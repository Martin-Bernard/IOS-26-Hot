// davinci perf8: leave out a draw that repeats, exactly, the draw just before it in the same render encoder (M2V_ELIDE,
// on unless the process's environment has M2V_ELIDE=0, e.g. a line of its /var/local/mtl2-env-<process>).
//
// Why: scrolling Settings, Core Animation's plain fill A2Xhfs comes 3 to 9 times in a row at the head of the full-screen
// passes (PASS ... A2Xhfs{0:fo,1:0o}/i6x1@0,0,1125x2436*9); the family costs ~20 ms of the ~52 ms of a frame (perf7m).
// Apple's GPU removes such overdraw by itself (hidden surface removal); the A618 draws every one.
//
// Rule (pixel-exact): a draw D is left out when the draw P recorded just before it in the encoder
//  - has the same pipeline, and that pipeline's redraw is idempotent: metal2vulkan's RenderPipelineState::redraw_changes()
//    is 0 (no color blended, no color read back by the fragment function - input attachment, rasterization-order access,
//    interlocked storage, imageblock -, no memory written by a stage, no depth or stencil format, no tessellation,
//    amplification or rasterizer discard);
//  - has every other input the same: no state set between them but vertex-stage buffers the pipeline's vertex
//    descriptor fetches from, fragment and vertex buffers or bytes set again to what they were, the same textures and
//    samplers, the same viewport and scissor; no visibility counting; the same draw call (primitive type, counts,
//    first vertex, base vertex, base instance, index type);
//  - fetched the same bytes: the same index values, and the same bytes of every vertex-descriptor buffer over the
//    vertices (and instances) those indices reach (Metal forbids a vertex function's own buffer argument at a
//    vertex-descriptor buffer index, so those bytes are all the function reads of them). Bytes are compared only where
//    the CPU's view is the GPU's: setVertexBytes data, or a buffer the plugin never saw a GPU write to (no blit into
//    it, no compute dispatch in the process, no memory-writing render pipeline, no IOSurface, no buffer-backed target);
//    elsewhere the same buffer at the same offset is required (the same memory, read by both draws of one pass).
// Then every fragment of D computes, from the same inputs, the value P wrote at the same sample, under the same mask, and
// writes nothing else: the attachments after D are the attachments after P. Nothing is dropped otherwise.
// Residual assumption: no GPU work encoded AFTER the draw writes a compared buffer and runs BEFORE it (Metal's own rule for
// CPU-written data the GPU reads; Core Animation writes its vertices before it encodes the draw that reads them).
#pragma once
#include <atomic>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <vector>

namespace elide {

inline bool enabled() {
  static int on = -1;
  if (on < 0) {
    const char *v = getenv("M2V_ELIDE");
    on = !(v && v[0] == '0');
  }
  return on != 0;
}

struct Counters {
  std::atomic<uint64_t> draws{0}, eligible{0}, elided{0};
  std::atomic<bool> contentOff{false};  // a GPU write the plugin cannot bound happened: compare identities only
  // perf9: why (bit 1: a compute dispatch, or a compute encoder's heap, while heaps or residency sets make any buffer
  // reachable; bit 2: a memory-writing render pipeline in the same case). Without heaps or residency sets, a compute
  // function writes only the buffers and textures it is given or told to use for writing (Metal's rule for indirect
  // resources), and those are marked one by one (perf8 turned the comparison off for the whole process at the first dispatch).
  std::atomic<uint32_t> offWhy{0};
};
inline Counters &counters() {
  static Counters c;
  return c;
}

// A vertex-descriptor buffer index of the pipeline: stride, MTLVertexStepFunction (0 constant, 1 per vertex,
// 2 per instance, others refused), step rate, and the largest attribute offset + 16 (the widest vertex format).
struct Layout {
  bool used = false;
  uint32_t stride = 0, step = 1, rate = 1, extent = 0;
};
enum { kSlots = 31, kTextures = 32, kSamplers = 16 };

struct Slot {
  bool set = false, isBytes = false, cpu = false;  // cpu: its contents are the GPU's view (see the rule above)
  const void *object = nullptr;
  const uint8_t *base = nullptr;  // contents, null for a buffer the CPU cannot read
  uint64_t length = 0, offset = 0;
  std::vector<uint8_t> bytes;
};

// One draw: what the call names. first = vertexStart (unindexed) or 0.
struct Call {
  uint64_t indexed = 0, type = 0, count = 0, instances = 0, baseInstance = 0, first = 0, indexType = 0;
  int64_t baseVertex = 0;
  bool operator==(const Call &o) const {
    return indexed == o.indexed && type == o.type && count == o.count && instances == o.instances &&
           baseInstance == o.baseInstance && first == o.first && indexType == o.indexType && baseVertex == o.baseVertex;
  }
};

class Track {
 public:
  // Asked again at each draw for a buffer compared by its bytes: whether its CPU view is still the GPU's (the plugin may
  // have seen a GPU write to it since it was bound) over the bytes [from, to) of the buffer (perf11: a compute dispatch
  // marks only the bytes its kernel may write; to may be UINT64_MAX, the end of the buffer).
  using Check = bool (*)(const void *object, uint64_t from, uint64_t to);
  void setCheck(Check check) { check_ = check; }
  // stage: the bridge's numbering, 1 vertex, 2 fragment; anything else marks the state changed.
  void setBuffer(uint32_t stage, uint64_t index, const void *object, const uint8_t *base, uint64_t length,
                 uint64_t offset, bool cpu = true) {
    Slot *s = slot(stage, index);
    if (!s) return;
    const bool same = s->set && !s->isBytes && s->object == object && s->offset == offset;
    s->set = true; s->isBytes = false; s->object = object; s->base = base; s->length = length; s->offset = offset;
    s->cpu = cpu;
    s->bytes.clear();
    if (!same) touch(stage, index);
  }
  void setOffset(uint32_t stage, uint64_t index, uint64_t offset) {
    Slot *s = slot(stage, index);
    if (!s) return;
    if (!s->set || s->isBytes) { dirty_ = true; return; }
    const bool same = s->offset == offset;
    s->offset = offset;
    if (!same) touch(stage, index);
  }
  void setBytes(uint32_t stage, uint64_t index, const void *p, uint64_t n) {
    Slot *s = slot(stage, index);
    if (!s) return;
    const bool same = s->set && s->isBytes && s->bytes.size() == n && (n == 0 || !memcmp(s->bytes.data(), p, n));
    s->set = true; s->isBytes = true; s->cpu = true; s->object = nullptr; s->base = nullptr; s->length = n; s->offset = 0;
    if (!same) s->bytes.assign((const uint8_t *)p, (const uint8_t *)p + n);
    if (!same) touch(stage, index);
  }
  void setTexture(uint32_t stage, uint64_t index, const void *object) {
    const int st = stageOf(stage);
    if (st < 0 || index >= kTextures) { dirty_ = true; return; }
    if (textures_[st][index] != object) dirty_ = true;
    textures_[st][index] = object;
  }
  void setSampler(uint32_t stage, uint64_t index, const void *object) {
    const int st = stageOf(stage);
    if (st < 0 || index >= kSamplers) { dirty_ = true; return; }
    if (samplers_[st][index] != object) dirty_ = true;
    samplers_[st][index] = object;
  }
  // The pipeline (its identity, its vertex-descriptor buffers, null for none, and whether its redraw is idempotent).
  void setPipeline(const void *pipeline, const Layout *layouts, bool idempotent) {
    if (pipeline != pipeline_) dirty_ = true;
    pipeline_ = pipeline; layouts_ = layouts; idempotent_ = idempotent;
  }
  void setValues(int which, const double *v, int n) {  // 0 viewport (6), 1 scissor (4)
    if (which < 0 || which > 1 || n > 6) { dirty_ = true; return; }
    if (!valuesSet_[which] || memcmp(values_[which], v, sizeof(double) * n)) dirty_ = true;
    memcpy(values_[which], v, sizeof(double) * n);
    valuesSet_[which] = true;
  }
  void setVisibility(bool counting) { visibility_ = counting; dirty_ = true; }
  void changed() { dirty_ = true; }

  // perf9 (M2V_COVER): a vertex-stage buffer's bytes from its offset, where the CPU's view is the GPU's (the rule above);
  // perf11: the caller reads at most the bytes [from, to) after the offset, which alone are asked of the check.
  bool view(uint64_t index, const uint8_t *&p, uint64_t &avail, uint64_t from = 0, uint64_t to = UINT64_MAX) const {
    if (index >= kSlots) return false;
    const Slot &s = slots_[0][index];
    if (!s.set) return false;
    if (s.isBytes) { p = s.bytes.data(); avail = s.bytes.size(); return p != nullptr; }
    if (s.offset > s.length || from > to) return false;
    const uint64_t lo = s.offset + from < s.offset ? UINT64_MAX : s.offset + from;
    const uint64_t hi = s.offset + to < s.offset ? UINT64_MAX : s.offset + to;
    if (!s.cpu || !s.base || counters().contentOff.load(std::memory_order_relaxed) || (check_ && !check_(s.object, lo, hi)))
      return false;
    p = s.base + s.offset; avail = s.length - s.offset;
    return true;
  }
  const double *viewport() const { return valuesSet_[0] ? values_[0] : nullptr; }
  // Every buffer and texture bound to the vertex and fragment stages (a memory-writing pipeline may write them).
  template <class F> void forEachObject(F f) const {
    for (int st = 0; st < 2; st++) {
      for (int i = 0; i < kSlots; i++)
        if (slots_[st][i].set && !slots_[st][i].isBytes && slots_[st][i].object) f(slots_[st][i].object);
      for (int i = 0; i < kTextures; i++)
        if (textures_[st][i]) f(textures_[st][i]);
    }
  }

  // A draw: true when it repeats the draw before it and is left out. index: the index bytes from the draw's offset
  // (null for an unindexed draw, or where the CPU's view of the index buffer is not the GPU's), indexBytes how many the
  // buffer holds past it; indexObject/indexOffset: the index buffer and offset (compared as such when index is null).
  bool draw(const Call &call, const uint8_t *index, uint64_t indexBytes, bool forceOff = false,
            const void *indexObject = nullptr, uint64_t indexOffset = 0) {
    Counters &c = counters();
    c.draws++;
    std::vector<uint8_t> now;
    bool eligible = !forceOff && enabled() && idempotent_ && !visibility_ && pipeline_;
    if (eligible) eligible = fetch(call, index, indexBytes, indexObject, indexOffset, now);
    if (!eligible) { reference_ = false; return false; }
    c.eligible++;
    if (reference_ && !dirty_ && call == call_ && now == fetched_) { c.elided++; return true; }
    call_ = call; fetched_.swap(now); reference_ = true; dirty_ = false;
    return false;
  }

 private:
  static int stageOf(uint32_t stage) { return stage == 1 ? 0 : stage == 2 ? 1 : -1; }
  Slot *slot(uint32_t stage, uint64_t index) {
    const int st = stageOf(stage);
    if (st < 0 || index >= kSlots) { dirty_ = true; return nullptr; }
    return &slots_[st][index];
  }
  // A vertex-descriptor buffer of the current pipeline changed: its bytes are compared at the draw.
  void touch(uint32_t stage, uint64_t index) {
    if (stage == 1 && layouts_ && index < kSlots && layouts_[index].used) return;
    dirty_ = true;
  }
  static void append(std::vector<uint8_t> &out, const void *p, size_t n) {
    out.insert(out.end(), (const uint8_t *)p, (const uint8_t *)p + n);
  }
  // The same memory, named: buffer identity and offset (both draws of one pass read it at the same moment).
  static void identity(std::vector<uint8_t> &out, uint8_t tag, uint64_t i, const void *object, uint64_t offset) {
    const uint8_t mark[2] = {tag, (uint8_t)i};
    const uint64_t o = (uint64_t)(uintptr_t)object;
    append(out, mark, 2); append(out, &o, 8); append(out, &offset, 8);
  }
  bool fetch(const Call &call, const uint8_t *index, uint64_t indexBytes, const void *indexObject, uint64_t indexOffset,
             std::vector<uint8_t> &out) {
    const uint64_t cap = 1u << 16;
    int64_t lo = 0, hi = -1;
    bool named = false;  // the indices are compared by identity: the vertex range is unknown, buffers by identity too
    if (call.count == 0 || call.instances == 0 || call.count > cap) return false;
    const bool content = !counters().contentOff.load(std::memory_order_relaxed);
    if (call.indexed && (!index || !content)) {
      if (!indexObject) return false;
      identity(out, 0xEF, 0, indexObject, indexOffset);
      named = true;
    } else if (call.indexed) {
      const uint64_t size = call.indexType == 0 ? 2 : 4;  // MTLIndexTypeUInt16 0, UInt32 1
      if (indexBytes < call.count * size) return false;
      append(out, index, call.count * size);
      uint64_t mn = UINT64_MAX, mx = 0;
      for (uint64_t i = 0; i < call.count; i++) {
        uint64_t v;
        if (size == 2) { uint16_t h; memcpy(&h, index + 2 * i, 2); v = h; }
        else { uint32_t w; memcpy(&w, index + 4 * i, 4); v = w; }
        if (v < mn) mn = v;
        if (v > mx) mx = v;
      }
      lo = (int64_t)mn + call.baseVertex; hi = (int64_t)mx + call.baseVertex;
    } else {
      lo = (int64_t)call.first; hi = (int64_t)(call.first + call.count - 1);
    }
    if (!named && (lo < 0 || hi < lo || (uint64_t)(hi - lo) > cap)) return false;
    if (!layouts_) return true;
    for (uint64_t i = 0; i < kSlots; i++) {
      const Layout &l = layouts_[i];
      if (!l.used) continue;
      const Slot &s = slots_[0][i];
      if (!s.set) return false;
      if (s.isBytes && named) {  // inline data: all of it
        const uint8_t mark[2] = {0xEC, (uint8_t)i};
        append(out, mark, 2); append(out, s.bytes.data(), s.bytes.size());
        continue;
      }
      if (!s.isBytes && (named || !s.cpu || !s.base || !content || (check_ && !check_(s.object, 0, UINT64_MAX)))) {
        identity(out, 0xED, i, s.object, s.offset);
        continue;
      }
      const uint8_t *base = s.isBytes ? s.bytes.data() : s.base;
      if (!base) return false;
      const uint64_t stride = l.stride, span = stride > l.extent ? stride : l.extent;
      uint64_t from, to;
      if (l.step == 1) { from = (uint64_t)lo * stride; to = (uint64_t)hi * stride + span; }
      else if (l.step == 2) {
        const uint64_t r = l.rate ? l.rate : 1;
        from = (call.baseInstance / r) * stride; to = ((call.baseInstance + call.instances - 1) / r) * stride + span;
      } else if (l.step == 0) { from = 0; to = span; }
      else return false;
      const uint64_t start = s.offset + from, end = s.offset + to;
      if (end < start || end > s.length || end - start > cap) return false;
      const uint8_t mark[2] = {0xEE, (uint8_t)i};
      append(out, mark, 2);
      append(out, base + start, end - start);
      if (out.size() > 4 * cap) return false;
    }
    return true;
  }

  Check check_ = nullptr;
  Slot slots_[2][kSlots];
  const void *textures_[2][kTextures] = {};
  const void *samplers_[2][kSamplers] = {};
  const void *pipeline_ = nullptr;
  const Layout *layouts_ = nullptr;
  bool idempotent_ = false, visibility_ = false;
  double values_[2][6] = {};
  bool valuesSet_[2] = {false, false};
  bool dirty_ = true, reference_ = false;
  Call call_;
  std::vector<uint8_t> fetched_;
};

}  // namespace elide
