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
//    vertex-descriptor buffer index, so those bytes are all the function reads of them).
// Then every fragment of D computes, from the same inputs, the value P wrote at the same sample, under the same mask, and
// writes nothing else: the attachments after D are the attachments after P. Nothing is dropped otherwise.
// The bytes are read at encode time (Core Animation writes its vertices before it encodes the draw that reads them).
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
  bool set = false, isBytes = false;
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
  // stage: the bridge's numbering, 1 vertex, 2 fragment; anything else marks the state changed.
  void setBuffer(uint32_t stage, uint64_t index, const void *object, const uint8_t *base, uint64_t length,
                 uint64_t offset) {
    Slot *s = slot(stage, index);
    if (!s) return;
    const bool same = s->set && !s->isBytes && s->object == object && s->offset == offset;
    s->set = true; s->isBytes = false; s->object = object; s->base = base; s->length = length; s->offset = offset;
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
    s->set = true; s->isBytes = true; s->object = nullptr; s->base = nullptr; s->length = n; s->offset = 0;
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

  // A draw: true when it repeats the draw before it and is left out. index: the index bytes from the draw's offset
  // (null for an unindexed draw), indexBytes how many the buffer holds past it.
  bool draw(const Call &call, const uint8_t *index, uint64_t indexBytes, bool forceOff = false) {
    Counters &c = counters();
    c.draws++;
    std::vector<uint8_t> now;
    bool eligible = !forceOff && enabled() && idempotent_ && !visibility_ && pipeline_;
    if (eligible) eligible = fetch(call, index, indexBytes, now);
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
  bool fetch(const Call &call, const uint8_t *index, uint64_t indexBytes, std::vector<uint8_t> &out) {
    const uint64_t cap = 1u << 16;
    int64_t lo = 0, hi = -1;
    if (call.count == 0 || call.instances == 0 || call.count > cap) return false;
    if (call.indexed) {
      const uint64_t size = call.indexType == 0 ? 2 : 4;  // MTLIndexTypeUInt16 0, UInt32 1
      if (!index || indexBytes < call.count * size) return false;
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
    if (lo < 0 || hi < lo || (uint64_t)(hi - lo) > cap) return false;
    if (!layouts_) return true;
    for (uint64_t i = 0; i < kSlots; i++) {
      const Layout &l = layouts_[i];
      if (!l.used) continue;
      const Slot &s = slots_[0][i];
      if (!s.set) return false;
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
