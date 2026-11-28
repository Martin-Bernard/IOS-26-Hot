// davinci perf8: host test of Elide.h (M2V_ELIDE). Renders the same stream of draws with and without leaving out exact
// repeats, on a CPU rasterizer that follows Metal's rules for the cases at hand (opaque overwrite, source-over blend),
// and compares the pixels byte for byte. Also proves the test can fail: a naive elider that ignores the blend state
// changes pixels. Build: c++ -std=c++17 -O1 -o elide_test elide_test.cpp && ./elide_test  (prints ELIDE_TEST_OK)
#include "Elide.h"
#include "Ranges.h"
#include <cstdio>
#include <cmath>

static int failures = 0;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); failures++; } } while (0)

enum { W = 64, H = 96 };
struct Vertex { float pos[4]; float a[2]; float b[2]; uint16_t color[4]; uint8_t pad[8]; };  // stride 48, like CA's VfxXh
static_assert(sizeof(Vertex) == 48, "stride");

static uint16_t half(float f) {  // exact for 0, 1 and k/255 values used here is not needed: we only copy bits
  uint32_t x; memcpy(&x, &f, 4);
  const uint32_t sign = (x >> 16) & 0x8000; int e = ((x >> 23) & 0xff) - 127 + 15; uint32_t m = (x >> 13) & 0x3ff;
  if (e <= 0) return (uint16_t)sign;
  if (e >= 31) return (uint16_t)(sign | 0x7c00);
  return (uint16_t)(sign | (e << 10) | m);
}
static float unhalf(uint16_t h) {
  const int e = (h >> 10) & 0x1f; const int m = h & 0x3ff; float v = e ? std::ldexp(1.0f + m / 1024.0f, e - 15) : std::ldexp(m / 1024.0f, -14);
  return (h & 0x8000) ? -v : v;
}

struct Pipeline { bool blend; elide::Layout layouts[elide::kSlots]; };
struct Gpu {  // the stream, as the bridge would see it
  uint32_t fb[W * H];
  const Pipeline *pipe = nullptr;
  const uint8_t *vb = nullptr; uint64_t vbOffset = 0;
  void clear(uint32_t c) { for (auto &p : fb) p = c; }
  void drawIndexed(const uint16_t *idx, int count) {
    // Quads only: the bounding box of the indexed vertices (axis-aligned), colour of the first vertex.
    float x0 = 1e9f, y0 = 1e9f, x1 = -1e9f, y1 = -1e9f; const Vertex *first = nullptr;
    for (int i = 0; i < count; i++) {
      const Vertex *v = (const Vertex *)(vb + vbOffset) + idx[i];
      if (!first) first = v;
      x0 = std::fmin(x0, v->pos[0]); x1 = std::fmax(x1, v->pos[0]); y0 = std::fmin(y0, v->pos[1]); y1 = std::fmax(y1, v->pos[1]);
    }
    float c[4]; for (int k = 0; k < 4; k++) c[k] = unhalf(first->color[k]);
    for (int y = 0; y < H; y++) for (int x = 0; x < W; x++) {
      const float px = x + 0.5f, py = y + 0.5f;
      if (px < x0 || px >= x1 || py < y0 || py >= y1) continue;
      uint32_t &d = fb[y * W + x]; float out[4];
      for (int k = 0; k < 4; k++) {
        const float dst = ((d >> (8 * k)) & 0xff) / 255.0f;
        out[k] = pipe->blend ? c[k] + dst * (1.0f - c[3]) : c[k];  // premultiplied source-over, or overwrite
      }
      uint32_t w = 0; for (int k = 0; k < 4; k++) w |= (uint32_t)std::lround(std::fmin(1.0f, std::fmax(0.0f, out[k])) * 255.0f) << (8 * k);
      d = w;
    }
  }
};

static void quad(Vertex *v, float x0, float y0, float x1, float y1, float r, float g, float b, float a) {
  const float xs[4] = {x0, x1, x0, x1}, ys[4] = {y0, y0, y1, y1};
  for (int i = 0; i < 4; i++) {
    memset(&v[i], 0, sizeof v[i]); v[i].pos[0] = xs[i]; v[i].pos[1] = ys[i]; v[i].pos[3] = 1;
    v[i].color[0] = half(r); v[i].color[1] = half(g); v[i].color[2] = half(b); v[i].color[3] = half(a);
  }
}

// One encoder: the scene's draws, each "setVertexBufferOffset + drawIndexed", like Core Animation's runs of A2Xhfs.
struct Scene { std::vector<Vertex> vertices; std::vector<int> pipeOf; };
static const uint16_t kQuad[6] = {0, 1, 2, 2, 1, 3};

static uint64_t render(const Scene &sc, const Pipeline *pipes, int mode, uint32_t *out) {
  // mode 0: every draw; 1: Elide.h; 2: naive (repeats left out whatever the pipeline)
  Gpu gpu; gpu.clear(0xff202020); gpu.vb = (const uint8_t *)sc.vertices.data();
  elide::Track track; const uint64_t before = elide::counters().elided.load();
  const int draws = (int)sc.pipeOf.size(); const Pipeline *bound = nullptr; std::vector<uint8_t> last; int lastPipe = -1;
  uint64_t naive = 0;
  for (int i = 0; i < draws; i++) {
    const Pipeline *p = &pipes[sc.pipeOf[i]];
    if (p != bound) { bound = p; gpu.pipe = p; track.setPipeline(p, p->layouts, !p->blend); }
    const uint64_t off = (uint64_t)i * 4 * sizeof(Vertex);
    gpu.vbOffset = off;
    track.setBuffer(1, 1, sc.vertices.data(), (const uint8_t *)sc.vertices.data(), sc.vertices.size() * sizeof(Vertex), off);
    elide::Call call; call.indexed = 1; call.type = 3; call.count = 6; call.instances = 1; call.indexType = 0;
    bool skip = false;
    if (mode == 1) skip = track.draw(call, (const uint8_t *)kQuad, sizeof kQuad);
    if (mode == 2) {
      std::vector<uint8_t> now((const uint8_t *)&sc.vertices[4 * i], (const uint8_t *)&sc.vertices[4 * i + 4]);
      skip = sc.pipeOf[i] == lastPipe && now == last; last = now; lastPipe = sc.pipeOf[i]; naive += skip;
    }
    if (!skip) gpu.drawIndexed(kQuad, 6);
  }
  memcpy(out, gpu.fb, sizeof gpu.fb);
  return mode == 2 ? naive : elide::counters().elided.load() - before;
}

int main() {
  Pipeline pipes[2] = {};
  for (auto &p : pipes) { p.layouts[1].used = true; p.layouts[1].stride = 48; p.layouts[1].step = 1; p.layouts[1].extent = 48; }
  pipes[0].blend = false;  // PBGRAXm_A2Xhfs: opaque overwrite
  pipes[1].blend = true;   // PBGRABsovXm_A2Xhfs: source-over
  Scene sc;
  auto add = [&](int pipe, float x0, float y0, float x1, float y1, float r, float g, float b, float a) {
    Vertex v[4]; quad(v, x0, y0, x1, y1, r, g, b, a); sc.vertices.insert(sc.vertices.end(), v, v + 4); sc.pipeOf.push_back(pipe);
  };
  // 9 full-frame opaque fills: 1 white then 8 times the grouped background (CA's stack of container layers).
  add(0, 0, 0, W, H, 1, 1, 1, 1);
  for (int k = 0; k < 8; k++) add(0, 0, 0, W, H, 242 / 255.f, 242 / 255.f, 247 / 255.f, 1);
  // cells: two equal opaque rects in a row, then a different one.
  add(0, 4, 10, 60, 30, 1, 1, 1, 1); add(0, 4, 10, 60, 30, 1, 1, 1, 1); add(0, 4, 40, 60, 60, 1, 1, 1, 1);
  // a translucent dimming drawn twice: must stay twice.
  add(1, 0, 0, W, H, 0, 0, 0, 0.25f); add(1, 0, 0, W, H, 0, 0, 0, 0.25f);
  // an opaque repeat after the translucent pair: the reference was broken by the blended draws, so it stays.
  add(0, 4, 70, 60, 90, 0.2f, 0.4f, 0.8f, 1); add(0, 4, 70, 60, 90, 0.2f, 0.4f, 0.8f, 1);

  static uint32_t all[W * H], elided[W * H], naive[W * H];
  render(sc, pipes, 0, all);
  const uint64_t n = render(sc, pipes, 1, elided);
  const uint64_t m = render(sc, pipes, 2, naive);
  CHECK(!memcmp(all, elided, sizeof all));          // pixel-identical
  CHECK(n == 7 + 1 + 1);                              // 7 of the 8 grey repeats, 1 cell, 1 opaque after the pair
  CHECK(m > n);                                       // the naive elider also drops the 2nd dimming...
  CHECK(memcmp(all, naive, sizeof all) != 0);         // ...and changes pixels: the comparison can fail

  // Unit rules.
  {
    elide::Track t; elide::Call c; c.indexed = 1; c.count = 6; c.instances = 1; c.type = 3;
    Vertex v[8]; quad(v, 0, 0, 8, 8, 1, 0, 0, 1); quad(v + 4, 0, 0, 8, 8, 1, 0, 0, 1);
    t.setPipeline(&pipes[0], pipes[0].layouts, true);
    t.setBuffer(1, 1, v, (const uint8_t *)v, sizeof v, 0);
    CHECK(!t.draw(c, (const uint8_t *)kQuad, 12));
    t.setOffset(1, 1, 4 * sizeof(Vertex));
    CHECK(t.draw(c, (const uint8_t *)kQuad, 12));      // same bytes at another offset: left out
    v[5].color[1] = half(0.5f);
    CHECK(!t.draw(c, (const uint8_t *)kQuad, 12));     // one channel of one vertex differs: drawn
    CHECK(t.draw(c, (const uint8_t *)kQuad, 12));      // its exact repeat: left out
    const uint8_t frag[4] = {1, 2, 3, 4}; t.setBytes(2, 0, frag, 4);
    CHECK(!t.draw(c, (const uint8_t *)kQuad, 12));     // fragment bytes changed: drawn
    t.setBytes(2, 0, frag, 4);
    CHECK(t.draw(c, (const uint8_t *)kQuad, 12));      // the same bytes set again: left out
    const double sc1[4] = {0, 0, 4, 4}; t.setValues(1, sc1, 4);
    CHECK(!t.draw(c, (const uint8_t *)kQuad, 12));     // scissor changed: drawn
    t.setTexture(2, 0, &pipes[1]);
    CHECK(!t.draw(c, (const uint8_t *)kQuad, 12));     // texture changed: drawn
    t.changed();
    CHECK(!t.draw(c, (const uint8_t *)kQuad, 12));     // any other state: drawn
    elide::Call c2 = c; c2.baseVertex = 4; t.setOffset(1, 1, 0);
    CHECK(!t.draw(c2, (const uint8_t *)kQuad, 12));    // base vertex differs (vertex_id): drawn
    t.setVisibility(true);
    CHECK(!t.draw(c2, (const uint8_t *)kQuad, 12)); CHECK(!t.draw(c2, (const uint8_t *)kQuad, 12));  // counting: never
    t.setVisibility(false);
    t.setPipeline(&pipes[1], pipes[1].layouts, false);
    CHECK(!t.draw(c2, (const uint8_t *)kQuad, 12)); CHECK(!t.draw(c2, (const uint8_t *)kQuad, 12));  // not idempotent
    t.setPipeline(&pipes[0], pipes[0].layouts, true);
    CHECK(!t.draw(c2, (const uint8_t *)kQuad, 12));
    CHECK(!t.draw(c2, nullptr, 0));                    // no readable indices: drawn
    CHECK(!t.draw(c2, (const uint8_t *)kQuad, 12));
    CHECK(!t.draw(c2, (const uint8_t *)kQuad, 6));     // index bytes short: drawn
    t.setBuffer(1, 1, v, nullptr, sizeof v, 0);        // a buffer the CPU cannot read: compared as the same memory
    CHECK(!t.draw(c, (const uint8_t *)kQuad, 12)); CHECK(t.draw(c, (const uint8_t *)kQuad, 12));
    t.setOffset(1, 1, 4 * sizeof(Vertex));             // same bytes elsewhere, but unreadable: drawn
    CHECK(!t.draw(c, (const uint8_t *)kQuad, 12));
    // a buffer a GPU write reached (cpu false at bind): equal bytes at another offset are not enough
    quad(v + 4, 0, 0, 8, 8, 1, 0, 0, 1); memcpy(&v[4], &v[0], 4 * sizeof(Vertex));
    t.setBuffer(1, 1, v, (const uint8_t *)v, sizeof v, 0, false);
    CHECK(!t.draw(c, (const uint8_t *)kQuad, 12));
    t.setOffset(1, 1, 4 * sizeof(Vertex));
    CHECK(!t.draw(c, (const uint8_t *)kQuad, 12));
    t.setOffset(1, 1, 4 * sizeof(Vertex));
    CHECK(t.draw(c, (const uint8_t *)kQuad, 12));      // same buffer, same offset: left out
    // the check asked at the draw (a GPU write seen after the bind)
    static bool written = false;
    t.setCheck([](const void *, uint64_t, uint64_t) { return !written; });
    t.setBuffer(1, 1, v, (const uint8_t *)v, sizeof v, 0);
    CHECK(!t.draw(c, (const uint8_t *)kQuad, 12));
    written = true; t.setOffset(1, 1, 4 * sizeof(Vertex));
    CHECK(!t.draw(c, (const uint8_t *)kQuad, 12));     // equal bytes, but no longer the GPU's view: drawn
    written = false; t.setCheck(nullptr);
    // indices the CPU cannot vouch for: the same index buffer and offset, and vertex buffers by identity
    t.setBuffer(1, 1, v, (const uint8_t *)v, sizeof v, 0);
    int ib = 0;
    CHECK(!t.draw(c, nullptr, 0, false, &ib, 0)); CHECK(t.draw(c, nullptr, 0, false, &ib, 0));
    CHECK(!t.draw(c, nullptr, 0, false, &ib, 12));     // another index offset: drawn
    t.setOffset(1, 1, 4 * sizeof(Vertex));
    CHECK(!t.draw(c, nullptr, 0, false, &ib, 12));     // another vertex offset (bytes equal, range unknown): drawn
    // a compute dispatch seen anywhere: identities only
    elide::counters().contentOff = true;
    t.setOffset(1, 1, 0); CHECK(!t.draw(c, (const uint8_t *)kQuad, 12, false, &ib, 0));
    t.setOffset(1, 1, 4 * sizeof(Vertex)); CHECK(!t.draw(c, (const uint8_t *)kQuad, 12, false, &ib, 0));  // equal bytes: drawn
    CHECK(t.draw(c, (const uint8_t *)kQuad, 12, false, &ib, 0));                                       // same memory: left out
    CHECK(!t.draw(c, (const uint8_t *)kQuad, 12)); CHECK(!t.draw(c, (const uint8_t *)kQuad, 12));      // no index identity
    elide::counters().contentOff = false;
    t.setBuffer(1, 1, v, (const uint8_t *)v, sizeof v, 4 * sizeof(Vertex));
    elide::Call far = c; far.baseVertex = 1;            // reaches past the buffer: drawn
    CHECK(!t.draw(far, (const uint8_t *)kQuad, 12)); CHECK(!t.draw(far, (const uint8_t *)kQuad, 12));
  }
  {
    // perf11: view() asks the check only for the bytes [offset + from, offset + to) the caller reads (a compute dispatch
    // marks only the bytes its kernel may write); the compare path asks for the whole buffer.
    static uint64_t wlo = 0, whi = 0;
    static int asked = 0;
    elide::Track u;
    u.setCheck([](const void *, uint64_t from, uint64_t to) { asked++; return !(from < whi && wlo < to); });
    static uint8_t buf[256] = {};
    u.setBuffer(1, 3, buf, buf, sizeof buf, 64);
    const uint8_t *p = nullptr; uint64_t n = 0;
    wlo = 0; whi = 64;
    CHECK(u.view(3, p, n, 0, 40) && p == buf + 64 && n == 192);  // written before the offset: readable
    CHECK(u.view(3, p, n));                                      // and the whole rest too
    wlo = 100; whi = 120;
    CHECK(u.view(3, p, n, 0, 36));                               // [64,100): clear
    CHECK(!u.view(3, p, n, 0, 37));                              // [64,101) meets [100,120)
    CHECK(!u.view(3, p, n, 40, 80));                             // [104,144) inside it
    CHECK(u.view(3, p, n, 56, 96));                              // [120,160): after it
    CHECK(!u.view(3, p, n));                                     // the whole rest meets it
    CHECK(!u.view(3, p, n, 0, UINT64_MAX));
    CHECK(asked == 8);
    wlo = whi = 0;
  }
  {
    // perf11: Ranges.h against a byte map. Soundness: any byte a mark reached is reported (hit), or the buffer turned whole;
    // merging never reports a byte no mark reached across a gap (two apart ranges stay apart).
    uint32_t seed = 12345;
    auto rnd = [&](uint32_t m) { seed = seed * 1103515245u + 12345u; return (seed >> 8) % m; };
    int wholes = 0, trials = 0, exact = 0;
    for (int trial = 0; trial < 4000; trial++) {
      const uint64_t length = 1 + rnd(512);
      ranges::Written w;
      bool map[512] = {}, whole = false;
      const int marks = 1 + (int)rnd(12);
      for (int k = 0; k < marks && !whole; k++) {
        const uint64_t a = rnd(600), b = a + rnd(80);
        whole = w.mark(a, b, length);
        for (uint64_t x = a; x < b && x < length; x++) map[x] = true;
      }
      if (whole) { wholes++; continue; }
      trials++;
      bool same = true;
      for (uint64_t x = 0; x < length; x++) {
        if (map[x] && !w.hit(x, x + 1)) { CHECK(!"marked byte not reported"); same = false; }
        if (!map[x] && w.hit(x, x + 1)) same = false;  // allowed only where two marks touched (b == a): never here
      }
      for (int q = 0; q < 8; q++) {  // spans
        const uint64_t a = rnd(600), b = a + rnd(100);
        bool any = false;
        for (uint64_t x = a; x < b && x < length; x++) any |= map[x];
        if (any) CHECK(w.hit(a, b));
        if (!any && w.hit(a, b)) same = false;
      }
      CHECK(w.n <= ranges::Written::kMax);
      exact += same;
    }
    CHECK(trials > 1000 && wholes > 0);
    CHECK(exact == trials);  // the union is exact: touching ranges merge, apart ones stay apart
    printf("ranges: %d trials exact %d, %d turned whole\n", trials, exact, wholes);
  }
  printf("pixels %dx%d: all draws vs left-out repeats identical=%d, left out %llu of %zu; naive elider left out %llu, identical=%d\n", W, H,
         !memcmp(all, elided, sizeof all), (unsigned long long)n, sc.pipeOf.size(), (unsigned long long)m, !memcmp(all, naive, sizeof all));
  if (failures) { printf("ELIDE_TEST_FAIL %d\n", failures); return 1; }
  printf("ELIDE_TEST_OK\n");
  return 0;
}
