// davinci perf9: host test of Cover.h (M2V_COVER). A CPU rasterizer that follows Vulkan's rules where they matter here
// (sub-pixel snapping to 1/256 pixel, a sample on an edge covered by exactly one of two triangles sharing that edge, one sample
// per pixel at its centre) draws, opaque and without blending, random pairs of fills A then B, and B alone over the same
// background: wherever cover::covers says B leaves none of A visible, both images must be identical, byte for byte. The
// positions are computed for the rasterizer in another order of operations than Cover.h's (a GPU's rounding differs from
// the CPU's). A naive rule (B's vertex box holds A's) must fail, so the test can see a wrong rule.
#include "Cover.h"
#include <cstdio>
#include <random>
#include <vector>

static const int W = 64, H = 96;
struct Image { std::vector<uint32_t> px = std::vector<uint32_t>(W * H, 0xff102030u); };

static int64_t snap(double v) { return (int64_t)std::llround(v * 256.0); }

static bool topLeft(int64_t ax, int64_t ay, int64_t bx, int64_t by) { return by < ay || (by == ay && bx < ax); }

static void triangle(Image &img, const double x[3], const double y[3], uint32_t color) {
  int64_t X[3], Y[3];
  for (int i = 0; i < 3; i++) { X[i] = snap(x[i]); Y[i] = snap(y[i]); }
  int64_t area = (X[1] - X[0]) * (Y[2] - Y[0]) - (Y[1] - Y[0]) * (X[2] - X[0]);
  if (area == 0) return;
  if (area < 0) { std::swap(X[1], X[2]); std::swap(Y[1], Y[2]); }
  for (int py = 0; py < H; py++)
    for (int pxl = 0; pxl < W; pxl++) {
      const int64_t sx = (int64_t)pxl * 256 + 128, sy = (int64_t)py * 256 + 128;
      bool in = true;
      for (int e = 0; e < 3 && in; e++) {
        const int a = e, b = (e + 1) % 3;
        const int64_t w = (X[b] - X[a]) * (sy - Y[a]) - (Y[b] - Y[a]) * (sx - X[a]);
        if (w < 0 || (w == 0 && !topLeft(X[a], Y[a], X[b], Y[b]))) in = false;
      }
      if (in) img.px[py * W + pxl] = color;
    }
}

// The "GPU": position = mvp * a with its own order of operations, viewport transform, then the two triangles of 6 indices.
static void draw(Image &img, const float *verts, const uint32_t idx[6], const float mvp[16], const double vp[6], uint32_t color) {
  double x[6], y[6];
  for (int i = 0; i < 6; i++) {
    const float *a = verts + 12 * idx[i];
    float p[4];
    for (int r = 0; r < 4; r++) p[r] = std::fma(mvp[12 + r], a[3], std::fma(mvp[8 + r], a[2], std::fma(mvp[4 + r], a[1], mvp[r] * a[0])));
    x[i] = vp[0] + ((double)p[0] / p[3] + 1.0) * 0.5 * vp[2];
    y[i] = vp[1] + (1.0 - (double)p[1] / p[3]) * 0.5 * vp[3];
  }
  for (int t = 0; t < 2; t++) {
    const double tx[3] = {x[3 * t], x[3 * t + 1], x[3 * t + 2]}, ty[3] = {y[3 * t], y[3 * t + 1], y[3 * t + 2]};
    triangle(img, tx, ty, color);
  }
}

int main() {
  std::mt19937 rng(9);
  auto unit = [&](void) { return std::uniform_real_distribution<double>(0, 1)(rng); };
  auto pick = [&](int n) { return (int)(rng() % (uint32_t)n); };
  int covered = 0, identical = 0, mismatch = 0, naiveCovered = 0, naiveMismatch = 0, refusedB = 0;
  for (int it = 0; it < 6000; it++) {
    // Pixel coordinates of edges: whole pixels, half pixels (on the centres), or anywhere.
    auto coord = [&](int extent) {
      const int kind = pick(3);
      if (kind == 0) return (double)pick(extent + 1);
      if (kind == 1) return pick(extent) + 0.5;
      return unit() * extent;
    };
    // mvp: identity, or a scale + translation (Core Animation's pixel-to-clip matrix).
    float mvp[16] = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
    const bool pixelSpace = pick(2) == 0;
    if (pixelSpace) { mvp[0] = 2.0f / W; mvp[5] = -2.0f / H; mvp[12] = -1; mvp[13] = 1; }
    const double vp[6] = {0, 0, W, H, 0, 1};
    auto toInput = [&](double px, double py, float out[2]) {
      if (pixelSpace) { out[0] = (float)px; out[1] = (float)py; }
      else { out[0] = (float)(px / W * 2 - 1); out[1] = (float)(1 - py / H * 2); }
    };
    // 8 vertices of 12 floats (48 bytes): A's 4 then B's 4; colour half4 at byte 32 (float 8..9).
    std::vector<float> verts(8 * 12, 0.0f);
    auto rect = [&](int base, double x0, double y0, double x1, double y1, float z) {
      const double cx[4] = {x0, x1, x0, x1}, cy[4] = {y0, y0, y1, y1};
      for (int c = 0; c < 4; c++) {
        float *v = &verts[12 * (base + c)];
        float in[2];
        toInput(cx[c], cy[c], in);
        v[0] = in[0]; v[1] = in[1]; v[2] = z; v[3] = 1;
        const uint16_t col[4] = {0x3c00, 0x3800, 0x3400, 0x3c00};
        memcpy(&v[8], col, 8);
      }
    };
    double ax0 = coord(W), ax1 = coord(W), ay0 = coord(H), ay1 = coord(H);
    if (ax0 > ax1) std::swap(ax0, ax1);
    if (ay0 > ay1) std::swap(ay0, ay1);
    double bx0 = coord(W), bx1 = coord(W), by0 = coord(H), by1 = coord(H);
    if (bx0 > bx1) std::swap(bx0, bx1);
    if (by0 > by1) std::swap(by0, by1);
    if (pick(3) == 0) { bx0 = std::min(bx0, ax0); bx1 = std::max(bx1, ax1); by0 = std::min(by0, ay0); by1 = std::max(by1, ay1); }
    rect(0, ax0, ay0, ax1, ay1, 0.5f);
    rect(4, bx0, by0, bx1, by1, pick(10) == 0 ? 1.5f : 0.25f);
    // Triangulations: along either diagonal, any order; sometimes a broken one (not the two halves of the box).
    auto tri = [&](uint32_t base, uint32_t out[6]) {
      const uint32_t diag[2][6] = {{0, 1, 3, 0, 3, 2}, {1, 3, 2, 1, 2, 0}};
      const uint32_t broken[6] = {0, 1, 3, 0, 1, 2};
      const uint32_t *src = pick(8) == 0 ? broken : diag[pick(2)];
      for (int i = 0; i < 6; i++) out[i] = base + src[i];
      if (pick(2)) { std::swap(out[0], out[3]); std::swap(out[1], out[4]); std::swap(out[2], out[5]); }
      if (pick(2)) std::swap(out[1], out[2]);
    };
    uint32_t ia[6], ib[6];
    tri(0, ia);
    tri(4, ib);
    cover::Box a, b;
    const uint8_t *bytes = (const uint8_t *)verts.data();
    if (!cover::box(ia, 6, bytes, verts.size() * 4, 48, mvp, vp, a) || !cover::box(ib, 6, bytes, verts.size() * 4, 48, mvp, vp, b)) {
      refusedB++;
      continue;
    }
    Image both, alone;
    draw(both, verts.data(), ia, mvp, vp, 0xff0000ffu);
    draw(both, verts.data(), ib, mvp, vp, 0xff00ff00u);
    draw(alone, verts.data(), ib, mvp, vp, 0xff00ff00u);
    const bool same = both.px == alone.px;
    if (cover::covers(b, a)) {
      covered++;
      if (same) identical++;
      else mismatch++;
    }
    const bool naive = b.x0 <= a.x0 && b.x1 >= a.x1 && b.y0 <= a.y0 && b.y1 >= a.y1;
    if (naive) {
      naiveCovered++;
      if (!same) naiveMismatch++;
    }
  }
  // Unit checks on the shapes Core Animation sends: a full-screen quad in pixels over another.
  int units = 0, unitsOk = 0;
  {
    const float mvp[16] = {2.0f / 1125, 0, 0, 0, 0, -2.0f / 2436, 0, 0, 0, 0, 1, 0, -1, 1, 0, 1};
    const double vp[6] = {0, 0, 1125, 2436, 0, 1};
    float v[8 * 12] = {};
    auto put = [&](int i, float x, float y) { v[12 * i] = x; v[12 * i + 1] = y; v[12 * i + 3] = 1; };
    put(0, 0, 0); put(1, 1125, 0); put(2, 0, 2436); put(3, 1125, 2436);
    put(4, 48, 78); put(5, 1077, 78); put(6, 48, 234); put(7, 1077, 234);
    const uint32_t full[6] = {0, 1, 2, 2, 1, 3}, cell[6] = {4, 5, 6, 6, 5, 7};
    cover::Box f, c;
    const uint8_t *bytes = (const uint8_t *)v;
    units++; unitsOk += cover::box(full, 6, bytes, sizeof v, 48, mvp, vp, f) && f.rect;
    units++; unitsOk += cover::box(cell, 6, bytes, sizeof v, 48, mvp, vp, c) && c.rect;
    units++; unitsOk += cover::covers(f, c);   // a full-screen fill hides a cell drawn before it
    units++; unitsOk += !cover::covers(c, f);  // a cell does not hide the full screen
    units++; unitsOk += cover::covers(f, f);   // nor does the same rectangle fail
    float w2[8 * 12];
    memcpy(w2, v, sizeof v);
    w2[3] = 2;  // w != 1: refused
    cover::Box r;
    units++; unitsOk += !cover::box(full, 6, (const uint8_t *)w2, sizeof w2, 48, mvp, vp, r);
    const double half[6] = {0.5, 0, 1125, 2436, 0, 1};
    units++; unitsOk += cover::box(full, 6, bytes, sizeof v, 48, mvp, half, r) && !r.rect;  // not a whole-pixel viewport
    const uint32_t past[6] = {0, 1, 2, 2, 1, 9};
    units++; unitsOk += !cover::box(past, 6, bytes, sizeof v, 48, mvp, vp, r);  // an index past the bytes
  }
  // perf11: stacks of opaque fills of one pipeline drawn through the encoder's hold (each readable fill held until the next
  // draw, left out when that draw covers it, recorded otherwise; the last one recorded at the end), against all of them drawn.
  // Stack 0 is the 25 ms pass's: 9 fills, each the whole target. The others mix whole-target fills and random rectangles.
  int stacks = 0, stacksSame = 0, stackDropped = 0, firstDropped = -1;
  for (int s = 0; s < 400; s++) {
    const int n = s == 0 ? 9 : 2 + pick(10);
    const float mvp[16] = {2.0f / W, 0, 0, 0, 0, -2.0f / H, 0, 0, 0, 0, 1, 0, -1, 1, 0, 1};
    const double vp[6] = {0, 0, W, H, 0, 1};
    std::vector<float> verts(n * 4 * 12, 0.0f);
    std::vector<uint32_t> idx(n * 6);
    for (int k = 0; k < n; k++) {
      double x0 = 0, y0 = 0, x1 = W, y1 = H;
      if (s != 0 && pick(2) == 0) {
        auto c = [&](int e) { return pick(2) ? (double)pick(e + 1) : unit() * e; };
        x0 = c(W); x1 = c(W); y0 = c(H); y1 = c(H);
        if (x0 > x1) std::swap(x0, x1);
        if (y0 > y1) std::swap(y0, y1);
      }
      const double cx[4] = {x0, x1, x0, x1}, cy[4] = {y0, y0, y1, y1};
      for (int c = 0; c < 4; c++) {
        float *v = &verts[12 * (4 * k + c)];
        v[0] = (float)cx[c]; v[1] = (float)cy[c]; v[2] = 0.5f; v[3] = 1;
      }
      const uint32_t q[6] = {0, 1, 3, 0, 3, 2};
      for (int i = 0; i < 6; i++) idx[6 * k + i] = 4 * k + q[i];
    }
    const uint8_t *bytes = (const uint8_t *)verts.data();
    auto color = [](int k) { return 0xff000000u | ((uint32_t)(k + 1) * 0x2f3a71u & 0xffffffu); };
    Image all, held;
    for (int k = 0; k < n; k++) draw(all, verts.data(), &idx[6 * k], mvp, vp, color(k));
    int h = -1, dropped = 0;
    cover::Box hb;
    for (int k = 0; k < n; k++) {
      cover::Box bk;
      const bool ok = cover::box(&idx[6 * k], 6, bytes, verts.size() * 4, 48, mvp, vp, bk);
      if (h >= 0) {
        if (ok && cover::covers(bk, hb)) dropped++;
        else draw(held, verts.data(), &idx[6 * h], mvp, vp, color(h));
      }
      if (ok) { h = k; hb = bk; }
      else { h = -1; draw(held, verts.data(), &idx[6 * k], mvp, vp, color(k)); }
    }
    if (h >= 0) draw(held, verts.data(), &idx[6 * h], mvp, vp, color(h));
    stacks++;
    stacksSame += held.px == all.px;
    stackDropped += dropped;
    if (s == 0) firstDropped = dropped;
  }
  printf("cover stacks: %d stacks, identical %d, fills left out %d; the 9 whole-target fills: %d left out\n", stacks, stacksSame,
         stackDropped, firstDropped);
  printf("cover: %d pairs B hides A (rule), identical %d, mismatch %d; naive box rule %d, mismatch %d; refused %d; units %d/%d\n",
         covered, identical, mismatch, naiveCovered, naiveMismatch, refusedB, unitsOk, units);
  const bool ok = covered > 100 && mismatch == 0 && naiveMismatch > 0 && unitsOk == units && stacksSame == stacks &&
                  firstDropped == 8 && stackDropped > 400;
  printf(ok ? "COVER_TEST_OK\n" : "COVER_TEST_FAILED\n");
  return ok ? 0 : 1;
}
