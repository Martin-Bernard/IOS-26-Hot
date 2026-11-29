// davinci perf12: host test of NoLoad.h (M2V_NOLOAD). The rasterizer of cover_test.cpp (Vulkan's rules where they matter:
// snapping to 1/256 pixel, an edge sample covered by exactly one of two triangles sharing it, one sample at the pixel centre)
// draws one fill over a background whose every pixel differs: wherever noload::fills says the draw overwrites the target, no
// background pixel may remain (then LOAD and DONT_CARE store the same image). A naive rule (the rectangle holds the target's
// pixel centres, edges allowed on them) must miss pixels, so the test can see a wrong rule.
#include "NoLoad.h"
#include <cstdio>
#include <cstring>
#include <random>
#include <vector>

static const int W = 64, H = 96;
static const uint32_t BG = 0xff102030u;

static int64_t snap(double v) { return (int64_t)std::llround(v * 256.0); }
static bool topLeft(int64_t ax, int64_t ay, int64_t bx, int64_t by) { return by < ay || (by == ay && bx < ax); }

static void triangle(std::vector<uint32_t> &img, const double x[3], const double y[3], uint32_t color) {
  int64_t X[3], Y[3];
  for (int i = 0; i < 3; i++) { X[i] = snap(x[i]); Y[i] = snap(y[i]); }
  int64_t area = (X[1] - X[0]) * (Y[2] - Y[0]) - (Y[1] - Y[0]) * (X[2] - X[0]);
  if (area == 0) return;
  if (area < 0) { std::swap(X[1], X[2]); std::swap(Y[1], Y[2]); }
  for (int py = 0; py < H; py++)
    for (int px = 0; px < W; px++) {
      const int64_t sx = (int64_t)px * 256 + 128, sy = (int64_t)py * 256 + 128;
      bool in = true;
      for (int e = 0; e < 3 && in; e++) {
        const int a = e, b = (e + 1) % 3;
        const int64_t wv = (X[b] - X[a]) * (sy - Y[a]) - (Y[b] - Y[a]) * (sx - X[a]);
        if (wv < 0 || (wv == 0 && !topLeft(X[a], Y[a], X[b], Y[b]))) in = false;
      }
      if (in) img[py * W + px] = color;
    }
}

static void draw(std::vector<uint32_t> &img, const float *verts, const uint32_t idx[6], const float mvp[16], const double vp[6]) {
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
    triangle(img, tx, ty, 0xff00ff00u);
  }
}

int main() {
  std::mt19937 rng(12);
  auto unit = [&]() { return std::uniform_real_distribution<double>(0, 1)(rng); };
  auto pick = [&](int n) { return (int)(rng() % (uint32_t)n); };
  int fit = 0, full = 0, missed = 0, naiveFit = 0, naiveMissed = 0, unread = 0;
  for (int it = 0; it < 20000; it++) {
    // Edges near the target's: on a pixel edge, on a centre, within 1/16 of a centre, or anywhere a pixel around.
    auto edge = [&](double at) {
      switch (pick(5)) {
        case 0: return at + (pick(3) - 1);
        case 1: return at + 0.5 * (pick(3) - 1);
        case 2: return at + (pick(2) ? 0.5 : -0.5) + (unit() - 0.5) / 8;
        case 3: return at + (unit() - 0.5) * 3;
        default: return at - 0.4375 + (pick(3) - 1) / 256.0;
      }
    };
    const double x0 = edge(0), y0 = edge(0), x1 = edge(W), y1 = edge(H);
    float mvp[16] = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
    const bool pixelSpace = pick(2) == 0;
    if (pixelSpace) { mvp[0] = 2.0f / W; mvp[5] = -2.0f / H; mvp[12] = -1; mvp[13] = 1; }
    const double vp[6] = {0, 0, W, H, 0, 1};
    std::vector<float> verts(4 * 12, 0.0f);
    const double cx[4] = {x0, x1, x0, x1}, cy[4] = {y0, y0, y1, y1};
    for (int c = 0; c < 4; c++) {
      float *v = &verts[12 * c];
      if (pixelSpace) { v[0] = (float)cx[c]; v[1] = (float)cy[c]; }
      else { v[0] = (float)(cx[c] / W * 2 - 1); v[1] = (float)(1 - cy[c] / H * 2); }
      v[2] = 0.25f; v[3] = 1;
      const uint16_t col[4] = {0x3c00, 0x3c00, 0x3c00, 0x3c00};
      memcpy(&v[8], col, 8);
    }
    const uint32_t diag[2][6] = {{0, 1, 3, 0, 3, 2}, {1, 3, 2, 1, 2, 0}};
    uint32_t idx[6];
    memcpy(idx, diag[pick(2)], sizeof idx);
    if (pick(2)) { std::swap(idx[0], idx[3]); std::swap(idx[1], idx[4]); std::swap(idx[2], idx[5]); }
    cover::Box b;
    if (!cover::box(idx, 6, (const uint8_t *)verts.data(), verts.size() * 4, 48, mvp, vp, b) || !b.rect) { unread++; continue; }
    std::vector<uint32_t> img(W * H, BG);
    draw(img, verts.data(), idx, mvp, vp);
    bool all = true;
    for (uint32_t p : img) if (p == BG) { all = false; break; }
    if (all) full++;
    if (noload::viewportHolds(vp, W, H) && noload::fills(b, W, H)) { fit++; if (!all) missed++; }
    const bool naive = b.x0 <= 0.5 && b.y0 <= 0.5 && b.x1 >= W - 0.5 && b.y1 >= H - 0.5;
    if (naive) { naiveFit++; if (!all) naiveMissed++; }
  }
  // Unit checks: Core Animation's full-screen quad in pixels (exactly the target), a viewport short of the target, a scissor-free
  // pass with z outside [0, 1], a rectangle a sixteenth short.
  int units = 0, unitsOk = 0;
  auto unitBox = [&](double x0, double y0, double x1, double y1, float z, cover::Box &b) {
    const float mvp[16] = {2.0f / 1125, 0, 0, 0, 0, -2.0f / 2436, 0, 0, 0, 0, 1, 0, -1, 1, 0, 1};
    const double vp[6] = {0, 0, 1125, 2436, 0, 1};
    std::vector<float> v(4 * 12, 0.0f);
    const double cx[4] = {x0, x1, x0, x1}, cy[4] = {y0, y0, y1, y1};
    for (int c = 0; c < 4; c++) { v[12 * c] = (float)cx[c]; v[12 * c + 1] = (float)cy[c]; v[12 * c + 2] = z; v[12 * c + 3] = 1; }
    const uint32_t idx[6] = {0, 1, 3, 0, 3, 2};
    return cover::box(idx, 6, (const uint8_t *)v.data(), v.size() * 4, 48, mvp, vp, b);
  };
  {
    cover::Box b;
    const double vp[6] = {0, 0, 1125, 2436, 0, 1}, small[6] = {0, 0, 1125, 2400, 0, 1};
    units++; if (unitBox(0, 0, 1125, 2436, 0, b) && noload::fills(b, 1125, 2436) && noload::viewportHolds(vp, 1125, 2436)) unitsOk++;
    units++; if (!noload::viewportHolds(small, 1125, 2436)) unitsOk++;
    units++; if (unitBox(0, 0, 1125, 2436, 1.5f, b) && !noload::fills(b, 1125, 2436)) unitsOk++;
    units++; if (unitBox(0.4375, 0, 1125, 2436, 0, b) && !noload::fills(b, 1125, 2436)) unitsOk++;
    units++; if (unitBox(0, 0, 1125, 2435.5, 0, b) && !noload::fills(b, 1125, 2436)) unitsOk++;
    units++; if (unitBox(-8, -8, 1200, 2500, 0, b) && noload::fills(b, 1125, 2436)) unitsOk++;
    units++; if (noload::plainFormat(80) && noload::plainFormat(115) && !noload::plainFormat(552) && !noload::plainFormat(90)) unitsOk++;
    // perf14 (metal2vulkan 0109): the runtime keeps a marked LOAD only for an attachment whose format the load pass rewrites
    // (ExtendedRange::of, metal2vulkan's format/mod.rs: the 13 Metal codes below, from metal/generated.rs). No format the
    // plugin marks is one of them, and every format it marks is a plain 8-bit or half 4-channel format (no unused bit).
    {
      const uint64_t rewritten[13] = {554, 555, 552, 553, 550, 551, 576, 578, 577, 579, 26, 66, 116};
      bool good = true;
      for (uint64_t pf : rewritten) good = good && !noload::plainFormat(pf);
      for (uint64_t pf = 0; pf < 4096; pf++)
        if (noload::plainFormat(pf)) good = good && (pf == 70 || pf == 71 || pf == 80 || pf == 81 || pf == 115);
      units++; if (good) unitsOk++;
    }
  }
  printf("noload: %d fills drawn, %d overwrite the whole target, rule says %d of them (missed %d), naive rule %d (missed %d), %d unread ; units %d/%d\n",
         20000 - unread, full, fit, missed, naiveFit, naiveMissed, unread, unitsOk, units);
  const bool ok = missed == 0 && fit > 1000 && naiveMissed > 0 && unitsOk == units;
  printf(ok ? "NOLOAD_TEST_OK\n" : "NOLOAD_TEST_FAILED\n");
  return ok ? 0 : 1;
}
