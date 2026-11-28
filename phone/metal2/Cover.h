// davinci perf9: leave out a plain fill that the next draw of the same encoder covers entirely (M2V_COVER, on unless the
// process's environment has M2V_COVER=0, e.g. a line of its /var/local/mtl2-env-<process>), and the geometry of Core
// Animation's fills for the G lines of the telemetry.
//
// Why: scrolling Settings, Core Animation's plain fill A2Xhfs comes up to 9 times in a row at the head of the full-screen
// passes, ~20 ms of ~52 a frame (perf7m), and they are not exact repeats (perf8). Apple's GPU removes a fill hidden by a
// later opaque one by itself (hidden surface removal); the A618 shades and writes every one.
//
// What the two functions compute (Apple's own binaries, QuartzCore default.metallib of iOS 26.5.2, AIR read with llvm-dis 18,
// perf/p9/air-vfxxh.md): the vertex function VfxXh (fixed_vert_lph_spc specialised) writes [[position]] = mvp * attribute 0
// (float4 at offset 0 of the vertex-descriptor buffer), mvp a float4x4 read from vertex buffer 2 (columns at 0, 16, 32, 48); it
// reads no vertex_id, no instance_id, and attributes 1-3 do not reach the position. The fragment function A2Xhfs
// (fixed_frag_lph_cph specialised) writes color(0) = half4(hdr_scale * colour.rgb, colour.a), reaches no discard_fragment and
// reads no destination.
//
// Rule (pixel-exact): a draw A is held back instead of recorded; it is left out when the next draw B of the encoder
//  - comes with no call between them but vertex-descriptor buffers set again (their bytes are read at each draw), so B has
//    A's pipeline, scissor, viewport, raster state, textures, samplers and every other binding;
//  - and that pipeline has the vertex function VfxXh and the fragment function A2Xhfs, metal2vulkan's redraw_changes() is 0
//    (no colour blended or read back, no memory written, no depth/stencil, rasterization on), one sample per pixel, cull mode
//    none, fill mode fill;
//  - and A and B are each one instance of a triangle list whose positions the CPU reads as the GPU will (setVertexBytes data,
//    or a buffer the plugin saw no GPU write to; the same rule as M2V_ELIDE), every w is exactly 1, and B's z lie in [0, 1];
//  - and B's 6 indices make the two halves of one axis-aligned rectangle, cut along one diagonal, whose edges are more than
//    1/16 pixel from any pixel centre, and whose box holds the box of all A's vertices.
// Then every sample A covers is strictly inside B's rectangle, B covers it (two triangles sharing an edge cover each sample of
// that edge once: Vulkan's rasterization rule), writes it with every channel A writes (same pipeline, same write masks, no
// blending, no discard), and A wrote nothing else (no memory, no depth, no stencil): the attachments after B are the same
// with or without A. Nothing is dropped otherwise; a call of any other kind first records the held draw.
#pragma once
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>

namespace cover {

inline bool enabled() {
  static int on = -1;
  if (on < 0) {
    const char *v = getenv("M2V_COVER");
    on = !(v && v[0] == '0');
  }
  return on != 0;
}

struct Counters {
  std::atomic<uint64_t> fills{0}, held{0}, covered{0}, recorded{0};
};
inline Counters &counters() {
  static Counters c;
  return c;
}

inline float half(uint16_t h) {
  const uint32_t s = (h >> 15) & 1, e = (h >> 10) & 31, m = h & 1023;
  float v;
  if (e == 0) v = std::ldexp((float)m, -24);
  else if (e == 31) v = m ? NAN : INFINITY;
  else v = std::ldexp((float)(m | 1024), (int)e - 25);
  return s ? -v : v;
}

// One draw of VfxXh, in pixels: the box of its vertices, whether its triangles are the two halves of that box, its first
// vertex's colour and whether all its vertices have it, its z range.
struct Box {
  double x0 = 0, y0 = 0, x1 = 0, y1 = 0;
  bool rect = false, oneColor = true;
  float color[4] = {0, 0, 0, 0};
  float zmin = 0, zmax = 0;
};

// n indices (already offset by the base vertex), the vertex-descriptor buffer's bytes from its offset (avail of them), its
// stride, mvp (16 floats, column-major as Metal stores a float4x4), viewport (originX, originY, width, height, znear, zfar).
// False when it cannot answer: not 1..64 indices, an index past the bytes, w not exactly 1, a non-finite value.
inline bool box(const uint32_t *idx, uint32_t n, const uint8_t *v, uint64_t avail, uint32_t stride, const float mvp[16],
                const double vp[6], Box &out) {
  if (!idx || !v || n == 0 || n > 64 || n % 3 || stride < 40) return false;
  double px[64], py[64];
  for (uint32_t i = 0; i < n; i++) {
    const uint64_t at = (uint64_t)idx[i] * stride;
    if (at + 40 > avail || at / stride != idx[i]) return false;
    float a[4];
    memcpy(a, v + at, 16);
    float p[4];
    for (int r = 0; r < 4; r++)  // column c of mvp is mvp[4c..4c+3]: p = sum_c a[c] * column c
      p[r] = mvp[r] * a[0] + mvp[4 + r] * a[1] + mvp[8 + r] * a[2] + mvp[12 + r] * a[3];
    if (!(p[3] == 1.0f) || !std::isfinite(p[0]) || !std::isfinite(p[1]) || !std::isfinite(p[2])) return false;
    px[i] = vp[0] + ((double)p[0] + 1.0) * 0.5 * vp[2];
    py[i] = vp[1] + (1.0 - (double)p[1]) * 0.5 * vp[3];
    if (i == 0 || p[2] < out.zmin) out.zmin = p[2];
    if (i == 0 || p[2] > out.zmax) out.zmax = p[2];
    uint16_t c[4];
    memcpy(c, v + at + 32, 8);
    float f[4] = {half(c[0]), half(c[1]), half(c[2]), half(c[3])};
    if (i == 0) memcpy(out.color, f, sizeof f);
    else if (memcmp(out.color, f, sizeof f)) out.oneColor = false;
    if (i == 0 || px[i] < out.x0) out.x0 = px[i];
    if (i == 0 || px[i] > out.x1) out.x1 = px[i];
    if (i == 0 || py[i] < out.y0) out.y0 = py[i];
    if (i == 0 || py[i] > out.y1) out.y1 = py[i];
  }
  out.rect = false;
  if (n != 6 || !(out.x0 < out.x1) || !(out.y0 < out.y1)) return true;
  for (int k = 0; k < 4; k++)  // a whole-pixel viewport: pixel centres stay pixel centres whichever way y is flipped
    if (vp[k] != std::floor(vp[k])) return true;
  // Each vertex at a corner of the box: bit 0 x at x1, bit 1 y at y1. The vertices at one corner fetch the same position
  // bytes (the GPU then computes the very same position for them: the shared diagonal is one edge).
  int corner[6];
  const uint8_t *at[4] = {nullptr, nullptr, nullptr, nullptr};
  for (int i = 0; i < 6; i++) {
    const bool xl = px[i] == out.x0, xh = px[i] == out.x1, yl = py[i] == out.y0, yh = py[i] == out.y1;
    if (!(xl || xh) || !(yl || yh)) return true;
    corner[i] = (xh ? 1 : 0) | (yh ? 2 : 0);
    const uint8_t *a = v + (uint64_t)idx[i] * stride;
    if (!at[corner[i]]) at[corner[i]] = a;
    else if (memcmp(at[corner[i]], a, 16)) return true;
  }
  int t0 = 0, t1 = 0;  // corner sets of the two triangles
  for (int i = 0; i < 3; i++) {
    if (t0 & (1 << corner[i])) return true;  // a degenerate triangle
    t0 |= 1 << corner[i];
  }
  for (int i = 3; i < 6; i++) {
    if (t1 & (1 << corner[i])) return true;
    t1 |= 1 << corner[i];
  }
  const int shared = t0 & t1;
  // The two triangles share exactly the two corners of one diagonal (0 and 3, or 1 and 2) and hold all four between them.
  if ((t0 | t1) != 15 || (shared != 9 && shared != 6)) return true;
  out.rect = true;
  return true;
}

// Whether a pixel-space coordinate is more than 1/16 pixel away from every pixel centre (k + 0.5): the rasterizer's snapping
// to its sub-pixel grid (at least 4 bits in Vulkan, 1/32 pixel at most) cannot then bring the edge onto a centre.
inline bool clearOfCentres(double c) {
  const double d = c - 0.5 - std::floor(c - 0.5);  // in [0, 1)
  return d > 1.0 / 16 && d < 1.0 - 1.0 / 16;
}

// Whether B, drawn right after A with the same pipeline and state, leaves none of A's samples visible (see the rule above).
inline bool covers(const Box &b, const Box &a) {
  if (!b.rect) return false;
  if (!(b.zmin >= 0.0f && b.zmax <= 1.0f)) return false;
  if (!clearOfCentres(b.x0) || !clearOfCentres(b.x1) || !clearOfCentres(b.y0) || !clearOfCentres(b.y1)) return false;
  return b.x0 <= a.x0 && b.x1 >= a.x1 && b.y0 <= a.y0 && b.y1 >= a.y1;
}

}  // namespace cover
