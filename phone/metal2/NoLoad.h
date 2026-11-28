// davinci perf12: a render pass whose first draw overwrites its colour attachment 0 whole need not load it (M2V_NOLOAD, on
// unless the process's environment has M2V_NOLOAD=0, e.g. a line of its /var/local/mtl2-env-<process>).
//
// Why: scrolling Settings, nearly every full-screen pass of backboardd (189 of the 217 logged in perf11, journaux/20261128-192224-
// perf11, PASS lines) starts with Core Animation's plain fill A2Xhfs over the whole 1125 x 2436 target, yet the pass loads that
// target (Turnip's trace: loadCPP=4, perf4p): on a tiler, every bin first reads its 192 x 224 pixels from memory (11 MB a pass) that
// the first draw overwrites before anything reads them. Apple's GPU would also load them; Core Animation relies on its HSR.
//
// Rule (pixel-exact), checked by the plugin, then by metal2vulkan 0108 as the pass ends:
//  - the pass loads (MTLLoadActionLoad) and stores (MTLStoreActionStore) colour attachment 0, a 2D single-sampled texture of a plain
//    format (BGRA8 / RGBA8, sRGB or not, RGBA16Float: every bit is a channel), not memoryless, whose level is the whole render
//    target of a one-layer pass (runtime: the render area is the attachment's extent);
//  - its first recorded draw (a held fill M2V_COVER leaves out is never recorded) has a cover-eligible pipeline (Cover.h: VfxXh +
//    A2Xhfs, no blend, no read-back, no memory write, no depth or stencil, rasterization on, one sample, and A2Xhfs reaches no
//    discard, perf/p9/air-vfxxh.md), colour 0's write mask all four channels, no alpha to coverage;
//  - its box is decoded as for M2V_COVER (one instance, two halves of one axis-aligned rectangle cut along a diagonal, w exactly 1,
//    culling none, fill), every z in [0, 1], and every pixel centre of the target is more than 1/16 pixel inside the rectangle
//    (Vulkan's snapping moves an edge by 1/32 pixel at most, so no centre lands on an edge); the viewport holds the whole target
//    (clipping removes nothing inside it) and the current scissor too.
// Then every sample of the target is written, every channel, before any later command of the pass runs, and nothing earlier in
// the pass read or wrote it: what the load put in the tile is overwritten unread, and the stored attachment is the same with
// LOAD or DONT_CARE. metal2vulkan keeps the LOAD wherever anything else of its pass could read the texels: a stand-in or sample
// planes, another layer count or extent, an indirect execution, a driver restart, rewritten unused bits, a resolve, or a pass
// whose draws drew nothing; and the plugin takes the mark back if the draw fails.
#pragma once
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include "Cover.h"

namespace noload {

inline bool enabled() {
  static int on = -1;
  if (on < 0) {
    const char *v = getenv("M2V_NOLOAD");
    on = !(v && v[0] == '0');
  }
  return on != 0;
}

struct Counters {
  std::atomic<uint64_t> first{0}, fit{0}, marked{0}, undone{0}, off{0};
  std::atomic<uint64_t> unfit[8];
  std::atomic<uint64_t> refused[16];
  uint64_t refusedTotal() const {
    uint64_t t = 0;
    for (const auto &r : refused) t += r.load();
    return t;
  }
};
inline Counters &counters() {
  static Counters c;  // static storage: zero before first use
  return c;
}

// MTLPixelFormat: RGBA8Unorm 70, RGBA8Unorm_sRGB 71, BGRA8Unorm 80, BGRA8Unorm_sRGB 81, RGBA16Float 115.
inline bool plainFormat(uint64_t pf) { return pf == 70 || pf == 71 || pf == 80 || pf == 81 || pf == 115; }

// The viewport (originX, originY, width, height, znear, zfar) holds the target [0, w] x [0, h].
inline bool viewportHolds(const double vp[6], uint32_t w, uint32_t h) {
  for (int k = 0; k < 4; k++)
    if (!std::isfinite(vp[k])) return false;
  return vp[2] > 0 && vp[3] > 0 && vp[0] <= 0 && vp[1] <= 0 && vp[0] + vp[2] >= w && vp[1] + vp[3] >= h;
}

// The draw's rectangle holds every pixel centre (k + 0.5) of the target more than 1/16 pixel inside, at z in [0, 1].
inline bool fills(const cover::Box &b, uint32_t w, uint32_t h) {
  if (!b.rect || w == 0 || h == 0) return false;
  if (!(b.zmin >= 0.0f && b.zmax <= 1.0f)) return false;
  const double m = 1.0 / 16;
  return b.x0 < 0.5 - m && b.y0 < 0.5 - m && b.x1 > (double)w - 0.5 + m && b.y1 > (double)h - 0.5 + m;
}

}  // namespace noload
