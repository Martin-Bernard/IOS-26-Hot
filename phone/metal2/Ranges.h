// davinci perf11: the bytes of a buffer a compute dispatch may write (metal2vulkan 0107: the kernel's buffer slot is written,
// within its proven window from the bind offset), so that M2V_ELIDE / M2V_COVER still read, as the GPU will, the bytes no kernel
// can reach (Core Animation hands its 256 KB shared ring, which also holds the indices of its plain fills, to a compute kernel).
// Rule: a byte any marked range holds is never read by the CPU as the GPU's view; ranges only grow (union), for the buffer's
// life. At most kMax disjoint ranges: one more turns the buffer into a whole mark (mark() answers true).
// Host test: elide_test.cpp (random ranges against a byte map).
#pragma once
#include <cstdint>

namespace ranges {

struct Written {
  static constexpr uint32_t kMax = 8;
  uint32_t n = 0;
  uint64_t lo[kMax] = {}, hi[kMax] = {};
  // Adds [a, b) clamped to [0, length); true when the buffer must be marked whole instead (more than kMax ranges).
  bool mark(uint64_t a, uint64_t b, uint64_t length) {
    if (b > length) b = length;
    if (a >= b) return false;
    uint32_t w = 0;
    for (uint32_t i = 0; i < n; i++) {
      if (hi[i] < a || lo[i] > b) { lo[w] = lo[i]; hi[w] = hi[i]; w++; }  // apart: kept
      else { if (lo[i] < a) a = lo[i]; if (hi[i] > b) b = hi[i]; }         // meets or touches: merged
    }
    if (w >= kMax) { n = w; return true; }
    lo[w] = a; hi[w] = b; n = w + 1;
    return false;
  }
  // Whether any byte of [a, b) is in a range (none for an empty span).
  bool hit(uint64_t a, uint64_t b) const {
    if (a >= b) return false;
    for (uint32_t i = 0; i < n; i++)
      if (lo[i] < b && a < hi[i]) return true;
    return false;
  }
};

}  // namespace ranges
