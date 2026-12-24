// fpvDROID: a watched bank's 64-bit words as the samples of its two antenna paths.
#pragma once
#include <algorithm>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <cstring>

#include "iq_block.h"
#if defined(__aarch64__)
#include <arm_neon.h>
#endif

namespace kp {

// The sample in a word's lowest 12 bits (wifi-sdr's la_i, whose header wants libusb's; the tests have neither).
inline int low12(uint64_t w) { return static_cast<int32_t>(static_cast<uint32_t>(w & 0xFFF) << 20) >> 20; }

// n of a bank's 64-bit words at p as samples of one path: its I in the 12 bits from kShift up, its Q in the next 12
// (The shift a constant: with it a variable the loop shifts every word once more.)
template <int kShift>
inline void unpack_words(const uint8_t *p, size_t n, cf *out) {
  for (size_t i = 0; i < n; i++) {
    uint64_t w;
    std::memcpy(&w, p + 8 * i, 8);
    w >>= kShift;
    out[i] = cf(static_cast<float>(low12(w)), static_cast<float>(low12(w >> 12)));
  }
}

// The same of path A (0: I [11:0], Q [23:12]) or path B (1: the same 24 bits up, kDmaBothPaths8822b).
inline void unpack_path(int path, const uint8_t *p, size_t n, cf *out) {
  if (path)
    unpack_words<24>(p, n, out);
  else
    unpack_words<0>(p, n, out);
}

// The word that has these two samples in it, to the nearest count.
inline uint64_t word_of(cf a, cf b) {
  const auto bits = [](float v) { return static_cast<uint64_t>(std::lround(std::clamp(v, -2048.f, 2047.f))) & 0xFFF; };
  return bits(a.real()) | bits(a.imag()) << 12 | bits(b.real()) << 24 | bits(b.imag()) << 36;
}

#if defined(__aarch64__)
// Eight words' samples: path A's I and Q of the words at a, path B's of those at b (kApart: not the same words), each number
// in the top 12 bits of a 16-bit integer. The words taken apart into their four 16-bit parts, a number lies in one of
// those or across two.
template <bool kApart>
__attribute__((always_inline)) inline int16x8x4_t eight_words(const uint8_t *a, const uint8_t *b) {
  const uint16x8x4_t w = vld4q_u16(reinterpret_cast<const uint16_t *>(a));
  const uint16x8x4_t v = kApart ? vld4q_u16(reinterpret_cast<const uint16_t *>(b)) : w;
  const uint16x8_t top = vdupq_n_u16(0xFFF0);
  return {vreinterpretq_s16_u16(vshlq_n_u16(w.val[0], 4)),                                                // [11:0]
          vreinterpretq_s16_u16(vandq_u16(vsliq_n_u16(vshrq_n_u16(w.val[0], 8), w.val[1], 8), top)),      // [23:12]
          vreinterpretq_s16_u16(vandq_u16(vsliq_n_u16(vshrq_n_u16(v.val[1], 4), v.val[2], 12), top)),     // [35:24]
          vreinterpretq_s16_u16(vandq_u16(v.val[2], top))};                                               // [47:36]
}
#endif

}  // namespace kp
