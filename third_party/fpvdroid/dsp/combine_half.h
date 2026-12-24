// fpvDROID: combining in 16-bit floats (half.h; Combiner::combine_block has the block this is the loop of). Eight
// samples to a NEON register where 32-bit floats are four. arm64 only.
#pragma once
#if defined(__aarch64__)
#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>

#include "bank_paths.h"
#include "combine.h"
#include "half.h"

namespace kp::combine_half {
using namespace half;

// The block's n samples (a multiple of 8) combined as w has it (Combiner::Ramp), into r + j q: path A's of the bank's words
// from a on, path B's of those from b on (kApart: not the same ones). Returns what each path's samples add up to: A's I and
// Q, B's. (Straight from the words: unpacked into arrays first, they are stored and loaded once more, and all this takes
// half as long again. 12 bits are exact as a 16-bit float.)
template <bool kApart>
KP_HALF_CODE std::array<float, 4> weighted(const uint8_t *a, const uint8_t *b, size_t n, const Combiner::Ramp &w,
                                           uint16_t *__restrict r, uint16_t *__restrict q) {
  constexpr size_t kStill = Combiner::kStill;
  const float32x4_t w0 = {w.a.real(), w.a.imag(), w.b.real(), w.b.imag()}, k0 = {w.k.real(), w.k.imag(), 0, 0};
  const float32x4_t dw = {w.da.real(), w.da.imag(), w.db.real(), w.db.imag()}, dk = {w.dk.real(), w.dk.imag(), 0, 0};
  float32x4_t t = vdupq_n_f32(0.5f * (kStill + 1));
  int32x4_t sum_ar = vdupq_n_s32(0), sum_ai = sum_ar, sum_br = sum_ar, sum_bi = sum_ar;
  for (size_t i = 0; i < n; t = vaddq_f32(t, vdupq_n_f32(kStill))) {
    const float16x4_t v = vcvt_f16_f32(vfmaq_f32(w0, t, dw)), k = vcvt_f16_f32(vfmaq_f32(k0, t, dk));
    const float16x8_t kr = vdupq_lane_f16(k, 0), ki = vdupq_lane_f16(k, 1);
    for (const size_t end = std::min(i + kStill, n); i < end; i += 8) {
      const int16x8x4_t x = eight_words<kApart>(a + 8 * i, b + 8 * i);
      sum_ar = vpadalq_s16(sum_ar, x.val[0]), sum_ai = vpadalq_s16(sum_ai, x.val[1]);
      sum_br = vpadalq_s16(sum_br, x.val[2]), sum_bi = vpadalq_s16(sum_bi, x.val[3]);
      const float16x8_t ar = vcvtq_n_f16_s16(x.val[0], 4), ai = vcvtq_n_f16_s16(x.val[1], 4);
      const float16x8_t br = vcvtq_n_f16_s16(x.val[2], 4), bi = vcvtq_n_f16_s16(x.val[3], 4);
      const float16x8_t re = vfmsq_lane_f16(vfmaq_lane_f16(kr, ar, v, 0), ai, v, 1);
      const float16x8_t im = vfmaq_lane_f16(vfmaq_lane_f16(ki, ai, v, 0), ar, v, 1);
      store8h(r + i, vfmsq_lane_f16(vfmaq_lane_f16(re, br, v, 2), bi, v, 3));
      store8h(q + i, vfmaq_lane_f16(vfmaq_lane_f16(im, bi, v, 2), br, v, 3));
    }
  }
  const auto counts = [](int32x4_t s) { return static_cast<float>(vaddvq_s32(s)) / 16; };
  return {counts(sum_ar), counts(sum_ai), counts(sum_br), counts(sum_bi)};
}

}  // namespace kp::combine_half
#endif
