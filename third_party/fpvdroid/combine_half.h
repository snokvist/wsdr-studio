// fpvDROID radio: the loops of combining in 16-bit floats (half.h; Combiner::combine_block has the block they are the
// steps of). Eight samples to a NEON register where 32-bit floats are four. arm64 only.
#pragma once
#if defined(__aarch64__)
#include <cstddef>
#include <cstdint>

#include "combine.h"
#include "half.h"

namespace kp::combine_half {
using namespace half;

// The mean of n of the ADC's integers.
inline float mean(const int16_t *x, size_t n) {
  int32x4_t s = vdupq_n_s32(0);
  for (size_t i = 0; i < n; i += 8) s = vpadalq_s16(s, vld1q_s16(x + i));
  return static_cast<float>(vaddvq_s32(s)) / static_cast<float>(n);
}

// The block's n samples combined, as w has it (Combiner::Ramp): x, A's I and Q and then B's, into r + j q. (The integers
// are exact as 16-bit floats, and so are the counts of samples.)
KP_HALF_CODE inline void weighted(const int16_t *const x[4], size_t n, const Combiner::Ramp &w, uint16_t *__restrict r,
                                  uint16_t *__restrict q) {
  constexpr __fp16 kCount[8] = {1, 2, 3, 4, 5, 6, 7, 8};
  float16x8_t t = vld1q_f16(kCount);
  const float16x8_t eight = dup8h(8);
  const float16x8_t ar0 = dup8h(w.a.real()), ai0 = dup8h(w.a.imag()), br0 = dup8h(w.b.real());
  const float16x8_t bi0 = dup8h(w.b.imag()), kr0 = dup8h(w.k.real()), ki0 = dup8h(w.k.imag());
  const float16x8_t dar = dup8h(w.da.real()), dai = dup8h(w.da.imag()), dbr = dup8h(w.db.real());
  const float16x8_t dbi = dup8h(w.db.imag()), dkr = dup8h(w.dk.real()), dki = dup8h(w.dk.imag());
  const int16_t *const xar = x[0], *const xai = x[1], *const xbr = x[2], *const xbi = x[3];
  for (size_t i = 0; i < n; i += 8, t = vaddq_f16(t, eight)) {
    const float16x8_t ar = vcvtq_f16_s16(vld1q_s16(xar + i)), ai = vcvtq_f16_s16(vld1q_s16(xai + i));
    const float16x8_t br = vcvtq_f16_s16(vld1q_s16(xbr + i)), bi = vcvtq_f16_s16(vld1q_s16(xbi + i));
    const float16x8_t war = vfmaq_f16(ar0, t, dar), wai = vfmaq_f16(ai0, t, dai);
    const float16x8_t wbr = vfmaq_f16(br0, t, dbr), wbi = vfmaq_f16(bi0, t, dbi);
    const float16x8_t re = vfmsq_f16(vfmaq_f16(vfmaq_f16(kr0, t, dkr), war, ar), wai, ai);
    const float16x8_t im = vfmaq_f16(vfmaq_f16(vfmaq_f16(ki0, t, dki), war, ai), wai, ar);
    store8h(r + i, vfmsq_f16(vfmaq_f16(re, wbr, br), wbi, bi));
    store8h(q + i, vfmaq_f16(vfmaq_f16(im, wbr, bi), wbi, br));
  }
}

}  // namespace kp::combine_half
#endif
