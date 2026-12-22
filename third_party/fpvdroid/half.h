// fpvDROID: 16-bit floats (IEEE half precision, eight to a NEON register) on an arm64 core that has ARMv8.2's FP16
// arithmetic: what HDZero's resampler (hdz/resample.cpp), the analog front end (half_demod.cpp: demod() at 40 MS/s;
// even_fir.cpp: the channel filter, and the narrower one of a carrier followed), the comb's lines
// (line_separator.cpp, by lanes.h) and the two-antenna combiner (radio/combine_half.h) share. The values are kept as
// their bits (uint16_t), so that arrays of them can be members on any machine; only arm64 builds the code that counts
// in them.
#pragma once

#include <cstdint>
#include <cstring>

#if defined(__aarch64__)
#include <arm_neon.h>
#if defined(__linux__)
#include <sys/auxv.h>
#endif
#endif

// Functions that use the FP16 instructions are compiled for cores that have them, and only such a core runs them
// (half::cpu_has_fp16). Elsewhere than arm64 the attributes are nothing (the resampler's plain C++ Half uses them).
#if defined(__aarch64__)
#define KP_HALF_CODE __attribute__((target("arch=armv8.2-a+fp16")))
#define KP_HALF_INLINE KP_HALF_CODE inline __attribute__((always_inline))  // (into such a function, or no build)
#else
#define KP_HALF_CODE
#define KP_HALF_INLINE inline
#endif

namespace kp::half {

// Whether this core has the FP16 arithmetic, scalar and vector (the Cortex-A55, A75 and Arm's cores since; not an
// A53, A57, A72 or A73): asked of the kernel. false off arm64.
inline bool cpu_has_fp16() {
#if defined(__aarch64__) && defined(__linux__)
  constexpr unsigned long fphp = 1ul << 9, asimdhp = 1ul << 10;  // <asm/hwcap.h>: FP16, scalar and vector
  return (getauxval(AT_HWCAP) & (fphp | asimdhp)) == (fphp | asimdhp);
#elif defined(__aarch64__) && defined(__ARM_FEATURE_FP16_VECTOR_ARITHMETIC)
  return true;  // (arm64 off Linux: built for cores that have it, as for an Apple one)
#else
  return false;
#endif
}

#if defined(__aarch64__)
// a 32-bit float as a 16-bit float's bits (to the nearest: fcvt, which every arm64 core has), and back
inline uint16_t to16(float v) {
  const __fp16 h = v;
  uint16_t u;
  std::memcpy(&u, &h, sizeof u);
  return u;
}
// ... and a double, rounded once (through a 32-bit float it would be rounded twice, and now and then one step off)
inline uint16_t to16(double v) {
  const __fp16 h = v;
  uint16_t u;
  std::memcpy(&u, &h, sizeof u);
  return u;
}
inline float to32(uint16_t bits) {
  __fp16 h;
  std::memcpy(&h, &bits, sizeof h);
  return static_cast<float>(h);
}

KP_HALF_INLINE float16x8_t load8h(const uint16_t *p) { return vreinterpretq_f16_u16(vld1q_u16(p)); }
KP_HALF_INLINE void store8h(uint16_t *p, float16x8_t v) { vst1q_u16(p, vreinterpretq_u16_f16(v)); }
KP_HALF_INLINE float16x8_t dup8h(float v) { return vdupq_n_f16(static_cast<float16_t>(v)); }
KP_HALF_INLINE float16x8_t dup8h_bits(uint16_t b) { return vreinterpretq_f16_u16(vdupq_n_u16(b)); }
// eight 32-bit floats at p as 16-bit, and back (to the nearest)
KP_HALF_INLINE float16x8_t load8f(const float *p) {
  return vcvt_high_f16_f32(vcvt_f16_f32(vld1q_f32(p)), vld1q_f32(p + 4));
}
KP_HALF_INLINE void store8f(float *p, float16x8_t v) {
  vst1q_f32(p, vcvt_f32_f16(vget_low_f16(v)));
  vst1q_f32(p + 4, vcvt_high_f32_f16(v));
}
// a vector's two halves as 32-bit floats, added up: four of its sum's eight terms, for sums longer than 16 bits hold
KP_HALF_INLINE float32x4_t halves_added(float16x8_t v) {
  return vaddq_f32(vcvt_f32_f16(vget_low_f16(v)), vcvt_high_f32_f16(v));
}
// n 16-bit floats at h as 32-bit at f, and on to the next multiple of 8 (both arrays have the room)
KP_HALF_CODE inline void to_floats(const uint16_t *__restrict h, int n, float *__restrict f) {
  for (int i = 0; i < n; i += 8) store8f(f + i, load8h(h + i));
}
#endif

}  // namespace kp::half
