// fpvDROID front end: a filter of 23 taps that are the same from either end. See even_fir.h.
#include "even_fir.h"

#include "half.h"
#include "sums.h"
#include "vec.h"

namespace kp {

#if defined(__aarch64__)
namespace {
using namespace half;
constexpr int kHc = EvenFir::kHistory, kD = kHc / 2, kGroups16 = EvenFir::kGroups16;

// run() in 16-bit floats: out[j] for j < n and on to the next multiple of 8 kGroups16, from the 16-bit samples s
// (the n + kHc of the chunk, and zeros after them) and taps h (the middle one last). The same steps for each
// output as run()'s, eight at a time: the middle tap's product, then each pair of taps' (the samples either side
// added first).
KP_HALF_INLINE void put(float *p, float16x8_t v) { store8f(p, v); }
KP_HALF_INLINE void put(uint16_t *p, float16x8_t v) { store8h(p, v); }
template <typename T>
KP_HALF_CODE void fir16(const uint16_t *__restrict s, int n, T *__restrict out, const uint16_t *h) {
  float16x8_t hv[kD + 1];
  for (int t = 0; t <= kD; t++) hv[t] = dup8h_bits(h[t]);
  for (int j = 0; j < n; j += 8 * kGroups16) {
    float16x8_t a[kGroups16];
    for (int g = 0; g < kGroups16; g++) a[g] = vmulq_f16(hv[kD], load8h(s + j + 8 * g + kD));
    for (int t = 0; t < kD; t++)
      for (int g = 0; g < kGroups16; g++)
        a[g] = vfmaq_f16(a[g], hv[t], vaddq_f16(load8h(s + j + 8 * g + t), load8h(s + j + 8 * g + kHc - t)));
    for (int g = 0; g < kGroups16; g++) put(out + j + 8 * g, a[g]);
  }
}

// the m samples at f as 16-bit floats into s, and zeros after them up to s's size
KP_HALF_CODE void to_half(const float *__restrict f, int m, uint16_t *__restrict s, int size) {
  int i = 0;
  for (; i + 8 <= m; i += 8) store8h(s + i, load8f(f + i));
  for (; i < m; i++) s[i] = to16(f[i]);
  for (; i < size; i++) s[i] = 0;
}
}  // namespace

void EvenFir::run16(const uint16_t *s, int n, uint16_t *out) const { fir16(s, n, out, _h16); }
#endif

void EvenFir::set(const float taps[kTaps]) {
  for (int t = 0; t < kTaps; t++) _h[t] = taps[t];
#if defined(__aarch64__)
  for (int t = 0; t <= kHistory / 2; t++) _h16[t] = to16(_h[t]);
#endif
}

void EvenFir::run(const float *s_in, int n, float *out_in) {
#if defined(__aarch64__)
  if (_half) {  // (the samples made 16-bit, filtered, and given out as 32-bit floats again)
    const int m = n + kHistory, size = m + kOver + 8;
    if (_s16.size() < static_cast<size_t>(size)) _s16.resize(static_cast<size_t>(size));
    to_half(s_in, m, _s16.data(), size);
    return fir16(_s16.data(), n, out_in, _h16);
  }
#endif
  constexpr int Hc = kHistory, D = Hc / 2;
  const float *__restrict s = s_in;
  float *__restrict out = out_in;
  // (the taps as locals: read from _h in the loop they are loaded again after every store to out, which for all
  // the compiler knows may have changed them: twelve loads more for every four outputs on arm64)
  float h[D + 1];
  for (int t = 0; t <= D; t++) h[t] = _h[t];
  // kGroups groups of four outputs a pass (vec.h), each output through the same arithmetic as one alone. A group's
  // windows are those of the group before it four places on, so most of what it reads another group of the pass
  // reads too and is loaded once: 31 loads for 12 outputs where group by group it is 69. A phone's core does
  // about one 128-bit load or operation a cycle (LG G7), so group by group half of this loop is loads: 36 cycles
  // for four outputs, 29 this way. (With four groups the compiler runs out of registers, and it is no faster.)
  // The middle tap's products come first, in a pass of their own, and the groups start from them as stored. A sum
  // that starts with two products leaves the compiler to pick which of them goes into the add whole (a fused
  // multiply-add on arm64), and with the middle tap's product made in the groups' loop it picked the other one
  // than it does for one output alone: other last bits, once in a few million samples.
  constexpr int kGroups = 3;
  const int whole = n - n % (4 * kGroups);  // what the groups take
  for (int i = 0; i < whole; i++) out[i] = h[D] * s[i + D];
  int j = 0;
  for (; j < whole; j += 4 * kGroups) {
    KP_SUMS_AS_WRITTEN
    v4f a[kGroups];
    for (int g = 0; g < kGroups; g++) a[g] = load4(out + j + 4 * g);
    for (int t = 0; t < D; t++)
      for (int g = 0; g < kGroups; g++)
        a[g] += h[t] * (load4(s + j + 4 * g + t) + load4(s + j + 4 * g + Hc - t));
    for (int g = 0; g < kGroups; g++) store4(out + j + 4 * g, a[g]);
  }
  for (; j < n; j++) {  // (what is left; the taps are the same from either end)
    float acc = h[D] * s[j + D];
    for (int t = 0; t < D; t++) acc += h[t] * (s[j + t] + s[j + Hc - t]);
    out[j] = acc;
  }
}

}  // namespace kp
