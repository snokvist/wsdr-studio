// fpvDROID front end: the FM discriminator. See discriminator.h.
#include "discriminator.h"

#include <algorithm>

namespace kp {

void discriminate(const float *r, const float *q, int n, float r0, float q0, float k, float *out) {
  if (n <= 0) return;
  const Atan at = atan_constants();
  out[0] = atan2_bf(q[0] * r0 - r[0] * q0, r[0] * r0 + q[0] * q0, k, at);
  // The rest a block at a time, in three loops: each sample times the conjugate of the one before and that
  // product's ratio (atan_ratio), the ratios' angles (atan_small), the angles in place and in MHz
  // (atan_place). In one loop, an output's operations hang on each other in a row some 75 cycles long on a
  // phone's core, with the divide in the middle, and the core has to get through it before it can begin the
  // next four outputs (LG G7: 59 cycles for four outputs; in two loops 44, in three 38).
  constexpr int kBlock = 128;
  float re[kBlock], im[kBlock], ratio[kBlock];
  for (int b = 1; b < n; b += kBlock) {
    const int nb = std::min(kBlock, n - b);
    const float *x = r + b, *y = q + b;
    for (int i = 0; i < nb; i++) {
      re[i] = x[i] * x[i - 1] + y[i] * y[i - 1];
      im[i] = y[i] * x[i - 1] - x[i] * y[i - 1];
      ratio[i] = atan_ratio(im[i], re[i], at);
    }
    for (int i = 0; i < nb; i++) ratio[i] = atan_small(ratio[i], at);
    float *o = out + b;
    for (int i = 0; i < nb; i++) o[i] = atan_place(ratio[i], im[i], re[i], k, at);
  }
}

}  // namespace kp
