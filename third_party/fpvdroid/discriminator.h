// fpvDROID front end: the FM discriminator, in 32-bit floats (in 16-bit ones: half_demod.cpp), and the angle of a
// product of two samples it is made of, which also says where a weak signal's carrier is (carrier_lines.cpp).
#pragma once
#include <cmath>

namespace kp {

// Branch-free atan2 (a polynomial, max error ~1e-4 rad) so the discriminator's loops vectorise. In three steps,
// each a loop of its own there: the ratio of the smaller of |x| and |y| to the larger (the divide), that ratio's
// angle (the polynomial), and the angle put where (x, y) is, times k.
struct Atan {
  float p3, p2, p1, half_pi, pi, tiny;
};
// (Read from memory once a call, which volatile sees to: as literals in the loops, each is made again from an
// integer at every pass on arm64, six instructions more for four outputs.)
inline const volatile Atan kAtan = {-0.0464964749f, 0.15931422f, -0.327622764f, 1.57079637f, 3.14159274f, 1e-20f};
inline Atan atan_constants() {
  return {kAtan.p3, kAtan.p2, kAtan.p1, kAtan.half_pi, kAtan.pi, kAtan.tiny};
}
inline float atan_ratio(float y, float x, const Atan &c) {
  const float ax = std::fabs(x), ay = std::fabs(y);
  const float mx = ax > ay ? ax : ay, mn = ax > ay ? ay : ax;
  return mn / (mx + c.tiny);
}
inline float atan_small(float a, const Atan &c) {
  const float s = a * a;
  return ((c.p3 * s + c.p2) * s + c.p1) * s * a + a;
}
// (under the x axis the angle is the other way: times -k there, which is the angle negated and then times k to
// the bit, and one operation less)
inline float atan_place(float r, float y, float x, float k, const Atan &c) {
  r = std::fabs(y) > std::fabs(x) ? c.half_pi - r : r;
  r = x < 0 ? c.pi - r : r;
  return r * (y < 0 ? -k : k);
}
// atan2(y, x) k, the three steps for one output
inline float atan2_bf(float y, float x, float k, const Atan &c) {
  return atan_place(atan_small(atan_ratio(y, x, c), c), y, x, k, c);
}

// The discriminator: out[i] = the angle from sample i - 1 to sample i of (r, q), times k, for i < n. (r0, q0): the
// sample ahead of the first.
void discriminate(const float *r, const float *q, int n, float r0, float q0, float k, float *out);

}  // namespace kp
