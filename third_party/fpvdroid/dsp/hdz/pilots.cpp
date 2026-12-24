#include "pilots.h"

#include <algorithm>
#include <cmath>

#include "tables.h"

namespace hdz {

namespace {

constexpr int NP = int(PILOTS.size());
// How much the expected slope counts against the pilots' own: 8 times as much as they do at their root mean square
// distance from the centre (270 carriers). The window moves by the VTX's clock, slowly; what swings a symbol's slope is an
// echo in a notch, or noise. (Level at 0 the slope a jump leaves would come off by halves only, all the while the window
// loop takes to follow it.)
constexpr float kHeld = 8 * 270 * 270;
// Under kAgree the pilots do not agree as they stand. A few samples may have gone missing, or an echo swung the
// channel's delay: then they agree for a window up to SHIFTS half samples away, to kMoved at least. (Noise: 0.42 at the
// best of the shifts, over 0.67 in one symbol of a thousand, never 0.8 in 200 000.)
constexpr float kAgree = 0.5f, kMoved = 0.8f;
constexpr int SHIFTS = 12;

struct Carriers {
  float k[NP];
  Carriers() { std::copy(PILOTS.begin(), PILOTS.end(), k); }
};
const Carriers AT;

// atan2 within 1e-6 rad, and sin and cos within 1e-7 (through the half angle, where short polynomials do): without
// branches, so loops over them vectorise
inline float atan2_fast(float y, float x) {
  const float ax = std::abs(x), ay = std::abs(y), t = std::min(ax, ay) / (std::max(ax, ay) + 1e-30f), u = t * t;
  float r = t * (0.999999328f + u * (-0.333263745f + u * (0.198798722f + u * (-0.134804056f + u * (0.0837415565f + u * (-0.0368986292f + u * 0.00782548295f))))));
  r = ay > ax ? float(M_PI / 2) - r : r;
  r = x < 0 ? float(M_PI) - r : r;
  return std::copysign(r, y);
}
inline void sincos_fast(float a, float &sn, float &cs) {
  a -= float(2 * M_PI) * float(int(a * float(1 / (2 * M_PI)) + (a < 0 ? -0.5f : 0.5f)));  // to +-pi
  const float h = a / 2, u = h * h;
  const float sh = h * (0.999999996f + u * (-0.16666658f + u * (0.00833305062f + u * (-0.000198090464f + u * 2.60516628e-06f))));
  const float ch = 0.999999953f + u * (-0.499999051f + u * (0.0416635789f + u * (-0.00138536669f + u * 2.31531742e-05f)));
  sn = 2 * sh * ch, cs = 1 - 2 * sh * sh;
}

struct Sum {
  float re = 0, im = 0;
  float size() const { return std::sqrt(re * re + im * im); }
};

// Every pilot turned by turn (K + from), and their sum
Sum turned(float *__restrict re, float *__restrict im, float turn, float from) {
  Sum s;
  for (int i = 0; i < NP; i++) {
    float sn, cs;
    sincos_fast(turn * (AT.k[i] + from), sn, cs);
    const float r = re[i] * cs - im[i] * sn, q = re[i] * sn + im[i] * cs;
    re[i] = r, im[i] = q, s.re += r, s.im += q;
  }
  return s;
}

}  // namespace

PilotFit fit_pilots(float re[24], float im[24], float ramp, float expected) {
  float w[NP], all = 1e-30f;  // each pilot's weight, its size
  for (int i = 0; i < NP; i++) w[i] = std::sqrt(re[i] * re[i] + im[i] * im[i]), all += w[i];
  Sum s = turned(re, im, ramp - expected, 1);
  float slope = 0;  // over the expected
  if (s.size() < kAgree * all) {
    constexpr float STEP = float(2 * M_PI / N) / 2;  // half a sample
    float r[NP], q[NP], best = 0;
    std::copy(re, re + NP, r), std::copy(im, im + NP, q);
    turned(r, q, (SHIFTS + 1) * STEP, 0);
    for (int d = -SHIFTS; d <= SHIFTS; d++)
      if (const float size = turned(r, q, -STEP, 0).size(); size > best) best = size, slope = float(d) * STEP;
    if (best >= kMoved * all) s = turned(re, im, -slope, 0);
    else slope = 0;
  }
  // the line through each pilot's angle from their sum's, by the weights
  float wk = 0, wkk = 0, a = 0, ak = 0;
  for (int i = 0; i < NP; i++) {
    const float k = AT.k[i], angle = w[i] * atan2_fast(im[i] * s.re - re[i] * s.im, re[i] * s.re + im[i] * s.im);
    wk += w[i] * k, wkk += w[i] * k * k, a += angle, ak += angle * k;
  }
  const float line = (all * ak - wk * a) / (all * (wkk + all * kHeld) - wk * wk);
  return {std::atan2(s.im, s.re) + (a - line * wk) / all + expected, slope + line + expected, s.size() / all};
}

}  // namespace hdz
