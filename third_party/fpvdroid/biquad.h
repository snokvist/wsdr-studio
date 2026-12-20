// fpvDROID decoder: second-order filter sections (RBJ designs), one at a time (Biquad), several side by side in
// the lanes of a vector (BiquadN), and one section four samples a step (FourAhead).
#pragma once
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>

#include "vec.h"

namespace kp {

struct Biquad {
  float b0 = 1, b1 = 0, b2 = 0, a1 = 0, a2 = 0, z1 = 0, z2 = 0;
  void design(double fc, double fs, double q = 0.7071) {  // low-pass
    const double w = 2 * M_PI * fc / fs, c = std::cos(w), s = std::sin(w), al = s / (2 * q);
    const double a0 = 1 + al;
    b0 = static_cast<float>((1 - c) / 2 / a0);
    b1 = static_cast<float>((1 - c) / a0);
    b2 = b0;
    a1 = static_cast<float>(-2 * c / a0);
    a2 = static_cast<float>((1 - al) / a0);
  }
  void bandpass(double fc, double fs, double q) {  // 0 dB at fc
    const double w = 2 * M_PI * fc / fs, c = std::cos(w), al = std::sin(w) / (2 * q);
    const double a0 = 1 + al;
    b0 = static_cast<float>(al / a0);
    b1 = 0;
    b2 = static_cast<float>(-al / a0);
    a1 = static_cast<float>(-2 * c / a0);
    a2 = static_cast<float>((1 - al) / a0);
  }
  void notch(double fc, double fs, double q) {
    const double w = 2 * M_PI * fc / fs, c = std::cos(w), al = std::sin(w) / (2 * q);
    const double a0 = 1 + al;
    b0 = static_cast<float>(1 / a0);
    b1 = static_cast<float>(-2 * c / a0);
    b2 = b0;
    a1 = b1;
    a2 = static_cast<float>((1 - al) / a0);
  }
  inline float run(float x) {
    const float y = b0 * x + z1;
    z1 = b1 * x - a1 * y + z2;
    z2 = b2 * x - a2 * y;
    return y;
  }
  // For a filter that is being fed zeros: once its state has died away to nothing (far below anything that could
  // reach a pixel), make it exactly zero, before it gets down to denormal numbers.
  void settle() {
    if (std::fabs(z1) < 1e-25f && std::fabs(z2) < 1e-25f) z1 = z2 = 0;
  }
};

// Biquads side by side, one per lane of a vector of 4 (or 2) floats (NEON on a phone, SSE on a PC): each lane
// goes through exactly Biquad::run's arithmetic, all of them in one step. For filters that run on every sample:
// a step of each on its own is most of their cost.
template <typename V> struct BiquadN {
  V b0{}, b1{}, b2{}, a1{}, a2{}, z1{}, z2{};
  void load(int i, const Biquad &q) {
    b0[i] = q.b0;
    b1[i] = q.b1;
    b2[i] = q.b2;
    a1[i] = q.a1;
    a2[i] = q.a2;
    z1[i] = q.z1;
    z2[i] = q.z2;
  }
  void store(int i, Biquad &q) const {
    q.z1 = z1[i];
    q.z2 = z2[i];
  }
  inline V run(V x) {
    const V y = b0 * x + z1;
    z1 = b1 * x - a1 * y + z2;
    z2 = b2 * x - a2 * y;
    return y;
  }
  void settle(int i) {  // Biquad::settle, for one lane
    if (std::fabs(z1[i]) < 1e-25f && std::fabs(z2[i]) < 1e-25f) z1[i] = z2[i] = 0;
  }
};
using Biquad4 = BiquadN<v4f>;
using Biquad2 = BiquadN<v2f>;

// a * b + c in one operation where the target has one, and then in the order written whatever -ffast-math would
// make of the sum otherwise.
inline float mul_add(float a, float b, float c) {
#ifdef __FP_FAST_FMAF
  return __builtin_fmaf(a, b, c);
#else
  return a * b + c;
#endif
}

// A Biquad four samples a step: the four outputs and the state after them, straight from the state before them and
// the four inputs. That is the section's own recursion written out over four samples: each output is so much of
// each input up to its own and so much of the state's two halves, and so is the state it leaves; the factors are
// found by running the section itself, in doubles, on each input at 1 by itself and on each half of the state at 1.
// For a section in a loop of its own: a sample at a time each output waits for the one before it through two
// multiply-adds, and where little else is done with a sample that wait is what the sample costs. This way only the
// state's step from one four to the next waits, two multiply-adds for four samples, and the rest is vectors' work
// that waits for nothing: 21 instructions for four samples on arm64 where a sample had 9. (The sync path's low-pass
// with the comb filter on: 26 ms less of an LG G7's big core for a second of signal, 3.6 cycles a sample.)
// It is the same filter in another order of arithmetic: its outputs are Biquad::run's to a few millionths of their
// size, not to the last bit, and what the two differ by does not grow (the section is stable). The state is
// Biquad's own, so samples may go through either way in turn.
struct FourAhead {
  v4f hx[4]{}, hz[2]{};  // the outputs: lane k of hx[j] is input j's share of output k; hz[0], hz[1]: z1's and z2's
  v4f sx[4]{};           // the state after them, z1 in lane 0 and z2 in lane 1: input j's share ...
  float sz[2][2]{};      // ... and sz[i][k]: the share of half i of the state before in half k of the state after
  void design(const Biquad &q) {
    // what the section makes of four inputs x from the state (z1, z2): y, and the state it is left in
    const auto four = [&q](const double x[4], double z1, double z2, float y[4], float z[2]) {
      for (int k = 0; k < 4; k++) {
        const double yk = q.b0 * x[k] + z1;
        z1 = q.b1 * x[k] - q.a1 * yk + z2;
        z2 = q.b2 * x[k] - q.a2 * yk;
        y[k] = static_cast<float>(yk);
      }
      z[0] = static_cast<float>(z1);
      z[1] = static_cast<float>(z2);
    };
    float y[4], z[2];
    for (int j = 0; j < 4; j++) {
      double x[4] = {};
      x[j] = 1;
      four(x, 0, 0, y, z);
      hx[j] = load4(y);
      sx[j] = v4f{z[0], z[1], 0.f, 0.f};
    }
    const double none[4] = {};
    for (int i = 0; i < 2; i++) {
      four(none, i == 0, i == 1, y, sz[i]);
      hz[i] = load4(y);
    }
  }
  // The next cnt samples of x into y, from q's state and on to it; x[0] is sample `at` of the stream. The fours are
  // counted from the stream's first sample, and what a piece has before its first four or behind its last goes a
  // sample at a time: so pieces cut wherever a four ends give the same values, and pieces cut elsewhere values as
  // near Biquad::run's as ever.
  void run(Biquad &q, const float *x, size_t cnt, float *y, uint64_t at) const {
    const size_t head = std::min(cnt, static_cast<size_t>(-at & 3)), tail = (cnt - head) & 3;
    for (size_t k = 0; k < head; k++) y[k] = q.run(x[k]);
    fours(q, x + head, cnt - head - tail, y + head);
    for (size_t k = cnt - tail; k < cnt; k++) y[k] = q.run(x[k]);
  }

private:
  // ... cnt of them a whole number of fours
  void fours(Biquad &q, const float *x, size_t cnt, float *y) const {
    const v4f h0 = hx[0], h1 = hx[1], h2 = hx[2], h3 = hx[3], h4 = hz[0], h5 = hz[1];
    const v4f s0 = sx[0], s1 = sx[1], s2 = sx[2], s3 = sx[3];
    const float a11 = sz[0][0], a12 = sz[0][1], a21 = sz[1][0], a22 = sz[1][1];
    float z1 = q.z1, z2 = q.z2;
    for (size_t k = 0; k < cnt; k += 4) {
      const v4f in = load4(x + k);
      const v4f ys = (h0 * in[0] + h1 * in[1]) + (h2 * in[2] + h3 * in[3]);
      const v4f zs = (s0 * in[0] + s1 * in[1]) + (s2 * in[2] + s3 * in[3]);
      store4(y + k, ys + (h4 * z1 + h5 * z2));
      // (the state's step last, onto the inputs' share of it, which is there ahead of time: left to -ffast-math the
      // inputs' share was added on behind it, and the wait was five additions longer)
      const float n1 = mul_add(a21, z2, mul_add(a11, z1, zs[0])), n2 = mul_add(a22, z2, mul_add(a12, z1, zs[1]));
      z1 = n1, z2 = n2;
    }
    q.z1 = z1;
    q.z2 = z2;
  }
};

}  // namespace kp
