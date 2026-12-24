#include "fourier.h"

#include <algorithm>
#include <cmath>
#include <utility>

namespace kp {

Fft::Fft(int n) : _n(n), _rev(n), _tw(std::max(1, n - 1)) {
  for (int i = 0, j = 0; i < n; i++) {
    _rev[i] = j;
    int bit = n >> 1;  // j: i with its bits the other way round, counted up from the top bit
    for (; j & bit; bit >>= 1) j ^= bit;
    j ^= bit;
  }
  // each from its own angle, in double: none carries the rounding of the one before
  for (int h = 1; h < n; h <<= 1)
    for (int k = 0; k < h; k++) {
      const double a = -M_PI * k / h;
      _tw[h - 1 + k] = cf(static_cast<float>(std::cos(a)), static_cast<float>(std::sin(a)));
    }
}

void Fft::butterflies(cf *x) const {
  // the first stage's twiddle is 1
  for (int i = 0; i + 1 < _n; i += 2) {
    const cf u = x[i], v = x[i + 1];
    x[i] = u + v;
    x[i + 1] = u - v;
  }
  for (int h = 2; h < _n; h <<= 1) {
    const cf *w = &_tw[h - 1];
    for (int i = 0; i < _n; i += 2 * h)
      for (int k = 0; k < h; k++) {
        const cf u = x[i + k], v = x[i + k + h] * w[k];
        x[i + k] = u + v;
        x[i + k + h] = u - v;
      }
  }
}

void Fft::run(cf *x) const {
  for (int i = 0; i < _n; i++)
    if (i < _rev[i]) std::swap(x[i], x[_rev[i]]);
  butterflies(x);
}

void Fft::run(const cf *in, const float *win, cf *out) const {
  for (int i = 0; i < _n; i++) out[_rev[i]] = in[i] * win[i];
  butterflies(out);
}

void fft_inplace(cf *x, int n) { Fft(n).run(x); }

std::vector<float> hann(int n) {
  std::vector<float> w(n);
  for (int i = 0; i < n; i++) w[i] = static_cast<float>(0.5 - 0.5 * std::cos(2 * M_PI * i / n));
  return w;
}

}  // namespace kp
