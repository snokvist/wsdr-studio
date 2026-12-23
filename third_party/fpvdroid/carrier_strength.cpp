// fpvDROID front end: how strong a weak signal's carrier is over the noise. See carrier_strength.h.
#include "carrier_strength.h"

#include <algorithm>
#include <cmath>

namespace kp {

void CarrierStrength::begin() {
  _lately = 0;
  _in = _out = 0;
  std::fill_n(_marks.anew() - kKept, kKept, uint8_t{0});
}

void CarrierStrength::measure(const float *yr, const float *yq, const float *xr, const float *xq, int n,
                              const float h[EvenFir::kTaps]) {
  constexpr int kTaps = EvenFir::kTaps;
  float h0 = 0, h2 = 0;
  for (int i = 0; i < kTaps; i++) h0 += h[i] * h[i], h2 += i >= 2 ? h[i] * h[i - 2] : 0;
  const float taken = 1 - 2 * h[kTaps / 2] + h0;  // (of white noise of power 1 h0 goes through, and so much does not)
  const float least = kNoisy * static_cast<float>(10e6 / _fs);
  float ins[kMost / kBlock], outs[kMost / kBlock];  // each block's, a sample
  int blocks = 0;
  uint8_t *marks = _marks.next(n);
  _marked = marks;
  for (int b = 0; b < n; b += kBlock) {
    const int m = std::min(kBlock, n - b);
    float in = 0, out = 0;
    for (int i = b; i < b + m; i++) {
      const float dr = xr[i] - yr[i], dq = xq[i] - yq[i];
      in += yr[i] * yr[i] + yq[i] * yq[i];
      out += dr * dr + dq * dq;
    }
    const float noise = (out + _out) / taken;  // (of this block and the last one)
    const bool noisy = in + _in - h0 * noise < least * noise;
    _in = in, _out = out;
    if (2 * m >= kBlock || b == 0)
      ins[blocks] = in / static_cast<float>(m), outs[blocks++] = out / static_cast<float>(m);
    // (from the two blocks' middle on, as far as the output has got)
    for (int i = b - _late; i < b + m; i++) marks[i] = noisy;
  }
  // (the chunk's are those of the block in the middle, by size: a burst of interference is not the whole chunk's noise)
  const auto middle = [blocks](float *v) {
    std::nth_element(v, v + blocks / 2, v + blocks);
    return static_cast<double>(v[blocks / 2]);
  };
  const double noise = middle(outs) / taken;
  _carrier = std::max(middle(ins) - noise * h0, 1e-3 * noise);
  _beside = noise * h2;
  const double over = _carrier / std::max(noise * 10e6 / _fs, 1e-20);
  _db = static_cast<float>(10 * std::log10(over));
  _lately += std::min(1., n / (kNoneS * _fs)) * (std::min(over, 1.) - _lately);
  _none = 10 * std::log10(_lately + 1e-9) < kNoneDb;
}

}  // namespace kp
