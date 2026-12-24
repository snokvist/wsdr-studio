// fpvDROID front end: how strong a weak signal's carrier is over the noise. See carrier_strength.h.
#include "carrier_strength.h"

#include <algorithm>
#include <cmath>

#include "lanes.h"

namespace kp {

// The Power of a block of n samples as the channel filter left them (y) and as they were before it (x).
template <class N>
KP_LANE_FN inline CarrierStrength::Power CarrierStrength::power(IqAt<typename N::T> y, IqAt<typename N::T> x, int n) {
  using V = typename N::V;
  constexpr int kN = N::kN, kSide = 4;
  // (four vectors' in N's floats, all of it in 32-bit ones. A stream far over the ADC's full scale is no reason for an
  // infinity)
  const V most = N::all(N::kHalf ? 6e4f : 1e30f);
  v4f in = {}, out = {}, squares[2] = {};
  int i = 0;
  for (; i + kSide * kN <= n; i += kSide * kN) {
    V a[kSide], b[kSide];
    for (int v = 0; v < kSide; v++) {
      const int at = i + kN * v;
      const V r = N::load(y.r + at), q = N::load(y.q + at), dr = N::load(x.r + at) - r, dq = N::load(x.q + at) - q;
      a[v] = r * r + q * q, b[v] = dr * dr + dq * dq;
    }
    for (int v = 0; v < kSide; v++)
      N::wide(a[v], [&](int at, v4f p) KP_LANE_FN { squares[(v + at / 4) % 2] += p * p; });
    N::wide(vmin((a[0] + a[1]) + (a[2] + a[3]), most), [&](int, v4f v) KP_LANE_FN { in += v; });
    N::wide(vmin((b[0] + b[1]) + (b[2] + b[3]), most), [&](int, v4f v) KP_LANE_FN { out += v; });
  }
  const auto sum = [](v4f v) KP_LANE_FN { return v[0] + v[1] + v[2] + v[3]; };
  Power p = {static_cast<float>(n), sum(in), sum(out), sum(squares[0] + squares[1])};
  for (; i < n; i++) {
    const float r = N::value(y.r[i]), q = N::value(y.q[i]), dr = N::value(x.r[i]) - r, dq = N::value(x.q[i]) - q;
    const float power = r * r + q * q;
    p.in += power, p.out += dr * dr + dq * dq, p.squares += power * power;
  }
  return p;
}

void CarrierStrength::begin() {
  _lately = 0;
  _last = {};
  std::fill_n(_marks.anew() - kKept, kKept, uint8_t{0});
}

template <class N>
void CarrierStrength::measure(IqAt<typename N::T> y, IqAt<typename N::T> x, int n, const float h[kFirTaps]) {
  Power each[kMost / kBlock];
  N::run([=, to = each]() KP_LANE_FN {
    for (int b = 0; b < n; b += kBlock) to[b / kBlock] = power<N>({y.r + b, y.q + b}, {x.r + b, x.q + b}, std::min(kBlock, n - b));
  });
  constexpr int kTaps = kFirTaps;
  double h0 = 0, h2 = 0;
  for (int i = 0; i < kTaps; i++) h0 += h[i] * h[i], h2 += i >= 2 ? h[i] * h[i - 2] : 0;
  const double taken = 1 - 2 * h[kTaps / 2] + h0;  // (of white noise of power 1 h0 goes through, and so much does not)
  // (the chunk's are those of the block in the middle, by size: a burst of interference is not the whole chunk's noise)
  const auto middle = [&each, whole = std::max(n / kBlock, 1)](auto of) {
    float v[kMost / kBlock];
    for (int b = 0; b < whole; b++) v[b] = static_cast<float>(of(each[b]));
    std::nth_element(v, v + whole / 2, v + whole);
    return static_cast<double>(v[whole / 2]);
  };
  const double in = middle([](const Power &p) { return p.in / p.n; });
  const double off = middle([](const Power &p) { return p.out / p.n; });
  // What came through is the carrier and h0 of the noise. So with less than `least` times the noise's power it has a
  // carrier of less than kNoisy times the noise in 10 MHz.
  const double band = 10e6 / _fs, least = h0 + kNoisy * band;
  // The noise by what the filter took off or, if that is less, by the envelope: the power's mean square is twice the
  // square of its mean, less that of the carrier's power.
  const auto noise_in = [h0, taken](double through, double out, double uneven) {
    return std::min(out / taken, through * (1 - std::sqrt(std::clamp(2 - uneven, 0., 1.))) / h0);
  };
  double noise = off / taken;
  if (n >= kEnough) {
    const double by_both = noise_in(in, off, middle([](const Power &p) { return p.uneven(); }));
    if (in > least * by_both) noise = by_both;
  }
  _carrier = std::max(in - noise * h0, 1e-3 * noise);
  _beside = noise * h2;
  const double over = _carrier / std::max(noise * band, 1e-20);
  _db = static_cast<float>(10 * std::log10(over));
  _lately += std::min(1., n / (kNoneS * _fs)) * (std::min(over, 1.) - _lately);
  _none = 10 * std::log10(_lately + 1e-9) < kNoneDb;

  // Of what the filter took off a block as much is noise as in the whole chunk. That hides a burst beside a strong
  // transmitter, and so a block with far more than the carrier is judged by its own envelope as well.
  const double part = noise / std::max(off, 1e-20);
  uint8_t *marks = _marks.next(n);
  _marked = marks;
  for (int b = 0; b < n; b += kBlock) {
    const Power &now = each[b / kBlock];
    const Power two = {now.n + _last.n, now.in + _last.in, now.out + _last.out, now.squares + _last.squares};
    double around = part * two.out;
    if (two.in > kBurst * _carrier * two.n) around = std::max(around, noise_in(two.in, two.out, two.uneven()));
    const bool noisy = two.in < least * around;
    _last = now;
    // (from the two blocks' middle on, as far as the output has got)
    _noise[b / kBlock] = _noise[b / kBlock + 1] = static_cast<float>(std::max(noise, around / two.n));
    for (int i = b - _late; i < std::min(b + kBlock, n); i++) marks[i] = noisy;
  }
}

template void CarrierStrength::measure<Lanes32>(IqAt<float>, IqAt<float>, int, const float *);
#if defined(__aarch64__)
template void CarrierStrength::measure<Lanes16>(IqAt<uint16_t>, IqAt<uint16_t>, int, const float *);
#endif

}  // namespace kp
