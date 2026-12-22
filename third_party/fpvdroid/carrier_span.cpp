// fpvDROID front end: where an analog carrier goes, as its spectrum shows it. See carrier_span.h.
#include "carrier_span.h"

#include <algorithm>
#include <cmath>

#include "half.h"
#include "spectrum.h"

namespace kp {

CarrierSpan::CarrierSpan(double fs, double fs_in, double shift_hz)
    : _fs(fs), _fs_in(fs_in), _shift_mhz(shift_hz / 1e6), _dc(static_cast<float>(-_shift_mhz)),
      _fft(std::make_unique<Fft>(kN)), _win(hann(kN)) {}

CarrierSpan::~CarrierSpan() = default;

void CarrierSpan::restart() {
  _pow.fill(0.0);
  _windows = 0;
  _fill = 0;
}

void CarrierSpan::look(const float *r, const float *q, int n, float centre) {
  look_at(r, q, n, centre, [](float v) { return v; });
}

#if defined(__aarch64__)
void CarrierSpan::look16(const uint16_t *r, const uint16_t *q, int n, float centre) {
  look_at(r, q, n, centre, half::to32);
}
#endif

template <class T, class F> void CarrierSpan::look_at(const T *r, const T *q, int n, float centre, F value) {
  for (int i = 0; i < n;) {
    if (_skip > 0) {
      const int s = std::min(_skip, n - i);
      _skip -= s;
      i += s;
      continue;
    }
    const int t = std::min(kN - _fill, n - i);
    for (int j = 0; j < t; j++) _buf[static_cast<size_t>(_fill + j)] = {value(r[i + j]), value(q[i + j])};
    _fill += t;
    i += t;
    if (_fill < kN) continue;
    _fill = 0;
    _skip = kEvery - kN;
    _fft->run(_buf.data(), _win.data(), _bins.data());
    for (size_t k = 0; k < kN; k++) _pow[k] += std::norm(_bins[k]);
    if (++_windows == kWindows) read(centre);
  }
}

void CarrierSpan::read(float centre) {
  // The bins, lowest first, each at its place in the stream's frame (f, MHz) with its power (p), but for the stream's
  // own 0 Hz (the adapter's DC: kDcNotchHz either side) and the band's outer fifth, of the stream as it came and as it
  // is here.
  const double step = _fs / kN / 1e6;
  std::array<float, kN> f, p, e;  // (e: each bin a median of five)
  int m = 0;
  for (int j = 0; j < kN; j++) {
    const double fm = (j - kN / 2) * step;       // the mixer's frame: its middle at 0
    const double own = fm + _shift_mhz + centre;  // the stream's own: its 0 Hz at 0
    if (std::fabs(own) <= kDcNotchHz / 1e6 || std::fabs(own) >= 0.4e-6 * _fs_in || std::fabs(fm) >= 0.4e-6 * _fs) continue;
    f[static_cast<size_t>(m)] = static_cast<float>(fm + centre);
    p[static_cast<size_t>(m++)] = static_cast<float>(_pow[static_cast<size_t>((j + kN / 2) % kN)]);
  }
  _pow.fill(0.0);
  _windows = 0;
  Span sp;
  if (m >= kMinBins) {
    // The noise among bins from..to: a low share of them (kNoiseShare).
    const auto noise_among = [&p](int from, int to) {
      std::array<float, kN> s;
      std::copy(p.begin() + from, p.begin() + to, s.begin());
      const auto at = s.begin() + static_cast<long>(kNoiseShare * static_cast<double>(to - from));
      std::nth_element(s.begin(), at, s.begin() + (to - from));
      return std::max(*at, 1e-30f);
    };
    for (int i = 0; i < m; i++) {
      float w[5];
      int c = 0;
      for (int k = std::max(0, i - 2); k <= std::min(m - 1, i + 2); k++) w[c++] = p[static_cast<size_t>(k)];
      std::nth_element(w, w + c / 2, w + c);
      e[static_cast<size_t>(i)] = w[c / 2];
    }
    const int b = static_cast<int>(std::max_element(e.begin(), e.begin() + m) - e.begin());
    const float noise = noise_among(0, m), top = e[static_cast<size_t>(b)] / noise - 1;
    if (top >= kFound) {
      const float over = std::max(static_cast<float>(kOver), static_cast<float>(kRel) * top);
      // That way (d) from the strongest bin, against that side's noise: the last bin over `over`, and then the
      // strongest within kPeakMhz back in from it: the hump's top, where the carrier rests (its edge lies further
      // out, the more so the stronger the signal).
      const auto end = [&](int d) {
        const bool own_noise = d < 0 ? b >= kMinBins : m - b - 1 >= kMinBins;
        const float side = std::max(noise, own_noise ? (d < 0 ? noise_among(0, b) : noise_among(b + 1, m)) : noise);
        int last = b;
        double gap = 0;
        for (int i = b + d; i >= 0 && i < m; i += d) {
          if (e[static_cast<size_t>(i)] / side - 1 >= over) last = i, gap = 0;
          else if ((gap += step) > kGapMhz) break;
        }
        int peak = last;
        for (int i = last - d; (i - b) * d >= 0 && std::fabs(f[static_cast<size_t>(i)] - f[static_cast<size_t>(last)]) <= kPeakMhz; i -= d)
          if (e[static_cast<size_t>(i)] > e[static_cast<size_t>(peak)]) peak = i;
        return f[static_cast<size_t>(peak)];
      };
      sp = Span{end(-1), end(+1)};
    }
  }
  _span.store(sp, std::memory_order_relaxed);
}

}  // namespace kp
