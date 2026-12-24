// See line_quality.h.
#include "line_quality.h"

#include <algorithm>
#include <cmath>

namespace kp {

LineQuality::LineQuality(double fs, double lag)
    : _fs(fs), _lag(lag), _len(std::max<size_t>(16, static_cast<size_t>(std::lround(fs * 6.4e-6)))) {
  // 80 ms of blocks: four fields and some, so a field still waiting to be merged finds its lines
  _ring.resize(static_cast<size_t>(std::ceil(0.08 * fs / static_cast<double>(_len))));
}

void LineQuality::feed(const std::complex<float> *x, size_t n, double t_end) {
  if (n == 0) return;
  std::complex<float> mean{};
  for (size_t i = 0; i < n; i++) mean += x[i];
  mean /= static_cast<float>(n);
  if (!_have) {  // (the start, or after a hole: a new DC, and the block under way dropped)
    _dc = mean;
    _sum2 = _sum4 = 0;
    _in = 0;
    _have = true;
  } else {
    _dc += (mean - _dc) * 0.01f;
  }
  // In stretches up to the end of the block under way: a loop without branches, in floats (a block is 256 samples)
  const float dr = _dc.real(), di = _dc.imag();
  for (size_t i = 0; i < n;) {
    const size_t m = std::min(n - i, _len - _in);
    float s2 = 0, s4 = 0;
    for (size_t j = i; j < i + m; j++) {
      const float re = x[j].real() - dr, im = x[j].imag() - di, p = re * re + im * im;
      s2 += p;
      s4 += p * p;
    }
    _sum2 += s2;
    _sum4 += s4;
    _in += m;
    i += m;
    if (_in == _len) {
      const double inv = 1.0 / static_cast<double>(_len);
      double t = t_end - static_cast<double>(n - i) / _fs;
      // The blocks stay in time order: a capture time a little before the last block's (the stamps of the adapter's
      // banks jitter by tens of us) is taken as the last block's; a step of the clock back drops the blocks before
      if (_count && t < block(_count - 1).t) {
        if (t < block(_count - 1).t - kStepBack)
          _count = 0;
        else
          t = block(_count - 1).t;
      }
      _ring[_next] = {t, static_cast<float>(_sum2 * inv), static_cast<float>(_sum4 * inv)};
      _next = (_next + 1) % _ring.size();
      _count = std::min(_count + 1, _ring.size());
      _sum2 = _sum4 = 0;
      _in = 0;
    }
  }
}

size_t LineQuality::find(double t) const {
  size_t lo = 0, hi = _count;
  while (lo < hi) {
    const size_t mid = (lo + hi) / 2;
    if (block(mid).t < t) lo = mid + 1;
    else hi = mid;
  }
  return lo;
}

float LineQuality::at(double t0, double t1) const {
  // The blocks that ended in [t0, t1] (about 10 for a line). Fewer than 3/4 of the blocks such a stretch holds
  // (samples lost: a line the decoder did not draw, keeping the picture before's) is not known.
  double m2 = 0, m4 = 0, k = 0;
  for (size_t j = find(t0); j < _count && block(j).t <= t1; j++, k++) {
    m2 += block(j).m2;
    m4 += block(j).m4;
  }
  if (k < 0.75 * (t1 - t0) * _fs / static_cast<double>(_len) || m2 <= 0) return kNone;
  m2 /= k;
  m4 /= k;
  const double s = std::min(std::sqrt(std::max(0.0, 2 * m2 * m2 - m4)), m2);  // the carrier's power, on Gaussian noise (M2M4)
  if (s <= m2 / kNone) return kNone;
  return static_cast<float>(std::clamp((m2 - s) / s, _fs < 30e6 ? static_cast<double>(kCut) : 0.0, static_cast<double>(kNone)));
}

void LineQuality::rows(const Frame &f, std::span<float> q) const {
  const int h = std::min<int>(f.height, static_cast<int>(q.size()));
  const int y0 = std::max(0, f.y0), y1 = std::min(h, f.y1);
  if (y1 <= y0) return;
  if (f.times.t_first <= 0 || f.times.t_last < f.times.t_first) {
    std::fill(q.begin() + y0, q.begin() + y1, kNone);
    return;
  }
  // The lines are drawn at an even pace from the first new row to the last (of NTSC the last that is not black: the
  // decoder stops there); a line takes its samples over the
  // line period before it is drawn, less the decoder's delay
  // (the two frame lines of a field row, its own and the one interpolated next to it, find the same period, near enough)
  const int drawn = (h == kNtsc.window.frame_lines() ? std::min(y1, 2 * kNtsc.window.lit_to) : y1) - y0;
  const double span = f.times.t_last - f.times.t_first, step = drawn > 1 ? span / (drawn - 1) : 0;
  for (int r = y0; r < y1; r++) {
    const double t = f.times.t_first + (r - y0) * step - _lag;
    q[r] = at(t - kLine, t);
  }
}

}  // namespace kp
