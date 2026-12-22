// fpvDROID front end: where a weak signal's carrier is, by the lines before. See carrier_lines.h.
#include "carrier_lines.h"

#include <algorithm>
#include <cmath>
#include <cstring>

#include "discriminator.h"

namespace kp {

namespace {
// The products are of samples two apart, so half of an angle is the turn a sample, in turns
constexpr float kTurns = 0.5f / 6.28318531f;
int64_t floor_div(int64_t a, int64_t b) { return a >= 0 ? a / b : -((-a + b - 1) / b); }
}  // namespace

CarrierLines::CarrierLines() : _sr(2 * kRing), _sq(2 * kRing), _f(kRing) {}

void CarrierLines::begin() {
  _at = 0;
  _next = floor_div(-kAhead, kGrid);
  _points = 0;
  _along = _by_itself[0] = _by_itself[1] = 0;
}

void CarrierLines::take(const float *yr, const float *yq, int n, double period, const CarrierStrength &s,
                        float *freq) {
  constexpr int kSums = 2 * kSpan + 1;
  _own = static_cast<float>(s.carrier() * kSums);
  _sure = ramp(s.db(), kSureDb[0], kSureDb[1]);
  const float of_noise = static_cast<float>(s.noise_beside() * kSums);
  // The points the samples in hand reach
  const int64_t last = floor_div(_at + n - 1 - 2 * kSpan, kGrid);
  while (_next <= last) {
    const int cnt = static_cast<int>(std::min<int64_t>(last - _next + 1, kPiece));
    // every second sample times the conjugate of the one two before it (0.1 us), and those added up about each point
    const float *a = yr + (kGrid * _next - _at) - 2 * kSpan, *b = yq + (kGrid * _next - _at) - 2 * kSpan;
    float pr[2 * (kPiece + kSpan)], pq[2 * (kPiece + kSpan)];
    for (int j = 0; j < 2 * (cnt + kSpan) - 1; j++) {  // (the last is 2 kSpan on from the last point's first)
      const float r = a[2 * j], q = b[2 * j], r0 = a[2 * j - 2], q0 = b[2 * j - 2];
      pr[j] = r * r0 + q * q0;
      pq[j] = q * r0 - r * q0;
    }
    float ar[kPiece + kSpan], aq[kPiece + kSpan];  // (by twos first: the points are two products apart)
    for (int j = 0; j < cnt + kSpan - 1; j++) ar[j] = pr[2 * j] + pr[2 * j + 1], aq[j] = pq[2 * j] + pq[2 * j + 1];
    float sr[kPiece], sq[kPiece];
    for (int i = 0; i < cnt; i++) {
      float x = pr[2 * (i + kSpan)] - of_noise, y = pq[2 * (i + kSpan)];
      for (int t = 0; t < kSpan; t++) x += ar[i + t], y += aq[i + t];
      sr[i] = x, sq[i] = y;
    }
    lines_before(cnt, period, sr, sq);
    put(cnt, sr, sq);
  }
  // The frequency at the samples kAhead back: a straight line from point to point
  const int64_t t0 = _at - kAhead, k0 = floor_div(t0, kGrid);
  const int skip = static_cast<int>(t0 - k0 * kGrid), spans = (skip + n + kGrid - 1) / kGrid;
  float g[kMost / kGrid + 4], each[kMost + 2 * kGrid];
  for (int i = 0; i <= spans; i++) g[i] = _f[(k0 + i) & (kRing - 1)];
  static_assert(kMost / kGrid + 2 <= kRing && kGrid == 4);  // (so many points a chunk reaches, all in the ring at once)
  for (int i = 0; i < spans; i++) {
    const float a = g[i], d = g[i + 1] - a;
    each[4 * i] = a + 0.125f * d, each[4 * i + 1] = a + 0.375f * d;
    each[4 * i + 2] = a + 0.625f * d, each[4 * i + 3] = a + 0.875f * d;
  }
  std::memcpy(freq, each + skip, static_cast<size_t>(n) * sizeof(float));
  _at += n;
}

// The next cnt points, by their sums.
void CarrierLines::put(int cnt, const float *sr, const float *sq) {
  const Atan at = atan_constants();
  float f[kPiece];
  for (int i = 0; i < cnt; i++) f[i] = atan2_bf(sq[i], sr[i], kTurns, at);
  for (int i = 0; i < cnt; i++) {
    const int64_t k = (_next + i) & (kRing - 1);
    _sr[k] = _sr[k + kRing] = sr[i], _sq[k] = _sq[k + kRing] = sq[i], _f[k] = f[i];
  }
  _next += cnt, _points += cnt;
}

// The points the hole has, and those that have samples of either side of it in their sums, are as the line before had
// them; and what that had counts for less by every whole line that is lost.
void CarrierLines::lost(uint64_t n, double period) {
  if (n == 0) return;
  const double lines = std::floor(static_cast<double>(n) / period);
  _at += std::llround(static_cast<double>(n) - lines * period);
  if (const float left = std::pow(kLines, static_cast<float>(lines)); lines > 0)
    for (auto *v : {&_sr, &_sq})
      for (float &x : *v) x *= left;
  const int64_t whole = floor_div(_at + 2 * kSpan + 2 + kGrid - 1, kGrid);  // the first point of samples after it alone
  while (_next < whole) {
    const int cnt = static_cast<int>(std::min<int64_t>(whole - _next, kPiece));
    float sr[kPiece] = {}, sq[kPiece] = {};
    lines_before(cnt, period, sr, sq);
    put(cnt, sr, sq);
  }
}

// What the lines before had at the cnt points from _next on, onto their sums.
void CarrierLines::lines_before(int cnt, double period, float *sr, float *sq) {
  // (a line back lies between two points of the grid: the one `whole` back and the one before that)
  const double back = period / kGrid;
  const int whole = static_cast<int>(back);
  if (whole + 1 + kPiece > kRing || _points <= whole + 2) return;
  const float part = static_cast<float>(back - whole), k0 = kLines * (1 - part), k1 = kLines * part;
  const float *r = _sr.data() + ((_next - whole - 1) & (kRing - 1)),
              *q = _sq.data() + ((_next - whole - 1) & (kRing - 1));
  float hr[kPiece], hq[kPiece];
  for (int i = 0; i < cnt; i++) hr[i] = k0 * r[i + 1] + k1 * r[i], hq[i] = k0 * q[i + 1] + k1 * q[i];
  if (_sure > 0 && _own > 0) {  // (another frequency than theirs: kAnew)
    float along[kPiece];
    for (int i = 0; i < cnt; i++)
      along[i] = (sr[i] * hr[i] + sq[i] * hq[i]) / std::sqrt(hr[i] * hr[i] + hq[i] * hq[i] + 1e-20f);
    constexpr float kKeep = 1 - 4.f / kAnewPoints;
    const float full = 1 / (_own * kAnewPoints * (kAnew[1] - kAnew[0]));
    for (int i = 0; i < cnt;) {  // (four points at a time)
      const int first = static_cast<int>((_next + i) & 3), e = std::min(cnt, i + 4 - first);
      if (first == 0) _along *= kKeep, _by_itself[0] *= kKeep, _by_itself[1] *= kKeep;
      for (int t = i; t < e; t++) _along += along[t], _by_itself[0] += sr[t], _by_itself[1] += sq[t];
      const float all = std::sqrt(_by_itself[0] * _by_itself[0] + _by_itself[1] * _by_itself[1]),
                  short_by = all - _along;
      const float g = 1 - _sure * std::clamp(short_by * full - kAnew[0] / (kAnew[1] - kAnew[0]), 0.f, 1.f);
      for (; i < e; i++) hr[i] *= g, hq[i] *= g;
    }
  }
  for (int i = 0; i < cnt; i++) sr[i] += hr[i], sq[i] += hq[i];
}

}  // namespace kp
