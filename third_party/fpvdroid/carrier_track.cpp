// fpvDROID front end: a weak signal's carrier followed ahead of the discriminator. See carrier_track.h.
#include "carrier_track.h"

#include <algorithm>
#include <cmath>
#include <cstring>

#include "discriminator.h"
#include "vec.h"

namespace kp {

namespace {
// Adds `by` times a low-pass cut at mhz to the taps h.
void add_lowpass(std::vector<float> &h, double mhz, double by, double fs) {
  const int n = static_cast<int>(h.size());
  std::vector<double> v(h.size());
  double sum = 0;
  const double fc = mhz * 1e6 / fs;
  for (int i = 0; i < n; i++) {
    const double k = i - n / 2, a = 2 * M_PI * (i + 1) / (n + 1);
    v[i] = (k == 0 ? 2 * fc : std::sin(2 * M_PI * fc * k) / (M_PI * k)) * (0.5 - 0.5 * std::cos(a));
    sum += v[i];
  }
  for (int i = 0; i < n; i++) h[i] += static_cast<float>(by * v[i] / sum);
}
}  // namespace

CarrierTrack::CarrierTrack(double fs, bool half)
    : _fs(fs), _strength(fs, kDelay), _zr(kMost), _zq(kMost), _freq(kMost), _narrow(half),
      _fr(1 + kMost + EvenFir::kOver), _fq(1 + kMost + EvenFir::kOver) {
  for (int k = 0; k < kFilters; k++) {
    const float db = static_cast<float>(kFromDb + k) + 0.5f, open = ramp(db, kOpenDb, kOpenAllDb);
    const float colour = std::max(kLeastColour + (1 - kLeastColour) * ramp(db, kColourDb[0], kColourDb[1]), open);
    std::vector<float> h(kTaps, 0.f);
    add_lowpass(h, 0.7 + 0.5 * ramp(db, 0, 6), 1 - open, fs);
    add_lowpass(h, 2.8, open - colour, fs);
    add_lowpass(h, 4.5 + 2.5 * ramp(db, 8, 12), colour, fs);
    _bank.push_back(std::move(h));
  }
}

// n samples from (yr, yq) on, turned back by the frequency at each (freq), into (zr, zq).
void CarrierTrack::turn_back(const float *yr, const float *yq, int n, const float *freq,
                             float *__restrict zr, float *__restrict zq) {
  // The phase, 2^32 a turn, so that it wraps by itself: the frequencies added up, four samples at a time.
  typedef int32_t v4s __attribute__((vector_size(16)));
  typedef uint32_t v4w __attribute__((vector_size(16)));
  constexpr float kTurn = 4294967296.f;
  int32_t phase[kMost];
  uint32_t p = _phase;
  int i = 0;
  for (v4w at = {p, p, p, p}; i + 4 <= n; i += 4) {
    const v4w none = {}, a = reinterpret_cast<v4w>(__builtin_convertvector(load4(freq + i) * kTurn, v4s));
    const v4w b = a + __builtin_shufflevector(none, a, 0, 4, 5, 6),
              d = b + __builtin_shufflevector(none, b, 0, 1, 4, 5) + at;
    std::memcpy(phase + i, &d, sizeof d);
    at = __builtin_shufflevector(d, d, 3, 3, 3, 3);
  }
  if (i > 0) p = static_cast<uint32_t>(phase[i - 1]);
  for (; i < n; i++) {
    p += static_cast<uint32_t>(static_cast<int32_t>(freq[i] * kTurn));
    phase[i] = static_cast<int32_t>(p);
  }
  _phase = p;
  for (int k = 0; k < n; k++) {
    // sine and cosine: folded to a quarter turn either side, two short polynomials (to 1e-3)
    const float x = static_cast<float>(phase[k]) * (6.28318531f / kTurn), ax = std::fabs(x);
    const bool far = ax > 1.57079637f;
    const float y = far ? 3.14159274f - ax : ax, y2 = y * y;
    const float s0 = y * (1.f + y2 * (-0.16605f + y2 * 0.00761f)), c0 = 1.f + y2 * (-0.4967f + y2 * 0.03705f);
    const float s = x < 0 ? -s0 : s0, c = far ? -c0 : c0;
    zr[k] = yr[k] * c + yq[k] * s;
    zq[k] = yq[k] * c - yr[k] * s;
  }
}

// From here on it is followed: until now the stream (yr, yq) was as it came, turned back by nothing.
void CarrierTrack::begin(const float *yr, const float *yq) {
  _following = true;
  _phase = 0;
  _strength.begin();
  _lines.begin();
  float *zr = _zr.anew(), *zq = _zq.anew(), *freq = _freq.anew();
  for (int i = -kTaps; i < 0; i++)
    zr[i] = yr[i - CarrierLines::kAhead], zq[i] = yq[i - CarrierLines::kAhead], freq[i] = 0;
}

void CarrierTrack::demod(const float *yr, const float *yq, const float *xr, const float *xq, int n, double period,
                         const float taps[EvenFir::kTaps], float centre, float *out) {
  if (!_following) begin(yr, yq);
  _strength.measure(yr, yq, xr, xq, n, taps);
  float *freq = _freq.next(n), *zr = _zr.next(n), *zq = _zq.next(n);
  _lines.take(yr, yq, n, period, _strength, freq);
  turn_back(yr - CarrierLines::kAhead, yq - CarrierLines::kAhead, n, freq, zr, zq);
  // (n samples and the one before them, all as they are given out now: that is what the discriminator wants in front)
  const float k = static_cast<float>(_fs / (2 * M_PI) / 1e6);
  if (_strength.none()) {
    const float *r = yr - kDelay, *q = yq - kDelay;
    discriminate(r, q, n, r[-1], q[-1], k, out);
    for (int i = 0; i < n; i++) out[i] += centre;
    return;
  }
  _narrow.set(_bank[static_cast<size_t>(std::clamp(_strength.db() - kFromDb, 0.f, kFilters - 1.f))].data());
  _narrow.run(zr - kTaps, n + 1, _fr.data());
  _narrow.run(zq - kTaps, n + 1, _fq.data());
  discriminate(_fr.data() + 1, _fq.data() + 1, n, _fr[0], _fq[0], k, out);
  const float mhz = static_cast<float>(_fs / 1e6), *back = freq - kTaps / 2;
  for (int i = 0; i < n; i++) out[i] += back[i] * mhz + centre;
}

}  // namespace kp
