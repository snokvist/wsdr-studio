// fpvDROID decoder: where NTSC's colour subcarrier is. See ntsc_reference.h.
#include "ntsc_reference.h"

#include <algorithm>
#include <cmath>

namespace kp {

namespace {
using cf = std::complex<float>;
cf turned(cf z, double by) { return z * std::polar(1.f, static_cast<float>(by)); }
double wrapped(double phase) { return std::remainder(phase, 2 * M_PI); }
}  // namespace

LineColour NtscReference::take(const Burst &burst, int64_t line, float depth) {
  if (_last < 0) {
    _phase = std::arg(burst.mean);
    _size = std::abs(burst.mean);
    _noise = burst.noise;
    open(kPhaseAtFirst, kDriftAtFirst, 0);
  } else {
    predict(static_cast<double>(std::max<int64_t>(1, line - _last)));
  }
  _last = line;
  _lines = std::min(_lines + 1, kMany);
  _noise += std::max(kLate, 1.f / static_cast<float>(_lines)) * (burst.noise - _noise);
  cf at = turned(burst.mean, -_phase);  // the burst against where the subcarrier should be
  if (jumped(at)) {
    const double by = std::arg(_off);
    _phase = wrapped(_phase + by);
    open(kPhaseFound, std::max(_p[1][1], kDriftAtFirst), 0);
    at = turned(at, -by);
  }
  keep(burst.mean);
  correct(at);
  if (_in == kBlock) {
    _in = 0;
    if (_head % kSearchEvery == 0) search();
  }
  const double phase = _phase + kDrawnSway * _sway;
  _err += 0.05f * (std::fabs(std::arg(turned(burst.mean, -phase))) - _err);
  LineColour c = judge(depth);
  c.phase = phase;
  return c;
}

void NtscReference::moved() {
  if (_last >= 0) open(kPhaseAtFirst, std::max(_p[1][1], kDriftAtFirst), 0);
}

// The reference starts over from where it is: this unsure of its phase and its drift, and of the two together, with no
// sway, and with nothing kept for the search.
void NtscReference::open(double phase, double drift, double both) {
  _sway = 0;
  _p[0][0] = phase, _p[1][1] = drift, _p[0][1] = both;
  _p[0][2] = _p[1][2] = 0, _p[2][2] = kSway * kSway;
  _filled = _in = 0;
}

// So many lines on: the phase by its drift, the sway a little less, and both less sure.
void NtscReference::predict(double lines) {
  const double kept = std::exp(-lines / kSwayLines);
  _phase += _drift * lines;
  _sway *= kept;
  auto &p = _p;
  p[0][0] += 2 * lines * p[0][1] + lines * lines * p[1][1] + kPhaseWalk * lines;
  p[0][1] += lines * p[1][1];
  p[0][2] = kept * (p[0][2] + lines * p[1][2]);
  p[1][1] += kDriftWalk * lines;
  p[1][2] *= kept;
  p[2][2] = kept * kept * p[2][2] + kSway * kSway * (1 - kept * kept);
}

// Have a clean signal's bursts lain off the reference for kOffLines lines? (Then _off has the way they lie. Clean: once
// its size is known, and the burst at least half that.)
bool NtscReference::jumped(cf at) {
  const bool clean = static_cast<float>(_lines) * kLate > 1 && _size * _size > kOffClean * in_a_burst() &&
                     std::norm(at) > 0.25f * _size * _size;
  if (!clean || std::fabs(std::arg(at)) <= kOffBy) {
    _off = {}, _off_n = 0;
    return false;
  }
  if (_off_n >= kOffLines) _off = {}, _off_n = 0;
  _off += at / std::abs(at), _off_n++;
  return _off_n >= kOffLines;
}

// The burst into the search's blocks.
void NtscReference::keep(cf burst) {
  if (_in == 0) {
    _head = (_head + 1) % kBlocks;
    _filled = std::min(_filled + 1, kBlocks);
    _blocks[_head] = {.phase = _phase, .drift = _drift, .line = _last};
  }
  Block &b = _blocks[_head];
  const float worth = 1 / in_a_burst();
  b.sum += worth * turned(burst, -(b.phase + b.drift * static_cast<double>(_last - b.line)));
  b.worth += worth;
  _in++;
}

// The burst's word on phase, drift and sway, by its worth against how sure each is. (Only what lies across the
// reference says something of the phase: for a burst far off, no more than one a quarter turn off does.)
void NtscReference::correct(cf at) {
  const cf d = turned(at, -_sway);
  _size += std::max(kLate, 1.f / static_cast<float>(_lines)) * (d.real() - _size);
  if (_size > 0) {
    auto &p = _p;
    const double across = std::clamp(d.imag() / _size, -1.f, 1.f), noise = in_a_burst() / (_size * _size);
    const double h[3] = {p[0][0] + p[0][2], p[0][1] + p[1][2], p[0][2] + p[2][2]}, all = h[0] + h[2] + noise;
    const double k[3] = {h[0] / all, h[1] / all, h[2] / all};
    _phase += k[0] * across;
    _drift = std::clamp(_drift + k[1] * across, -kDriftMost, kDriftMost);
    _sway += k[2] * across;
    for (int i = 0; i < 3; i++)
      for (int j = i; j < 3; j++) p[i][j] -= k[i] * h[j];
  }
  _phase = wrapped(_phase);
}

// Is the subcarrier somewhere else than the reference has it, and has been for a while? The phase and drift that
// explain the blocks best, against how well the reference explains them.
void NtscReference::search() {
  const int m = _filled;
  // each block against the reference as it runs now, and how many lines ago its middle was
  cf z[kBlocks];
  double ago[kBlocks] = {};
  float worth = 0, mine = 0;
  for (int i = 0; i < m; i++) {
    const Block &b = _blocks[(_head - i + kBlocks) % kBlocks];
    ago[i] = static_cast<double>(_last - b.line) - (kBlock - 1) / 2.;
    z[i] = turned(b.sum, b.phase + b.drift * (kBlock - 1) / 2. - (_phase - _drift * ago[i]));
    worth += b.worth;
    mine += z[i].real();
  }
  mine = mine > 0 ? mine * mine / (2 * worth) : 0;  // (none, where they lie against it)
  const double lines = ago[m - 1] + kBlock / 2., step = M_PI / (2 * lines);
  const int from = static_cast<int>((-kDriftMost - _drift) / step), to = static_cast<int>((kDriftMost - _drift) / step);
  cf turn[kBlocks], by[kBlocks];  // each block's turn at the drift in hand, and from one drift to the next
  for (int i = 0; i < m; i++) {
    turn[i] = std::polar(1.f, static_cast<float>(from * step * ago[i]));
    by[i] = std::polar(1.f, static_cast<float>(step * ago[i]));
  }
  float best = 0;
  double drift = 0;
  cf sum{};
  for (int g = from; g <= to; g++) {
    cf s{};
    for (int i = 0; i < m; i++) s += z[i] * turn[i], turn[i] *= by[i];
    if (const float l = std::norm(s) / (2 * worth); l > best) best = l, drift = g * step, sum = s;
  }
  if (best - mine < kBetter || (std::fabs(std::arg(sum)) < kOffLeast && std::fabs(drift) * lines < 1.5)) return;
  // (a straight line fitted through so many lines' phases: this unsure of its end and its slope)
  const double r = kPhaseFound + 1 / best;
  _phase = wrapped(_phase + std::arg(sum));
  _drift = std::clamp(_drift + drift, -kDriftMost, kDriftMost);
  _size = std::abs(sum) / worth;
  open(4 * r, 12 * r / (lines * lines), 6 * r / lines);
}

// How far the colour is to be believed: whole with a burst to speak of that is well out of the noise and a reference
// that is sure of itself, paler with less, and none without.
LineColour NtscReference::judge(float depth) {
  const float size = std::max(_size, 1e-3f), least = kSmallBurst * depth;
  const float by_noise = std::sqrt(in_a_burst() * kLate / 2);  // (of the size: it is the mean of so many lines)
  _camera.line(_size, by_noise, kFaint * least);
  float sure = std::clamp((size / std::max(least, 1e-6f) - kFaint) / (kPlain - kFaint), 0.f, 1.f);
  if (!_camera.colour) sure *= std::clamp(size / (kMaybeNoise * by_noise) - 1, 0.f, 1.f);
  sure *= std::exp(-0.5f * static_cast<float>(std::min(_p[0][0], 20.)));
  LineColour c;
  c.on = _lines > kFirst && sure > kLeastSure && _size > 0;
  c.size = std::max(size, least) / std::max(sure, kLeastSure);
  return c;
}

// One more line, with a burst of this size, where noise alone makes one of by_noise and less than `least` is none.
void NtscReference::Camera::line(float size, float by_noise, float least) {
  if (size > kStandsOut * by_noise && size > least) {
    missing = 0;
    if (++seen < kCameraLines) return;
    burst += (colour ? kLate / 4 : 1.f) * (size - burst);
    colour = true;
    seen = kCameraLines;
  } else {
    seen = 0;
    missing = size + 2 * by_noise < 0.25f * burst ? missing + 1 : std::max(0, missing - 1);
    if (missing >= kMissingLines) colour = false, burst = 0;
  }
}

}  // namespace kp
