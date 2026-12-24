// fpvDROID decoder: where the colour subcarrier is. See colour_reference.h.
#include "colour_reference.h"

#include <algorithm>
#include <cmath>

namespace kp {

namespace {
using cf = std::complex<float>;
cf turned(cf z, double by) { return z * std::polar(1.f, static_cast<float>(by)); }
double wrapped(double phase) { return std::remainder(phase, 2 * M_PI); }
}  // namespace

LineColour ColourReference::take(const Burst &burst, int64_t line, float depth) {
  _lines = std::min(_lines + 1, kMany);
  const float late = std::max(kLate, 1.f / static_cast<float>(_lines));
  _noise += late * (burst.noise - _noise);
  _power += late * (std::norm(burst.mean) - _power);
  LineColour c;
  cf mean = burst.mean;
  if (_pal) {  // (without the swing that the switch of V gives it)
    const float size2 = std::max(_power - 2 * in_a_burst(), 0.f);
    if (_switch.take(mean, line, size2, in_a_burst()) && _last >= 0) start_over();
    c.v_switched = _switch.switched(line);
    mean = turned(mean, c.v_switched ? -M_PI / 4 : M_PI / 4);
  }
  if (_last < 0) {
    _phase = std::arg(mean);
    _size = std::abs(mean);
    open(kPhaseAtFirst, kDriftAtFirst, 0);
  } else {
    predict(static_cast<double>(std::max<int64_t>(1, line - _last)));
  }
  _last = line;
  keep(mean);
  correct(turned(mean, -_phase));
  look_for_a_jump();
  if (_in == kBlock) {
    _in = 0;
    if (_head % kSearchEvery == 0) search();
  }
  c.phase = _phase + kDrawnSway * _sway;
  _err += 0.05f * (std::fabs(std::arg(turned(mean, -c.phase))) - _err);
  judge(depth, c);
  return c;
}

void ColourReference::moved() {
  _switch.moved();
  if (_last >= 0) start_over();
}

void ColourReference::start_over() { open(kPhaseAtFirst, std::max(_p[1][1], kDriftAtFirst), 0); }

// The reference starts over from where it is: this unsure of its phase and its drift, and of the two together, with no
// sway, and with nothing kept for the search.
void ColourReference::open(double phase, double drift, double both) {
  _sway = 0;
  _p[0][0] = phase, _p[1][1] = drift, _p[0][1] = both;
  _p[0][2] = _p[1][2] = 0, _p[2][2] = kSway * kSway;
  _filled = _in = 0;
  _swayed = 0;
}

// So many lines on: the phase by its drift, the sway a little less, and both less sure.
void ColourReference::predict(double lines) {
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

// Is the subcarrier somewhere else since a few lines ago, by what the filter makes of its bursts?
void ColourReference::look_for_a_jump() {
  if (_size < 0 && _size * _size > kAgainst * in_a_burst()) {  // they lie against it: half a turn
    _size = -_size;
    _phase = wrapped(_phase + M_PI);
    start_over();
    return;
  }
  const double by = std::fabs(_sway) - kSwayFree;
  _swayed = std::copysign(std::max((_swayed * _sway > 0 ? std::fabs(_swayed) : 0) + by, 0.), _sway);
  if (std::fabs(_swayed) < kSwayMost) return;
  // the sway was no sway: it is the phase that is off by that, and as unsure as the two were together
  _phase = wrapped(_phase + _sway);
  open(_p[0][0] + 2 * _p[0][2] + _p[2][2], std::max(_p[1][1], kDriftAtFirst), 0);
}

// The burst into the search's blocks.
void ColourReference::keep(cf burst) {
  if (_in == 0) {
    _head = (_head + 1) % kBlocks;
    _filled = std::min(_filled + 1, kBlocks);
    _blocks[_head] = {.phase = _phase, .drift = _drift, .line = _last};
  }
  Block &b = _blocks[_head];
  const float worth = 1 / (in_a_burst() + kSwayALine * _size * _size);
  b.sum += worth * turned(burst, -(b.phase + b.drift * static_cast<double>(_last - b.line)));
  b.worth += worth;
  b.power += std::norm(burst);
  _in++;
}

// The burst's word on phase, drift and sway, by its worth against how sure each is. (Only what lies across the
// reference says something of the phase: for a burst far off, no more than one a quarter turn off does.)
void ColourReference::correct(cf at) {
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
void ColourReference::search() {
  const int m = _filled;
  // each block against the reference as it runs now, and how many lines ago its middle was
  cf z[kBlocks];
  double ago[kBlocks] = {};
  float worth = 0, mine = 0, most = 0, power = 0;
  for (int i = 0; i < m; i++) {
    const Block &b = _blocks[(_head - i + kBlocks) % kBlocks];
    ago[i] = static_cast<double>(_last - b.line) - (kBlock - 1) / 2.;
    z[i] = turned(b.sum, b.phase + b.drift * (kBlock - 1) / 2. - (_phase - _drift * ago[i]));
    worth += b.worth;
    power += b.power;
    mine += z[i].real();
    most += std::abs(z[i]);
  }
  mine = mine > 0 ? mine * mine / (2 * worth) : 0;  // (none, where they lie against it)
  if (most * most / (2 * worth) - mine < kBetter) return;  // (not if the blocks lay in one line)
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
  // (Nor if so much would be there by chance, of bursts as strong as these that lie another way on every line: a tone of
  // something else's, where a signal without colour has none of its own.)
  const float size = std::abs(sum) / worth, lines_in = static_cast<float>(m * kBlock);
  if (size * size * lines_in * lines_in < kBetter * power) return;
  // (a straight line fitted through so many lines' phases: this unsure of its end and its slope)
  const double r = kPhaseFound + 1 / best;
  _phase = wrapped(_phase + std::arg(sum));
  _drift = std::clamp(_drift + drift, -kDriftMost, kDriftMost);
  _size = size;
  open(4 * r, 12 * r / (lines * lines), 6 * r / lines);
}

// How far the colour is to be believed: whole with a burst to speak of that is well out of the noise and a reference
// that is sure of itself, paler with less, and none without.
void ColourReference::judge(float depth, LineColour &c) {
  const float size = std::max(_size, 1e-3f), least = kSmallBurst * depth;
  // what noise makes of the size, which is the mean of so many lines: the noise in a burst, or what the bursts are off the
  // reference by where that is more (a tone of something else's in their place: search)
  const float by_noise = std::sqrt(std::max(in_a_burst(), (_power - _size * _size) / 2) * kLate / 2);
  _camera.line(_size, by_noise, kFaint * least);
  float sure = std::clamp((size / std::max(least, 1e-6f) - kFaint) / (kPlain - kFaint), 0.f, 1.f);
  if (!_camera.colour) sure *= std::clamp(size / (kMaybeNoise * by_noise) - 1, 0.f, 1.f);
  sure *= std::exp(-0.5f * static_cast<float>(std::min(_p[0][0], 20.)));
  if (_pal) sure *= _switch.sure();
  c.on = _lines > kFirst && sure > kLeastSure && _size > 0;
  c.size = std::max(size, least) / std::max(sure, kLeastSure);
}

// One more line, with a burst of this size, where noise alone makes one of by_noise and less than `least` is none.
void ColourReference::Camera::line(float size, float by_noise, float least) {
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
