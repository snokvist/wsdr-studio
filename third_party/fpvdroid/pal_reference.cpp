// fpvDROID decoder: where PAL's colour subcarrier is. See pal_reference.h.
#include "pal_reference.h"

#include <algorithm>
#include <cmath>

namespace kp {

using cf = std::complex<float>;

LineColour PalReference::take(const Burst &burst, int64_t line, float depth, bool noisy) {
  LineColour c;
  const cf b = burst.mean;
  const bool first = _last < 0;
  if (first) _phase = std::arg(b);
  else _phase += _drift * static_cast<double>(line - _last);
  const cf d = b * std::polar(1.f, static_cast<float>(-_phase));  // the burst against the reference
  double e = std::arg(d);
  // The burst sits 45 degrees either side of the reference: at baseband a normal line's burst (135 deg in U/V) lands at
  // -45, a V-switched line's (225 deg) at +45.
  c.v_switched = e > 0;
  e += c.v_switched ? -M_PI / 4 : M_PI / 4;
  if (first) {
    _phase += e;
  } else if (line - _last == 1) {
    // this line's burst and the last line's together: their sum is on the subcarrier (see the header)
    follow(std::arg(d + _last_d), kPairStep, kPairDrift, 1);
  } else {
    follow(e, kEachStep, kEachDrift, static_cast<double>(std::max<int64_t>(1, line - _last)));
  }
  _phase = std::remainder(_phase, 2 * M_PI);
  _last = line;
  _last_d = d;
  _size += 0.05f * (std::abs(b) - _size);
  _err += 0.05f * (static_cast<float>(std::fabs(e)) - _err);
  // a burst near the expected size and steady, in a signal whose sync is not too noisy
  c.on = killer(!noisy && _size > kSmallBurst * depth && _err < 0.5f);
  c.phase = _phase;
  c.size = _size;
  return c;
}

// The reference by a phase error of e rad, `lines` after the last one: its phase by `step` of it, its drift by `drift`
// of it over the lines between, and that kept within kDriftMost (see the header).
void PalReference::follow(double e, double step, double drift, double lines) {
  _phase += step * e;
  _drift = std::clamp(_drift + drift * e / lines, -kDriftMost, kDriftMost);
}

// The colour killer, with hysteresis: a count that a good burst raises by one (to 60 at most) and a bad one lowers
// by two. Colour comes on at 40 and goes off at 0.
bool PalReference::killer(bool ok) {
  _good = ok ? std::min(_good + 1, 60) : std::max(_good - 2, 0);
  if (!_on && _good >= 40) _on = true;
  if (_on && _good == 0) _on = false;
  return _on;
}

}  // namespace kp
