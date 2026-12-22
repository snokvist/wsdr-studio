// fpvDROID decoder: what the bursts say of a line's colour. See burst_lock.h.
#include "burst_lock.h"

#include <algorithm>
#include <cmath>

namespace kp {

LineColour BurstLock::line(const Burst &b, int64_t line, float depth) {
  _bursts.add(b);
  LineColour c = _pal ? _pal_ref.take(b, line, depth, _noise.noisy) : _ntsc_ref.take(b, line, depth);
  _on = c.on;
  if (c.on) c.calm = calm(), c.noise = noise();
  return c;
}

// How calm the colour is drawn (NTSC). A noisy signal's, by its sync or by its bursts: kNoisyCalm. Else, with the
// sync's snr known and under kEachHi: t of the way from sharp to kEachCalm, which it is at kEachLo and under.
Calm BurstLock::calm() const {
  if (_pal) return {};
  if (_noise.noisy || !_bursts.clean) return kNoisyCalm;
  if (_snr <= 0 || _snr >= kEachHi) return {};
  const float t = std::min(1.f, (kEachHi - _snr) / (kEachHi - kEachLo));
  return {1.f - t * (1.f - kEachCalm.share), static_cast<int>(std::lround(t * kEachCalm.cells))};
}

// How noisy the colour is, and how far the noise filter goes: by the colour path's noise over the bursts, from not at
// all (at kNoiseLo of the bursts' size and under, and until enough of them are in) to whole (kNoiseHi and over).
LineNoise BurstLock::noise() const {
  if (_bursts.lines < kMin || _bursts.power <= 0) return {};
  const float over = std::sqrt(_bursts.noise / _bursts.power);
  return {std::clamp((over - kNoiseLo) / (kNoiseHi - kNoiseLo), 0.f, 1.f), _bursts.noise};
}

}  // namespace kp
