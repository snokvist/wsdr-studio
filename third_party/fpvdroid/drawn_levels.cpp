// fpvDROID decoder: the levels a noisy signal's lines are drawn against. See drawn_levels.h.
#include "drawn_levels.h"

#include <algorithm>
#include <cmath>

namespace kp {

void DrawnLevels::restart() {
  _blank.p = kUnknown;
  _in_use = false;
}

void DrawnLevels::begin_field() { _blank.p += kFieldStep; }

void DrawnLevels::line(const SyncReading &s, float sign, LevelPair kept, bool held, float snr) {
  const auto mean_of = [&](Reading f) { return Reading{sign * f.mean, f.var / kWorth + kFloor}; };
  const Reading tip = mean_of(s.tip), porch = mean_of(s.porch), depth{porch.mean - tip.mean, porch.var + tip.var};
  const bool noisy = held || (snr > 0 && snr < kNoisySnr);
  if (!held && snr >= kNoisySnr) _sure = true;
  // Is it a sync at all? In a noisy signal, once the levels are sure, by its depth; its porch also by where it is.
  const bool sync = !(noisy && _sure) || std::fabs(depth.mean - _depth.x) < kSameDepth * _depth.x;
  const bool near_blank = !_blank.known() || std::fabs(porch.mean - _blank.x) < kNearBlank * _depth.x;
  if (sync || near_blank) _blank.take(porch, kBlankStep);
  else _blank.p += kBlankStep;
  if (sync) _depth.take(depth, kDepthStep);
  if (!(_depth.x > 0.05f)) {  // (no signal's: noise from the start)
    _in_use = false;
    return;
  }
  const float near = kAgree * _depth.x;
  const bool agree = std::fabs(kept.blank - _blank.x) < near && std::fabs(kept.blank - kept.tip - _depth.x) < near;
  _in_use = noisy || (_in_use && !agree);
}

}  // namespace kp
