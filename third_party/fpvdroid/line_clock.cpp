// fpvDROID decoder: the line clock. See line_clock.h.
#include "line_clock.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>

namespace kp {

double LineClock::began(double edge, double len, double due, const SampleRings *R, const SyncLevels &levels,
                        double ls) const {
  const double by_end = edge + len - _len;
  const bool odd = _len > 0 && std::fabs(len - _len) > 0.1 * _us;
  if (odd && std::fabs(by_end - due) < std::fabs(edge - due)) return by_end;
  return R ? by_levels(*R, levels, edge, ls) : edge;
}

double LineClock::by_levels(const SampleRings &R, const SyncLevels &levels, double at, double ls) const {
  const double late = kCrossingLateUs * _us, near = std::round(kStepUs * _us), c = std::round(at - late);
  float step, tip, blank;
  if (!levels.mean(R, c - near, c + near, step) || !levels.mean(R, c + near, c + kTipUs * _us, tip) ||
      !levels.mean(R, ls - late + kPorchUs[0] * _us, ls - late + kPorchUs[1] * _us, blank))
    return at;
  const float height = blank - tip, kept = levels.blank - levels.tip;
  if (!(height > 0.5f * kept && height < 1.5f * kept)) return at;
  // (the share of the samples about c that is still at blanking, from the first of them on)
  const double e = c - near + 2 * near * (step - tip) / height + late;
  return std::fabs(e - at) > kClickUs * _us ? at : e;
}

LineClock::Step LineClock::follow(double at, double due, double len, double T, double trust) {
  // (a sixteenth of a sample at a time, whatever the pulse's length: one that something ran into does not move it)
  _len = _len > 0 ? _len + std::clamp(len - _len, -1.0, 1.0) / 16 : len;
  const double err = at - due, moved = kMovedUs * _us;
  const int side = err >= moved ? 1 : err <= -moved ? -1 : 0;
  _moved = side * _moved > 0 ? _moved + side : side;
  if (std::abs(_moved) == kMovedLines) _taken = 0;
  const double a = std::clamp(4.0 / ++_taken, kLeast * trust * trust, kMost), b = std::min(a * a / 4, kMostPeriod);
  return {due + a * err, T + b * std::clamp(err, -moved, moved)};
}

}  // namespace kp
