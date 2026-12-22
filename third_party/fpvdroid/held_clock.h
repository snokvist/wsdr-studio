// fpvDROID decoder: the line clock of a grid the hold carries (line_hold.h): how far the grid goes to where each look at
// the fold has the hsync, and the line period with it. (A signal whose lines find their own: line_clock.h.)
//
// A camera's line clock is as steady as its crystal, so what a look finds is nearly all noise. kSettle looks after the
// grid was put where it is the steps get smaller, to the k-th look since 1 / k of the way, as the mean of them all
// would, down to kLeast; and with it right to begin with (the signal has only got weak) they are that small from the
// first. The period follows too, critically damped at first and a tenth of that (kSteady) once it has been followed for
// kPeriodLooks looks, within kPeriodMost of what a long stretch of lines has shown: another camera's crystal is some
// tens of ppm off this one's, and one that warms up drifts. Where the looks' mean error is more than they scatter by
// (kOffBy times, and kOffUs), the grid is off after all, and the steps are larger again.
// MEASURED on two recorded flights, the line starts against the camera's own clock: off by more than 0.1 us 31 and 9
// lines in a hundred with steps of kMost throughout and the period held still, 16 and 4 this way. A camera whose crystal
// was 10 ppm off this one's was drawn 1.3 us to the side so for as long as it was weak; now 0.11. And a dropout after a
// weak spell runs on at the period as it was followed: 0.01 to 0.2 us off the lines after 1.5 s, for 0.15 to 0.4.
#pragma once
#include <algorithm>
#include <cmath>
#include <optional>

namespace kp {

class HeldClock {
public:
  // Of the way to where a look has the hsync, at most: all of the time, while the line period is not known (LineHold).
  static constexpr double kMost = 1.0 / 16;

  explicit HeldClock(double fs) : _us(1e-6 * fs) {}
  // The hold begins, on a grid that is right (the signal has only got weak) or on one that is new.
  void restart(bool right) {
    _looks = right ? kSettled : 0;
    _err = _var = 0;
    _T.reset();
  }
  // The grid has been put somewhere else: the period is what it was.
  void moved() { _looks = 0, _err = 0; }

  struct Step {
    double by, T;  // how far the grid goes, samples, and the line period from here on
  };
  // A look (kLookLines lines after the last one) has the hsync err samples off the grid. T_long: the period as a long
  // stretch of lines has it. gone: nothing had been seen of the hsync for a while.
  Step look(double err, double T_long, bool gone) {
    if (!_T || gone) _T = T_long;
    _looks = std::min(_looks + 1, kSettled);
    const double d = err - _err;
    _err += d / 16;
    _var += (d * d - _var) / 32;
    if (_looks > 32 && std::fabs(_err) > kOffBy * std::sqrt(_var) + kOffUs * _us)
      _looks = std::max(kSettle + 16, std::min(_looks, kSettled - kSettle) / 2);
    const double a = std::clamp(1.0 / std::max(1, _looks - kSettle), kLeast, kMost);
    _err -= a * err;  // (the grid is that much nearer)
    const double b = a * a / 4 * (_looks < kSettle + kPeriodLooks ? 1 : kSteady);
    *_T += std::clamp(b * err / kLookLines, -kPeriodStep, kPeriodStep);
    *_T = std::clamp(*_T, T_long * (1 - kPeriodMost), T_long * (1 + kPeriodMost));
    return {a * err, *_T};
  }

private:
  static constexpr int kLookLines = 4;
  static constexpr double kLeast = 1.0 / 512, kSteady = 0.1, kPeriodMost = 200e-6;
  static constexpr double kPeriodStep = 1e-3;  // samples: the most a look moves it by
  static constexpr int kSettle = 96, kPeriodLooks = 256;
  static constexpr int kSettled = kSettle + 512;  // looks from which on the steps are of kLeast
  static constexpr double kOffBy = 3, kOffUs = 0.1;

  double _us;                 // samples a microsecond
  int _looks = 0;             // looks since the grid was put where it is (up to kSettled) ...
  double _err = 0, _var = 0;  // ... their mean error lately, samples, and how they scatter about it (mean square)
  std::optional<double> _T;   // the line period as the looks steer it (none yet: as the long stretch has it)
};

}  // namespace kp
