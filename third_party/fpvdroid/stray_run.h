// fpvDROID decoder: re-phase instead of re-acquire. After a jump in the signal (a stream restart, a dropped bank) the
// hsyncs keep coming, one line apart, but outside the line PLL's window. A run of such strays on a steady grid, while
// the lines find no hsync, says where the signal is now, within a few lines; the decoder then moves the line grid there.
//
// A run is of kRun strays, each a line after the one before to kEven of a line. Noise has as many now and then: where
// the hold carries the lines and the line period is known (held), it is of kHeldRun of them, each to kHeldEvenUs.
// MEASURED on a weak flight: 8 re-phases of a held grid by the first, none of them right (4 us to the side, and back 50
// lines later), 1 by the second. And a signal that has really moved, untold, is found all the same, by these or by the
// hold's own fold: 29 blocks missing from each of three weak recordings, every one found, with up to 1 % fewer lines
// locked than by 8 strays to 0.6 us (which made 2 to 4 of the wrong ones).
#pragma once
#include <cmath>

namespace kp {

class StrayRun {
public:
  explicit StrayRun(double fs) : _us(1e-6 * fs) {}
  // A line has found its hsync, or the grid is another: no strays, and no lines without one.
  void clear() { _run = _missed = 0; }
  // Samples were lost: a run does not go on across them.
  void cut() { _run = 0; }
  // A line has ended without an hsync.
  void missed() { _missed++; }
  int lines_missed() const { return _missed; }

  // An hsync's pulse off the grid, at sample `edge`, with the line period T: is the signal there now?
  bool stray(double edge, double T, bool held) {
    _run = _run > 0 && off(edge, T) < (held ? kHeldEvenUs * _us : kEven * T) ? _run + 1 : 1;
    _last = edge;
    return _run >= (held ? kHeldRun : kRun) && _missed >= kMissed;
  }
  // Would one there be the third or later of a run?
  bool third(double edge, double T) const { return _run >= 2 && off(edge, T) < kEven * T; }

private:
  static constexpr int kRun = 6, kHeldRun = 12;
  static constexpr double kEven = 0.03, kHeldEvenUs = 0.3;
  static constexpr int kMissed = 4;  // ... with this many lines without an hsync
  double off(double edge, double T) const { return std::fabs(edge - _last - T); }  // from a line after the last one

  double _us;        // samples a microsecond
  int _run = 0;      // strays running, each a line after the one before ...
  double _last = 0;  // ... and where the last of them began
  int _missed = 0;   // lines running without an hsync
};

}  // namespace kp
