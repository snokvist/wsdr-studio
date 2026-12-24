// fpvDROID decoder: the line clock. Where each line begins, from its hsync: when that was, to a fraction of a sample
// (began), and how far the line grid goes towards it (follow). A camera's lines come as evenly as its crystal has them,
// so what an hsync is off the grid by is nearly all noise, on it or on the threshold it was found by.
// The fewer of the lines find theirs, the less is one worth: the grid goes less of the way (follow).
// (All three ideas are from tinkerglass's analog mod for the DJI Goggles 3, tinkerglass-org/tinkerglass-mod-analog,
// AGPL-3.0; written anew.)
#pragma once
#include "rings.h"
#include "sync_levels.h"

namespace kp {

class LineClock {
public:
  explicit LineClock(double fs) : _us(1e-6 * fs) {}
  // The grid is on another signal, or another place of it: it goes to the next hsyncs in large steps again.
  void restart() { _taken = _moved = 0; }

  // Where the hsync found as a pulse from sample `edge` on, len long, and due at `due`, began. A dip in the signal
  // just ahead of the pulse (a click, the black edge of an OSD character at the end of the picture) runs into it, and
  // the pulse seems to begin early; one inside it splits it, and the part that is left begins late. The pulse's end is
  // then still right, and where the hsync began follows from that and from how long hsyncs are (_len); with a dip
  // behind the pulse it is the other way round. So when the pulse is not as long as hsyncs are (by more than 0.1 us:
  // they vary by a sample), of the two the one nearer to where it was due is taken. (Taken by its beginning alone, a
  // pulse that began 0.85 us early moved the grid 0.5 us at once, 7 pixels.)
  // Else by its own levels, where the comb filter's ring has them (R; the line before it began at ls): by_levels.
  double began(double edge, double len, double due, const SampleRings *R, const SyncLevels &levels, double ls) const;

  struct Step {
    double start, T;  // where the line begins, and the line period
  };
  // The line's hsync began at `at` and was due at `due`, a period T after the one before it. The grid goes 4 / k of the
  // way to the k-th hsync since restart(), as a straight line fitted to them all would, but never less than kLeast of it;
  // or, where not every line finds its hsync, than trust^2 of that (LineHold::trust): the pulses found then are worse,
  // and some are noise. The period follows at critical damping, slowly at first. kMovedLines hsyncs running kMovedUs or
  // more off to one side are no noise: the signal has moved, and the clock restarts. One hsync moves the period by no
  // more than one kMovedUs off does (a step in the timing says nothing of the period). len: how long the pulse was, for
  // began(). MEASURED on 51 weak and strong recordings: 1.9 lines in a hundred more than a pixel off, 2.6 with trust 1.
  Step follow(double at, double due, double len, double T, double trust);

private:
  // Where the hsync that crossed the threshold at sample `at` began, off the discriminator's output as it is
  // (SampleRings::put_raw): the area under its step, by its own tip and by the back porch of the line before it. `at`,
  // where there is no step of a sync's height there, or one far off (a click). Not off the sync path: behind its 1 MHz
  // low-pass the picture's end runs into the front porch, and one camera's lines came out 30 ns late under white OSD
  // text at the right and 20 ns early under dark trees, in every field the same.
  double by_levels(const SampleRings &R, const SyncLevels &levels, double at, double ls) const;

  // The share of the way the grid goes, at most and at least; and the most of it the period takes
  static constexpr double kMost = 0.6, kLeast = 1.0 / 16, kMostPeriod = 0.003;
  static constexpr double kMovedUs = 0.25;
  static constexpr int kMovedLines = 3;
  // Where by_levels() reads the signal, us from the edge: the step this far either side, the tip as far as this, the
  // back porch (whole cycles of the burst: 8 of NTSC's, 10 of PAL's)
  static constexpr double kStepUs = 0.35, kTipUs = 2.0, kPorchUs[2] = {5.6, 7.85};
  static constexpr double kClickUs = 0.3;  // an edge further than this from the crossing is none
  // How far behind the discriminator's output the sync path crosses the threshold (its low-pass and median: 5.7 samples
  // measured, 6.0 on a camera's edges), less the half sample that the first one past a crossing is late by on average.
  // The picture window (video_std.h) goes by the crossing.
  static constexpr double kCrossingLateUs = 0.2875;

  double _us;       // samples a microsecond
  double _len = 0;  // how long hsyncs have been lately, samples (0: not known)
  int _taken = 0;   // hsyncs since restart()
  int _moved = 0;   // hsyncs running that were kMovedUs or more late (below 0: early)
};

}  // namespace kp
