// fpvDROID decoder: where PAL's colour subcarrier is, by the bursts of a clean signal, each line's V switch, and whether
// there is colour at all (burst_lock.h has every line's burst taken here; NTSC's: ntsc_reference.h).
//
// A PLL follows the bursts line by line, and its small frequency error with it. Its drift is kept within kDriftMost:
// well inside what it pulls back from (about 1.5 rad a line; from 2 or so it slips cycles for ever). That is all that
// bounds it where bursts are followed through noise. A colour killer says whether there is colour. The burst's +-45
// degree swing gives each line's V switch. A signal whose sync is noisy has no colour: its bursts are mostly noise.
// (NTSC's way with those wants the lines' V switch from more than one line.)
//
// The PLL follows two lines' bursts at a time. Which of its two bursts a line has is read from the side
// of the reference the burst lies on, which is right within 45 degrees of the subcarrier. Followed line by line by
// that reading, the burst's error taken 45 degrees back from where it lies, a reference within 45 degrees of half a
// turn off is held there: each line is taken for the other kind, its burst found 90 degrees off, one way and the
// other by turns, and the steps cancel. The errors are too large for the colour killer and every V switch is read
// wrong. That is one phase in four, and the reference is anywhere against the subcarrier when a signal comes up at
// full strength whose bursts were not there to follow: a camera or a transmitter switched on (a battery changed),
// another one on the channel. (A re-acquisition of the same standard keeps the reference.) 7 of 32 such restarts of
// the test signal stayed grey; noise shakes the loop out of it, so a signal 20 dB over the noise was grey for a third
// of a second on average, one at 30 dB and over for as long as it lasted.
// But a line's burst and the one before it lie either side of the subcarrier, whatever the reference: their sum is
// on the subcarrier, so following it leaves a reference half a turn off at once, and only a reference that is right
// is held. The V switch is still read line by line. Each burst is in two such sums, so the reference follows them by
// kPairStep, half of a line's own kEachStep (a fifth): by a fifth the reference's noise rose a quarter over line by
// line's (0.23 rad rms against 0.19 with 0.4 rad of noise on each burst); by a tenth it is a little less (0.17), and
// the colour lasts further into the noise (with 0.6 rad, grey for 48 % of the lines where line by line was for 59 %).
// Colour is back within 10 lines of a jump of the subcarrier.
// A line whose last burst was not the line before's (none measured, or the start) is followed by itself as before.
#pragma once
#include <complex>
#include <cstdint>

#include "line_colour.h"

namespace kp {

class PalReference {
public:
  // The burst of line `line`. depth: the sync depth, which its size is judged by; noisy: the sync is too noisy for a
  // line's burst. The line's colour, but for how noisy it is.
  LineColour take(const Burst &burst, int64_t line, float depth, bool noisy);
  float err() const { return _err; }  // the bursts' mean |phase| against it (rad)

private:
  // The reference follows each burst by kEachStep of its error, and its drift by kEachDrift of it; two lines' bursts
  // together (see the top) by half of each.
  static constexpr double kEachStep = 0.2, kEachDrift = 0.01;
  static constexpr double kPairStep = kEachStep / 2, kPairDrift = kEachDrift / 2;

  void follow(double e, double step, double drift, double lines);
  bool killer(bool ok);

  double _phase = 0, _drift = 0;  // rad, rad a line
  int64_t _last = -1;             // the line of the last burst (-1: none yet) ...
  std::complex<float> _last_d{};  // ... and that burst, against the reference predicted for its line
  float _size = 0, _err = 1;      // the bursts' amplitude (MHz) and mean |phase error| (rad), smoothed
  int _good = 0;                  // the colour killer's count: up with a good burst, down two with a bad one
  bool _on = false;
};

}  // namespace kp
