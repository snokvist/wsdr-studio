// fpvDROID decoder: the levels a noisy signal's lines are drawn against. The sync levels (sync_levels.h, and in a
// weak signal the fold's: line_hold.h) are kept for finding the sync pulses, and in a fade they go where the noise
// takes the pulses. An FM signal's levels do not sink into the noise together: the sync tip, furthest from the middle
// of the band, is lost first, or by itself, where the room's echoes take out just the frequency it is sent at; the
// blanking and the picture beside it are still whole. In the fold of 64 lines tip and blanking then lie 0.3 to 0.5 MHz
// apart where the transmitter puts them 1.55 apart, and take another field to come back once the signal has. Drawn
// against that, a stretch of the frame had three to five times its contrast, from one row to the next: a white band
// with every branch in it sharp, and the black of the lines before it 10 to 40 % of white off (a field recording
// beside an analog receiver's of the same flight, 2026-12-20: the analog one's brightness stayed where it was).
//
// So the picture has levels of its own while the signal is noisy, by what does not change and what can be seen:
//  - the sync depth is the transmitter's: it is the same through a fade, and so is the picture's contrast;
//  - blanking moves with the picture, down the field and from field to field (a camera's AC coupling), and every
//    line shows it, on its back porch.
// Both are measured on every line of the picture, each line for as much as it is worth: how far the samples on the
// porch (and on the tip) lie from their mean says how much noise is in that mean (a Kalman filter of one number each).
// A line in a burst of noise moves nothing, a quiet one behind it is followed at once, and in a signal that is noisy
// all over the levels are the mean of many lines. Not from the sync pulses: whether the line's hsync was found does
// not come into it, only where the line grid has the line. In a fade the grid may be some microseconds off for a while,
// though, and what lies where the porch should be is then the picture, as quiet as a porch: so in a noisy signal,
// once a clean one has shown the levels, a porch far from the last ones only counts with a sync tip under it as deep
// as the transmitter's. (A signal known to be clean: right after a lock its noise is not known yet, and in a lock found
// in the middle of a fade the first lines show the fade's shallow sync, which was then kept for the transmitter's for
// as long as the signal was noisy.)
//
// The decoder has the depth of better times as well (depth_ref, for the channel filter), but that one goes by the sync
// levels while nearly every line finds its hsync, and so some of the way into a fade with them, and a signal weak from
// the start has none: drawn by it the weak recordings' bands were stronger, on one of them 1.7 times.
//
// A clean signal's lines are drawn against the sync levels, as before. These take over with the first line that is
// noisy (the hold carries the lines, or the sync's snr is under kNoisySnr), and give over again once the signal is not
// and the sync levels agree with them: after a fade those are still on their way back.
#pragma once
#include <cstdint>

#include "sync_levels.h"
#include "sync_noise.h"

namespace kp {

class DrawnLevels {
public:
  // Another standard, so another transmitter: nothing is known.
  void forget() { *this = {}; }
  // The lock is lost: blanking is had afresh, whatever the next line's is. (The depth is the transmitter's, and most
  // likely the same one's: it is kept until a clean signal says otherwise.)
  void restart();
  // A field begins: over the vertical interval a camera's blanking may have moved a good way.
  void begin_field();
  // A picture line has ended: what its sync showed. sign: the polarity; kept: the sync levels it would be drawn
  // against; held: the hold carries the lines (LineHold::holding); snr: the sync's (SyncNoise::snr; 0: not known).
  void line(const SyncReading &s, float sign, LevelPair kept, bool held, float snr);

  // These are the levels to draw against (and not the sync levels), and here they are.
  bool in_use() const { return _in_use; }
  LevelPair levels() const { return {_blank.x - _depth.x, _blank.x}; }

private:
  static constexpr float kNoisySnr = 24;  // the sync's snr under which a signal counts as noisy
  // The sync levels agree with these: blanking and the sync depth each within so much of the depth.
  static constexpr float kAgree = 0.03f;
  // How far a level wanders from one line to the next (MHz, mean square): blanking as fast as a camera's AC coupling
  // slides it (0.3 MHz down a field) ...
  static constexpr float kBlankStep = 1.6e-5f;
  static constexpr float kFieldStep = 0.02f;  // ... and over the vertical interval, 0.14 MHz; the depth all but not
  static constexpr float kDepthStep = 1e-7f;
  static constexpr float kUnknown = 1;    // nothing is known of the level yet
  static constexpr float kFloor = 1e-4f;  // a quiet line's mean is not better than 0.01 MHz
  // The sync path's samples are 1 MHz wide: in a stretch of 2.3 us there are so many that say something new.
  static constexpr float kWorth = 3;
  // In a noisy signal, of the sync depth: a porch this near to blanking is taken for one as it is, one further off only
  // with a tip under it at the sync depth to within kSameDepth. (Nearer than a camera's blanking moves over the
  // vertical interval, 0.15 to 0.2 of it, it would have to have one as well.)
  static constexpr float kNearBlank = 0.25f, kSameDepth = 0.2f;

  using Reading = SyncReading::Flat;  // ... its var the noise in the mean
  // A level followed by readings of unequal worth: where it is, and how far off that may be (mean square).
  struct Followed {
    float x = 0, p = kUnknown;
    bool known() const { return p < kUnknown; }
    void take(Reading r, float step) {
      p += step;
      const float k = p / (p + r.var);
      x += k * (r.mean - x);
      p *= 1 - k;
    }
  };
  Followed _blank, _depth;
  bool _sure = false;  // a clean signal has shown them
  bool _in_use = false;
};

}  // namespace kp
