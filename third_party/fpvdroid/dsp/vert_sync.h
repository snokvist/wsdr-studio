// fpvDROID decoder: the vertical sync of a weak signal. The decoder finds the broad pulses by how long the signal
// stays under the threshold in one run (video.cpp: close_line), and in noise as large as the sync is deep no run
// lasts. But the signal's mean over the middle of a half line says what that half line is, noise or not: at the
// tip's level in a broad pulse, at blanking's in an equalising one, at or above it in the picture. So each line's
// two half lines are measured (0: the tip's level, 1: blanking's), and a vertical sync is found by them two ways:
//  - By its own half lines (line): the standard's six of them (PAL five) nearer the tip, with one nearer blanking
//    either side. It is known three lines after the line it began in, still well before the field's first line of
//    picture. Eight half lines have to be right for it, and in noise they are not: the weakest recordings show 4 to 50
//    of their vertical syncs in 100 this way.
//  - By the fields before (best): the half lines are folded over a field's length, a leaky mean over some four
//    fields, and the vertical sync is where that looks most like one, of all the places in a field: in recordings of
//    weak signals the right place 94 times in 100 after one field, 98 after two and 99 after four.
// What is done with either: FieldRhythm::seen.
#pragma once
#include <algorithm>
#include <array>
#include <cstdint>
#include <optional>

#include "field_rhythm.h"
#include "rings.h"
#include "sync_levels.h"
#include "video_std.h"

namespace kp {

class VertSync {
public:
  VertSync() { set_std(kNtsc); }
  // So many lines after a field was due is a vertical sync known by its own half lines: the flywheel waits them, with
  // a weak signal.
  static constexpr int kWait = 4;
  void set_std(const VideoStd &s);
  // The half lines from here on are of another grid, or of another signal.
  void reset();
  // Lines go by that are not measured (lost samples, a dropout): a vertical sync under way is cut. The count of lines
  // goes on over them, so what the fields before showed still holds.
  void cut() { _n = 0; }
  // Line `line` has ended, which began at ls and was T long (samples; fs: the sample rate): its two half lines
  // are measured, against the levels as the decoder has them. The start of the field whose vertical sync has all
  // of its broad pulses, and the half line after them, in with this line; nothing when there is none.
  std::optional<FieldStart> line(const SyncSamples &s, double ls, double T, double fs, float sign, LevelPair levels,
                                 int64_t line);
  // By the fields before, with `line` the last one measured: where the last field to begin did, a place clearly
  // better than any other, or than that of the field in hand, where there is one to go by. Nothing: no place is,
  // there is too little of a vertical sync at it, or there has not been a whole field to look at yet.
  std::optional<FieldStart> best(std::optional<FieldStart> in_hand, int64_t line) const;
  // One of the last line's half lines was a broad pulse.
  bool broad() const { return _n >= 2 && (_q[(_n - 1) & 15] < 0.5f || _q[(_n - 2) & 15] < 0.5f); }

private:
  static constexpr size_t kMost = 625;  // half lines in a field, at most (PAL's)
  static constexpr int kFields = 4;     // the fold is the mean of all the fields there were, and from so many on leaky
  // best(): of 1 for a clean vertical sync and 0 for none (kOver: by one field; by more, that much less)
  static constexpr float kLeast = 0.4f, kOver = 0.15f;

  int _per_field = 0, _pulses = 0;  // half lines: in a field, and those of its broad pulses

  float _q[16] = {};  // the last half lines
  uint64_t _n = 0;    // ... how many of them, one after the other
  std::array<float, kMost> _fold;  // the half lines by their place in a field (half lines counted, mod a field's) ...
  int _lines = 0;                  // ... of so many lines, since reset()
  int fields() const { return std::min(2 * _lines / _per_field, kFields); }  // ... and whole fields, kFields at most
};

}  // namespace kp
