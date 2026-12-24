// fpvDROID front end: where a weak signal's carrier is, by the line in hand and the lines before it: for what turns the
// signal back by that (carrier_track.h).
//
// Each sample times the conjugate of the one 0.1 us before it, whose angle is the frequency, is added up over 0.8 us
// and, by kLines, over the lines before (each line back counts kLines times as much as the one after it). Added up
// before the angle is taken there is no threshold: the noise averages out, whatever its size, but for a constant, which
// is known and taken off (CarrierStrength::noise_beside).
#pragma once
#include <algorithm>
#include <cstdint>
#include <vector>

#include "carrier_strength.h"

namespace kp {

// 0 up to a, 1 from b on, and straight in between
inline float ramp(float x, float a, float b) { return std::clamp((x - a) / (b - a), 0.f, 1.f); }

class CarrierLines {
public:
  static constexpr int kSpan = 4;                   // the products are added up over 2 kSpan + 1 of them, 0.1 us apart
  static constexpr int kGrid = 4;                   // the frequency is worked out for every fourth sample
  static constexpr int kAhead = 2 * kSpan + kGrid;  // so many samples after a sample say where the carrier is there
  static constexpr int kBefore = kAhead + 2 * kSpan + kGrid + 16;  // samples read ahead of a chunk's, no more than
  static constexpr int kOver = 64;                                  // ... and after it, whatever they are
  static constexpr int kMost = CarrierStrength::kMost;             // a chunk, at most

  CarrierLines();
  void begin();  // there are no lines before the chunk that comes next
  // A chunk of the stream in N's arithmetic (lanes.h), n samples, whose carrier is as strong as s has it. period: of the
  // lines, samples. steps[i], for i < n: the frequency at sample i - kAhead, as how far the carrier turns in a sample,
  // a whole turn being all that a Whole counts (signed). A few past n are written as well.
  template <class N>
  void take(IqAt<typename N::T> y, int n, double period, const CarrierStrength &s, typename N::Whole *steps);
  // n samples were lost on the way just before the chunk that comes next: the lines before it lie so much further back.
  // (Not told of it, the first lines after a hole have the carrier followed where those had it elsewhere in the line:
  // MEASURED on a signal 5 dB over the noise: 0.90 MHz off in the first line, where the others are 0.61.)
  void lost(uint64_t n, double period);
  // The mixer moved (the channel filter with it): from the next chunk on every sample is turned back by `by` turns more
  // than until now, and so is what the lines before had. (Left as it was, that was of another frequency, and the first
  // lines after the move were followed by neither. MEASURED on a signal 6 dB over the noise, a move of 1.5 MHz: 0.93 MHz
  // off in the first line, where the others are 0.50.)
  void moved(double by);

private:
  static constexpr int kRing = 2048;  // of the grid's points: more than a line of them, and than a chunk
  static constexpr int kPiece = 256;  // ... worked out so many at a time, and
  static constexpr int kSpare = 16;   // ... with so many more after them, for whole vectors
  // The lines before: each counts this much of the one after it.
  static constexpr float kLines = 0.8f;
  // Where the line in hand holds one frequency for kAnewPoints points of the grid or so (3 us), and another than the
  // lines before did (the broad pulses of the vertical sync, the picture's first line, the edge of something large),
  // those count for nothing: from there on the sums begin anew. From kAnew[0] to [1] of the carrier's own part of
  // such a sum, by how much what it adds up to along the lines before is short of what it is. (Not where the signal
  // is far under its noise, kSureDb: it would be the noise that says so. From 1 to -3 dB, as that was at first, no
  // vertical sync came through at -2 and under, and a signal acquired there had no picture, with 95 % of its lines.)
  static constexpr int kAnewPoints = 15;
  static constexpr float kAnew[2] = {0.15f, 0.35f}, kSureDb[2] = {-5, -3};

  int piece(int64_t last) const;
  void lines_before(int count, double period);
  void put(int count);

  int64_t _at = 0;  // samples taken since begin(), and those lost (less whole lines)
  // the grid's points: the next one to work out (sample kGrid times that), and how many running there have been; their
  // sums and their frequencies, turns a sample (each twice, kRing apart, so that a stretch of them is in one piece)
  int64_t _next = 0, _points = 0;
  std::vector<float> _sr, _sq, _f;
  float _own = 0;   // the carrier's own part of a point's sum, this chunk
  float _sure = 0;  // how far the carrier is strong enough for its lines to begin anew (kSureDb), 0 to 1
  float _along = 0, _by_itself[2] = {};  // the last few points: along the lines before, and by themselves
};

}  // namespace kp
