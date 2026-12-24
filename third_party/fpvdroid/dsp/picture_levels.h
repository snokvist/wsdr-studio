// fpvDROID decoder: the picture's black and white points, from the picture itself (PictureOpts::auto_levels, the
// app's Auto levels).
//
// The sync gives the decoder blanking and the sync depth, and a standard signal has black at blanking and white
// 2.5 sync depths above it (PAL: 2.33; VideoStd::white). An FPV camera seldom keeps to that: some put their black
// above blanking (a washed-out, grey picture), some their white well under the standard's (a dull one) or over it
// (whites cut off flat), and the transmitter's video input moves both. So the camera's range is learned from the
// picture: the darkest and the brightest it has sent, drawn black and white.
//
// Only the brightness: the colour is drawn as the signal has it, not stretched with it. Stretched as well (1.7
// times, on a flight's dull picture), its saturated green and the colour noise in the trees went out of range:
// 13 to 17 % of the pixels had a channel at 255 and 11 to 14 % one at 0, against 4 to 6 % and 3 to 4 % with the
// colour as it is (and 1 % and 2 to 4 % with neither stretched).
//
// How it is measured: every other picture line, kPoints points across the middle of the line (the window's edges
// may hold a porch), each the mean of one subcarrier period of the ring's samples (that takes the colour out where
// the ring holds the discriminator's output as it is, with the comb filter, and some of the noise in any case),
// into a histogram in black-to-white units of the sync (0 at blanking, 1 at the standard's white). Every
// kUpdateLines measured lines (about a field: 35 to 40 a second on the recordings), its 1st and 99th percentiles are
// the darkest and brightest of the picture, as far as two updates in a row agree on them (a field's flash or click
// does not count). Only lines whose hsync was found, and only from a clean signal (the decoder's word: the hold not
// carrying the lines, and the sync's snr kLearnSnr or more): the range only widens, and noise would widen it for
// good (on a flight whose sync snr hovered about 30, its white crept from 0.79 to 0.86 in ten seconds). A line that
// is not clean lets go of what was counted.
//
// How the range is learned: the first two updates set it; after that it only widens, never narrows. Black goes down
// and white up half the way at each update that shows the picture darker or brighter than the range so far (a sky,
// a shadow coming in), so most of the way within a tenth of a second; a dull scene after a bright one leaves it as
// it was, for the camera's range has not changed. Within limits: black no lower than kBlackLo or higher than
// kBlackHi, white no lower than kWhiteLo or higher than kWhiteHi, and black to white never less than kMinSpan (a
// first look at the night, or at a grey wall, is stretched 1/kMinSpan at the most). It starts over with the
// decoder: on a new channel, and on a change of the sample rate. It is eased in over kInS as it is first learned,
// and as it is switched on again (switched off, the standard's levels at once, and nothing is learned meanwhile).
//
// On a weak signal the range stays in use (the picture keeps its look through a fade; on the recordings its noise
// was no worse to see than with the standard's levels), but nothing is learned: the noise reached past both ends of
// a fading flight's picture (0.04..0.91 at a sync snr of 44, -0.10..1.17 in the noise), and the range would keep it.
#pragma once
#include <cstdint>
#include <optional>
#include <vector>

#include "rings.h"
#include "sync_levels.h"
#include "video.h"
#include "video_std.h"

namespace kp {

class PictureLevels {
public:
  static constexpr int kUpdateLines = 128;  // measured lines to an update
  static constexpr float kBlackLo = -0.1f, kBlackHi = 0.3f, kWhiteLo = 0.6f, kWhiteHi = 1.5f, kMinSpan = 0.6f;
  static constexpr float kLearnSnr = 36;  // the sync's snr a clean signal has (the decoder's to judge: line())
  static constexpr double kInS = 0.5;     // how long the range takes to be eased in

  // Off until set_on(true): the standard's levels (drawn() is BlackWhite{}).
  explicit PictureLevels(double fs);
  // On: the learned range drawn, eased in, and learned on. Off: the standard's levels from now on; what was learned is
  // kept for when it is on again. Cheap to call for every line.
  void set_on(bool on);
  // The standard: where in a line to measure, over how many samples a point is, and how many lines a second.
  void set_std(const VideoStd &s);
  // A picture line that began at ls, its brightness on this scale. locked: its hsync was found; clean: the signal is
  // clean enough to learn from (the hold not carrying the lines, and the sync's snr kLearnSnr or more). Learns from
  // it only when both; a line that is not clean lets go of what was counted.
  void line(const SampleRings &R, double ls, const BrightnessScale &scale, bool locked, bool clean);

  // What the picture is drawn with: the learned range, eased in as it is first learned.
  BlackWhite drawn() const { return {_use * _camera.black, 1 + _use * (_camera.white - 1)}; }
  // The camera's range as learned so far (BlackWhite{} until there is one).
  BlackWhite camera() const { return _camera; }

private:
  static constexpr int kPoints = 64;                            // measured across a line ...
  static constexpr double kFrom = 0.04, kTo = 0.96;             // ... over this part of the picture window
  static constexpr float kDarkest = 0.01f, kBrightest = 0.99f;  // the percentiles taken as the picture's range
  static constexpr float kWiden = 0.5f;                         // of the way the range widens at an update
  static constexpr int kBins = 256;
  static constexpr float kHistLo = -0.5f, kHistHi = 2.0f;  // the histogram's range (black-to-white units)

  void update();
  void restart_count();

  double _fs;
  bool _on = false;
  double _from = 0, _step = 0;  // the first point's offset from the line's start, and from one point to the next
  int _box = 1;                 // samples to a point: a subcarrier period's whole samples ...
  float _part = 0;              // ... and the share of the one after
  float _in = 0;                // how far _use moves a line
  std::vector<uint32_t> _hist;
  int _lines = 0;     // measured lines in it (kPoints points each)
  bool _odd = false;  // every other line
  std::optional<BlackWhite> _last;  // the last update's darkest and brightest
  bool _learned = false;
  BlackWhite _camera;  // the camera's range
  float _use = 0;      // how much of the range is used, 0..1
};

}  // namespace kp
