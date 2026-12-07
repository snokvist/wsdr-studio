// fpvDROID decoder: the colour through the channel filter, evened out (DecoderOpts::filter_colour).
//
// The channel filter (channel_filter.h) is a narrow low-pass round the middle of the signal's swing. A colour is a
// small wobble of the carrier at the subcarrier's rate, which on the air is two sidebands, a subcarrier (3.58 or
// 4.43 MHz) either side of wherever the carrier is at that moment: at the picture's brightness. The filter is 7 to
// 13 MHz wide, so one sideband or both lie on its slopes, and which, and how far down, goes with the brightness.
// With the carrier f MHz from the filter's middle the discriminator gives back of a colour
//
//     G(f) = (H(f + fsc) + H(f - fsc)) / (2 H(f)),
//
// H being the filter's response (a real number: its taps are the same from either end, so the two sidebands stay in
// step and it is the colour's size that changes, not its hue). The decoder sizes the colour by the burst it
// measures (LineDrawer::draw), and the burst rides at blanking: a colour comes out G(its brightness) / G(blanking)
// of what it should be. Measured through the decoder on a test picture of one colour size over a ramp of
// brightness, with the filter held in (DecoderOpts::channel_filter_in), as a share of the middle brightness's:
// NTSC 1.11 (dark) to 0.85 (bright) with the filter 8 MHz wide, 1.17 to 0.73 at 10 MHz; PAL 0.86 to 1.28 at 8 MHz,
// level at 9, 1.15 to 0.79 at 10. G from the taps gives each of those figures to a hundredth.
//
// So the colour drawn is multiplied by gain(its brightness) / gain(blanking), gain being 1 / G: a table, made
// again when the filter's width changes (and for the standard: its subcarrier). Both drawers (LineDrawer and
// LineSeparator, each in its size_by_brightness) do it for stretches of kStretch pixels at a time, each by its
// mean brightness, worked out once a line and not in the draw loops for every four pixels: there the lookups cost
// a fifth of drawing the line, so a fifteenth, and the picture's colour comes out the same to 1 % either way. That
// leaves the test picture's colour within a hundredth of level, and a noisy one's (the filter in by itself, the
// carrier 5 to 10 dB over the noise) within a twentieth where it was up to a third off. The filter is in on a noisy
// signal, and the colour's noise is turned up and down with the colour: at most about a third up, at the bright
// end of an NTSC picture. It adds 6 to 9 % to the drawing of a line while the filter is in (a PC, g++ and clang).
#pragma once
#include <cmath>

#include "channel_filter.h"
#include "video_std.h"

namespace kp {

class FilterColour {
public:
  // Pixels whose colour is sized together, by their mean brightness: three times as long as the colour is fine,
  // and a multiple of the four the drawers take at a time.
  static constexpr int kStretch = 16;

  // fs: the sample rate where the channel filter sits
  explicit FilterColour(double fs);
  // The standard: its subcarrier.
  void set_std(const VideoStd &s);
  // The filter that the samples now coming went through (ChannelFilter::in_use; width 0: none).
  void set_filter(ChannelFilter::Shape filter);
  // There is a filter in: the colour has something to be evened out for.
  bool on() const { return _filter.width > 0; }
  // 1 / G for a colour on a carrier at `mhz` (the discriminator's output there: the brightness, or blanking for
  // the burst). Kept within 1 / kMost .. kMost.
  float gain(float mhz) const {
    const float x = std::fabs(mhz - _filter.centre) * kPerMhz;
    return _gain[x < kN - 1 ? static_cast<int>(x) : kN - 1];  // (the same either side of the middle: H is)
  }

private:
  static constexpr int kN = 256;
  static constexpr float kPerMhz = 40;  // table entries a MHz: it reaches 6.4 MHz from the filter's middle
  static constexpr double kMost = 8;
  // Where the filter lets less than this of the carrier itself through (its far slopes: overshoots, noise) there
  // is no colour to size: the gain stays what it was at the last place that had.
  static constexpr double kLeastCarrier = 0.1;

  void make();  // the table, for the filter and subcarrier as they are

  double _fs, _fsc = 0;
  ChannelFilter::Shape _filter;
  float _gain[kN];
};

}  // namespace kp
