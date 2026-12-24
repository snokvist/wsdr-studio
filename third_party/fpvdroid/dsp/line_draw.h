// fpvDROID decoder: one line of video out of the sample rings into a row of pixels: what the notch chain
// (picture_filters.h) made of it, with the comb filter off. (With it on a line is drawn by the whole-line
// separator, line_separator.h.)
#pragma once
#include <complex>
#include <cstdint>
#include <optional>
#include <vector>

#include "line_colour.h"
#include "filter_colour.h"
#include "rings.h"
#include "sync_levels.h"
#include "video.h"
#include "video_std.h"

namespace kp {

// A line of video between the decoder's sync tracking and the picture: where it is and what was measured on it.
struct LineInfo {
  double ls = -1;      // its start (the hsync's leading edge), in samples
  int64_t k = -1;      // its row in the field's picture; outside 0 .. PictureWindow::lines - 1 it is not picture
  int field = -1;
  LineColour colour;   // whether it is drawn in colour, and against what (the burst lock's reference)
  // What its brightness is drawn against: by the sync levels, or by its own where its sync was at others
  // (SyncLevels::look), or by a noisy signal's (drawn_levels.h)
  BrightnessScale scale{};
};

class LineDrawer {
public:
  // filter: what the front end's channel filter took of the colour at each brightness while it is in
  // (filter_colour.h), which is given back
  LineDrawer(int width, double fs, const FilterColour &filter);
  // Forgets the line before (PAL-D).
  void set_std(const VideoStd &s);
  // The line into row (`width` RGBX pixels): luma between the two samples either side of each pixel, chroma
  // likewise, turned onto the burst's phase and scaled, PAL-D averaged with the row above, to RGB. Pixels
  // whose samples are not in the rings (past the stream's end, or too far back) are black. With the channel
  // filter in the colour is sized for the brightness it lies on as well, FilterColour::kStretch pixels at a time.
  // The brightness between the picture's black and white points bw (picture_levels.h); the colour as it is.
  // cdel: the chroma filter's delay less the luma filter's, samples.
  void draw(uint32_t *row, const SampleRings &R, const LineInfo &l, double cdel, BlackWhite bw);
  // Row k of the field is not drawn: its line was lost (DrawnRow::lost).
  void lost_row(int field, int64_t k) { _drawn.lost(field, k); }

private:
  // A sample of luma as the pixel's brightness: sign * (sample - black) * scale. black: the picture's black point,
  // MHz by the polarity; scale: to 1 at its white point.
  struct Brightness {
    float sign, black, scale;
  };
  // pixels [x0, x1) of the row, from the samples at base (the picture's start) on. sized: behind the channel
  // filter, what the colour of every four pixels is multiplied by on top of k_uv (size_by_brightness); null:
  // nothing. above: PAL-D's share of the row above in the colour (0: it is not there).
  void draw_grey(uint32_t *row, const SampleRings &R, double base, Brightness br, int x0, int x1);
  void draw_colour(uint32_t *row, const SampleRings &R, double base, Brightness br, std::complex<float> rot,
                   float k_uv, const float *sized, bool pal_v, float above, int x0, int x1, double cdel);
  void draw_colour_calm(uint32_t *row, const SampleRings &R, double base, Brightness br, std::complex<float> rot,
                        float k_uv, const float *sized, Calm calm, bool pal_v, int x0, int x1, double cdel);
  // blank: where the stream has blanking, MHz
  const float *size_by_brightness(const SampleRings &R, double base, int x0, int x1, float blank);

  static constexpr int kPad = 3;  // entries past the row's end in what the draw loops read per pixel (set_std)
  // draw_colour_calm: U and V at every so many pixels (a cell), each the mean over Calm::cells cells either side
  static constexpr int kCalmStep = 4;
  // size_by_brightness: a stretch's brightness (FilterColour::kStretch pixels) from so many samples across it
  static constexpr int kSizedTaps = 4;
  int _w;
  double _fs;
  const FilterColour &_filter;
  double _a0 = 0, _aw = 0;  // the picture's start after the line's, and its width, in samples
  bool _pal = false;
  std::vector<double> _px_off;  // pixel x is _px_off[x] samples into the line's picture
  DrawnRow _drawn;              // the row drawn last
  std::vector<float> _prev_u, _prev_v;  // PAL-D: the U/V of the last one drawn in colour as it comes
  // size_by_brightness: where a stretch's samples of brightness lie after its first pixel's, and what the colour
  // of the line in hand is to be multiplied by: an entry for every four pixels (a stretch's are all alike)
  int _sized_at[kSizedTaps] = {};
  std::vector<float> _sized;
  // draw_colour_calm: the line's U and V summed up to each cell; and what the lines above it in the field had at each
  // cell (smoothed)
  std::vector<float> _sum_u, _sum_v, _calm_u, _calm_v;
};

}  // namespace kp
