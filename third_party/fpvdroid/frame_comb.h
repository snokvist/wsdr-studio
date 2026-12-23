// fpvDROID decoder: brightness detail told from colour by the frame before (NTSC; with the comb filter:
// LineSeparator::refer has it done to each line in colour, ahead of the comb over three lines).
//
// An edge that leans by half a subcarrier cycle a line has its detail in the colour band the same way round on
// neighbouring lines, as a colour has it, so the comb over three lines draws it as one: OSD arrows, a satellite, an X or
// a % in purple and green, the two in turn every frame. But from one frame to the next, 525 lines, detail that stays
// where it is turns over against the subcarrier, and a colour does not. So a line's colour band is held against the same
// row's a frame ago: half of what is between the two is that detail, and is taken out, as far as the band did nothing
// but turn over. The separator then has the line as if the detail had never been in its colour band, and so the
// brightness has it. A colour that comes, goes or moves did not turn over, and is left alone.
// One frame is as far back as it looks. "The band is what it was two frames ago" finds the detail on a strong colour
// too, but it is also so of what was at a place for one frame, a narrow thing that moves: half of its colour stayed
// there for the next.
// PAL's subcarrier turns over in two frames, not one, and that is not done.
#pragma once
#include <vector>

namespace kp {

// The comb over frames, in N's arithmetic (lanes.h: Lanes32, Lanes16).
template <typename N> class FrameComb {
  using T = typename N::T;

public:
  // rows: a field's (0: none are kept, PAL); width: a row's pixels.
  void set(int rows, int width);
  // The lines kept are forgotten: nothing has turned over since them.
  void forget();
  // A field's (0 or 1) row, in its turn: the line's colour band qr, qi on the reference, of which what turned over is
  // taken out. (Read and written up to the next multiple of 16 pixels.) noise: the band's, a sample (mean square, of
  // black to white).
  void line(int field, int row, T *qr, T *qi, float noise);

private:
  // The band did nothing but turn over where the sum of the two frames' (nothing then), squared, is no more than this
  // part of their difference, and did not where it is as large: that is a colour that has come or gone, or a line kept
  // from when the subcarrier lay another way (the row's line lost since, a camera whose fields are all alike).
  static constexpr float kSum = 0.25f;
  // And a band whose difference from the last frame's is no larger (its size, squared, of black to white; full from
  // twice that) than so many times the noise, or than kTurned, is left as it is. It is noise mostly, and what is taken
  // out of the colour goes to the brightness: without that floor a signal 20 dB over the noise was a seventh grainier,
  // and with kTurned alone the sky of a weak one.
  static constexpr float kOverNoise = 10, kTurned = 0.001f;

  // t, a point for every second pixel, off the pixels q
  void take_out(T *q, T *t) const;
  // Where the line kept of a row is (row: field 1's come after field 0's)
  T *before(int row) { return _before.data() + static_cast<size_t>(row) * 2 * static_cast<size_t>(_n); }

  int _n = 0;     // a line's points, a multiple of 8
  int _rows = 0;  // a field's
  // The colour band of the last line on each row, before anything was taken out: r and then i, a point for every second
  // pixel (it is low-passed to well under half of what that holds). 0 where there is none.
  std::vector<T> _before;
  std::vector<T> _tr, _ti;  // line(): what is taken out of the points, and one more (take_out)
};

}  // namespace kp
