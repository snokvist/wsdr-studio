// fpvDROID decoder: brightness detail told from colour by the frames before (with the comb filter:
// LineSeparator::refer has it done to each line in colour, ahead of the comb over three lines).
//
// An edge that leans by half a subcarrier cycle a line has its detail in the colour band the same way round on
// neighbouring lines, as a colour has it, so the comb over three lines draws it as one: OSD arrows, a satellite, an X
// or a % in purple and green, the two in turn every frame. But detail that stays where it is turns over against the
// subcarrier, and a colour does not: in NTSC from one frame to the next (525 lines, 119437.5 cycles), in PAL over two
// (1250 lines, 354689.5 cycles, with V switched the same way again). So a line's colour band is held against that of
// the same place so long ago: half of what is between the two is that detail, and is taken out, as far as the band did
// nothing but turn over. The separator then has the line as if the detail had never been in its colour band, and so
// the brightness has it. A colour that comes, goes or moves did not turn over, and is left alone.
// But one that takes the place of its opposite looks as if it had, blue sky where brown earth was as the horizon
// moves: it had a band of dots along it. So nothing is taken out either where the brightness below the band is not
// what it was. (Between two opposite colours as bright as each other the dots are still there.)
// That is as far back as it looks. "The band is what it was twice as long ago" finds the detail on a strong colour
// too, but it is also so of what was at a place for one frame, a narrow thing that moves: half of its colour stayed
// there for the next.
// PAL's detail has turned over 312 lines on as well (88530.5 cycles), a quarter of the lines to keep. But that line is
// of the other field, the next row of the frame: a level edge between two colours had a row of dots all along it, and
// up to twice as much of an OSD's false colour was left.
#pragma once
#include <vector>

namespace kp {

// The comb over frames, in N's arithmetic (lanes.h: Lanes32, Lanes16).
template <typename N> class FrameComb {
  using T = typename N::T;

public:
  // lines: how many are kept, all there are until a detail has turned over (NTSC: a frame's, PAL: two frames'); width: a
  // row's pixels.
  void set(int lines, int width);
  // The lines kept are forgotten: nothing has turned over since them.
  void forget();
  // A line, in its turn, that is held against the last one kept as number `at` and then kept there itself: its colour
  // band qr, qi on the reference, of which what turned over is taken out, and its brightness below that band, yl; an
  // entry for every second pixel. (Read and written up to the next multiple of 8 entries.) noise: the band's, a sample
  // (mean square, of black to white).
  void line(int at, T *qr, T *qi, const T *yl, float noise);

private:
  // The band did nothing but turn over where the sum of the two (nothing then), squared, is no more than this part of
  // their difference, and did not where it is as large: that is a colour that has come or gone, or a line kept from when
  // the subcarrier lay another way (the row's line lost since, a camera whose fields are all alike).
  static constexpr float kSum = 0.25f;
  // And a band whose difference from the one kept is no larger (its size, squared, of black to white; full from
  // twice that) than so many times the noise, or than kTurned, is left as it is. It is noise mostly, and what is taken
  // out of the colour goes to the brightness: without that floor a signal 20 dB over the noise was a seventh grainier,
  // and with kTurned alone the sky of a weak one.
  static constexpr float kOverNoise = 10, kTurned = 0.001f;
  // The brightness below the band is what it was if it is no further off than kSame (of black to white), and is not from
  // kOther on. (A blue sky over earth or grass: 0.2 and more. With 0.05 and 0.15 a tenth more of an OSD's false colour
  // was left over a picture that moves, and with 0.1 and 0.3 the horizon's dots were two thirds as strong.)
  static constexpr float kSame = 0.1f, kOther = 0.2f;

  // What is kept of a line, before anything is taken out: r, i and the brightness, _n entries each
  static constexpr size_t kKept = 3;
  T *before(int at) { return _before.data() + static_cast<size_t>(at) * kKept * static_cast<size_t>(_n); }

  int _n = 0;              // a line's entries, a multiple of 8
  int _lines = 1;          // set()
  std::vector<T> _before;  // the last line kept at each number (0 where there is none)
};

}  // namespace kp
