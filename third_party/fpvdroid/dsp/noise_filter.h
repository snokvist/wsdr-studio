// fpvDROID decoder: a signal's noise out of the level parts of the picture (PictureOpts::noise_filter, the app's "Noise
// filter"; with the comb filter: LineSeparator::draw has it done to each row before the row is painted).
//
// An FM signal's noise grows with the frequency. The colour sits at the top of the band and the brightness's fine
// detail below it, so a sky is mottled purple and green and has a fine grain while the sync still reads clean. How
// noisy a line is the burst lock measures over the bursts, and how far the filter goes by it (BurstLock::noise).
//  - The colour is smoothed along the row and down the field, over neighbours of the same brightness and the same
//    colour (colour()). Not a noisy signal's, which is followed in cells instead (colour_cells.h).
//  - The brightness is blended with the row above where the two differ by no more than noise, and then its detail is
//    turned down where that is no stronger than noise (brightness()).
// What differs by more than noise makes it is the picture's, and stays: an edge, grass, a letter of the OSD. Only rows
// of the same field are used, so nothing waits. A row is worked on in cells of 4 pixels: the colour is no finer than
// ten, and in cells it takes a fraction of the time that the same over every pixel took and smooths as much to a tenth.
// The passes are written once, for either arithmetic (lanes.h), as the separator's are.
#pragma once
#include <array>
#include <vector>

#include "line_colour.h"

namespace kp {

// The filter in N's arithmetic (Lanes32, Lanes16).
template <typename N> class NoiseFilter {
  using T = typename N::T;

public:
  // n: a row's pixels, a multiple of 16, at least 32; fsc: the standard's subcarrier, MHz.
  void set_std(int n, float fsc);

  // One row, in its turn: its colour u, v in place, an entry for every second pixel, and then its brightness y: where
  // that then is. yl: its brightness below the colour band, with as many entries as the other has. noise: the line's,
  // its power in the row's own units (black to white, squared). runs_on: the row above it in the field was filtered
  // last; else this one starts over.
  void colour(T *u, T *v, const T *yl, LineNoise noise, bool runs_on);
  // edge: from where the brightness is rolled off, MHz
  const T *brightness(const T *y, const T *yl, LineNoise noise, float edge, bool runs_on);

private:
  // Cells of room either side of a row of them: for a cell's neighbours, and for the last vector of cells, which may
  // reach past the row's end.
  static constexpr int kPad = 16;
  // A cell's level neighbours are the kReach cells either side of it, each as far as its brightness below the colour
  // band is the cell's own: whole where they are the same, not at all from kLevel of black to white apart ...
  static constexpr int kReach = 3;
  static constexpr float kLevel = 0.03f;
  // ... and as far as its colour is: not at all from kOther times the noise's power apart (two cells of one colour are
  // twice the noise's power apart on average: a sixth of the smoothing is given up, and a colour that changes where
  // the brightness does not is kept)
  static constexpr float kOther = 12;
  static constexpr float kAboveColour = 0.7f;  // of a cell's colour, the row above's where that is as level
  static constexpr float kAboveShare = 0.5f;   // of the brightness, the row above's where the two differ by noise alone
  // ... whole where they differ by this many times the noise or less, none of it at twice that (mean square)
  static constexpr float kAboveNoise = 1.6f;
  // The noise in the detail (the brightness less what is below the colour band) is this much of the colour path's, by
  // the square of how far up the brightness goes against the subcarrier: the noise grows with the frequency. MEASURED on
  // a flat colour 16 to 22 dB over the noise: 0.66 to 0.78 (PAL: 1.2 to 1.3).
  static constexpr float kDetailNoise = 0.8f;
  static constexpr float kDetailLeast = 0.5f;  // detail that is all noise comes down to this: a grain is left

  // A row of cells' colour and brightness, with room either side.
  struct Cells {
    std::vector<T> u, v, y;
  };
  template <typename S> void towards(const T *a, const T *b, T *out, S share);

  int _n = 0, _m = 0;  // a row's pixels, and its cells
  float _fsc = 0;
  Cells _own, _above, _change;                 // the row in hand; the row above, filtered; what the filter changes
  std::array<std::vector<T>, kReach> _alike;   // how alike the cells 1, 2 .. kReach apart are
  std::vector<T> _row, _out;                   // the brightness: blended with the rows above; as it is drawn
  std::vector<T> _apart, _share;               // towards()
};

}  // namespace kp
