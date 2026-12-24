// fpvDROID decoder: a line's burst, and what is made of it: the colour the line is drawn in. What the parts that make a
// line's colour (the notch chain, picture_filters.h, and the whole-line separator, line_separator.h) and the burst lock
// between them hand each other (burst_lock.h).
#pragma once
#include <complex>
#include <cstdint>

namespace kp {

// A line's burst, as whatever made the line's colour measured it (the notch chain: PictureFilters::burst; the
// whole-line separator: LineSeparator::take): its mean against a free-running oscillator at the nominal
// subcarrier, the same one for every line, MHz, at its size in the signal (it is weighed against the sync depth);
// and the colour path's noise over it, a sample (mean square: how far the burst's samples lie from their mean), on
// the same scale.
struct Burst {
  std::complex<float> mean;
  float noise;
};

// Whatever the standard: a burst is about a quarter of the sync's depth, and a small one, which may be none, this much
// of it. And a subcarrier runs off the oscillator by this much at the most, rad a line: 750 Hz, far over what two
// crystals give (some tens of ppm each).
constexpr float kSmallBurst = 0.08f;
constexpr double kDriftMost = 0.3;

// How calm a noisy signal's colour is drawn. By the notch chain (LineDrawer::draw_colour_calm): U and V smoothed
// down the field and along the line, by this much. By the whole-line separator, which goes by LineNoise::power for how
// much: over the cells of colour_cells.h (any share over 0).
struct Calm {
  float share = 0;  // down the field: the line's own share of what is drawn, the rest being what the lines above
                    // it had (0: not calm, the colour as it comes)
  int cells = 0;    // along the line: the mean over so many cells either side (a cell: a few pixels)
};

// How noisy a line's colour path is, and how far that is filtered away (PictureOpts::noise_filter, noise_filter.h).
struct LineNoise {
  float filter = 0;  // 0: not at all (the line is drawn as it comes), 1: whole
  float power = 0;   // a sample, mean square, MHz^2 (as Burst::noise, over the last lines)
};

// The colour of a line, as both ways of drawing one take it (LineDrawer::draw, LineSeparator::refer): whether there is
// any, and the reference it is drawn against.
struct LineColour {
  bool on = false;          // the line is drawn in colour
  bool v_switched = false;  // PAL: its V is switched
  double phase = 0;         // the reference phase after its burst, rad ...
  float size = 0;           // ... and the burst amplitude its colour is drawn against, MHz
  Calm calm;                // how calm that is drawn (share 0: as it comes)
  LineNoise noise;          // how noisy, and how far that is filtered away (filter 0: not at all)
};

// The row a drawer (LineDrawer, LineSeparator) drew last, for what of its colour runs on into the row below it.
struct DrawnRow {
  int field = -1;
  int64_t k = -1;       // its row in the field's picture
  bool colour = false;  // it was drawn in colour ...
  bool calm = false;    // ... and that calm (Calm)
  // Is it the row right above row `row` of the field?
  bool above(int of_field, int64_t row) const { return of_field == field && row == k + 1; }
  // Row `row` of the field is not drawn: its line was lost on the way (Decoder::lost). A calm colour runs on over it
  // from the row above, as though it had been drawn so: started afresh after every hole, the first rows had their own
  // noise's colour, which took a dozen rows to smooth away (a stream losing a third of its banks was striped with it).
  // PAL's mean of two rows' colours does not: it wants the line right above.
  void lost(int of_field, int64_t row) {
    if (above(of_field, row)) k = row, colour = false;
  }
};

}  // namespace kp
