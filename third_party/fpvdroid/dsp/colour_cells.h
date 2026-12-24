// fpvDROID decoder: a noisy signal's colour, in cells of the picture (with the comb filter: LineSeparator::draw
// has it done to each row BurstLock::calm says is noisy).
//
// Coloured snow is as fine as the colour filter lets it be, a megahertz and more across, and another on every line
// and in every field. The picture's colours change slowly along a row, from row to row and from field to field. So
// the colour is taken in cells of 8 pixels, the mean over 24 pixels about each cell's start, and each cell
// is followed by a Kalman filter, down the field and from the last field to this one: what the row above and the last
// field have there, each for as much as it is still worth, and the row's own for as much as its noise leaves of it.
// The colour is drawn as a straight line from each cell to the next, paler where even all of that together is unsure.
//  - Detail finer than a cell is put back on top as far as the pixels under it are spread wider than noise spreads
//    them.
//  - The picture moves, and its light changes. Where a row's colour over a few cells is off what the last field had
//    there by more than their noise, the last field counts for less.
// MEASURED on ten clips of a scene behind recorded weak links, on top of the reference (colour_reference.h): the
// colour's error against the scene 11.1 to 9.4 and 12.1 to 10.7 levels. A coloured box moving 9 and 14 pixels a field
// leaves none of its colour behind after four fields with noise a fifth of that, and 6 and 2 % with noise nearly as
// large.
#pragma once
#include <cstdint>
#include <vector>

#include "lanes.h"

namespace kp {

template <typename N> class ColourCells {
  using T = typename N::T;

public:
  // width: the picture's pixels. Everything is forgotten.
  void set_width(int width);
  // Row k of a field, in its turn: its colour u, v, in place, an entry for every second pixel from the picture's first
  // on. There are to be kWindow / 2 of the line's before that one, and kWindow after the last. scale: from the row's
  // units to U and V's, black to white; noise: the colour path's noise, a pixel (the row's units, mean square). field:
  // which one it is, counted from 1, the ones that did not come here too (a clean signal's: what a row had before those
  // is as old as it is). runs_on: the row above in the field came here last; else this one starts over.
  void smooth(T *u, T *v, float scale, float noise, uint64_t field, int64_t k, bool runs_on);

private:
  static constexpr int kCell = 4, kWindow = 12;  // (entries: 8 pixels, and 24)
  static constexpr int kRows = 300;
  // The noise in a cell's mean, U and V together: so much of the cell's spread (less its detail), and of the noise in
  // the row. MEASURED behind the comb on a flat colour through three amounts of noise: 0.06, 0.10 and 0.16 of the row's;
  // taken for 0.11, 0.12 and 0.15.
  static constexpr float kOwnNoise = 0.16f, kUsualNoise = 0.035f;
  // How far colours go from one row to the next, and from one field to the next (U and V, black to white, squared), and
  // how far from grey they are to begin with (kAnyColour). MEASURED, as all of these here, on two weak links with the
  // scene known: with kRowWalk ten times that, or kFieldWalk twice, the colours' error is 3 to 4 % larger.
  static constexpr float kRowWalk = 1e-4f, kFieldWalk = 5e-3f, kAnyColour = 0.04f;
  // Fields after which what a row had is forgotten: colours have gone as far then as they are from grey to begin with
  static constexpr uint64_t kStale = static_cast<uint64_t>(kAnyColour / kFieldWalk + 0.5f);
  // The row above and the last field are not two witnesses (the row above has the last field in it): together this much
  // less sure than two would be. (As two, 19 and 34 % of the pictures had patches of a wrong hue, for 0 and 11 %.)
  static constexpr float kNotTwo = 1.5f;
  // As unsure as this: half as strong. (All of it as strong, the colours have 0.86 of their strength, for 0.79, and
  // 12 % more of the noise.)
  static constexpr float kPaler = 0.01f;
  // Fine detail is what a cell's spread has over the noise's own, and less of it the noisier the row (4 % less noise so
  // where the signal is weakest).
  static constexpr float kDetailLess = 100;
  // The last field's colour is another: by what the row is off it over kChangedCells cells, more than kChanged times
  // the noise's. Then it is that much less sure (kDoubt times): a change of the light 8 dB over the noise is 0.86 of
  // the way there in the first field, for 0.68.
  static constexpr float kChanged = 16, kDoubt = 2;
  static constexpr int kChangedCells = 5;

  // What is known of a row's cells: the colour (U and V), and how unsure it is (mean square, U and V together).
  struct Row {
    float *u, *v, *p;
  };
  Row row(size_t k) { return {&_rows[3 * k * _m], &_rows[(3 * k + 1) * _m], &_rows[(3 * k + 2) * _m]}; }
  void measure(const T *u, const T *v, float scale, float noise);
  void compare(const Row &last, bool known, float walk);

  int _cells = 0;      // a row's cells: one at every kCell-th entry, and one past the last
  size_t _m = 0;       // ... to a multiple of four
  std::vector<float> _rows;    // each row as it was drawn last, and the row drawn last of all (kRows)
  std::vector<uint64_t> _at;   // in which field that was (0: never)
  // the row in hand, by cells: its mean, the noise in that, how much of its spread is detail; what it is drawn as
  std::vector<float> _mu, _mv, _noise, _detail, _du, _dv;
  std::vector<float> _doubt;  // ... how much less sure the last field's is, for being off this row's (compare)
  std::vector<float> _sum;    // (scratch)
};

}  // namespace kp
