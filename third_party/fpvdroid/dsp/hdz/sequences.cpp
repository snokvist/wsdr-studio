#include "sequences.h"

#include <algorithm>

namespace hdz {

namespace {

constexpr int PARTS = 8, PART = 112;  // of the band's carriers from -444 on: 896, the last 7 past the band
constexpr float kSame = 0.06f;        // the share from which a symbol is the sequence

struct Signs {
  float fill[PARTS * PART] = {};       // the fill's signs, 0 on the carriers that have no cell in some pilot phase
  float turned[PARTS * PART] = {};     // the sync's against the fill's
  float cells = 0;                     // the carriers that are not 0
  Signs() {
    for (size_t c = 0; c < kFill.size(); c++)
      if (always_a_cell(table_bin(int(c) - kEdge))) fill[c] = kFill[c], turned[c] = kFill[c] * kSync[c], cells++;
  }
};
const Signs SIGNS;

}  // namespace

Sequence sequence_of(const float *z) {
  float fill = 0, sync = 0;
  for (int p = 0; p < PARTS; p++) {
    const float *const x = z + 2 * PART * p, *const f = SIGNS.fill + PART * p, *const t = SIGNS.turned + PART * p;
    float power = 1e-30f, fr = 0, fi = 0, sr = 0, si = 0;
    for (int j = 0; j < PART; j++) {
      const float re = x[2 * j] * f[j], im = x[2 * j + 1] * f[j];
      power += re * re + im * im, fr += re, fi += im, sr += re * t[j], si += im * t[j];
    }
    fill += (fr * fr + fi * fi) / power, sync += (sr * sr + si * si) / power;
  }
  if (std::max(fill, sync) < kSame * SIGNS.cells) return Sequence::None;
  return sync > fill ? Sequence::Sync : Sequence::Fill;
}

}  // namespace hdz
