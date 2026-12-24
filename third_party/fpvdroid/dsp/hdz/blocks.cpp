#include "blocks.h"

#include <algorithm>
#include <chrono>
#include <cstring>

#include "block_code.h"
#include "block_pixels.h"
#include "block_repair.h"
#include "doubt.h"
#include "hdz.h"

namespace hdz {

using namespace block;

void decode_frame(const Mode &mode, const uint8_t *cells, size_t n_cells, uint8_t *rgbx, Profile *prof,
                  const Hide *hide) {
  decode_rows(mode, cells, n_cells, rgbx, 0, mode.rows, prof, hide);
}

namespace {

// decode_rows for one kind of unit (mode.h Unit: the blocks' lengths are constants), in E's arithmetic (eight.h).
template <class E, Unit K>
KP_LANE_FN inline void rows(const Mode &mode, const uint8_t *cells, size_t n_cells, uint8_t *rgbx, int row0, int row1,
                            Profile *prof, const Hide *hide) {
  constexpr int U = K.cells(), W = Row<K>::W;
  n_cells = std::min(n_cells, mode.stream());
  const int units = mode.units, w = mode.w;
  const auto now = [] { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); };
  const double t0 = prof ? now() : 0;
  double colour = 0;
  const auto read = [&](auto &row, int r) KP_LANE_FN {
    for (int u = 0; u < units; u++) {
      const size_t at = (size_t(r) * units + u) * U;
      const uint8_t *unit = cells + at;
      uint8_t pad[U];
      if (at + U > n_cells) {  // the stream ends inside or before this unit: cells that never came, doubted most
        std::memset(pad, kAllDoubts, U);
        if (at < n_cells) std::memcpy(pad, cells + at, n_cells - at);
        unit = pad;
      }
      for (int j = 0; j < 2; j++) {
        draw<E, false>(block_bits<K.luma>(unit + K.block_at(j)), row.block(u, j), W);
        draw<E, true>(block_bits<K.chroma>(unit + K.block_at(2 + j)), row.block(u, 2 + j), W);
      }
      row.note(u, unit);
    }
  };
  const auto paint = [&](const Row<K> &row, int r) KP_LANE_FN {
    const double t = prof ? now() : 0;
    for (int i = 0; i < 8; i++) colour_line(row.y[i], row.cb[i], row.cr[i], rgbx + (size_t(r) * 8 + i) * w * 4, w);
    if (prof) colour += now() - t;
  };
  if (hide) {
    rows_repaired<K>(row0, row1, units, *hide, read, paint);
  } else {
    Row<K> row;
    for (int r = row0; r < row1; r++) read(row, r), paint(row, r);
  }
  if (prof) prof->blocks += now() - t0 - colour, prof->colour += colour;
}

static_assert(std::all_of(std::begin(kModes), std::end(kModes),
                          [](const Mode *m) {
                            return m->unit == kUnit62 || m->unit == kUnit54 || m->unit == kUnit56 || m->unit == kUnit66;
                          }),
              "decode_rows has every mode's kind of unit");
static_assert(std::all_of(std::begin(kModes), std::end(kModes), [](const Mode *m) { return m->w % 8 == 0; }),
              "colour_line takes eight pixels a pass");

}  // namespace

void decode_rows(const Mode &mode, const uint8_t *cells, size_t n_cells, uint8_t *rgbx, int row0, int row1,
                 Profile *prof, const Hide *hide) {
  const auto of = [&]<Unit K>() {
    in_arithmetic([=, &mode]<class E>() KP_LANE_FN { rows<E, K>(mode, cells, n_cells, rgbx, row0, row1, prof, hide); });
  };
  if (mode.unit == kUnit62) of.operator()<kUnit62>();
  else if (mode.unit == kUnit54) of.operator()<kUnit54>();
  else if (mode.unit == kUnit56) of.operator()<kUnit56>();
  else of.operator()<kUnit66>();
}

}  // namespace hdz
