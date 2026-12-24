// Block decoder: picture stream (one byte per cell) -> DCT coefficients -> frame. Port of spike/thumb.py.
#pragma once
#include <algorithm>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "mode.h"

namespace hdz {

// Hiding what was received badly. Every block is coded alone and the picture has no error correction, so a wrong bit
// spoils one block of one frame and nothing else: it breaks off from the blocks around it, and flashes. With a Hide,
// decode_rows shows a block that has doubtful bits (doubt.h) another way where that fits the blocks around it better
// (block_repair.h has the rule): read again with one of its doubted bits turned; or as it was last shown, from the
// cells it was shown from then, which the Hide keeps: at most kHideFrames frames in a row, so that no part of the
// picture stands still for long.
constexpr int kHideFrames = 4;
constexpr uint8_t kHideNothing = 255;  // an age that keeps nothing: no picture before it
// The rows judged together: a row's blocks look at the rows above and below them within these alone, counted from
// decode_rows' first. So a picture in strips of as many rows, or of a multiple, is the one its whole frame gives.
constexpr int kHideRows = 10;
constexpr int kMaxUnits = MAX_W / 16;  // units a row, and cells a unit, of any mode
constexpr int kMaxUnitCells = largest([](const Mode &m) { return m.unit.cells(); });
// What a Hide judged, added up (decode_rows adds each call's rows, from any thread): the blocks it decoded (four a unit),
// and of those the ones received badly: something fits better than what came, whether that is shown or, kept kHideFrames
// frames already, not. (The app's count of corrupt blocks.)
struct HideCount {
  std::atomic<uint64_t> blocks{0}, bad{0};
};
struct Hide {
  // Per unit of the picture (mode.units a row), from the first row decode_rows is given:
  uint8_t *age;    // 4 each: frames in a row its two luma blocks, its Cb and its Cr have been kept (kHideNothing: none)
  uint8_t *shown;  // mode.unit.cells() each: its cells as each of those blocks was last shown
  HideCount *count = nullptr;  // where what it judges is added up; null: nowhere
};
// A Hide's memory: that of the last picture decoded with it, of whichever mode.
class HideState {
 public:
  // The Hide for decode_rows given `mode`'s rows row0 <= r < row1 (the cells and the pixels from row0's). A picture of
  // another mode than the last has nothing before it: none of it is kept.
  // A picture comes whole or in strips (FrontEnd::set_strips), top to bottom: rows that do not follow on from the last
  // strip's begin another. The memory is of finished pictures alone (those whose last row came): what the strips of a
  // picture that never finished (its frame given up partway) left in it is taken back when the next begins, as a
  // decoder of whole frames never had them, so that strips and whole frames give the same pictures. (Their rows stay
  // on the screen until the next picture's cover them, and blocks kept there are then as the picture before had them.)
  // A strip's rows are set aside for that as they are before it is decoded: a frame given whole costs no copy.
  Hide from(const Mode &mode, int row0, int row1) {
    if (&mode != mode_) clear(), mode_ = &mode;
    if (to_ && row0 != to_) now_.take(before_, mode, from_, to_), to_ = 0;  // the picture under way never finished
    if (row1 < mode.rows) {  // a strip, and not its picture's last
      before_.take(now_, mode, row0, row1);
      if (!to_) from_ = row0;
      to_ = row1;
    } else {
      to_ = 0;
    }
    const size_t u = size_t(row0) * mode.units;
    return {now_.age.data() + 4 * u, now_.shown.data() + size_t(mode.unit.cells()) * u};
  }
  // Nothing before the next picture: what is kept is decoded again from the cells it was last shown from, which are
  // of a picture long gone after one decoded without the Hide (hdz_watch.cpp: hiding off).
  void clear() { std::fill(now_.age.begin(), now_.age.end(), kHideNothing), to_ = 0; }

 private:
  struct Memory {  // what a Hide points into (age, shown), for every unit of the largest picture
    std::vector<uint8_t> age = std::vector<uint8_t>(size_t(MAX_ROWS) * kMaxUnits * 4);
    std::vector<uint8_t> shown = std::vector<uint8_t>(size_t(MAX_ROWS) * kMaxUnits * kMaxUnitCells);
    // `mode`'s rows row0 <= r < row1 as `o` has them
    void take(const Memory &o, const Mode &mode, int row0, int row1) {
      const size_t u = size_t(row0) * mode.units, n = size_t(row1 - row0) * mode.units, c = size_t(mode.unit.cells());
      std::copy_n(o.age.begin() + 4 * u, 4 * n, age.begin() + 4 * u);
      std::copy_n(o.shown.begin() + c * u, c * n, shown.begin() + c * u);
    }
  };
  Memory now_;     // the pictures', as decode_rows leaves it
  Memory before_;  // rows from_ <= r < to_ as they were before the picture under way's strips
  const Mode *mode_ = nullptr;
  int from_ = 0, to_ = 0;  // the rows of the picture under way given so far, in strips (to_ 0: none under way)
};

// One frame's picture stream (n_cells bytes, sending order), in units of mode.unit.cells() cells (1080p30's blocks are
// smaller: mode.h) -> mode.w x mode.h x 4 bytes R, G, B, 255: thumb.rgb, but for the values of the coefficients
// (block_code.h) and the colour at each pixel's place (block_pixels.h Dct). Cells past n_cells decode as zero bits.
// prof (optional): seconds spent in the blocks (parse + inverse DCT) and in the colour conversion are added to it.
// hide (optional): blocks received badly are hidden (Hide).
struct Profile;
void decode_frame(const Mode &mode, const uint8_t *cells, size_t n_cells, uint8_t *rgbx, Profile *prof = nullptr,
                  const Hide *hide = nullptr);
// The same for picture rows row0 <= r < row1 only (8 lines each, mode.rows in a frame). Threads may decode different
// rows of one frame at the same time: with a Hide, kHideRows to a call at least, so that they have their neighbours.
void decode_rows(const Mode &mode, const uint8_t *cells, size_t n_cells, uint8_t *rgbx, int row0, int row1,
                 Profile *prof = nullptr, const Hide *hide = nullptr);

}  // namespace hdz
