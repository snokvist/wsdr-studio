// fpvDROID decoder: Hold torn lines (PictureOpts::hold_torn). Which lines a burst of interference has torn, and
// which rows of the picture are held for it: left as the frame before had them.
//
// A line torn by a burst of interference has, for a stretch of it, samples beyond anything the video reaches (more
// than a sync depth under the tip, or over white), and so has its blanking. A line's noise is its longest run of
// such blocks of ~4.2 us (a few samples out in each); a line whose tip and back porch are both clean (each within a
// depth of its mean) is no torn line however busy its picture (a bright sky, a lamp shone into the camera), and
// gets kCleanMost at most. A row is held from kBurstBegin on (kBurstGoesOn on the row after a torn one), up to
// kHoldMax frames in a row, while fewer than kBurstLines of the last few hundred rows were torn: more is a weak
// signal, whose noise is shown as it is. A row that is noise from end to end (a dropout) is held whatever the count.
//
// The decoder draws a held row beside the picture and not into it (Decoder::row_to_draw), so this keeps no pixels:
// the field's own row is what the frame before had.
#pragma once
#include <cstddef>
#include <cstdint>
#include <vector>

#include "rings.h"
#include "sync_levels.h"
#include "video_std.h"

namespace kp {

class TornLines {
public:
  explicit TornLines(double fs);
  // The standard's rows; nothing is kept of what went before (forget).
  void set_std(const VideoStd &s);
  // Nothing kept: no row is held until it has been drawn again, and no line is measured on samples from before.
  // (The switch has gone on or off: what was kept until then is not the picture's that comes.)
  void forget();
  // The discriminator's output as it came, the next cnt samples of it (no more than the ring holds), the first
  // being sample `at`: every one while the switch is on, for line() to measure.
  void keep(uint64_t at, const float *d, size_t cnt) {
    if (!_keeping) _from = at;
    _keeping = true;
    ring_put(_raw.data(), kMask, at, d, cnt);
    _w = at + cnt;
  }
  // A field begins: none of its lines is measured yet.
  void begin_field();
  // The picture line of row k has ended: it began at sample ls and is T samples long, in a signal at these levels
  // (sign: its polarity; the levels are the signal's the right way up, sync_levels.h). Its noise is measured.
  void line(int64_t k, double ls, double T, float sign, LevelPair lv);
  // Row k of a field (0 or 1) is about to be drawn; lag: how many rows away the lines it is combed with are (the
  // comb filter; 0: with none). True: it is held, and is to keep what it has. False: it is drawn, and counts as
  // shown. (Once for each row that is drawn: the rule goes by the rows before it.)
  bool hold_row(int field, int64_t k, int lag);
  // Rows that were torn as they were drawn, and rows held.
  uint64_t rows_torn() const { return _torn; }
  uint64_t rows_held() const { return _held; }

private:
  static constexpr uint8_t kCleanMost = 2, kBurstBegin = 5, kBurstGoesOn = 3, kHoldMax = 2;
  static constexpr int kBurstLines = 32;
  static constexpr double kBlockUs = 4.2;
  // The ring of the discriminator's output: a line is measured as it ends, a piece of samples already kept past it,
  // so some lines' worth is plenty.
  static constexpr size_t kMask = 8191;

  // What line() makes of a line: its longest run of noisy blocks (0: not known, or none), and whether that is the
  // line from end to end.
  struct LineNoise {
    uint8_t run = 0;
    bool whole = false;
  };
  // A row of a field: how many frames in a row it has been held, and whether it has been shown since forget().
  struct Row {
    uint8_t held = 0;
    bool shown = false;
  };

  uint8_t run_of(double ls, double T, float sign, LevelPair lv);
  const float *stretch(int64_t i0, int64_t i1);

  double _fs;
  int _block, _need;  // a block, in samples, and how many of them out of range make it a noisy one
  // The discriminator's output by sample index: samples [_from, _w) of it, the last kMask + 1 at most, while
  // _keeping. (_wrap: a line of it in one piece, where it runs over the ring's end.)
  std::vector<float> _raw, _wrap;
  uint64_t _from = 0, _w = 0;
  bool _keeping = false;
  std::vector<LineNoise> _noise;  // of each row's line, in the field in hand
  std::vector<Row> _rows[2];      // each field's rows
  bool _torn_before = false;      // the row judged before this one was torn
  int _leak = 0;                  // torn rows of the last few hundred, times 256 (a leaky count)
  uint64_t _torn = 0, _held = 0;
};

}  // namespace kp
