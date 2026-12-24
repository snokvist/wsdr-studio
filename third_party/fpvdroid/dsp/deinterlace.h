// fpvDROID decoder: fields into frames. A field is every other line of the picture: W x A pixels (RGBX), into a
// frame of W x 2A.
#pragma once
#include <cstdint>
#include <vector>

#include "video.h"
#include "video_std.h"

namespace kp {

// Field a on the frame's even lines and b on the odd ones: a frame woven from its two fields.
void weave(const uint8_t *a, const uint8_t *b, int W, int A, uint8_t *frame);

// Lines [y0, y1) of the frame made from one field with each of its lines twice: frame line y is field row y / 2.
// frame is the whole frame (line 0 first). Rows not drawn (drawn: one flag a row) leave their lines as the frame has
// them.
void double_lines(const uint8_t *f, const uint8_t *drawn, int W, int A, uint8_t *frame, int y0, int y1);

// Smooth lines (PictureOpts::smooth_lines): one field into the frame at its own lines (the even ones when upper), and the
// lines between made up in two steps.
//  - From the field alone: interpolated from its lines above and below, along whichever of 5 directions matches best, so
//    that a diagonal edge stays a clean diagonal instead of a staircase. Each pixel is kept between the pixels straight
//    above and below it.
//  - What stands still has its own line at that place: the other field's, in the picture before. So the brightness of a
//    pixel made up is brought to that one's, as near as what moves there allows (reach). Without this step an edge that
//    lies level was whole in one picture and half grey in the next: an OSD's letters, half of whose edges one field has
//    and the other has not. The colour stays the field's own, for a noisy signal's is another in every field: held
//    against the picture before as well, it was drawn in stripes a line high.
// (The second step is after the bound of yadif, ffmpeg's deinterlacer, with fields that are past alone: none is waited
// for.)
class Deinterlacer {
public:
  // Lines [y0, y1) of the frame; frame is the whole frame (line 0 first). A field's lines come in order from line 0 on, in
  // as many parts as it is drawn in (PictureOpts::strips), each the same as in the whole frame: a line between field rows
  // reads the rows either side of it, line y up to row y / 2 + 1 (upper) or y / 2.
  // A row not drawn (drawn: one flag a row) is the frame's own line there, which stays as it is; so does a line
  // between two of those. W: 20 at least.
  void smooth(const uint8_t *field, const uint8_t *drawn, bool upper, int W, int A, uint8_t *frame, int y0, int y1);
  // The fields so far are no longer what the next ones are held against.
  void forget() { _seen[0] = _seen[1] = {}, _rows = 0; }

private:
  // Of each kind of field (the lower ones, the upper), a byte a pixel: the brightness of each row when it was last drawn,
  // and how far that was from the time before (255: not known), the most of the pixel and the two beside it.
  struct Seen {
    std::vector<uint8_t> bright, moved, drawn;  // (drawn: a flag a row)
  };
  void see(Seen &s, int r, const uint8_t *row, bool drawn, int W);
  Seen _seen[2];
  int _rows = 0;                    // how many of the field's rows are in there already
  std::vector<uint8_t> _was, _off;  // see(): the row's brightness before, and how far off that it is
};

// The decoder's fields on their way out as frames. The field in hand is drawn a row at a time (row, drawn). It goes
// into the frame and to the sink all at once when it ends, each of its lines twice or with smooth lines, or with low
// latency (PictureOpts::strips) a strip at a time as its rows are drawn; without DecoderOpts::fields a frame is woven
// from every two fields.
// A row that is not drawn (held for Hold torn lines, or with samples of its line lost) shows what the picture before
// had at its place: that picture is the other field's, and newer than this field's own row of a frame ago, which on
// the screen would be an older picture after a newer one. A frame line made from such rows alone stays as it was, to
// the byte, however many pictures in a row. (Woven, both fields go out at once, and the row keeps the frame before's.)
// The first and the last few rows, which not every field has picture in, are never drawn: the frame is black there
// (PictureWindow::lit_from).
class FieldFrames {
public:
  // fields: DecoderOpts::fields
  FieldFrames(int width, bool fields, FrameSink sink, PictureKeeper keep);
  void set_std(const VideoStd &s);
  // No field in hand, and none kept towards a woven frame or for smooth lines: the lock is lost.
  void restart();
  // The field in hand has had no row yet, and will have none: it is no picture, and nothing of it goes out.
  void discard() { _field = -1; }
  // A field begins (0: A, the lower one; 1: B, whose row k is drawn above A's row k): the one in hand is done, and
  // what is not out yet of its frame, its last rows never drawn, goes out. pic: the switches as they stand (strips or
  // not is the field's from its beginning to its end).
  void begin(int field, PictureOpts pic);
  // Row k of the field in hand, as pixels, to draw its line into; held, or black in the frame: a row beside the
  // picture in its place.
  uint32_t *row(int64_t k, bool held);
  // Row k of the field has been drawn where row() said, from samples the newest of which was taken at t (LineTimes;
  // 0: not known). The picture's last row: the frame goes out. With strips, the frame lines that are now final go out
  // once there are a strip's worth of them. Final: with smooth lines the frame line below an upper field's row is made
  // with the row after it too.
  void drawn(int64_t k, double t, PictureOpts pic);
  uint64_t frames() const { return _frames; }  // finished pictures, since construction

private:
  void put_part(int y1, PictureOpts pic);
  LineTimes times_of(int y0, int y1) const;
  void emit(int y0, int y1, const LineTimes &t);

  int _w;
  bool _fields;
  FrameSink _sink;
  PictureKeeper _keep;
  const VideoStd *_std = &kNtsc;
  std::vector<uint8_t> _a, _b;            // the two fields
  bool _have_a = false, _have_b = false;  // each is whole, for a woven frame
  int _field = -1;                        // the one in hand (-1: none)
  bool _strips = false;                   // it goes out in strips (strips as it began)
  int _part_y = 0;                        // the frame's lines [0, _part_y) are in and out already
  std::vector<uint8_t> _drawn;            // which of the field's rows are in it
  std::vector<uint32_t> _spare;           // where a row is drawn that does not go into the frame ...
  bool _beside = false;                   // ... as the one in hand is (row)
  std::vector<double> _row_t;  // when the samples each of the field's rows was drawn from were taken (LineTimes)
  PictureInHand _frame;        // the picture being drawn, and the one before while the keeper has it (emit)
  Deinterlacer _deint;
  uint64_t _frames = 0;
};

}  // namespace kp
