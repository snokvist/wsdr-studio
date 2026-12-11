// kepyur: analog FPV video decoder (FM composite -> RGBX frames). Shared by the app and the desktop
// tools. Grown from vtx-spike/viewer/vtxview.cpp; the weak-signal work (hold, flywheel, coast, channel filter, level
// following) and the split into modules are fpvDROID's (github.com/Auburn/fpvDROID, GPL-2.0), a fork of kepyur.
//
//   FrontEnd fe(fs_in, shift_hz, on_frame);   // fs_in 40e6 (halfband to 20 MS/s) or 20e6
//   for (each IQ sample) fe.feed(x);
//
// Single-threaded: feed() and every callback run on the caller's thread.
#pragma once
#include <atomic>
#include <complex>
#include <cstdint>
#include <functional>
#include <vector>

#include "video_std.h"

namespace kp {

using cf = std::complex<float>;

// When the lines of a picture, or of a part of one, were taken: for telling how old they are on screen. On the
// steady clock, in seconds: when the adapter took the sample that was the decoder's newest as a line was drawn,
// reckoned from the time given with each block (FrontEnd::decode). 0: not known (no time was given, or none of the
// lines is drawn). first: the first line drawn of those in the part, last: the last.
struct LineTimes {
  double t_first = 0, t_last = 0;
};

// The picture, 4 bytes per pixel (R, G, B, 0xff), with its lines [y0, y1) new since the frame before. Valid only
// during the callback.
// Normally every frame is a finished picture with all of its lines new: [0, height). With low latency
// (PictureOpts::strips) a field goes out as several frames instead, each as soon as its lines are drawn: in order
// down the picture without gaps or overlaps, from line 0 to the bottom. The one that reaches the bottom finishes
// the picture (finished()); until then the lines from y1 down are still the picture before's.
struct Frame {
  const uint8_t *data;  // the whole picture, line 0 first
  int width, height;    // DecoderOpts::width x PictureWindow::frame_lines(): 720 x 484 (NTSC) / 720 x 576 (PAL)
  const VideoStd *std;  // the analog standard (nullptr: an HDZero picture, its mode's size: 960 x 720, 720 x 536, 1440 x 1080)
  int y0 = 0, y1 = height;  // the lines that are new with this frame (unless said: all of them) ...
  LineTimes times{};    // ... and when they were taken
  bool finished() const { return y1 >= height; }
};
using FrameSink = std::function<void(const Frame &)>;


struct DecoderStats {
  bool acquiring = true;
  float sign = 1, tip = 0, blank = 0;     // levels in MHz of discriminator output
  uint64_t lines = 0, lines_locked = 0;   // since the last acquisition
  uint64_t fields = 0, frames = 0;        // since construction
  uint64_t acquisitions = 0, losses = 0;  // successful acquisitions, lock losses
  // (lock_recent below counts lines that found their own hsync: while the grid is held, see holding, few do)
  uint64_t rephases = 0;                  // line grid moved onto a jumped signal without re-acquiring
  uint64_t level_jumps = 0;               // sync levels moved onto a signal that jumped up or down, likewise
  uint64_t fields_coasted = 0;            // fields begun by the flywheel, their vertical sync not found ...
  uint64_t starts_put_right = 0;          // ... and field starts found a line or two off, begun where it said
  double line_us = 0;                     // tracked line period
  float lock_recent = 0;                  // locked fraction over the last ~2 fields
  bool colour = false;                    // colour is being decoded (burst present and steady)
  float burst_err = 0;                    // mean burst phase error (rad)
  const char *std_name = "?";
  // Where the line grid is, for the bench (kp_replay --grid): the start of the line in hand and of the field in
  // hand, in samples of discriminator output since the decoder was made (-1: none), and which field that is.
  double grid = -1, field0 = -1;
  int field = -1;
  bool holding = false;                   // the signal is weak: the grid is held by the fold of the lines ...
  uint64_t holds = 0;                     // ... and how often that has begun
  // How clean the sync is: its depth over its noise, in the sync path (sync_noise.h; 0: not known). And the sync
  // depth of better times (MHz; 0: none yet), which a weak signal does not show (its levels shrink together).
  float sync_snr = 0, depth_ref = 0;
  float filter_mhz = 0;                   // the front end's channel filter: how wide (0: out) ...
  uint64_t filter_changes = 0;            // ... and how often it has come in, gone out or been retuned
};

struct DecoderOpts {
  int width = 720;
  bool fields = true;          // true: every field, line-doubled (60/50 Hz, no combing); false: woven frames
  int std_force = 0;           // 0 auto, 1 NTSC, 2 PAL
  bool force_invert = false;   // only try sync at the high-frequency end
  bool colour = true;          // decode colour (falls back to grey when there is no usable burst)
  // Three things the decoder does to keep its picture, each of which the bench and the tests can turn off to see
  // what the others do by themselves (kp_replay --no-levels, --no-flywheel, --no-hold):
  bool follow_levels = true;   // the sync levels follow a signal that jumps up or down, or slides (sync_levels.h)
  bool flywheel = true;        // a field begins where the fields before say, when its vertical sync is not found
  // The line grid is held through a signal too weak for its lines' hsyncs to be found, by the fold of many
  // lines; such a signal's fields are found by what their half lines are, and it is acquired by that fold.
  bool hold = true;
  // ... and through a dropout, with nothing of the hsync left even in that fold, the lines and the fields run on
  // as they were, and nothing found in the noise moves either: for as long as the lock had lasted, coast_s
  // seconds at most, before it is given up and looked for again. A signal back inside that time has its picture
  // back at once, in its place; one that is not leaves snow on the screen for that long, as an analogue receiver
  // does. Off: the lock is given up after half a second without the pulse. (It is part of the hold.)
  bool coast = true;
  double coast_s = 5.0;
  // A channel filter ahead of the discriminator while the sync is noisy (channel_filter.h): less of the noise
  // reaches it, and a weak signal's picture has fewer sparkles and less snow. (It goes by the hold's measure of
  // the sync's noise: without the hold there is no filter either.)
  bool channel_filter = true;
  // The filter takes more of a colour at some brightnesses than at others, and that is given back when the line is
  // drawn (filter_colour.h). Off: the colour as the filter leaves it.
  bool filter_colour = true;
  // For the bench (kp_replay --filter-in): the channel filter in whatever the sync's noise, to see what it does to
  // a clean picture.
  bool channel_filter_in = false;
};

// The picture switches: one value, given to a FrontEnd when it is made and changed with set_picture(). A new set
// takes effect within a line of video, without rebuilding the decoder (but the comb filter: as the FrontEnd was
// made), and none of the switches holds the picture back (no added delay). All off by default. Smooth lines is from Play RX (github.com/scerstt/PlayRX,
// GPL-2.0), where it was tuned on RTL8812BU adapters.
// One byte, so that a set is stored and read whole (std::atomic<PictureOpts>).
struct PictureOpts {
  // Comb filter: how colour is kept out of the picture's brightness.
  //  on:  the whole-line separator (line_separator.h): one 3-line comb for brightness and colour. The fine
  //       detail is kept, with no rainbow fringes on it or on OSD text. Each line is drawn one line late
  //       (NTSC: combed with the lines next to it) or two (PAL: with the lines two away).
  //  off: a 3 MHz low-pass and a notch at the subcarrier (picture_filters.h, line_draw.h): softer, with
  //       fringes, for less of the decoder's time (on a Pixel 8 Pro an eighth less on a clean signal, a
  //       fifth less on a weak one).
  bool comb : 1 = false;
  // Smooth lines (DecoderOpts::fields). A field is every other line of the picture; shown with each line twice
  // it has stair-stepped edges, and the two fields sit half a line apart, so the picture shimmers up and down.
  // On: each field's lines go in their own place and the lines between are interpolated along edges (edge-based
  // line averaging), as each field ends.
  bool smooth_lines : 1 = false;
  // Low latency (DecoderOpts::fields): each field goes out in strips, frames with about kStripRows of its lines new
  // (Frame::y0, y1), each as soon as those are drawn, instead of as one frame once the field has ended: the top of
  // the picture reaches the screen a field earlier. With smooth lines the line below the newest one waits for the
  // next strip. Takes effect at the next field. Only for a sink that takes a picture in parts (one that wants whole
  // pictures would have to wait for Frame::finished()).
  // From the Play RX fork's line sink (github.com/scerstt/PlayRX).
  bool strips : 1 = false;
};

// Low latency: how many field lines a strip (PictureOpts::strips) holds: ~2 ms of picture, 8 strips a field NTSC,
// 9 PAL.
constexpr int kStripRows = 32;

class Decoder;
class ChannelFilter;

// IQ (at fs_in) -> DC removal -> NCO -> [halfband /2 when fs_in >= 40e6] -> [channel filter, while the sync is
// noisy] -> FM discriminator -> Decoder.
class FrontEnd {
public:
  FrontEnd(double fs_in, double shift_hz, FrameSink sink, const DecoderOpts &o = {}, const PictureOpts &p = {});
  ~FrontEnd();
  void set_shift(double shift_hz);  // carrier offset from the stream centre (Hz) to bring to 0
  double shift() const { return _shift; }
  // Any thread. decode() takes the new set at the next line of video.
  void set_picture(const PictureOpts &p) { _picture.store(p, std::memory_order_relaxed); }
  void feed(const cf *x, size_t n);  // demod + decode
  // The two halves, for running them on two threads: demod() -> discriminator output (MHz at fs_demod),
  // decode() -> frames. Each half is single-threaded.
  // t_end: when the adapter took the last sample of d (steady clock, s; 0: not known), for the frames' LineTimes.
  void demod(const cf *x, size_t n, std::vector<float> &out);
  void decode(const std::vector<float> &d, double t_end = 0);
  DecoderStats stats() const;
  double fs_demod() const { return _fs_out; }

private:
  double _fs_in, _fs_out, _shift = 0;
  bool _decimate;
  static constexpr int kHb = 23;   // halfband taps
  static constexpr int kTab = 4096;  // mixer table / chunk length
  float _h[kHb];
  std::vector<float> _tr, _ti;     // step^i, i < kTab
  cf _stepN{1, 0}, _rot{1, 0}, _dc{}, _prev{1, 0};
  std::vector<float> _wr, _wi;     // mixed samples with kHb-1 of history in front (and one to spare)
  std::vector<float> _er, _ei;     // the halfband's input at the even places of its windows; _cr, _ci: the odd
  std::vector<float> _cr, _ci;
  std::vector<float> _yr, _yi;     // decimated, with room in front for the channel filter's history
  int _phase = 0;                  // start of the next halfband window in the next chunk (0 or 1)
  std::vector<float> _dbuf;
  std::atomic<PictureOpts> _picture;  // set_picture(): read by the decoder at each line
  void tune(double hz);
  Decoder *_dec;
  ChannelFilter *_chan = nullptr;  // the channel filter (channel_filter.h); null: none (DecoderOpts::channel_filter)
};

}  // namespace kp
