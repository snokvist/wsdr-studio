// fpvDROID: analog FPV video decoder (FM composite -> 8-bit grey frames). Shared by the app and the desktop
// tools. Grown from vtx-spike/viewer/vtxview.cpp.
//
//   FrontEnd fe(fs_in, shift_hz, on_frame);   // fs_in: 40e6, 20e6 or 5e6 (FrontEnd::takes)
//   for (each IQ sample) fe.feed(x);
//
// Single-threaded: feed() and every callback run on the caller's thread.
#pragma once
#include <atomic>
#include <algorithm>
#include <complex>
#include <cstdint>
#include <functional>
#include <memory>
#include <cstring>
#include <vector>

#include "demodulated.h"
#include "iq_block.h"
#include "picture_layer.h"
#include "video_std.h"

namespace kp {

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
// the picture (finished()); until then the lines from y1 down are still the picture before's: in data, or in rest
// where the picture before was kept (PictureKeeper) and this one is drawn into other storage.
struct Frame {
  const uint8_t *data;  // the picture, line 0 first: lines [0, y1) at least, the rest too unless rest says
  int width, height;    // kPictureWidth x PictureWindow::frame_lines(): 720 x 484 (NTSC) / 720 x 576 (PAL)
  int y0, y1;           // the lines that are new with this frame ...
  LineTimes times{};    // ... and when they were taken
  const uint8_t *rest = nullptr;  // the picture before, whole, for the lines from y1 down; null: they are in data
  // What is shown over the picture and is not in it: HDZero's OSD. Null: nothing.
  std::shared_ptr<const PictureLayer> layer = {};
  // Lines [lo, hi) of the picture as it stands into dst (rows of width * 4 bytes, line 0 first)
  void copy_rows(uint8_t *dst, int lo, int hi) const {
    const size_t stride = static_cast<size_t>(width) * 4;
    const int split = rest ? std::clamp(y1, lo, hi) : hi;
    if (split > lo) std::memcpy(dst + lo * stride, data + lo * stride, (split - lo) * stride);
    if (hi > split) std::memcpy(dst + split * stride, rest + split * stride, (hi - split) * stride);
  }
  bool finished() const { return y1 >= height; }
};
using FrameSink = std::function<void(const Frame &)>;

// A finished picture's storage: its frame's data, width x height x 4 bytes.
using PictureBuffer = std::shared_ptr<std::vector<uint8_t>>;
// Offered each finished picture's storage after the sink has had its frame, on the decode thread: it may swap the
// storage for a spare of the same size and so keep the picture without a copy; the decoder draws the next one into
// the spare. It must not wait. Both decoders offer theirs (PictureInHand).
using PictureKeeper = std::function<void(const Frame &, PictureBuffer &)>;

// A decoder's picture while it is drawn, and the keeper's part in it. Where the keeper took the picture before, the
// lines the decoder has not drawn yet of this one are still that picture's, in its storage: a frame says so
// (Frame::rest) until this one is finished.
struct PictureInHand {
  PictureBuffer now;     // the picture being drawn
  PictureBuffer before;  // the one before, while the keeper has it and `now` is not finished
  // Frame::rest for a frame of `now`
  const uint8_t *rest() const { return before ? before->data() : nullptr; }
  // Lines [y0, y1) (stride bytes each) are not drawn: the picture before's, which `now` has unless the keeper took it.
  void keep(int y0, int y1, size_t stride) {
    if (before) std::memcpy(now->data() + y0 * stride, before->data() + y0 * stride, (y1 - y0) * stride);
  }
  // `now` has its last lines: all of them are its own.
  void finished() { before.reset(); }
  // The finished picture to the keeper, after the sink has had its frame f. True: the keeper took it, and `now` is
  // the spare it gave, holding a picture long gone.
  bool offer(const PictureKeeper &keep, const Frame &f) {
    PictureBuffer drawn = now;
    keep(f, now);
    if (now == drawn) return false;
    before = std::move(drawn);
    return true;
  }
};

// A picture's black and white points (PictureOpts::auto_levels; picture_levels.h), in black-to-white units of the
// sync: 0 at blanking, 1 at the standard's white (VideoStd::white sync depths above it). Brightness y is drawn as
// (y - black) * gain(); the colour as it is.
struct BlackWhite {
  float black = 0, white = 1;
  float gain() const { return 1.f / (white - black); }
};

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
  float burst_err = 0;                    // the bursts' mean |phase| against the colour's reference (rad)
  const char *std_name = "?";
  double std_field_hz = 0;                // that standard's fields a second (VideoStd::field_hz(); 0: none)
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
  float filter_centre = 0;                // ... its middle as the samples now coming went through it (MHz) ...
  uint64_t filter_changes = 0;            // ... and how often it has come in, gone out or been retuned
  // Hold torn lines (PictureOpts::hold_torn): rows drawn torn, and rows shown as the picture before had
  // them
  uint64_t rows_torn = 0, rows_held = 0;
  // Lines with samples of theirs lost on the way (Demodulated::cut, holes): not drawn, their rows as the picture before had
  // them
  uint64_t lines_lost = 0;
  // The picture's black and white points as it is drawn, and the camera's range as learned (the same, once it is
  // eased in and while Auto levels is on).
  BlackWhite levels_drawn, camera_range;
};

struct DecoderOpts {
  // What a sample's I or Q is at the receiver's full scale: the adapter's 12-bit counts, unless told otherwise. 32768
  // for an int16 as a float, 1 for samples of -1 to 1, and a std::invalid_argument beyond those two. (Wrong, a PC shows
  // the picture all the same, and a core that counts in 16-bit floats (half_floats) may have none.)
  float full_scale = 2048;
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
  // In 16-bit floats where the core has the arithmetic (half.h): demod() (demodulator.h) and the comb's passes over a
  // line (line_separator.h). The discriminator's output, the sync and the other ways of drawing a line stay 32-bit, and
  // so does every core without it and every other machine (the PC, the browser). Off (kp_replay --demod-float): 32-bit
  // throughout, to compare. docs/development.md, "The analog front end and the comb in 16-bit floats".
  bool half_floats = true;
};

// The picture switches: one value, given to a FrontEnd when it is made and changed with set_picture(). A new set
// takes effect within a line of video, without rebuilding the decoder, and none of the switches holds the
// picture back (no added delay). All off by default. Smooth lines is from Play RX (github.com/scerstt/PlayRX,
// GPL-2.0), where it was tuned on RTL8812BU adapters.
// One byte, so that a set is stored and read whole (std::atomic<PictureOpts>).
struct PictureOpts {
  // Comb filter: how colour is kept out of the picture's brightness.
  //  on:  the whole-line separator (line_separator.h): one 3-line comb for brightness and colour. The fine
  //       detail is kept, with no rainbow fringes on it or on OSD text. Each line is drawn one line late
  //       (NTSC: combed with the lines next to it) or two (PAL: with the lines two away).
  //  off: a 3 MHz low-pass and a notch at the subcarrier (picture_filters.h, line_draw.h): softer, with
  //       fringes, and no cheaper: a tenth to a third more of the decoder's time on a core with 16-bit floats.
  bool comb : 1 = false;
  // Smooth lines (DecoderOpts::fields). A field is every other line of the picture; shown with each line twice
  // it has stair-stepped edges, and the two fields sit half a line apart, so the picture shimmers up and down.
  // On: each field's lines go in their own place and the lines between are interpolated along edges (edge-based
  // line averaging) and, where nothing moves, as bright as the picture before has them (Deinterlacer).
  bool smooth_lines : 1 = false;
  // Low latency (DecoderOpts::fields): each field goes out in strips, frames with about kStripRows of its lines new
  // (Frame::y0, y1), each as soon as those are drawn, instead of as one frame once the field has ended: the top of
  // the picture reaches the screen a field earlier. With smooth lines the line below the newest one waits for the
  // next strip. Takes effect at the next field. Only for a sink that takes a picture in parts (one that wants whole
  // pictures would have to wait for Frame::finished()).
  // From the Play RX fork's line sink (github.com/scerstt/PlayRX).
  bool strips : 1 = false;
  // Hold torn lines: a line torn by a short burst of interference (a Wi-Fi network's beacon, say), with noise in its
  // blanking and across a stretch of its picture, is shown as the picture before had it (FieldFrames, deinterlace.h),
  // two frames in a row at most, while such lines are rare: a weak signal's noise is shown as it is. A line that is
  // noise from end to end (a dropout) is held the same way, however many there are, so a dropout of a frame or two
  // shows the picture before instead of snow. After an idea of tinkerglass's analog mod for DJI Goggles 3
  // (tinkerglass-org/tinkerglass-mod-analog, AGPL-3.0: the idea only, written anew).
  bool hold_torn : 1 = false;
  // Auto levels: the picture's black and white points at the camera's range, learned from the picture
  // (picture_levels.h); off, black at blanking and white where the standard has it (VideoStd::white). Takes
  // effect at once: off, the standard's levels from the next line; on, the range as learned so far (learning goes on
  // only while on), eased in.
  bool auto_levels : 1 = false;
  // Noise filter (noise_filter.h; with the comb filter only): a signal's noise taken out of the level parts of the
  // picture, its colour speckle and its grain, by how noisy the bursts say the colour is (BurstLock::noise). Edges and
  // texture stay. Little is done to a clean signal, and nothing to a picture without colour (the bursts tell the noise).
  bool noise_filter : 1 = false;
  // Weak signal recovery (carrier_track.h): while the channel filter is in, the carrier is followed by what the lines
  // before had, ahead of the discriminator, whose threshold a signal under 10 dB is lost at. Shapes and lines come
  // out of the noise; at 6 to 9 dB some fine detail goes with it. demod() costs two to three times
  // as much while it is at work (radio/analog_watch.h).
  bool follow_carrier : 1 = false;
};

// Low latency: how many field lines a strip (PictureOpts::strips) holds: ~2 ms of picture, 8 strips a field NTSC,
// 9 PAL.
constexpr int kStripRows = 32;

class AnalogDecoder;
class ChannelFilter;
class Demodulator;

// A stream of 5 MS/s is a USB 2 link's, folded: unfold.h, in place of all of this up to the decoder.
// IQ (at fs_in) -> DC removal -> NCO -> [halfband /2 when fs_in >= 40e6] -> [channel filter, while the sync is
// noisy -> the carrier followed (PictureOpts::follow_carrier)] -> FM discriminator -> the decoder.
class FrontEnd {
public:
  // Can a stream of so many samples a second be brought to the decoder's kDecoderFs? 40, 20 and 5 MS/s can, and fs_in
  // below is one of these: another one is a std::invalid_argument.
  static bool takes(double fs_in);
  FrontEnd(double fs_in, double shift_hz, FrameSink sink, const DecoderOpts &o = {}, const PictureOpts &p = {},
           PictureKeeper keep = {});
  ~FrontEnd();
  double shift() const { return _shift; }  // carrier offset from the stream centre (Hz) brought to 0
  // Any thread. decode() takes the new set at the next line of video.
  void set_picture(const PictureOpts &p) { _picture.store(p, std::memory_order_relaxed); }
  void feed(const cf *x, size_t n);  // demod + decode
  // The two halves, for running them on two threads, each half on one: demod() makes a block of discriminator output,
  // decode() frames of that. What the one has found of the block goes with it (demodulated.h).
  // cut: how the block follows on from the one before it. out is filled anew, but for what only the caller knows of the
  // input, which is his to add: its holes and when its last sample was taken.
  void demod(const cf *x, size_t n, Demodulated &out, const StreamCut &cut = {});
  // The same of a block in either kind of floats: in 16-bit ones only where takes_halves() says so. The adapter's DC line
  // is taken off where the block says that it is in it still.
  void demod(const IqBlock &x, Demodulated &out, const StreamCut &cut = {});
  // After a cut (Demodulated::cut) the line grid runs on over the samples lost at its period and the fields at their
  // rhythm, and the lines they cut into are not drawn: their rows keep the picture before. (The stream joined over them
  // instead, the grid moves by their length less whole lines, and the decoder finds it again a few lines later, the
  // picture torn meanwhile.) So through the holes in the block itself. But not over a cut that tears the picture
  // (StreamCut::torn).
  void decode(const Demodulated &b);
  // How many samples of discriminator output n samples of the stream make.
  size_t outputs(size_t n) const;
  // How much later than the stream its output is, s, where that is worth counting (the unfolder's half a millisecond).
  double late_s() const;
  // The discriminator output of a demod() that its input's samples [from, to) reach: from their own place up to as
  // far after it as the halfband's, the channel filter's, the carrier follower's and the discriminator's history keep
  // anything of them, which may be past the end of that output, into the next demod()'s. (Through all of the input,
  // the mean the DC is taken out by, a little.)
  Demodulated::Stretch reached(size_t from, size_t to) const;
  DecoderStats stats() const;
  // Whether demod() counts in 16-bit floats (DecoderOpts::half_floats, on a core that has them), and so takes samples
  // that are such already. (The comb's lines go by the same option: LineSeparator.)
  bool takes_halves() const;

private:
  SignalLines follow() const;
  const double _shift;
  std::atomic<PictureOpts> _picture;  // set_picture(): read by the decoder at each line
  std::unique_ptr<AnalogDecoder> _dec;
  std::unique_ptr<ChannelFilter> _chan;  // the channel filter (channel_filter.h); null: none (DecoderOpts::channel_filter)
  std::unique_ptr<Demodulator> _demod;   // demod()'s half
  // The signal's lines as decode() last had them, for demod()
  std::atomic<SignalLines> _lines{};
  Demodulated _fed;  // feed()'s block
  Demodulated::Stretch _lost_ahead;  // the decode half: what a stretch lost in the last block had of the next one
};

}  // namespace kp
