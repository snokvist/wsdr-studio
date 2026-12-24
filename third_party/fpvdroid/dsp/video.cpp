// fpvDROID video decoder. See video.h. The algorithm follows vtx-spike/viewer/vtxview.cpp (measured on a
// real R4 NTSC VTX: 93-96 % of lines locked); changes are marked "fpvDROID:".
#include "video.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <optional>
#include <utility>

#include "acquire.h"
#include "analog_decoder.h"
#include "biquad.h"
#include "burst_lock.h"
#include "deinterlace.h"
#include "drawn_levels.h"
#include "field_rhythm.h"
#include "filter_colour.h"
#include "half.h"
#include "line_clock.h"
#include "line_draw.h"
#include "line_hold.h"
#include "line_separator.h"
#include "log.h"
#include "picture_filters.h"
#include "picture_levels.h"
#include "rings.h"
#include "stray_run.h"
#include "sync_levels.h"
#include "sync_noise.h"
#include "torn_lines.h"
#include "vert_sync.h"

namespace kp {

// ---- the decoder: discriminator output (MHz) in, frames out ---------------------------------------------
// It finds the sync pulses (a line PLL that freewheels and re-phases, the field starts by the broad pulses' run),
// which is its own; for the rest it runs the modules: acquisition (acquire.h); when each hsync was and how far the
// line grid goes to it (line_clock.h); the levels the pulses are found by (sync_levels.h), and while the signal is
// noisy the ones the lines are drawn against (drawn_levels.h); for a weak signal the fold of the lines that holds the
// grid (line_hold.h), its vertical sync (vert_sync.h) and how noisy its sync is (sync_noise.h); where a field begins
// when its vertical sync is not found (field_rhythm.h); the sync path, and the luma and colour paths a piece ahead of
// the pulse tracking into the sample rings (picture_filters.h, rings.h), and as each line ends, its burst
// (burst_lock.h), the line into a row (line_draw.h; with the comb filter: the whole-line separator in place of those
// paths, line_separator.h), unless the line is torn and its row held (torn_lines.h), and, as each field ends, the
// frame (deinterlace.h); with strips (PictureOpts::strips), the frame a strip at a time as the rows come in.
class Decoder final : public AnalogDecoder {
public:
  Decoder(FrameSink sink, PictureKeeper keep, const DecoderOpts &o, const std::atomic<PictureOpts> &picture)
      : o(o), picture(picture), levels(fs, o.follow_levels), filter_colour(fs), drawer(kPictureWidth, fs, filter_colour),
        sep(LineSeparator::make(filter_colour, o.half_floats && half::cpu_has_fp16())),
        filt(fs, o.colour), snap(filt), clock(fs), flip(fs),
        out(kPictureWidth, o.fields, std::move(sink), std::move(keep)), torn(fs),
        pic_levels(fs), strays(fs), hold(fs, o.coast ? o.coast_s : 0) {
    acq.resize(static_cast<size_t>(fs * kAcqS));
    set_std(o.std_force == 2 ? kPal : kNtsc);
    refresh_switches();
  }

  DecoderStats stats() const override {
    DecoderStats s;
    s.acquiring = acquiring;
    s.sign = levels.sign;
    s.tip = levels.tip;
    s.blank = levels.blank;
    s.lines = lines;
    s.lines_locked = lines_locked;
    s.fields = fields_seen;
    s.frames = out.frames();
    s.acquisitions = acquisitions;
    s.losses = losses;
    s.line_us = T / fs * 1e6;
    s.lock_recent = recent_n ? static_cast<float>(recent_locked) / recent_n : 0.f;
    s.std_name = std_->name;
    s.std_field_hz = std_->field_hz();
    s.rephases = rephases;
    s.level_jumps = levels.jumps;
    s.fields_coasted = fields_coasted;
    s.starts_put_right = starts_put_right;
    s.colour = burst.on();
    s.burst_err = burst.err();
    s.holding = hold.holding();
    s.holds = hold.holds();
    s.sync_snr = sync_snr();
    s.depth_ref = depth_ref;
    s.rows_torn = torn.rows_torn();
    s.rows_held = torn.rows_held();
    s.lines_lost = lines_lost;
    s.levels_drawn = pic_levels.drawn();
    s.camera_range = pic_levels.camera();
    if (!acquiring && line_start >= 0) {
      s.grid = line_start;
      s.field = cur_field;
      if (cur_field >= 0) s.field0 = line_start - static_cast<double>(line_idx - field_line0) * T;
    }
    return s;
  }

  bool has_grid() const override { return !acquiring; }
  SignalLines signal_lines() const override {
    return {acquiring ? 0 : static_cast<float>(T), levels.sign * levels.thr};
  }
  ChannelFilter::Sync sync() const override {
    return {acquiring, sync_snr(), levels.tip, levels.blank, depth_ref, levels.sign, acq_missed, acq_mean};
  }
  void filtered_by(ChannelFilter::Shape f) override {
    filter_colour.set_filter(o.filter_colour ? f : ChannelFilter::Shape{});
  }

  // A block of discriminator output, MHz.
  // Each piece of up to kPiece samples goes through in two passes. First the filters, over the whole piece
  // (picture_filters.h): the luma and colour paths into the sample rings, and the sync path (a 1 MHz low-pass and a
  // 3-point median). Then the pulse tracking, a sample at a time (track), which reads the rings only as far as it has
  // got itself (R.n). So the filters run in one tight loop with the state in registers (a sample at a time
  // through everything, each filter's state goes through memory for every sample: a third of the decode thread on a
  // Pixel 8 Pro). A change to them (the standard, the comb filter) takes effect at the sample in hand all the same
  // (filters_change), so every sample gets the same arithmetic, in the same order, with the switches as they were
  // when it came.
  // (fpvDROID had the luma and colour paths follow behind the tracking, in runs between its events, and the sync
  // path in a loop of its own; one pass ahead of it, the sync path's low-pass in a spare lane, is kepyur's,
  // gilankpam/kepyur 3c9f51d.)
  void push_block(const Demodulated &b, size_t from, size_t to) override {
    const float *d = b.d.data() + from;
    size_t cnt = to - from;
    blk_end = n + cnt;
    blk_t = b.t_end != 0 ? b.t_end - static_cast<double>(b.d.size() - to) / fs : 0;  // (for the frames' LineTimes)
    while (cnt > 0) {
      const size_t pn = std::min(cnt, kPiece);
      piece_d = d;
      piece_n0 = n;
      snap = filt;
      snap_at = n;
      piece_rings = rings_due(pn);
      if (pic.hold_torn) torn.keep(n, b, to - cnt, pn, comb && piece_rings);
      float *const mb = sync_ring.piece(n);  // the sync path
      filt.run(R, d, pn, mb, comb, piece_rings);
      sync_ring.written(n, pn);
      // (forced upside down, there is no other way up to acquire it)
      if (!o.force_invert)
        if (const std::optional<UpsideDown::Scores> s = flip.feed(mb, pn, poor(), levels.sign)) upside_down(*s);
      for (size_t k = 0; k < pn;) {
        k += acquiring ? stretch_run(mb + k, pn - k) : quiet_run(mb + k, pn - k);
        if (k < pn) track(mb[k++]);
      }
      d += pn;
      cnt -= pn;
    }
  }

  // fpvDROID: cnt samples of the stream were lost before the next ones (Demodulated::cut, holes). The tracking moves on past
  // them: the line in hand and every line after it that ends inside them end on the grid, at its period, as lost
  // lines (lost_line), and the fields begin by their rhythm; so do the lines the hole cuts into, as they end. The
  // rings keep nothing of the hole (its places in them are left as they were: only lost lines would read them). While
  // acquiring there is no grid to keep: the stream is taken joined over the hole, as it comes.
  void lost(uint64_t cnt) override {
    if (cnt == 0) return;
    stream_epoch++;  // (no line is combed with one on the other side of the hole)
    if (acquiring) return;
    pulses_cut();
    const uint64_t end = n + cnt;
    const double settle = kSettleUs * 1e-6 * fs;
    if (static_cast<double>(n) - settle >= lost_to) lost_from = static_cast<double>(n) - settle;  // (else one with the last)
    lost_to = static_cast<double>(end) + settle;
    R.n = n;  // (the samples before the hole are all there for a line that ends before it, its hsync cut by the hole)
    while (!acquiring && line_start >= 0 && line_start + T <= static_cast<double>(end)) end_line(line_start + T, false);
    filt.skip(end - R.w);
    n = R.n = R.w = end;
  }

  // fpvDROID: the stream goes on at some other place of the signal, nobody knows which. The samples are taken joined, and
  // the grid runs on until the hsyncs have it move (rephase); but the fields go by the next start found, not by where the
  // ones before were due. (Not told, the flywheel went on beginning fields where the old stream had them, wherever the new
  // lines lay near enough to the old grid that nothing re-phased: until it had been wrong three times running, the
  // pictures were out of place.)
  void restarted() override {
    if (acquiring) return;
    pulses_cut();
    place_lost();
  }

private:
  static constexpr double fs = kDecoderFs;
  DecoderOpts o;
  const std::atomic<PictureOpts> &picture;
  PictureOpts pic;  // ... as of the start of the line being received (refresh_switches)
  const VideoStd *std_ = &kNtsc;
  SyncLevels levels;  // the polarity, the sync tip and blanking levels, the threshold the pulses are found by
  uint64_t n = 0;     // samples taken (the pulse tracking's count)
  // push_block: the piece in hand (piece_n0: n at its first sample), as many samples as the filters take at a time.
  // The filters write the rings a piece ahead of what is read.
  static constexpr size_t kPiece = PictureFilters::kPiece;
  static_assert(SampleRings::kSize >= SampleRings::kLook + 1 + kPiece && SyncRing::kPiece >= kPiece);
  const float *piece_d = nullptr;
  uint64_t piece_n0 = 0;
  bool piece_rings = true;  // its samples go into the rings (rings_due)
  // ... and the block: n after its last sample, and when that one was taken (0: not known)
  uint64_t blk_end = 0;
  double blk_t = 0;
  // overdue_at: the line_start and T it was worked out for
  bool od_valid = false;
  double od_ls = 0, od_T = 0;
  uint64_t od_at = UINT64_MAX;
  // What the filters below have made of the samples. They are read as far as the pulse tracking has got: track()
  // sets R.n to n before anything that reads them.
  SampleRings R;
  // What the front end's channel filter took of the colour at each brightness, as the samples in hand went through
  // it (filtered_by; filter_colour.h): both drawers give it back
  FilterColour filter_colour;
  LineDrawer drawer;  // a line into its row, out of what the notch chain made of it
  // With the comb filter (PictureOpts::comb): the whole-line separator (line_separator.h), in place of the notch
  // chain and LineDrawer, off the discriminator's output as it is. It draws each line once the lines it is combed
  // with are in: one line late (NTSC, with the lines above and below it) or two (PAL, with the lines two away).
  std::unique_ptr<LineSeparator> sep;
  bool comb = false;          // the lines go through it (refresh_switches)
  uint64_t stream_epoch = 0;  // bumped where the sample stream may have jumped: lines across it don't comb
  BurstLock burst;  // fpvDROID: colour. The reference the lines' bursts give (PAL: and each line's V switch)
  PictureFilters filt;  // the sync path and the notch chain (the luma and colour paths), a piece ahead
  PictureFilters snap;  // ... as they were at sample snap_at of the piece in hand (filters_change)
  uint64_t snap_at = 0;
  bool low = false, longrun = false;
  uint64_t low_start = 0;
  static constexpr double kHsMinUs = 3.0, kHsMaxUs = 6.5;  // an hsync: a pulse this long (4.7 us nominal)
  double T = 0, line_start = -1;
  LineClock clock;  // fpvDROID: when each hsync was, and how far the grid goes to it (line_clock.h)
  uint64_t lines = 0, lines_locked = 0, acquisitions = 0, losses = 0;
  int64_t line_idx = 0;  // the line in hand, counted from construction
  uint64_t line_low = 0;
  bool line_has_longrun = false;
  uint64_t line_longrun_start = 0;
  bool prev_line_vsync = false;
  std::optional<FieldStart> pending_start;  // a field start found, which waits for the lines after it (close_line)
  FieldRhythm rhythm;  // fpvDROID: the vertical flywheel (DecoderOpts::flywheel): where a field is due to begin
  uint64_t fields_coasted = 0, starts_put_right = 0;
  std::vector<float> acq;  // acquisition's stretch of the sync path (kAcqS)
  size_t acq_n = 0;
  bool acquiring = true;
  uint64_t acq_missed = 0;  // fpvDROID: acquisitions that found nothing, and the mean of the last one's stretch (MHz):
  float acq_mean = 0;       // where the signal lies, for the channel filter (channel_filter.h)
  UpsideDown flip;  // fpvDROID: while the lock is poor, is the signal plainly the other way up? (acquire.h)
  // The field being drawn, a row at a time, and the frames it goes out in (deinterlace.h); which field that is (-1:
  // none), and the line it began at
  FieldFrames out;
  int cur_field = -1;
  int64_t field_line0 = 0;
  uint64_t fields_seen = 0;
  // Hold torn lines (PictureOpts::hold_torn): which lines are torn and which rows are held for it (torn_lines.h)
  TornLines torn;
  // The levels a noisy signal's lines are drawn against, in place of the sync levels (DecoderOpts::hold)
  DrawnLevels drawn;
  // The picture's black and white points, from its own brightness (picture_levels.h), both drawers draw by
  PictureLevels pic_levels;
  // fpvDROID: the hsyncs outside the PLL's window, a run of which moves the line grid onto them (stray_run.h)
  StrayRun strays;
  uint64_t rephases = 0;
  // fpvDROID: samples lost on the way, the decoder told (lost()). A line with any of [lost_from, lost_to) in it is a
  // lost line (lost_line): the hole and kSettleUs either side of it, after it for the filters to forget what came
  // before it (the front end's, the notch chain's), and both ways for what reads a little beyond a line's ends (the
  // whole-line separator's margins).
  static constexpr double kSettleUs = 4;
  double lost_from = 0, lost_to = 0;  // (samples)
  bool in_hole(double a, double b) const { return a < lost_to && b > lost_from; }  // samples [a, b) reach into it
  uint64_t lines_lost = 0;
  // Which of the lines before the one in hand were lost ones: bit 0 the line before it, bit 1 the one before that
  // (next_line), for the whole-line separator, which draws a line that late
  uint32_t lost_before = 0;
  bool was_lost(int back) const { return lost_before >> (back - 1) & 1; }  // the line so many before the one in hand
  // fpvDROID: lock quality over a sliding window of lines (the spike counted since acquisition)
  static constexpr int kRecent = 1024;
  uint8_t recent[kRecent] = {};
  int recent_pos = 0, recent_n = 0, recent_locked = 0;
  // fpvDROID: a weak signal (DecoderOpts::hold). The sync path's samples are kept (sync_ring) for three things
  // that look at each line's sync once the line has ended: the fold of the lines, which holds the grid when the
  // lines' own hsyncs are no longer found (hold); the vertical sync by what its half lines are (vert); and how
  // noisy the sync is (noise).
  SyncRing sync_ring;
  LineHold hold;
  VertSync vert;
  SyncNoise noise;
  std::optional<SyncReading> sync_read;  // what the sync of the line that has just ended showed (end_line)
  // The sync's snr over the last SyncNoise::kEvery lines, as of the last time it was judged (0: not known): what the
  // hold goes by, which has to see the noise rise within a few lines (the colour and the channel filter go by a
  // field's lines)
  float snr_now = 0;
  // The sync depth of better times, while nearly every line finds its hsync: a weak signal does not show it (the
  // discriminator is then captured by the noise part of the time, and tip and blanking both shrink towards the
  // middle of the band). For the front end's channel filter (sync).
  float depth_ref = 0;
  SyncSamples sync_now() const { return {sync_ring, n}; }  // the sync path's samples as the pulse tracking has them
  // Is the signal a faint one: held by the fold now, or within the last two fields? Such a signal shows the
  // vertical sync of few of its fields (one in nine, in one recording): see FieldRhythm::doubt and Signal.
  bool faint() const { return o.hold && hold.lately(2 * std_->field_lines); }
  FieldRhythm::Signal signal() const {
    return hold.holding() ? FieldRhythm::Signal::held : faint() ? FieldRhythm::Signal::faint : FieldRhythm::Signal::steady;
  }

  // The pulse tracking for the next sample (m: its sync-path value). The rings are read as far as it has got (see
  // push_block): R.n = n gives them up to and including this sample before anything that uses them.
  inline void track(float m) {
    const uint64_t now = n++;
    if (acquiring) {  // (the sample after acquisition's stretch is full: the ones before went into it, stretch_run)
      R.n = n;
      acquire();
      return;
    }
    if (!levels.settled()) levels.track(m);  // until the sync-gated measurement has settled
    const float w = levels.sign * m, thr = levels.thr;
    if (!low && w < thr) {
      low = true;
      low_start = now;
      longrun = false;
    } else if (low) {
      if (!longrun && now - low_start > 0.3 * T) {
        longrun = true;
        if (!line_has_longrun) {
          line_has_longrun = true;
          line_longrun_start = low_start;
        }
      }
      if (w >= thr) {
        low = false;
        const double wid = (now - low_start) / fs * 1e6;
        if (wid > kHsMinUs && wid < kHsMaxUs) {
          R.n = n;
          on_hsync(static_cast<double>(low_start), static_cast<double>(now - low_start));
        }
      }
      line_low++;
    }
    // freewheel: line overdue by > 8 % with no edge. A pulse that is low now and may yet be an hsync counts as
    // an edge: what it is shows only when it ends, 4.7 us after it began, and the line is overdue 5.1 us after
    // its hsync was due. Without the wait an hsync more than 0.4 us late was never taken, though the window is
    // 5.1 us either side: the line freewheeled, the pulse came out as a stray one line off, and so did every
    // hsync after it, until the run of strays re-phased the grid six lines on.
    if (now > overdue_at() && !(low && (now - low_start) / fs * 1e6 < kHsMaxUs)) {
      R.n = n;
      strays.missed();
      end_line(line_start + T, false);
    }
  }

  // The line in hand has ended, on its hsync (locked) or overdue without one, and the next begins at next_start:
  // it is counted, its sync looked at for levels that have moved (DecoderOpts::follow_levels), drawn and closed.
  void end_line(double next_start, bool locked) {
    const double ls = line_start;
    if (in_hole(ls, next_start)) {  // (some of its samples were lost: lost())
      lost_line(next_start);
      return;
    }
    count_line(locked);
    sync_read = o.hold ? SyncReading::of(sync_now(), ls, fs, std_->fsc) : std::nullopt;
    LineLevels sync;
    if (!hold.holding()) {  // (held by the fold, the levels are the fold's)
      const float was = levels.tip;
      sync = levels.look(R, ls);
      if (sync.jumped) {
        KP_LOGD("video: the levels moved by %+.2f MHz, to tip %.2f blank %.2f, at line %lld of the field",
                levels.tip - was, levels.tip, levels.blank, line_in_field());
        pending_start.reset();  // the field start that waits (close_line) was the signal dropping
      }
      // They go by the picture's lines, and by any line while no field is known: until then they are a histogram's, which
      // in noise takes the wrong peak at times, and by such levels no vertical sync looks like one. (There were locks
      // with no picture for half a second.)
      if (locked && !sync.own && (cur_field < 0 || in_picture(picture_line()))) levels.measure(R, ls);
    }
    render_line(ls, locked, sync.own);
    close_line(next_start, sync.own.has_value());
    check_lost();
  }

  // fpvDROID: a line some of whose samples were lost (lost()) has ended, on the grid; the next begins at next_start.
  // Nothing is made of it: it is not counted (the lock, the hold's say whether the grid is right) or measured (the
  // levels, the sync's noise, the fold, the vertical sync, the burst), and it is not drawn: its row keeps the picture
  // before, and the drawer in use is told (the whole-line separator has its place, and draws the line it is combed
  // with above, without it below). The fields go on by their rhythm.
  void lost_line(double next_start) {
    lines_lost++;
    if (cur_field >= 0) {
      LineInfo l;
      l.ls = line_start, l.k = picture_line(), l.field = cur_field;
      if (comb) comb_line(l, false, false);
      else if (in_picture(l.k)) drawer.lost_row(l.field, l.k);
    }
    coast_field();
    next_line(next_start, false);
    lost_before |= 1;
    check_lost();
  }

  // Which line of the field in hand the line in hand is, for the log (-1: no field)
  long long line_in_field() const { return cur_field < 0 ? -1LL : static_cast<long long>(line_idx - field_line0); }

  // How many of the next samples (sync-path values m[0..cnt)) track() would do nothing with but count: locked on (not
  // acquiring, the levels settled), and the signal still on the side of the threshold it is on: above it between
  // pulses, the line not yet overdue; or below it in one, which has not become a long run or, no hsync any more, left
  // the line overdue. They are passed over here, n moved on past them; the first that would do something is left to
  // track(). Nearly all the samples, looked at sixteen at a time (vector compares), where track() takes each on its own.
  size_t quiet_run(const float *m, size_t cnt) {
    if (acquiring || !levels.settled()) return 0;
    const bool in = low;
    uint64_t last = overdue_at();  // samples up to and including this one do nothing by the clock alone
    if (in) {
      last = std::max(last, low_start + static_cast<uint64_t>(kHsMaxUs * 1e-6 * fs) - 1);
      if (!longrun) last = std::min(last, low_start + static_cast<uint64_t>(0.3 * T));
    }
    if (last < n) return 0;
    if (last - n < cnt) cnt = static_cast<size_t>(last - n) + 1;
    const float s = levels.sign, t = levels.thr;
    size_t j = 0;
    for (; j + 16 <= cnt; j += 16) {
      bool hit = false;
      for (int q = 0; q < 16; q++) hit |= (s * m[j + q] < t) != in;
      if (hit) break;
    }
    while (j < cnt && (s * m[j] < t) == in) j++;
    n += j;
    if (in) line_low += j;
    return j;
  }

  // Do the next pn samples go into the sample rings? Not while acquiring: no line reads them then, and a line of the
  // signal once acquired reads no further back than the rings keep, kLook + 1 samples. acquire() runs at a sample known
  // ahead, the one after its stretch is full, so only the last kLook + 1 samples before that one have to be there.
  bool rings_due(size_t pn) const { return !acquiring || acq.size() - acq_n < pn + SampleRings::kLook + 1; }

  // While acquiring: as many of the next samples (sync-path values m[0..cnt)) as acquisition's stretch still has
  // room for go into it in one piece, n moved on past them. The sample after the stretch is full is left to track(),
  // which acquires. (Each through track() on its own, with the stretch's fill kept in memory from one to the next,
  // was 150 ms of an LG G7's big core for a second of an empty channel: more than a third of the decode thread
  // there.)
  size_t stretch_run(const float *m, size_t cnt) {
    const size_t j = std::min(cnt, acq.size() - acq_n);
    std::copy_n(m, j, acq.data() + acq_n);
    acq_n += j;
    n += j;
    return j;
  }

  // The first sample past which the line is overdue (line_start + 8 % of T; none while there is no line), as
  // an integer, worked out again only when line_start or T has changed: for a whole number now, now > x exactly
  // when now > floor(x). Per sample in doubles it cost ~10 % of the decode thread on a phone.
  uint64_t overdue_at() {
    if (!od_valid || line_start != od_ls || T != od_T) {
      od_valid = true;
      od_ls = line_start;
      od_T = T;
      const double x = line_start + T * 1.08;
      od_at = line_start < 0 || !(x < 1.8e19) ? UINT64_MAX : static_cast<uint64_t>(std::floor(x));
    }
    return od_at;
  }

  // A change to the filters (change(): the standard, the comb filter) takes effect at the sample in hand, n, as when
  // they followed behind the pulse tracking. They have run on to the piece's end (push_block), so they are taken
  // back to n first: from their snapshot, through the same samples again (the same values into the rings, and the
  // state they leave at n). Then they are changed and run on to the piece's end again. The sync path, whose samples
  // the tracking has in hand already and which no change touches, is left as it was.
  template <typename F> void filters_change(F change) {
    const uint64_t end = R.w;  // the piece's end (or n, between pieces)
    const PictureFilters::SyncPath sync = filt.sync_path();
    if (end > n) {
      filt = snap;
      refilter(snap_at, n);
    }
    change();
    snap = filt;
    snap_at = n;
    if (end > n) refilter(n, end);
    filt.set_sync_path(sync);
  }
  // ... the filters over the piece's samples [from, to) again, for the rings alone
  void refilter(uint64_t from, uint64_t to) {
    float unused[kPiece];
    R.w = from;
    filt.run(R, piece_d + (from - piece_n0), static_cast<size_t>(to - from), unused, comb, piece_rings);
  }

  void set_std(const VideoStd &s) {
    std_ = &s;
    rhythm.reset();
    T = s.T_us * 1e-6 * fs;
    hold.set_std(T);
    out.set_std(s);
    torn.set_std(s);
    drawn.forget();
    pic_levels.set_std(s);
    filters_change([&] { filt.set_std(s); });
    sep->set_std(s);
    stream_epoch++;
    drawer.set_std(s);
    burst.set_std(&s == &kPal);
    filter_colour.set_std(s);
    vert.set_std(s);
  }

  // The picture switches as they now stand, for the line that begins.
  void refresh_switches() {
    const bool held_before = pic.hold_torn;
    pic = picture.load(std::memory_order_relaxed);
    if (pic.hold_torn != held_before) torn.forget();  // (what it kept until now is not the picture's that comes)
    pic_levels.set_on(pic.auto_levels);
    if (comb == pic.comb) return;
    // The whole-line separator comes on or goes off. The rings hold another kind of sample from here on
    // (filters_change), which no line across the change may be drawn from; and the lines the separator was holding
    // back (it draws each a line or two late) are not drawn: their rows keep what the picture before had.
    filters_change([&] { comb = pic.comb; });
    stream_epoch++;
    sep->forget();
  }

  void count_line(bool locked) {
    lines++;
    if (locked) lines_locked++;
    if (recent_n == kRecent) recent_locked -= recent[recent_pos];
    else recent_n++;
    recent[recent_pos] = locked;
    recent_locked += locked;
    recent_pos = (recent_pos + 1) % kRecent;
    hold.count(locked);
  }

  // fpvDROID: lost when fewer than 40 % of the last ~2 fields' lines found their hsync (a healthy picture
  // locks ~90 %: only the vertical interval freewheels). The spike used the ratio since acquisition. With the
  // hold, which takes such a signal over long before: when nothing has shown the grid to be right for half a
  // second, neither the lines' own hsyncs nor the fold, or coasting for as long as the lock had lasted
  // (LineHold::lost), whether the fold holds the grid or not, and however often it was re-phased meanwhile.
  void check_lost() {
    if (o.hold) {
      if (hold.lost(T, lines)) {
        KP_LOGI("video: lost lock (nothing has shown the line grid right for %.1f s, %s), re-acquiring",
                hold.unsure_s(T), hold.holding() ? "held by the fold" : "not held");
        restart_acquisition();
      }
      return;
    }
    const int window = std::min(kRecent, 2 * std_->field_lines);
    if (recent_n < window) return;
    if (recent_locked * 10 < recent_n * 4) {
      KP_LOGI("video: lost lock (%d/%d recent lines), re-acquiring", recent_locked, recent_n);
      restart_acquisition();
    }
  }

  // The lock is poor: fewer than half of the lines lately found their hsync (256 lines at least since the
  // acquisition). Not while acquiring.
  bool poor() const { return recent_n >= 256 && 2 * recent_locked < recent_n; }

  // The signal is plainly the other way up from how it was acquired (UpsideDown): it is acquired again.
  void upside_down(const UpsideDown::Scores &s) {
    KP_LOGI("video: lost lock (upside down: the signal scores %.2f the other way up, %.2f the way it was acquired), "
            "re-acquiring",
            s.other, s.own);
    restart_acquisition();
  }

  // The signal may be anywhere now, in time and in its subcarrier's phase: no line is combed with one from before, the
  // colour's reference looks for it, and a vertical sync under way was cut.
  void signal_moved() {
    stream_epoch++;
    burst.moved();
    vert.reset();
  }

  // ... and so its lines and fields may be anywhere: the count of lines is lost.
  void place_lost() {
    signal_moved();
    if (faint()) rhythm.doubt();
    else rhythm.forget();
    clock.restart();
  }

  // The samples do not go on from the last one: whatever was under way in them is cut.
  void pulses_cut() {
    low = longrun = false;
    strays.cut();
    pending_start.reset();  // (the line after it, which was to say whether the field begins there, is lost)
    vert.cut();
  }

  // The lock is lost: the signal is acquired again.
  void restart_acquisition() {
    losses++;
    acquiring = true;
    signal_moved();
    acq_n = 0;
    flip.restart();
    lines = lines_locked = 0;
    cur_field = -1;
    out.restart();
    recent_n = recent_locked = recent_pos = 0;
    line_start = -1;
    levels.restart();
    drawn.restart();
    clock = LineClock(fs);
    pending_start.reset();
    rhythm.reset();
    strays.clear();
    hold.restart();
    noise.restart();
    snr_now = 0;
  }

  // acquisition: pick polarity + levels + line period from a 60 ms buffer
  void acquire() {
    const std::optional<PulseLock> p = acquire_by_pulses(acq, acq_n, fs, o.force_invert, o.std_force, std_);
    if (p) {  // (whatever the score)
      if (p->std != std_) set_std(*p->std);
      T = p->T;
    }
    if (p && p->by.score > 0.3f) {
      const LevelPair lv = p->by.levels;
      levels.acquired(p->sign, lv.tip, lv.blank);
      acquiring = false;
      line_start = -1;
      acquisitions++;
      // the transmitter's line period is what it was before, and known better than from this buffer
      const std::optional<double> known = o.hold ? hold.period() : std::nullopt;
      if (known && std::fabs(T - *known) < 0.25) T = *known;
      else hold.forget_period();
      KP_LOGI("video: acquired, sync %s end, tip %.2f blank %.2f MHz, line %.3f us -> %s, score %.2f",
              p->sign > 0 ? "low" : "high", lv.tip, lv.blank, T / fs * 1e6, std_->name, p->by.score);
    }
    // fpvDROID: a signal too weak for the above is acquired by the fold of its lines (acquire.h)
    if (acquiring && o.hold)
      if (const std::optional<FoldLock> got = acquire_by_fold(acq, acq_n, fs, levels.sign, o.std_force, std_, hold.period()))
        acquired_by_fold(*got);
    if (acquiring) {
      acq_mean = stretch_mean(acq, acq_n);
      acq_missed++;
      KP_LOGD("video acq: nothing found; the stretch's mean %+.2f MHz", acq_mean);
    }
    acq_n = 0;
  }

  // ... and the fold holds its grid from the first line on.
  void acquired_by_fold(const FoldLock &got) {
    if (got.std != std_) set_std(*got.std);
    T = got.T;
    levels.set(got.tip, got.blank);  // (measured levels: none of the histogram's after this)
    acquiring = false;
    acquisitions++;
    // sample j of the buffer is sample n - 1 - acq_n + j of the signal; an hsync is found a little before where
    // the fold has its edge (LineHold::ref)
    line_start = static_cast<double>(n - 1 - acq_n) + got.edge - hold.ref();
    hold.acquired();
    KP_LOGI("video: acquired by the fold of the lines (%d of %d parts), tip %.2f blank %.2f MHz, line %.4f us -> %s",
            got.parts, kAcqParts, levels.tip, levels.blank, T / fs * 1e6, std_->name);
  }

  // Which line of the field's picture the line in hand is, and whether that is one of them.
  int64_t picture_line() const { return line_idx - field_line0 - std_->window.first_line; }
  bool in_picture(int64_t k) const { return k >= 0 && k < std_->window.lines; }
  // Row k of the picture is drawn: but for the last ones, which are black in the frame. (So are the first, but what runs
  // on from row to row comes down through them.)
  bool to_draw(int64_t k) const { return k >= 0 && k < std_->window.lit_to; }

  // A line has ended (ls: its start; locked: its hsync was found; own: the levels of its sync, where they are not
  // the kept ones). It is measured, then its burst, and it is drawn: through the notch chain, or with the comb filter
  // through the whole-line separator.
  void render_line(double ls, bool locked, const std::optional<LevelPair> &own) {
    if (cur_field < 0) return;
    LineInfo l;
    l.ls = ls;
    l.k = picture_line();
    l.field = cur_field;
    const bool picture = in_picture(l.k);
    if (picture) measure_line(l, own.value_or(LevelPair{levels.tip, levels.blank}), locked);
    // A clean signal's line that ends without an hsync is one that interference has torn. (Not where the levels have jumped,
    // the line's own being known; nor the picture's last, which may end at an equalising pulse.)
    const bool torn_line = !locked && !own && clean() && l.k < std_->window.lines - 1;
    if (comb) comb_line(l, picture, torn_line);
    else if (picture) notch_line(l, torn_line);
  }

  // ... a picture line, for the levels it is drawn against (its sync's, lv, or a noisy signal's), for Hold torn lines
  // and for Auto levels.
  void measure_line(LineInfo &l, LevelPair lv, bool locked) {
    if (sync_read) drawn.line(*sync_read, levels.sign, lv, hold.holding(), snr_now);
    if (drawn.in_use()) lv = drawn.levels();
    l.scale = {levels.sign, lv.blank, std_->white * (lv.blank - lv.tip)};
    // (torn by the sync levels, also where the line is drawn against others. Those are no better at it: the same by a
    // clean replay with fades and noise added, and in field fades more rows held in some frames and fewer in others,
    // where rows of noise and slipped pieces of the picture were shown that the shrunken sync levels had held.)
    if (pic.hold_torn) torn.line(l.k, R, l.ls, T, levels.sign, {levels.tip, levels.blank});
    pic_levels.line(R, l.ls, l.scale, locked, clean());
  }

  // ... through the notch chain: its burst out of the colour ring, and the line into its row (line_draw.h).
  void notch_line(LineInfo &l, bool torn_line) {
    l.colour = colour(filt.burst(R, l.ls), torn_line);
    if (!to_draw(l.k)) return;
    drawer.draw(row_to_draw(l.k), R, l, filt.cdel(), pic_levels.drawn());
    row_drawn(l.k);
  }

  // ... through the whole-line separator (line_separator.h): the line onto the pixel grid, and its burst from
  // there. Then the line it is combed with above it is drawn (the line before it, NTSC; two before it, PAL), now
  // that this one is in. (picture: the line is one of the picture's. The separator is told of the others too: the
  // lines after the picture's last bring its last rows.)
  void comb_line(const LineInfo &l, bool picture, bool torn_line) {
    const LineSeparator::Place at{l.field, l.k, stream_epoch, fields_seen};
    if (picture) sep->refer(colour(sep->take(R, l.ls, at, l.scale), torn_line));
    else sep->pass(at);
    const int64_t above = l.k - sep->lag();
    if (!to_draw(above)) return;
    if (was_lost(sep->lag())) sep->lost_row(l.field, above);
    else if (sep->draw(row_to_draw(above), pic_levels.drawn())) row_drawn(above);
  }

  // Is the signal a clean one, by the last lines' sync? (Without the hold its snr is not measured: it counts as clean.)
  bool clean() const { return !hold.holding() && (!o.hold || snr_now >= PictureLevels::kLearnSnr); }

  // What the burst lock makes of a line's burst (b; none: it was not there to measure): whether the line is in
  // colour, and the reference its colour is drawn against.
  // A torn line is grey: its noise stays out of the reference, and no line is combed with it. (In colour, with a line in
  // 30 torn, it left the other rows of a clean picture 3.7 levels off, for 2.4 in NTSC and 1.9 in PAL:
  // torn_lines_tests.cpp.) A noisy signal's line has its colour whether its hsync was found or not: the grid has its
  // start all the same.
  LineColour colour(const std::optional<Burst> &b, bool torn_line) {
    if (!b || !o.colour || torn_line) return {};
    LineColour c = burst.line(*b, line_idx, levels.blank - levels.tip);
    if (!pic.noise_filter) c.noise.filter = 0;
    return c;
  }

  // Row k of the field being drawn, as pixels. Held (Hold torn lines has it so: torn_lines.h), the line is drawn beside
  // the picture all the same, for what the drawers carry on from one row into the next (DrawnRow).
  uint32_t *row_to_draw(int64_t k) {
    return out.row(k, pic.hold_torn && torn.hold_row(cur_field, k, comb ? sep->lag() : 0));
  }

  // Row k of the field has been drawn: the newest sample it was drawn from is the newest taken, that far before the
  // end of the block in hand.
  void row_drawn(int64_t k) { out.drawn(k, blk_t > 0 ? blk_t - static_cast<double>(blk_end - n) / fs : 0, pic); }

  // The line in hand is closed, and the next begins at next_start. moved: its sync was at other levels than the
  // kept ones (end_line).
  void close_line(double next_start, bool moved) {
    // A line whose levels have moved was low against a threshold that was no longer right: it starts no field.
    // Nor does the line before the first of them, the one the signal dropped in, low from there to its end (the
    // picture's black under the old threshold). So a field start waits for the line after it, in a vertical sync
    // another of its lines, and while lines say the levels have moved: when they have (end_line), it is dropped.
    const bool vs = line_low > 0.5 * T;
    if (o.hold) {  // the vertical sync by what its half lines are, which shows in noise
      // (not in a dropout: its half lines are noise, and the fields go by their rhythm, where there is one to go
      // by: the flywheel's, with a field in hand. Cut, it also calls none of the dropout's lines one of broad
      // pulses (broad, below), so all of them go into the fold: left running on the noise it kept some out, and
      // after a gap the lines and the fields were right a little less of the time.)
      if (hold.coasting() && rhythm.knows(cur_field)) {
        vert.cut();
      } else {
        std::optional<FieldStart> s =
            vert.line(sync_now(), line_start, T, fs, levels.sign, {levels.tip, levels.blank}, line_idx);
        if (!s) s = start_by_fields();
        if (s) found_start(*s, StartBy::halves);
      }
    }
    if (hold.holding()) {
      pending_start.reset();  // (a run under the threshold says nothing in such noise)
    } else if (!moved) {
      if (pending_start) {
        found_start(*std::exchange(pending_start, std::nullopt), StartBy::run);
      } else if (vs && !prev_line_vsync && line_has_longrun) {
        // field start: phase of the broad-pulse start inside this line
        double ph = (static_cast<double>(line_longrun_start) - line_start) / T;
        ph -= std::floor(ph + 0.25);  // -> [-0.25, 0.75)
        pending_start = FieldStart{std::fabs(ph) < 0.25 ? 0 : 1, line_idx};
      }
    }
    if (!pending_start) coast_field();  // (no vertical sync waited on)
    if (o.hold) next_start = held_line(next_start, vs || vert.broad());
    next_line(next_start, vs);
  }

  // Where the fields before say that the last field began (VertSync::best), when it is time to ask. While that is not
  // known, or in doubt since the signal moved, every few lines: a picture is waiting for it, or out of its place. Else
  // once a field, ahead of its first line of picture, whether it began where it should have. (Not in a dropout, where
  // there is nothing to find; nor with fields that do not come as the standard's, whose fold blurs; nor without the
  // flywheel: a field then begins by its own vertical sync alone.)
  std::optional<FieldStart> start_by_fields() const {
    constexpr int kAskLines = 8;
    if (!o.flywheel || rhythm.own() || hold.coasting()) return std::nullopt;
    const bool sure = rhythm.sure(cur_field);
    if (sure ? line_idx - field_line0 != kAskLines : line_idx % kAskLines != 0) return std::nullopt;
    return vert.best(sure ? std::optional(FieldStart{cur_field, field_line0}) : std::nullopt, line_idx);
  }

  // The flywheel: no vertical sync where the field in hand should end (with a weak signal a vertical sync is known
  // VertSync::kWait lines later), so the next field begins where the fields' rhythm has it due.
  void coast_field() {
    if (const std::optional<FieldStart> due =
            rhythm.overdue({cur_field, field_line0}, line_idx - (hold.holding() ? VertSync::kWait : 0))) {
      fields_coasted++;
      start_field(*due);
    }
  }

  // The next line begins, at next_start. vs: the one that has ended was low for more than half of it (a vertical
  // sync's).
  void next_line(double next_start, bool vs) {
    prev_line_vsync = vs;
    line_idx++;
    line_low = 0;
    line_has_longrun = false;
    line_start = next_start;
    lost_before <<= 1;  // (a lost line says so itself: lost_line)
    refresh_switches();
  }

  // A field start has been found, by the broad pulses' run under the threshold (close_line) or by what the half
  // lines are (vert_sync.h): the field begins there, or with the flywheel where the fields' rhythm says it is due
  // (the start is put right), or the start is passed over (field_rhythm.h: found, seen). Without the flywheel a
  // field begins wherever either way finds one, once.
  enum class StartBy { run, halves };
  void found_start(FieldStart s, StartBy by) {
    const FieldStart in_hand{cur_field, field_line0};
    std::optional<FieldStart> at = s;
    if (o.flywheel) {
      at = by == StartBy::run ? rhythm.found(in_hand, s, std_->field_lines) : rhythm.seen(in_hand, s, std_->field_lines, signal());
    } else if (by == StartBy::halves && in_hand == s) {
      return;  // (the run has begun it already)
    }
    if (!at) return;
    if (*at != s) starts_put_right++;
    start_field(*at);
  }

  // How clean the sync is (DecoderStats::sync_snr): its depth over the noise on its tip and porch (sync_noise.h); 0
  // while that is not known. (settled: the levels are measured ones, on locked lines or in the fold, not the
  // histogram's)
  float sync_snr() const { return !acquiring && levels.settled() ? noise.snr(levels.blank - levels.tip) : 0; }

  // The line in hand has ended, and the next begins at `next` (DecoderOpts::hold): how noisy its sync is, and the
  // line into the fold, which steers when the signal is weak (line_hold.h). Returns where the next line begins.
  double held_line(double next, bool broad) {
    const SyncSamples s = sync_now();
    if (sync_read) {
      noise.line(*sync_read);
      const float depth = levels.blank - levels.tip;
      if (noise.round()) {
        if (const float snr = noise.snr(depth); snr > 0) {
          burst.sync_snr(snr);  // (colour goes by it ...
          sep->sync_snr(snr);   // ... and how much fine detail the whole-line separator keeps)
        }
        snr_now = noise.snr(depth, SyncNoise::kEvery);
      }
      // (lines >= 128: the first 64 lines after an acquisition count as found before they are)
      if (hold.clean() && lines >= 128 && depth > 0.2f) depth_ref += (depth_ref > 0 ? 1.f / 16 : 1.f) * (depth - depth_ref);
    }
    const LineHold::Verdict v = hold.line(s, {line_start, next, line_idx, line_in_field(), lines, broad, T, levels.sign,
                                              {levels.tip, levels.blank}, snr_now});
    T = v.T;
    if (v.levels) levels.set(v.levels->tip, v.levels->blank);
    if (v.rephased) {  // the signal had moved, and the grid is on it again
      rephases++;
      signal_moved();
      rhythm.doubt();
    }
    return v.next;
  }

  // A field begins, at line s.line (the first of its vertical sync): the one before it is done. (Or it is the one in
  // hand, moved before it had a line of picture: that is no picture of its own.)
  void start_field(FieldStart s) {
    if (cur_field >= 0 && picture_line() < 0) out.discard();
    out.begin(s.kind, pic);
    cur_field = s.kind;
    field_line0 = s.line;
    fields_seen++;
    torn.begin_field();
    drawn.begin_field();
  }

  // An hsync-width pulse has ended: it began at edge and was len samples long.
  void on_hsync(double edge, double len) {
    if (line_start < 0) {
      line_start = edge;
      return;
    }
    const double pred = line_start + T;
    // fpvDROID: a pulse that begins inside a hole's lost samples or soon after (lost()) is in samples the filters have
    // not settled on: it moves nothing, and the line ends on the grid once it is overdue.
    if (in_hole(edge, edge + len)) return;
    const LineHold::Pulses say = hold.pulses();
    const bool held = say == LineHold::Pulses::counted;
    // (Its own levels: off the comb filter's ring alone, and not across a hole. Nor held: the pulse steers nothing then,
    // it only counts, and in a faint signal the reading put late ones later still, out of the window: too few counted
    // for the hold to end.)
    const bool own = comb && !held && !in_hole(line_start, edge);
    const double at = clock.began(edge, len, pred, own ? &R : nullptr, levels, line_start);
    // How far from where it was due a pulse may begin and still be the line's hsync: the line PLL's own window, or
    // less where the hold says so (LineHold::pulses).
    //  - Held by the fold, a pulse where the grid has the hsync counts as that line's, and steers nothing. One
    //    further off is a stray like any other.
    //  - Guarded: in a signal with noise in it, one where more than a few lines in 64 miss their hsync, a pulse far
    //    from the grid is no hsync while the fold shows the hsync where the grid is: such pulses threw the grid
    //    about, and the line period with it. A signal that has really moved brings them in a row, a line apart: the
    //    third of such a run is followed as ever (the grid a few us off after a vertical interval's pulses pulled it:
    //    left to the sixth, a re-phase, the fields' rhythm went with it), and six further off re-phase. A clean signal
    //    that steps is followed in a few lines (LineClock::follow).
    const double window = held ? LineHold::kTightUs * 1e-6 * fs
                               : say == LineHold::Pulses::guarded && !strays.third(edge, T) ? LineHold::kNearUs * 1e-6 * fs : 0.08 * T;
    if (std::fabs(at - pred) <= window) {
      double ns = pred;
      if (!held) {
        const LineClock::Step step = clock.follow(at, pred, len, T, hold.trust());
        ns = step.start;
        T = step.T;
      }
      strays.clear();
      end_line(ns, true);
      return;
    }
    // an hsync-width pulse off the grid: noise, an equalising pulse, or the picture has jumped
    if (strays.stray(edge, T, hold.holding() && hold.period())) rephase(edge);
  }

  // The signal has jumped, and its lines begin at `edge` now: the line grid goes there.
  void rephase(double edge) {
    rephases++;
    place_lost();
    // In the log every time, with how far the grid moved (the shorter way round), because that says why. A
    // block of samples lost on the way here (the decode queue drops 4096 at a time, the stream a bank, which
    // is as many) moves it by that many samples less whole lines: -14.1 us for each at 20 MS/s NTSC, -12.8 us
    // PAL. A stream restart moves it by anything. A small move the late way (+) with nothing lost is hsyncs
    // that came later than their line.
    KP_LOGI("video: re-phased the line grid by %+.2f us at line %lld of the field, after %d lines without an hsync",
            std::remainder(edge - line_start, T) / fs * 1e6, line_in_field(), strays.lines_missed());
    line_start = edge;
    line_low = 0;
    line_has_longrun = false;
    strays.clear();
    hold.jumped();
  }
};

std::unique_ptr<AnalogDecoder> AnalogDecoder::make(FrameSink sink, PictureKeeper keep, const DecoderOpts &o,
                                                   const std::atomic<PictureOpts> &picture) {
  return std::make_unique<Decoder>(std::move(sink), std::move(keep), o, picture);
}

}  // namespace kp
