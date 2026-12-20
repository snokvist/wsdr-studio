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
#include "biquad.h"
#include "burst_lock.h"
#include "channel_filter.h"
#include "deinterlace.h"
#include "field_rhythm.h"
#include "filter_colour.h"
#include "line_draw.h"
#include "line_hold.h"
#include "line_separator.h"
#include "log.h"
#include "picture_filters.h"
#include "rings.h"
#include "sync_levels.h"
#include "sync_noise.h"
#include "torn_lines.h"
#include "vert_sync.h"

namespace kp {

// ---- the decoder: discriminator output (MHz) in, frames out ---------------------------------------------
// It finds the sync pulses (a line PLL that freewheels and re-phases, the field starts by the broad pulses' run),
// which is its own; for the rest it runs the modules: acquisition (acquire.h); the levels the pulses are found by
// (sync_levels.h); for a weak signal the fold of the lines that holds the grid (line_hold.h), its vertical sync
// (vert_sync.h) and how noisy its sync is (sync_noise.h); where a field begins when its vertical sync is not found
// (field_rhythm.h); the sync path, and the luma and colour paths a piece ahead of the pulse tracking into the sample
// rings (picture_filters.h, rings.h), and as each line ends, its burst (burst_lock.h), the line into a row
// (line_draw.h; with the comb filter: the whole-line separator in place of those paths, line_separator.h), unless
// the line is torn and its row held (torn_lines.h), and, as each field ends, the frame (deinterlace.h); with strips
// (PictureOpts::strips), the frame a strip at a time as the rows come in.
class Decoder {
public:
  // picture: the switches, which whoever owns the decoder may change at any time (FrontEnd::set_picture)
  Decoder(double fs, FrameSink sink, PictureKeeper keep, const DecoderOpts &o,
          const std::atomic<PictureOpts> &picture)
      : fs(fs), o(o), picture(picture), levels(fs, o.follow_levels), filter_colour(fs),
        drawer(o.width, fs, filter_colour), sep(fs, o.width, filter_colour), burst(o.hold), filt(fs, o.colour),
        snap(filt), flip(fs), out(o.width, o.fields, std::move(sink), std::move(keep)), torn(fs),
        spare_row(static_cast<size_t>(o.width)), hold(fs, o.coast ? o.coast_s : 0) {
    acq.resize(static_cast<size_t>(fs * kAcqS));
    set_std(o.std_force == 2 ? kPal : kNtsc);
    refresh_switches();
  }

  DecoderStats stats() const {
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
    if (!acquiring && line_start >= 0) {
      s.grid = line_start;
      s.field = cur_field;
      if (cur_field >= 0) s.field0 = line_start - static_cast<double>(line_idx - field_line0) * T;
    }
    return s;
  }

  // There is a line grid to run on over samples lost (lost()): not while acquiring.
  bool has_grid() const { return !acquiring; }
  // The sync as the front end's channel filter steers by it (channel_filter.h).
  ChannelFilter::Sync sync() const {
    return {acquiring, sync_snr(), levels.tip, levels.blank, depth_ref, levels.sign, acq_missed, acq_mean};
  }
  // ... and that filter as the samples about to come went through it (FrontEnd::decode, ahead of each block): what
  // it took of the colour is given back, unless that is switched off (DecoderOpts::filter_colour).
  void filtered_by(ChannelFilter::Shape f) { filter_colour.set_filter(o.filter_colour ? f : ChannelFilter::Shape{}); }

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
  // t_end: when the block's last sample was taken (steady clock, s; 0: not known), for the frames' LineTimes.
  void push_block(const float *d, size_t cnt, double t_end) {
    blk_end = n + cnt;
    blk_t = t_end;
    float mb[kPiece];  // the sync path
    while (cnt > 0) {
      const size_t pn = std::min(cnt, kPiece);
      piece_d = d;
      piece_n0 = n;
      snap = filt;
      snap_at = n;
      piece_rings = rings_due(pn);
      if (pic.hold_torn) torn.keep(n, d, pn);
      filt.run(R, d, pn, mb, comb, piece_rings);
      if (o.hold && piece_rings) sync_ring.put(n, mb, pn);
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

  // fpvDROID: cnt samples of the stream were lost before the next block (FrontEnd::lost). The tracking moves on past
  // them: the line in hand and every line after it that ends inside them end on the grid, at its period, as lost
  // lines (lost_line), and the fields begin by their rhythm; so do the lines the hole cuts into, as they end. The
  // rings keep nothing of the hole (its places in them are left as they were: only lost lines would read them). While
  // acquiring there is no grid to keep: the stream is taken joined over the hole, as it comes.
  void lost(uint64_t cnt) {
    if (cnt == 0) return;
    stream_epoch++;  // (no line is combed with one on the other side of the hole)
    if (acquiring) return;
    const uint64_t end = n + cnt;
    const double settle = kSettleUs * 1e-6 * fs;
    if (static_cast<double>(n) - settle >= lost_to) lost_from = static_cast<double>(n) - settle;  // (else one with the last)
    lost_to = static_cast<double>(end) + settle;
    R.n = n;  // (the samples before the hole are all there for a line that ends before it, its hsync cut by the hole)
    low = longrun = false;  // (a pulse under way is cut)
    stray_run = 0;
    last_stray = -1;
    pending_start.reset();  // (the line after it, which was to say whether the field begins there, is lost)
    vert.reset();
    while (!acquiring && line_start >= 0 && line_start + T <= static_cast<double>(end)) end_line(line_start + T, false);
    filt.skip(end - R.w);
    n = R.n = R.w = end;
  }

private:
  double fs;
  DecoderOpts o;
  const std::atomic<PictureOpts> &picture;
  PictureOpts pic;  // ... as of the start of the line being received (refresh_switches)
  const VideoStd *std_ = &kNtsc;
  SyncLevels levels;  // the polarity, the sync tip and blanking levels, the threshold the pulses are found by
  uint64_t n = 0;     // samples taken (the pulse tracking's count)
  // push_block: the piece in hand (piece_n0: n at its first sample), as many samples as the filters take at a time.
  // The filters write the rings a piece ahead of what is read.
  static constexpr size_t kPiece = PictureFilters::kPiece;
  static_assert(SampleRings::kSize >= SampleRings::kLook + 1 + kPiece);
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
  LineSeparator sep;
  bool comb = false;          // the lines go through it (refresh_switches)
  uint64_t stream_epoch = 0;  // bumped where the sample stream may have jumped: lines across it don't comb
  BurstLock burst;  // fpvDROID: colour. The reference the lines' bursts give (PAL: and each line's V switch)
  PictureFilters filt;  // the sync path and the notch chain (the luma and colour paths), a piece ahead
  PictureFilters snap;  // ... as they were at sample snap_at of the piece in hand (filters_change)
  uint64_t snap_at = 0;
  bool low = false, longrun = false;
  uint64_t low_start = 0;
  static constexpr double kHsMinUs = 3.0, kHsMaxUs = 6.5;  // an hsync: a pulse this long (4.7 us nominal)
  double hs_len = 0;  // how long hsyncs have been lately, in samples (on_hsync)
  double T = 0, line_start = -1;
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
  // Hold torn lines (PictureOpts::hold_torn): which lines are torn and which rows are held for it (torn_lines.h),
  // and the row a held one is drawn into in place of its own (row_to_draw)
  TornLines torn;
  std::vector<uint32_t> spare_row;
  // fpvDROID: re-phase instead of re-acquire. After a jump in the signal (stream restart, a dropped bank)
  // the hsyncs keep coming, one line apart, but outside the PLL's window. A run of them on a steady grid
  // while the PLL freewheels moves the line grid onto them within a few lines.
  int miss_run = 0, stray_run = 0;
  double last_stray = -1;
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
  // (next_line), for the rows that are drawn after them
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
      miss_run++;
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
    LineLevels sync;
    if (!hold.holding()) {  // (held by the fold, the levels are the fold's)
      const float was = levels.tip;
      sync = levels.look(R, ls);
      if (sync.jumped) {
        KP_LOGD("video: the levels moved by %+.2f MHz, to tip %.2f blank %.2f, at line %lld of the field",
                levels.tip - was, levels.tip, levels.blank, line_in_field());
        pending_start.reset();  // the field start that waits (close_line) was the signal dropping
      }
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
      l.ls = line_start, l.k = line_idx - field_line0 - std_->window.first_line, l.field = cur_field;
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

  // How many of the next samples (sync-path values m[0..cnt)) track() would do nothing with: locked on (not
  // acquiring, the levels settled), between pulses, still above the threshold, and the line not yet overdue.
  // They are passed over here, n moved on past them; the first that would do something is left to track().
  // ~90 % of the samples, looked at eight at a time (a vector compare), where track() takes each on its own.
  size_t quiet_run(const float *m, size_t cnt) {
    if (acquiring || !levels.settled() || low) return 0;
    const uint64_t od = overdue_at();
    if (od < n) return 0;  // the next sample is overdue
    if (od - n < cnt) cnt = static_cast<size_t>(od - n) + 1;  // samples up to and including od are not
    const float s = levels.sign, t = levels.thr;
    size_t j = 0;
    for (; j + 8 <= cnt; j += 8) {
      bool hit = false;
      for (int q = 0; q < 8; q++) hit |= s * m[j + q] < t;
      if (hit) break;
    }
    while (j < cnt && !(s * m[j] < t)) j++;
    n += j;
    return j;
  }

  // Do the next pn samples go into the rings (the sample rings, and the sync path's)? Not while acquiring: no line
  // reads them then, and a line of the signal once acquired reads no further back than the rings keep, kLook + 1
  // samples (the sync path's ring: as many). acquire() runs at a sample known ahead, the one after its stretch is
  // full, so only the last kLook + 1 samples before that one have to be there.
  static_assert(SyncRing::kMask == SampleRings::kLook);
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
    filters_change([&] { filt.set_std(s); });
    sep.set_std(s);
    stream_epoch++;
    drawer.set_std(s);
    burst.set_std(&s == &kPal);
    filter_colour.set_std(s);
  }

  // The picture switches as they now stand, for the line that begins.
  void refresh_switches() {
    const bool held_before = pic.hold_torn;
    pic = picture.load(std::memory_order_relaxed);
    if (pic.hold_torn != held_before) torn.forget();  // (what it kept until now is not the picture's that comes)
    if (comb == pic.comb) return;
    // The whole-line separator comes on or goes off. The rings hold another kind of sample from here on
    // (filters_change), which no line across the change may be drawn from; and the lines the separator was holding
    // back (it draws each a line or two late) are not drawn: their rows keep what the frame before had.
    filters_change([&] { comb = pic.comb; });
    stream_epoch++;
    sep.forget();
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

  // The lock is lost: the signal is acquired again.
  void restart_acquisition() {
    losses++;
    acquiring = true;
    acq_n = 0;
    flip.restart();
    lines = lines_locked = 0;
    cur_field = -1;
    out.restart();
    recent_n = recent_locked = recent_pos = 0;
    line_start = -1;
    levels.restart();
    pending_start.reset();
    rhythm.reset();
    miss_run = stray_run = 0;
    last_stray = -1;
    hs_len = 0;
    stream_epoch++;
    hold.restart();
    vert.reset();
    noise.restart();
    snr_now = 0;
  }

  // acquisition: pick polarity + levels + line period from a 60 ms buffer
  void acquire() {
    float best = 0, bs = 0;
    LevelPair bl{};
    for (float sgn : {+1.f, -1.f}) {
      if (o.force_invert && sgn > 0) continue;
      const std::optional<PulseScore> ps = score_pulses(acq, acq_n, fs, sgn);
      if (!ps) continue;
      KP_LOGD("video acq: sign %+.0f tip %.2f blank %.2f, %zu pulses, score %.2f", sgn, ps->levels.tip,
              ps->levels.blank, ps->pulses, ps->score);
      if (ps->score > best) {  // (so some pulses came a line apart: there is a period)
        best = ps->score;
        bs = sgn;
        bl = ps->levels;
        const double Tus = ps->T_us;
        if (!o.std_force) {
          const VideoStd &s = std::fabs(Tus - kNtsc.T_us) < std::fabs(Tus - kPal.T_us) ? kNtsc : kPal;
          if (&s != std_) set_std(s);
        }
        T = Tus * 1e-6 * fs;
      }
    }
    if (best > 0.3f) {
      levels.acquired(bs, bl.tip, bl.blank);
      acquiring = false;
      line_start = -1;
      acquisitions++;
      // the transmitter's line period is what it was before, and known far better than from this buffer's median
      const std::optional<double> known = o.hold ? hold.period() : std::nullopt;
      if (known && std::fabs(T - *known) < 0.25) T = *known;
      else hold.forget_period();
      KP_LOGI("video: acquired, sync %s end, tip %.2f blank %.2f MHz, line %.3f us -> %s, score %.2f",
              bs > 0 ? "low" : "high", bl.tip, bl.blank, T / fs * 1e6, std_->name, best);
    }
    // fpvDROID: a signal too weak for the above is acquired by the fold of its lines (acquire.h)
    if (acquiring && o.hold)
      if (const std::optional<FoldLock> got = acquire_by_fold(acq, acq_n, fs, levels.sign, o.std_force, std_, hold.period()))
        acquired_by_fold(*got);
    if (acquiring) {
      double sum = 0;  // (every fourth sample: the sync path is a 1 MHz low-pass)
      size_t k = 0;
      for (size_t i = 0; i < acq_n; i += 4, k++) sum += acq[i];
      acq_mean = k ? static_cast<float>(sum / static_cast<double>(k)) : 0.f;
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

  bool in_picture(int64_t k) const { return k >= 0 && k < std_->window.lines; }

  // A line has ended (ls: its start; locked: its hsync was found; own: the levels of its sync, where they are not
  // the kept ones). Levels are measured on it, then its burst, and it is drawn: through the notch chain, or with
  // the comb filter through the whole-line separator.
  void render_line(double ls, bool locked, const std::optional<LevelPair> &own) {
    if (cur_field < 0) return;
    LineInfo l;
    l.ls = ls;
    l.k = line_idx - field_line0 - std_->window.first_line;
    l.field = cur_field;
    l.own = own;
    const bool picture = in_picture(l.k);
    if (picture && locked && !own && !hold.holding()) levels.measure(R, ls);
    if (picture && pic.hold_torn) torn.line(l.k, ls, T, levels.sign, {levels.tip, levels.blank});
    if (comb) comb_line(l, picture, locked);
    else if (picture) notch_line(l, locked);
  }

  // ... through the notch chain: its burst out of the colour ring, and the line into its row (line_draw.h). PAL-D
  // means each line's colour with the line drawn before it: the first after lost ones is drawn beside the picture, to
  // be that line for the next, and its row keeps the picture before, as theirs do.
  void notch_line(LineInfo &l, bool locked) {
    l.colour = colour(filt.burst(R, l.ls), locked);
    const LevelPair lv = drawn_against(l);
    const bool beside = std_ == &kPal && was_lost(1);
    drawer.draw(beside ? spare_row.data() : row_to_draw(l.k), R, l, DrawParams{levels.sign, lv.tip, lv.blank, filt.cdel()});
    if (!beside) row_drawn(l.k);
  }

  // ... through the whole-line separator (line_separator.h): the line onto the pixel grid, and its burst from
  // there. Then the line it is combed with above it is drawn (the line before it, NTSC; two before it, PAL), now
  // that this one is in. (picture: the line is one of the picture's. The separator is told of the others too: the
  // lines after the picture's last bring its last rows.)
  void comb_line(const LineInfo &l, bool picture, bool locked) {
    const LineSeparator::Place at{l.field, l.k, stream_epoch};
    if (picture) sep.refer(colour(sep.take(R, l.ls, at, levels.sign, drawn_against(l)), locked));
    else sep.pass(at);
    const int64_t above = l.k - sep.lag();
    if (!in_picture(above)) return;
    if (was_lost(sep.lag())) sep.lost_row(l.field, above);
    else if (sep.draw(row_to_draw(above))) row_drawn(above);
  }

  // What the burst lock makes of a line's burst (b; none: it was not there to measure): whether the line is in
  // colour, and the reference its colour is drawn against.
  LineColour colour(const std::optional<Burst> &b, bool locked) {
    // (in colour: a line whose hsync was found, or one the hold has the start of, for a noisy signal's colour)
    const bool wanted = o.colour && (locked || (hold.holding() && burst.averaging()));
    LineColour c;
    c.on = wanted && b && burst.line(*b, line_idx, levels.blank - levels.tip, c.v_switched);
    c.phase = burst.phase();
    c.size = burst.size();
    if (c.on) c.calm = burst.calm();
    return c;
  }

  // The levels a line is drawn against: its own, where its sync was at other levels than the kept ones.
  LevelPair drawn_against(const LineInfo &l) const { return l.own.value_or(LevelPair{levels.tip, levels.blank}); }

  // Row k of the field being drawn, as pixels; or, where the row is held (Hold torn lines, torn_lines.h), a spare
  // row in its place: the field's own row keeps what the frame before had. The line is drawn all the same, for what
  // the drawers carry on from one row into the next (PAL's mean with the line before, a noisy signal's calm colour).
  uint32_t *row_to_draw(int64_t k) {
    const bool held = pic.hold_torn && torn.hold_row(cur_field, k, comb ? sep.lag() : 0);
    return held ? spare_row.data() : out.row(k);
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
      // by: the flywheel's, with a field in hand. Reset, it also calls none of the dropout's lines one of broad
      // pulses (broad, below), so all of them go into the fold: left running on the noise it kept some out, and
      // after a gap the lines and the fields were right a little less of the time.)
      if (hold.coasting() && rhythm.knows(cur_field)) {
        vert.reset();
      } else if (const std::optional<FieldStart> s = vert.line(sync_now(), line_start, T, fs, levels.sign,
                                                               {levels.tip, levels.blank}, std_ == &kPal, line_idx)) {
        found_start(*s, StartBy::halves);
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
    if (noise.line(s, line_start, fs, std_->fsc)) {
      const float depth = levels.blank - levels.tip;
      if (noise.round()) {
        if (const float snr = noise.snr(depth); snr > 0) {
          burst.sync_snr(snr);  // (colour goes by it ...
          sep.sync_snr(snr);    // ... and how much fine detail the whole-line separator keeps)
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
      stream_epoch++;
      rhythm.doubt();
      vert.reset();
    }
    return v.next;
  }

  // A field begins, at line s.line (the first of its vertical sync): the one before it is done.
  void start_field(FieldStart s) {
    out.begin(s.kind, pic);
    cur_field = s.kind;
    field_line0 = s.line;
    fields_seen++;
    torn.begin_field();
  }

  // Is a pulse that begins at edge the third or later of a run of strays a line apart?
  bool in_a_run(double edge) const {
    return stray_run >= 2 && last_stray >= 0 && std::fabs(edge - last_stray - T) < 0.03 * T;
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
    // Where the hsync began. A dip in the signal just ahead of the pulse (a click, the black edge of an OSD
    // character at the end of the picture) runs into it, and the pulse seems to begin early; one inside it
    // splits it, and the part that is left begins late. The pulse's end is then still right, and where the hsync
    // began follows from that and from how long hsyncs are (hs_len); with a dip behind the pulse it is the other
    // way round. So when the pulse is not as long as hsyncs are (by more than 0.1 us: they vary by a sample), of
    // the two, its own beginning and its end less hs_len, the one nearer to where the hsync was due is taken.
    // (Taken by its beginning alone, a pulse that began 0.85 us early moved the grid 0.5 us at once, 7 pixels,
    // for the lines after it to pull back.)
    const double by_end = edge + len - hs_len;
    const bool odd = hs_len > 0 && std::fabs(len - hs_len) > 0.1e-6 * fs;
    const double at = odd && std::fabs(by_end - pred) < std::fabs(edge - pred) ? by_end : edge;
    // How far from where it was due a pulse may begin and still be the line's hsync: the line PLL's own window, or
    // less where the hold says so (LineHold::pulses).
    //  - Held by the fold, a pulse where the grid has the hsync counts as that line's, and steers nothing. One
    //    further off is a stray like any other.
    //  - Guarded: in a signal with noise in it, one where more than a few lines in 64 miss their hsync, a pulse far
    //    from the grid is no hsync while the fold shows the hsync where the grid is: at six tenths of the way
    //    towards each such pulse the grid was thrown about, and the line period with it. A signal that has really
    //    moved brings them in a row, a line apart: the third of such a run is followed as ever (the grid a few us
    //    off after a vertical interval's pulses pulled it: left to the sixth, a re-phase, the fields' rhythm went
    //    with it), and six further off re-phase. A clean signal that steps is followed at once, as ever.
    const LineHold::Pulses say = hold.pulses();
    const bool held = say == LineHold::Pulses::counted;
    const double window = held ? LineHold::kTightUs * 1e-6 * fs
                               : say == LineHold::Pulses::guarded && !in_a_run(edge) ? LineHold::kNearUs * 1e-6 * fs : 0.08 * T;
    if (std::fabs(at - pred) <= window) {
      double ns = pred;
      if (!held) {
        // hs_len follows the pulses a sixteenth of a sample at a time, whatever their length: one that something
        // ran into does not move it
        hs_len = hs_len > 0 ? hs_len + std::clamp(len - hs_len, -1.0, 1.0) * (1.0 / 16) : len;
        ns = 0.6 * at + 0.4 * pred;
        T = 0.995 * T + 0.005 * (ns - line_start);
      }
      miss_run = 0;
      stray_run = 0;
      end_line(ns, true);
      return;
    }
    // an hsync-width pulse off the grid: noise, an equalising pulse, or the picture has jumped
    if (last_stray >= 0 && std::fabs(edge - last_stray - T) < 0.03 * T) stray_run++;
    else stray_run = 1;
    last_stray = edge;
    if (stray_run >= 6 && miss_run >= 4) {
      rephases++;
      stream_epoch++;
      if (faint()) rhythm.doubt();
      else rhythm.forget();
      // In the log every time, with how far the grid moved (the shorter way round), because that says why. A
      // block of samples lost on the way here (the decode queue drops 4096 at a time, the stream a bank, which
      // is as many) moves it by that many samples less whole lines: -14.1 us for each at 20 MS/s NTSC, -12.8 us
      // PAL. A stream restart moves it by anything. A small move the late way (+) with nothing lost is hsyncs
      // that came later than their line.
      KP_LOGI("video: re-phased the line grid by %+.2f us at line %lld of the field, after %d lines without an hsync",
              std::remainder(edge - line_start, T) / fs * 1e6, line_in_field(), miss_run);
      line_start = edge;
      line_low = 0;
      line_has_longrun = false;
      stray_run = 0;
      miss_run = 0;
      hold.jumped();
      vert.reset();
    }
  }
};

// ---- front end: its two halves made, and decode()'s (demod()'s is in demod.cpp) --------------------------
FrontEnd::FrontEnd(double fs_in, double shift_hz, FrameSink sink, const DecoderOpts &o, const PictureOpts &p,
                   PictureKeeper keep)
    : _fs_in(fs_in), _fs_out(fs_in >= 40e6 ? fs_in / 2 : fs_in), _decimate(fs_in >= 40e6), _picture(p) {
  for (int i = 0; i < kHb; i++) {
    const int k = i - kHb / 2;
    const double w = 0.5 - 0.5 * std::cos(2 * M_PI * (i + 0.5) / kHb);
    _h[i] = k == 0 ? 0.5f : static_cast<float>(std::sin(M_PI * k / 2) / (M_PI * k) * w);
  }
  if (_decimate) {  // (a chunk's outputs, the halfband's reach or the channel filter's room, a pass's overrun)
    for (auto *v : {&_er, &_ei, &_cr, &_ci, &_yr, &_yi}) v->assign(kTab / 2 + 2 * kHb + 4 * kHbGroups, 0.f);
  } else {
    _wr.assign(kHb + kTab, 0.f);
    _wi.assign(kHb + kTab, 0.f);
  }
  _dec = new Decoder(_fs_out, std::move(sink), std::move(keep), o, _picture);
  // (the filter goes by the hold's measure of the sync's noise: without the hold there is none)
  if (o.channel_filter && o.hold) _chan = new ChannelFilter(_fs_out, fs_in, shift_hz, o.channel_filter_in);
  set_shift(shift_hz);
}

FrontEnd::~FrontEnd() {
  delete _chan;
  delete _dec;
}

DecoderStats FrontEnd::stats() const {
  DecoderStats s = _dec->stats();
  if (_chan) {
    s.filter_mhz = _chan->width();
    s.filter_centre = _chan->in_use().centre;
    s.filter_changes = _chan->changes();
  }
  return s;
}

void FrontEnd::decode(const std::vector<float> &d, double t_end) { decode(d, t_end, {}); }

void FrontEnd::decode(const std::vector<float> &d, double t_end, std::span<const Stretch> lost_in) {
  size_t at = 0;  // d decoded up to here
  const auto decode_to = [&](size_t to) {
    if (to <= at) return;
    // (the filter demod() has in use now: this block's, or with the two halves on two threads that of a block
    // a moment after it, which matters to a few lines' colour when the filter changes)
    if (_chan) _dec->filtered_by(_chan->in_use());
    _dec->push_block(d.data() + at, to - at, t_end != 0 ? t_end - static_cast<double>(d.size() - to) / _fs_out : 0);
    if (_chan) _chan->steer(_dec->sync(), static_cast<double>(to - at) / _fs_out);
    at = to;
  };
  // (While it acquires, the decoder has no grid to run on over a stretch and would join over it: taken as it comes,
  // what fills it keeps the stream's timing, which the acquisition goes by. With a bank in 37 holed, joined over
  // the holes a weak signal took a quarter of a second longer to acquire: kp_replay --holes on ant-155036.)
  const auto lose = [&](Stretch s) {
    const size_t from = std::max(s.from, at), to = std::min(s.to, d.size());  // (within d, after the one before)
    if (from >= to) return;
    decode_to(from);
    if (!_dec->has_grid()) return;  // (decoded with what comes after it)
    _dec->lost(to - from);
    at = to;
  };
  lose({0, std::exchange(_lost_ahead, 0)});
  for (const Stretch &s : lost_in) {
    lose(s);
    if (s.to > d.size()) _lost_ahead = s.to - d.size();
  }
  decode_to(d.size());
}

// At 40 MS/s output j's halfband window is the input's 2j - 22 to 2j (from where the stream's first window began, 0 or
// 1): a sample reaches from its own half place to kHb / 2 outputs after it. The channel filter's window is the
// kHistory outputs before each and the output itself, the discriminator's the one before.
FrontEnd::Stretch FrontEnd::reached(size_t from, size_t to) const {
  const size_t k = _decimate ? 2 : 1;
  return {from / k, (to + k - 1) / k + (_decimate ? kHb / 2 : 0) + (_chan ? ChannelFilter::kHistory : 0) + 1};
}

void FrontEnd::lost(uint64_t n) { _dec->lost(n); }

void FrontEnd::feed(const cf *xs, size_t n) {
  demod(xs, n, _dbuf);
  decode(_dbuf);
}

}  // namespace kp
