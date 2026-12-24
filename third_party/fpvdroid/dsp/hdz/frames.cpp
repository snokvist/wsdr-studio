// The frames in the front end's symbols (FrontEnd): where each begins, at its header or on schedule (start_frame), which
// headers are a frame's own (own_span), and the mode the frames go by, as the VTX's status packets name it
// (told_by_status) or its frames vote it in (mode_changed). What a symbol brings to the frame under way is
// frontend.cpp's (frame_symbol).
#include "frontend.h"

#include <algorithm>
#include <iterator>

namespace hdz {

namespace {

// `gap` symbols as frames of mode m: how many they are (to the nearest), and the symbols over, one for each long
// frame among them
struct Frames {
  int64_t n, longs;
};
constexpr Frames frames_in(const Mode &m, uint64_t gap) {
  const uint64_t cyc = uint64_t(m.cycle());
  const int64_t n = int64_t((gap * uint64_t(m.long_every) + cyc / 2) / cyc);
  return {n, int64_t(gap) - n * m.frame};
}
// Whether `gap` symbols are whole frames of mode m apart: m.frame each and a symbol more for about every
// m.long_every-th (now and then fewer: the VTX's frames keep its camera's time, which no fixed cycle matches, so this
// does not go by FrontEnd::cycle_) ...
constexpr bool whole_frames(const Mode &m, uint64_t gap) {
  const auto [n, longs] = frames_in(m, gap);
  return n >= 1 && longs >= 0 && longs <= n / m.long_every + 1;
}
// ... of any mode a front end of the band takes
bool whole_frames(uint64_t gap, Band band) {
  return std::any_of(std::begin(kModes), std::end(kModes),
                     [gap, band](const Mode *m) { return m->band == band && whole_frames(*m, gap); });
}
// Whether a header `gap` symbols after a frame's start is late against whole frames of mode m, by no more than a
// header can be seen late: past the most long frames' symbols they can have, its 13 symbols ending before the mode's
// first picture symbol (its run of the header's kind goes on to there; a fade took its first symbols)
constexpr bool late_header(const Mode &m, uint64_t gap) {
  const auto [n, longs] = frames_in(m, gap);
  const int64_t late = longs - (n / m.long_every + 1);
  return n >= 1 && late > 0 && late <= m.picture_from - 16;
}
static_assert(late_header(k540p90crop, 285 + 39) && !late_header(k540p90crop, 285 + 40) &&
                  late_header(k1080p30, 853 + 18) && !late_header(k1080p30, 853 + 19) &&
                  late_header(k720p60, 427 + 1) && !late_header(k720p60, 427 + 2),
              "late past a long frame by up to 39 symbols in 540p90 crop, 18 in 1080p30, 1 in 720p60");
constexpr int FLY_MAX = 30;               // frames (0.5 s) started on schedule without their header being seen

}  // namespace

// Begins the frame that starts 15 symbols before s, if one does: s ends its header (header_ends: SymbolKinds::tell), whose
// 13 symbols begin 3 after the frame, or no header shows and a frame is due there on schedule.
// A fade, or an input too strong, can take a header and leave the picture symbols after it. The frames come m.frame
// symbols apart and every m.long_every-th one more (m: the mode). cycle_ holds the places in that cycle the current
// frame can still have (a bit each; the long gap follows the last place): every header seen strikes those that do
// not fit the symbols since the last start. With one place left the next frame is started on schedule when its
// header does not show: for FLY_MAX frames in a row at most, and only while the last frame read said the mode
// (VtxMode::agreed).
//
// A header that ends a symbol after a frame was begun on schedule is that frame's: the frame stays where it began and
// goes on as one whose header was seen (read for its mode, given in strips, judged as those are at its end). MEASURED
// on rec-221735 (1080p30, 240 frames): the VTX's header comes a symbol late against its picture in the long frame of a
// cycle through stretches of frames (mode.h), and a long frame comes after three frames now and then, not four (3
// times), so with the cycle known such a frame is due while its header's run stands at 12: 38 frames as recorded. Begun
// there its picture is where the mode has it (the schedule keeps the pictures' time through such a stretch), but as a
// frame begun on schedule it came whole and never in strips, and was given up as noise wherever its symbols' error is
// over -18 dB: with noise added at 20 dB or less every one of them, a sixth of the recording's frames. The frame is not
// moved to the header: one whose header's first symbol noise took for a picture symbol ends a symbol late too, and is
// where the schedule has it. (Moved, the next frames' places taken from the longer gap, the recordings gave the same
// frames to within one in 6000.)
//
// A header late against the frames' rhythm, once that is known (rhythm_), is the header of the frame at the rhythm's
// place, which began neither at a header nor on schedule (late_header: its 13 symbols end before the mode's first
// picture symbol; it comes half a frame or more after the last start, past the frame's own span: own_span): it begins
// nothing, and is no sign that the frames moved. Missing samples bring them sooner (a lost bank by 5 symbols, and the
// window is moved), and no loss of whole banks that leaves the window on the symbols (in the wide band 55, 110, ...
// banks: 288, 576, ... symbols) puts them late against the rhythm in any mode. MEASURED on rec-134831 as recorded, on
// main 9fed9fc: two such headers 285 symbols apart, 11 and 10 late, were taken for moved frames (below), and the true
// headers of the next two frames, off that, began none: two whole frames. (On main 29a84cd the seventeen recordings
// never take two late headers for moved frames: the rule passes over 10 to 21 headers in each condition and changes
// no frame.)
void FrontEnd::start_frame(uint64_t s, bool header_ends) {
  const Mode &m = vtx_mode_.mode();
  const int le = m.long_every, cyc = m.cycle();
  // where the frame would start, and how long after the last one's start (0: there was none since the lock)
  const uint64_t start = s - 15, gap = have_start_ ? start - frame_start_ : 0;
  bool seen = header_ends && s >= 15;
  if (seen && have_start_ && gap < own_span()) {  // that frame's own
    if (gap == 1 && in_frame_ && frame_sched_) frame_sched_ = false, fly_ = 0;  // its own, a symbol late (above)
    return;
  }
  // A header where no frame can begin is noise's (a fade's end, samples that were zeros: kepyur MEASURED 125 such in 4 s
  // of a phone's recording, each a frame cut short and a frame of noise begun). Once the frames' rhythm is known
  // (rhythm_), such a header begins nothing, unless the header before it was such a one too and this one is whole
  // frames after that one: the frames have moved. Whole frames of any mode: a VTX set to another mode has its headers
  // off the old mode's rhythm. (One late against the rhythm is its frame's own, seen late: above.)
  const bool fits = whole_frames(gap, band_);
  bool moved = false;
  if (seen && rhythm_ && !fits && gap < 64 * uint64_t(cyc)) {
    if (late_header(m, gap)) {
      seen = false;
    } else {
      seen = moved = have_odd_ && whole_frames(start - odd_start_, band_);
      have_odd_ = true, odd_start_ = start;
    }
  }
  const bool known = (cycle_ & (cycle_ - 1)) == 0;
  const bool due = !seen && known && vtx_mode_.agreed() && fly_ < FLY_MAX &&
                   s == frame_start_ + m.frame + (cycle_ == 1u << (le - 1)) + 15;
  if (!seen && !due) return;
  if (vtx_mode_.frame_begins(seen, gap)) {  // the VTX's mode is another now, and this frame the first laid out by it
    mode_changed();
  } else {
    const auto [n, longs] = frames_in(m, gap);  // frames, long gaps passed
    unsigned next = 0;
    for (int c = 0; c < le; c++)
      if ((cycle_ >> c & 1) && (c + n) / le == longs) next |= 1u << (c + n) % le;
    cycle_ = have_start_ && gap < 64 * uint64_t(cyc) && next ? next : any_cycle(m);
  }
  have_odd_ = false;
  if (!due) rhythm_ = fits || moved;
  fly_ = due ? fly_ + 1 : 0;
  frame_sched_ = due, frame_syms_ = frame_bad_ = frame_noise_ = 0;
  picture_.frame_begins(seen);
  if (in_frame_) dropped_++;
  in_frame_ = true, have_start_ = true;
  frame_start_ = start;
  n_cells_ = 0;
  count_.frame_begins();
  row_out_ = strip_syms_ = strip_noise_ = 0;
}

// The symbols after the last frame's start within which a header seen is that frame's own, and begins nothing: up to
// HEADER_SPAN (a fade can cut the run of the header's kind after the header short, and 13 more of it look like a header
// of their own). And all its picture, when the frame has said the VTX's mode by the run of the header's kind after its
// header (540p90 crop, 1080p30: VtxMode::frame_says_long_header; a frame begun at a header-like run inside a picture
// reads as 720p60): it is the VTX's frame, and a header in its picture is a header-like run (a fade's turned symbols).
// After a lock or a move, until two headers whole frames apart showed the frames' rhythm (rhythm_), such a run began a
// frame of its own, 60 to 200 symbols into the true one, which went. The span ends where the next frame's header can
// come at the soonest, should this one's have been seen late (late_header): the frame's word proves its header, not
// its place to the symbol (a 540p90 crop frame reads as such begun up to 7 symbols late, a 1080p30 one up to 11), so
// the frames' rhythm still waits for the next header. (Taken as the rhythm, a frame begun two symbols early after a
// move had the next nine headers passed over as late.) MEASURED on the phone's seventeen recordings that decode
// (antenna A, whole) on main 29a84cd, as recorded, with a lost bank every 0.7 s and with noise to 14, 11 and 8 dB:
// true frames given up for a later header 4 -> 0, 4 -> 0, 4 -> 1, 3 -> 1, 10 -> 4; frames given 1, 1, 2, 0 and 1 more,
// whole frames the same; 2 to 7 fewer dropped.
uint64_t FrontEnd::own_span() const {
  const Mode &m = vtx_mode_.mode();
  return vtx_mode_.frame_says_long_header() ? uint64_t(m.frame - (m.picture_from - 16)) : uint64_t(HEADER_SPAN);
}

// The VTX's status packets name its mode (told_mode): the frames go by it from the first two in a row on, and a frame
// under way laid out by another mode goes. True when they changed the mode. (Looked at once a packet.)
bool FrontEnd::told_by_status() {
  const Osd &o = dl_.osd();
  if (o.packets == told_packets_) return false;
  told_packets_ = o.packets;
  const Mode *t = told_mode(o, band_);
  if (!t || !vtx_mode_.told(*t)) return false;
  if (in_frame_) in_frame_ = false, dropped_++;
  mode_changed();
  return true;
}

// The frames go by vtx_mode_'s mode from now on (its frames voted it in, or the VTX's status said it): where in its
// cycle of long frames the next one is, is not known, and where its pictures begin is its own.
void FrontEnd::mode_changed() {
  count_.mode();
  const Mode &m = vtx_mode_.mode();
  cycle_ = any_cycle(m), shown_mode_ = &m;
  picture_.mode(m);
}

}  // namespace hdz
