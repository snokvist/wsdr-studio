// What kind a symbol is: the front end finds the frames' headers by it, reads their mode (mode.h) and takes the
// picture's cells from the picture symbols alone.
//
// The symbols without cells of every VTX seen are two known ones, and from the first sync since a lock on a symbol is
// told by what was sent: it is one of the two (sequences.h), or it brings cells (SymbolKinds::tell). Until then, and
// from a VTX that sends others, it is told by how its cells lie, as follows.
//
// A symbol is a picture symbol (16QAM: a quarter of its cells on the inner points) or of the header's kind (the
// header's own, and those of its kind inside the picture: QPSK-like, none there). Noise moves cells of both kinds
// over the line between inner and outer: MEASURED by kepyur on a 720p60 recording with noise added, 16 down to 8 dB
// (the share of cells on the inner points, median): the picture symbols' 0.258 clean, 0.288 at 12 dB, 0.327 at 8 dB,
// the others' 0.003, 0.054, 0.141, so they rise twice as fast. Held against a line fixed at 0.1 a header passed for
// picture from 14 dB down, so no frame began though the lock held to 6 dB, and from 10 dB so did a symbol of the
// header's kind inside the picture, which moves the rest of the frame's cells by a symbol. (kepyur's fix, 66ecb98:
// the line follows the noise.) How the cells lie (Shares::axes) tells the kinds where no line does, and comes first
// wherever it is sure: for the symbol's kind (picture) and, inside a frame, for its cells (picture_cells).
//
// (The lines below were MEASURED while the equalizer's scale was a running mean of 64 symbols' power, which lagged a
// fall by milliseconds. It is the pilots' of the 16 symbols around now: channel.h. A fall still shrinks the points of the
// few symbols after it, a rise blows up those before it, so the rules stand, and have less to do.)
#pragma once
#include <algorithm>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <optional>
#include <vector>

#include "sequences.h"

namespace hdz {

// The kind of each symbol of a run of them (since a lock, an unlock or a gap: reset()), from measures of it: its power
// over the band as it came (came()) and, once the front end has equalized it half its channel window later, which of
// the known symbols it is (sequence_of), the share of its cells on the inner points and how they lie (Shares).
class SymbolKinds {
 public:
  // Where in its frame a symbol is that picture_cells is asked about: before the frame's picture has begun (the
  // header's kind before it), inside the picture, or at its end (the frame's last two symbols and the next frame's
  // first, where the header's kind is around again).
  enum class Place : uint8_t { Before, Inside, End };
  // What the equalizer measures of every symbol, over the cells every pilot phase carries (FrontEnd::equalize_symbol;
  // the share by the symbol's own power, which picture_cells alone weighs, it works out only when asked)
  struct Shares {
    float inner;  // the share on the 16QAM's inner points, by the equalizer's scale (the pilots' around the symbol)
    float axes;   // how they lie: 2 x the share within 22.5 degrees of an axis, less 1 (below)
  };
  // How they lie, `axes`: of the cells every phase carries, 2 x the share whose z^4 has a real part over 0 (within 22.5
  // degrees of an axis), less 1. The header's kind are four points on the axes (MEASURED on the phone's recordings in
  // 720p60, 540p90 crop and 1080p30: their cells at 0 and 90 degrees, 1.3 the picture's power; not on the 16QAM's
  // corners, as kepyur had it): +1. Every 16QAM point lies 18.4 to 45 degrees off the axes: -1, and with noise about
  // -0.6 at -14 dB EVM (the points at 26.6 degrees are 4 from the border). Neither the scale nor a cell far off the
  // others moves it (each cell counts 1: a sum of z^4 instead was swayed by the adapter's DC on one carrier where the
  // front end does not take it out), and it does not follow the noise as the share does, so the kinds stay apart
  // where the share's line cannot part them. MEASURED on clean stretches of rec-134602 (540p90 crop), rec-213551
  // (720p60) and rec-221735 (1080p30) as truth, white noise added to -17.6 .. -12.3 dB EVM (720p60 -16 .. -7), three
  // seeds each, the symbols inside the pictures: picture symbols median -0.6 to -0.7, 99 % under -0.07, 5 of 1.36
  // million over 0.2; the header's kind median +0.96 to +0.98, 99 % over 0.25, 60 of 30 353 under 0.2 and none under
  // -0.15.
  //
  // What it cannot tell: deep in a fade the equalizer's phase can be off by tens of degrees, and z^4 turns four times
  // as far: a 16QAM symbol turned by 45 degrees reads as the header's kind, one of the header's kind turned by 30 as
  // 16QAM, and either in a fade's dip near 0. So each rule goes by it only where it is sure.

  // look: how many symbols have come after one when it is asked about (FrontEnd: kLook)
  explicit SymbolKinds(int look) : came_(size_t(look) + 3) { reset(); }
  // lock: a new lock, so perhaps another VTX: whether it sends the known symbols is to be seen again.
  void reset(bool lock = false) {
    std::fill(std::begin(share_), std::end(share_), CLEAN), mid_ = CLEAN, since_ = 0;
    for (Came &c : came_) c.sym = NONE;
    header_run_ = 0, sync_.reset();
    if (lock) by_sequence_ = false;
  }
  // Symbol `sym` as it came: its power over the band, both antennas'.
  void came(uint64_t sym, float power) { came_[sym % came_.size()] = {sym, power}; }

  // What a symbol is to the frames (FrontEnd::frame_symbol).
  struct Told {
    bool picture;      // a picture symbol (a lost one passes for one), not of the header's kind
    bool lost;         // not heard, and neither of the known symbols: nothing of it is to be judged
    bool header_ends;  // the last of a header's 13 symbols
  };
  // Every symbol, equalized, in order. sent: which of the known symbols it is; heard: it was received at all.
  Told tell(uint64_t s, const Shares &c, Sequence sent, bool heard) {
    if (sent == Sequence::Sync) by_sequence_ = true, sync_ = s;
    known_ = by_sequence_ && sent != Sequence::None;
    const bool lost = !heard && !known_, lies_as_picture = lost || picture(s, c);
    header_run_ = lies_as_picture ? 0 : header_run_ + 1;
    if (by_sequence_) return {!known_, lost, sync_ && s == *sync_ + 12};
    return {lies_as_picture, lost, header_run_ == 13};
  }
  // Whether that symbol, told just now and not lost, brings picture cells where it is in its frame (own: picture_cells),
  // and whether what was said of it (`taken`) is in doubt, so that the frame's count of symbols passed over may yet move
  // it (skip_count.h). A known symbol brings none, any other does, and there is no doubt of it.
  bool brings_cells(uint64_t s, const Shares &c, Place at, const std::invocable auto &own) const {
    return by_sequence_ ? !known_ : picture_cells(s, c, at, own);
  }
  bool doubtful(const Shares &c, bool taken) const { return !by_sequence_ && lies_doubtful(c, taken); }

  // ---- by how it lies

  // Whether symbol s is a picture symbol: the frames' headers are found by it (a run of the header's kind), their
  // mode is read by it and their picture's start told. By how its cells lie where that is sure, whatever its share:
  // 16QAM's cells (axes < AXES_QAM) are a picture symbol's, points on the axes (axes > AXES_KIND) the header's
  // kind's. Else by its share over the line, which follows the noise. The line is put halfway
  // between the two kinds, by the picture symbols' share a: (a + 2 (a - CLEAN)) / 2, a being the median of the last
  // WIN symbols' shares, whatever they were taken for (so the line is where it would be whatever is decided here),
  // worked out every EVERY symbols. Every symbol, in order.
  //
  // The share alone took headers for picture and picture for headers where the lie is plain. MEASURED on the phone's
  // recordings (8 s each: rec-134602, rec-134613 and rec-134831 540p90 crop in flight, rec-213551 720p60, rec-221735
  // and rec-214144 1080p30; as recorded and with noise added at 20, 14, 10 and 8 dB; the frames' true starts found
  // from the whole header's pattern): of the header's 13 symbols the line took 3.4 to 16 % for picture symbols as
  // recorded, and one such loses the header: in a fast fall the running scale lags and every point shrinks into the
  // inner square; in rec-221735's first 1.4 s the header's kind have 0.10 to 0.15 of their cells there with the line
  // at 0.128 and the picture symbols' shares as ever (their EVM -16 dB), their cells on the axes all the same (0.98);
  // and noise. By the lie first 0.5 to 3.8 %. And at a fade's end, the scale too small, picture symbols' shares fall
  // under the line and 13 of them in a row begin a frame where none is: their cells still lie as 16QAM's.
  //
  // AXES_KIND is lower than the cells' AXES_ON: nothing of 16QAM lies over it but a symbol a fade has turned (above),
  // and a header takes 13 symbols in a row, a mode's reading 5 of 8, where one symbol's cells taken or left out move
  // the rest of a frame. No check on the share for a turned symbol either (as picture_cells has): with one, the
  // headers of rec-221735, their shares over the line, were lost again. MEASURED on those recordings: frames given at
  // true starts 8772 by the line, 9672 with AXES_ON's 0.45, 10 079 with 0.2 (10 143 with 0.1, but from 0.1 to 0.2
  // the stretches above have 54 picture symbols to 15 of the header's kind); with the cells' check 9367.
  bool picture(uint64_t s, const Shares &c) {
    share_[s % WIN] = c.inner, since_ += since_ < WIN;
    if (s % EVERY == 0) {
      float w[WIN];
      std::copy(std::begin(share_), std::end(share_), w);
      std::nth_element(w, w + WIN / 2, w + WIN);
      mid_ = w[WIN / 2];
    }
    return c.axes < AXES_QAM || (c.axes <= AXES_KIND && c.inner >= line());
  }
  // Whether symbol s, its share under the line, is a picture symbol all the same: one whose cells a fade has pushed
  // outwards. Between the fixed line (MIN) and the one that follows the noise is either such a symbol (the scale lagged
  // the signal: a running mean of 64 symbols' power; on the phone's recordings of a VTX in flight
  // these cut the frames' streams short and slipped the cells after them) or one of the header's kind that noise has
  // moved inwards (1080p30 has ~21 inside a frame's picture). The header's kind are louder (four points on the axes:
  // 1.3 the picture's mean power, 1.1 dB), so: a picture symbol unless it is LOUD x the symbols around it, two each
  // side as they came (MEASURED on the phone's recordings: the header's kind inside the picture 1.1 to 1.3, picture
  // symbols 0.9 to 1.0; a fade changes too slowly to matter over two symbols). Only for a symbol with picture symbols
  // around it: next to a header's run the symbols around are of the header's kind too. (picture_cells asks this.)
  bool faded_picture(uint64_t s, float share) const {
    const float loud = loudness(s);
    return share >= MIN && loud >= 0 && loud < LOUD;  // (loudness not known: not one)
  }
  // Whether symbol s, inside a frame (from the first symbol its picture's cells are taken from), brings picture cells:
  // first by how its cells lie (`axes`, above), then by the share's line as picture() left it for this symbol (asked
  // after it) and, inside the picture (`at`), faded_picture(). One symbol taken or left out wrongly moves the rest
  // of its frame's cells by a symbol, so more is asked here than of the symbol's kind, and the symbols around it,
  // picture symbols here, have their say.
  //
  // The share's line and the loudness cannot part the kinds here: a header's-kind symbol in a fade's dip (the running
  // scale lagging a fast fall, its points shrunk into the inner square) or one noise pushed over the line was taken
  // for picture (in 1080p30 they are only 1.02 to 1.09 x as loud as their neighbours there, under LOUD), and a picture
  // symbol under the line, as loud as the header's kind, was left out. How the cells lie can, but for a symbol a fade
  // has turned. So it decides where it is sure and the other two measures do not speak against it: 16QAM's cells
  // (axes < AXES_QAM) are the picture's; points on the axes (axes > AXES_ON) are the header's kind unless the share
  // is over the line by NEAR or more and the symbol is not loud (a turned 16QAM symbol, whose share stays the
  // 16QAM's) - the share by the running scale or by the symbol's own power (`own`), whichever is less, as a fast fall
  // pushes the first up; and where it is not sure, a symbol LOUDER than its neighbours whose share is not FAR over
  // the line is of the header's kind. Else the line and faded_picture(). MEASURED on the stretches above: the
  // header's kind inside the pictures taken for picture symbols went from 135 to 10 and the picture symbols missed
  // from 21 to 13, and the frames with a slip in 540p90 crop from 5.0 .. 7.2 % to 0 .. 0.8 %, in 1080p30 from 1.8 ..
  // 2.7 % to none (docs/development.md, HDZero, "Stream slips").
  //
  // Before the frame's picture has begun (Place::Before) the symbol may be the header's last, which the rules above do
  // not tell from a picture symbol: it has its own kind on one side only, so it is hardly louder than the symbols
  // around it, and in noise its points are under AXES_ON and its share over the line as often as not. MEASURED on
  // rec-221735 (1080p30) with noise added to 8 dB (EVM -9.5 dB), the symbol before each frame's picture: 1.07 x as loud
  // as the symbols around it (one of its kind alone inside the picture 1.14; as recorded 1.09 and 1.20), axes +0.43 (a
  // tenth under +0.27, a tenth over +0.54), its share over the line in 64 %; by the rules above it would bring picture
  // cells in 223 of 416 frames, which moves all a frame's cells where the mode's pictures are taken from before that
  // symbol (1080p30's and 540p90's: mode.h PictureStart). The picture's first symbol there: axes -0.23 (-0.32 ..
  // -0.13). So before the picture, points on the axes over AXES_EDGE are the header's kind whatever the share and the
  // loudness say: 4 of the 416 (at 10 dB 96 of 460 by the rules above, 2 so), and the picture's first symbol passed
  // over in none. Not at the picture's end, though the header's kind is around there too: tried there as well, it cut
  // the stream of 5 of 540p90 crop's 4192 frames short (rec-134602, as recorded and with noise at four levels: a
  // picture symbol that a fade has turned is passed over by it) and gained none.
  //
  // own(): the share by the symbol's own power. Only the two rules that weigh how far over the line the share is ask
  // for it (points on the axes of a symbol that is not loud: NEAR; a LOUDER symbol: FAR), so the front end works it
  // out for those symbols alone (FrontEnd::own_share), not in the equalizer's loop for every symbol.
  bool picture_cells(uint64_t s, const Shares &c, Place at, const std::invocable auto &own) const {
    if (c.axes < AXES_QAM) return true;
    if (at == Place::Before && c.axes > AXES_EDGE) return false;
    const float loud = loudness(s);
    const bool on_axes = c.axes > AXES_ON;
    if (on_axes && loud >= LOUD_AXES) return false;
    if ((on_axes || loud >= LOUDER) && std::min(c.inner, own()) - line() < (on_axes ? NEAR : FAR)) return false;
    return c.inner >= line() || (at == Place::Inside && faded_picture(s, c.inner));
  }
  // How loud symbol s came against the symbols around it: its power over the mean of the middle two of the four (two
  // each side); < 0: not known (one of the five did not come in this run, or those had no power)
  float loudness(uint64_t s) const {
    if (s < 2) return -1;
    float around[4];
    int n = 0;
    for (const uint64_t k : {s - 2, s - 1, s + 1, s + 2}) around[n++] = power(k);
    std::sort(around, around + 4);
    const float me = power(s), mid = 0.5f * (around[1] + around[2]);
    return me < 0 || around[0] < 0 || !(mid > 0) ? -1 : me / mid;
  }
  // The line picture() puts the share against (as the last symbol given to it left it)
  float line() const { return std::clamp(1.5f * mid_ - CLEAN, MIN, MAX); }
  // Whether the signal is clean enough to learn from where a frame's picture begins (mode.h PictureStart): the line
  // worked out from this run's own symbols, and still near where a clean signal has it. MEASURED on four recordings of
  // a Nano 90 (540p90 and 540p60, both antennas combined) with noise added: the line 0.10 to 0.13 clean (the synthetic
  // transmitter's 0.126), up to 0.14 at 16 dB, 0.11 to 0.16 at 14 dB, 0.12 to 0.18 at 12 dB and 0.12 to 0.26 at 10 dB;
  // and where the frames' pictures seemed to begin was wrong in none of 320 frames clean and at 16 dB, in one each at
  // 14 and 12 dB (the recording whose line was highest) and in 17 of 296 at 10 dB, on the two recordings whose line
  // stayed at 0.136 and over there. Until WIN symbols have come since reset(), the median is partly the CLEAN it put
  // in, whatever the signal. MEASURED (the four recordings as if not measured, eight times in a row, noise from the
  // first sample, three draws): on the one whose runs of symbols begin again in it (Wall), 16 or 17 frames of its 8 s
  // began within WIN symbols of a reset at every level, and at 12 and 10 dB those taught the only wrong starts (3, at
  // 21 and 26), where none of the 7691 frames that taught at those levels by their run's own line had one.
  bool quiet() const { return since_ == WIN && line() < QUIET; }
  // Whether a symbol is noise alone (a frame or a strip mostly of such symbols is not given: FrontEnd::frame_symbol),
  // by its share or by how its cells lie:
  // - its share: 0.43 of its cells on the inner points (samples that were zeros: all of them), where a picture symbol
  //   at 5 dB, where the lock goes, has 0.37 (MEASURED: one in a hundred over 0.416). The share goes by the
  //   equalizer's scale, and noise is only 0.01 over its line where that is the noise's own. (With less signal than
  //   noise a symbol is a lost one, and not asked about: FrontEnd::kHeard.)
  // - its lie, which no scale moves: noise's `axes` is 0 (+-0.037 over a symbol's 745 cells), a picture symbol's where
  //   the lock goes -0.11 (kp_hdz_tests' transmitter at 4 dB, frames 0.33 right; -0.12 on the phone's 540p90
  //   recording with noise added to 6 dB). Noise that lies as 16QAM's is the share's alone: samples that were zeros,
  //   and a fall's symbols shrunk into the inner square (their levels wrong: going by the lie alone wherever it says
  //   16QAM gave frames with 0.07 of their cells right).
  // By the share alone a frame a fade spoiled from its header on had about half its symbols noise, and the sums' last
  // places decided whether it was given. MEASURED on two_antennas_combined_through_fades (antenna A 40 dB down, the
  // frame 0.17 right): 0.57 of them on x86, 0.49 as the app's arm64 build (fused multiply-adds), which gave it; with
  // the fades 2 ms later x86 gave it in 8 draws of the noise of 8 (0.29 right). By either, 0.78 on both. Over the
  // phone's recordings with noise added (14 to 6 dB, one antenna and Combine; 15 200 frames against the same
  // recording's frames as recorded) the lie drops 47 frames the share alone gave, 34 of them under 0.3 right and 1
  // over 0.5, as the share's own line drops frames (131 of its 452 at 0.3 or more right, 39 over 0.5).
  static constexpr bool noise_alone(const Shares &c) {
    return c.inner > NOISE || (c.axes > AXES_NOISE && c.axes < AXES_KIND);
  }
  // Whether a symbol's cells lie as neither kind's: not off the axes as 16QAM's (axes < AXES_QAM), not on them as the
  // header's kind's (axes > AXES_ON). So lies noise, and so lies every symbol when the front end's window is off the
  // symbols (two symbols' samples in one FFT; FrontEnd::track asks the cyclic prefix after a run of them). MEASURED on
  // the synthetic 720p60 with the window 256, 512, 544 and 800 samples off: axes -0.06 to 0.00 (median), 98 to 99.9 %
  // of the symbols within 0.2 of 0, where their share of inner points does not tell (0.41 at 256 samples, under
  // noise_alone's line, and at a break it lags by the equalizer's running scale). On the phone's recordings whose
  // signal holds (seven, 0.4 million symbols, two of them 1080p30 with its header's symbols of neither kind) never 8
  // in a row. The lines are the cells' (picture_cells): a symbol between AXES_KIND and AXES_ON, which picture() takes
  // for the header's kind, is of neither here, as it was when those measurements were made.
  static constexpr bool neither(const Shares &c) { return c.axes >= AXES_QAM && c.axes <= AXES_ON; }
  // Whether how a symbol's cells lie leaves in doubt what picture_cells said of it (`taken`: it brings cells): taken
  // though they do not lie surely as 16QAM's (a picture symbol: -0.6), or passed over though they do not lie surely
  // on the axes (the header's kind: +1).
  static constexpr bool lies_doubtful(const Shares &c, bool taken) {
    return taken ? c.axes > AXES_SURE_QAM : c.axes < AXES_SURE_ON;
  }
  // Whether a symbol is a picture symbol beyond doubt, of a VTX that sends the known sequences (sequences.h): its cells lie
  // as 16QAM's, and a quarter of them on the inner points. (One of the sequences that a fade has turned onto the 16QAM's
  // corners has none there; MEASURED, 600 000 symbols of recordings, flights and with fades and noise added: never one of
  // the sequences, and 65 to 95 % of all symbols, which need not be held against the sequences then.)
  static constexpr bool plain_picture(const Shares &c) { return c.axes < AXES_SURE_QAM && c.inner > 0.2f && c.inner < 0.36f; }
  // How loud against its neighbours (loudness) a symbol without points on the axes is of the header's kind all the
  // same (picture_cells), and a doubtful one looks like that kind (SkipCount)
  static constexpr float LOUDER = 1.15f;

  // The window the median is of. Longer than kepyur's 64: 540p90 crop's header has 52 symbols of its kind in a row,
  // and the median must be a picture symbol's.
  static constexpr int WIN = 128;

 private:
  static constexpr float CLEAN = 0.258f, MIN = 0.1f, MAX = 0.3f, NOISE = 0.42f, LOUD = 1.08f;
  static constexpr float QUIET = 0.14f;  // quiet(): the line under this
  // `axes` sure of 16QAM's cells (picture, picture_cells), and of points on the axes for the symbol's kind (picture)
  static constexpr float AXES_QAM = -0.15f, AXES_KIND = 0.2f;
  // noise_alone(): over this (and under AXES_KIND) a symbol's cells lie as noise's (86 % of noise alone's symbols, 4 %
  // of a picture symbol's where the lock goes; a frame there 0.28 at most by the share or the lie, 0.25 with -0.02,
  // 0.36 with -0.06)
  static constexpr float AXES_NOISE = -0.04f;
  // picture_cells: `axes` sure of points on the axes for the cells; how far over the line a turned 16QAM
  // symbol's share is at least; loud enough to be of the header's kind with points on the axes (without: LOUDER); how
  // far over the line the share of such a loud symbol may be; points on the axes before a frame's picture has begun
  static constexpr float AXES_ON = 0.45f, NEAR = 0.03f, LOUD_AXES = 1.1f, FAR = 0.1f;
  static constexpr float AXES_EDGE = 0.1f;
  // lies_doubtful(): `axes` this sure of 16QAM's cells, and of points on the axes
  static constexpr float AXES_SURE_QAM = -0.3f, AXES_SURE_ON = 0.7f;
  static constexpr int EVERY = 8;
  static constexpr uint64_t NONE = ~uint64_t(0);
  struct Came {
    uint64_t sym;  // NONE: no symbol of this run
    float power;
  };
  // Symbol sym's power as it came; < 0: it did not come in this run (or too long ago)
  float power(uint64_t sym) const {
    const Came &c = came_[sym % came_.size()];
    return c.sym == sym ? c.power : -1;
  }

  float share_[WIN], mid_;
  int since_;  // symbols since reset(), up to WIN: the median is of this run's alone once there are WIN
  std::vector<Came> came_;  // by sym: the symbol asked about, the two before it and the `look` after it
  int header_run_;                // symbols in a row that lie as the header's kind
  bool by_sequence_ = false;      // the VTX has sent the sync since the lock: its symbols are told by what was sent
  bool known_ = false;            // ... and the last one told is a known one
  std::optional<uint64_t> sync_;  // the last sync of this run
};

}  // namespace hdz
