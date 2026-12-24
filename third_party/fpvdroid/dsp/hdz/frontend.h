// Front end: 40 MS/s IQ samples -> the picture stream of each video frame. Streaming port of spike/ofdm.py and
// thumb.picture_symbols / stream_bits.
#pragma once
#include <atomic>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <vector>

#include "channel.h"
#include "datalink.h"
#include "doubt.h"
#include "lost_runs.h"
#include "mode.h"
#include "mrc.h"
#include "resample.h"
#include "samples.h"
#include "sequences.h"
#include "skip_count.h"
#include "symbol.h"
#include "symbol_kind.h"

namespace hdz {

struct Status {
  bool locked;
  double carrier_hz;  // relative to the tuned centre
  double clock_ppm;   // the VTX's sample clock against ours
  double evm_db;      // constellation error, as ofdm.py prints it
  uint64_t frames, dropped;  // whole frames; frames begun and lost
  uint64_t held;  // of `frames`, those not given: the VTX said it was in a mode the decoder does not take (mode.h)
  // per antenna: channel power over the noise on the empty carriers (0: none yet, unlocked, or under the noise)
  float ant_snr_db[2];
  int ants;             // 1 or 2: how many of ant_snr_db are set
  const Mode *mode = &k720p60;  // the VTX's mode, as its frames settled it (VtxMode; never null)
};

// Seconds spent per stage (hdz_replay --bench). The front end's are of push and push_resampled; one fed by push_sync
// and equalize, as the radio's two threads feed it, counts none: reading the clock twice a symbol on either side was
// 3 to 5 % of each thread on an LG G7.
struct Profile {
  double resample = 0, sync_fft = 0, equalize = 0, blocks = 0, colour = 0;
};

// The symbols whose pilots the channel comes from. MEASURED (docs/development.md, HDZero, "The scattered pilots"): more is
// a little better standing still and much worse where an echo moves.
inline constexpr int kWindow = 16;
// The symbols that share one working-out of the channel's gains (a pilot cycle): the middle ones of the window ...
inline constexpr int kGainSymbols = 4;
// ... so a symbol is equalized so many after it came: from the first of those to the window's end.
inline constexpr int kLook = (kWindow + kGainSymbols) / 2 - 1;

// What the equalizer takes per symbol (FrontEnd::push_sync -> FrontEnd::equalize): symbol `sym` as the sync side wrote it.
// Or a lock / unlock, in order with the symbols; or the window moved onto the symbols again after missing samples
// (`sym`: the how-manyth time, FrontEnd::move_window). All but kind and sym are a Symbol's; band_b is unset with one
// antenna.
struct EqIn {
  enum Kind : uint8_t { Symbol, Lock, Unlock, Moved };
  static constexpr int NB = kBand;  // the band's carriers, from the lowest up
  Kind kind;
  uint8_t ph;     // its pilot phase: the quarter of the comb its scattered pilots are on
  uint8_t heard;  // by antenna (bit 0: the first), whether it was received (FrontEnd::kHeard); 0: it is lost
  uint64_t sym;  // which symbol since the lock `band` is of
  float power;    // of `band` (and band_b): the carriers' powers summed
  union { std::complex<float> band[NB]; };  // (a union: EqIn())
  float dc;        // the samples' 0 Hz (the adapter's DC) as a carrier of the band, by the tuning and the carrier loop
  float noise[2];  // per antenna: power on the empty centre carriers, a running mean
  SharedNoise shared;  // two antennas: what is the same noise on both (mrc.h)
  union { std::complex<float> band_b[NB]; };
  // Nothing set: 14 kB, 25 600 a second. The bands are each a union's member because an
  // array of std::complex is zeroed when it is made (its constructor's), and a union's member is not made at all: as
  // plain members they were 14 kB of zeros for every symbol the sync side made, 3 to 6 % of its thread on an LG G7.
  EqIn() {}
};

// Samples that stand in for lost ones (FrontEnd::push_lost, push_sync's `lost`; the radio's HdzWatch for a bank the
// stream lost): n values of faint noise, +-16 each, one step of the adapter's 12 bits as the decoder takes them. Not
// zeros: a run of samples that were zeros has read as a header (FrontEnd::start_frame). seed: carried from one call
// to the next.
void placeholders(int16_t *iq, size_t n, uint32_t &seed);
// The most lost samples in a row worth standing in for, in pairs at 40 MS/s: 16 of the adapter's banks, 3.3 ms (the
// fork's number, not measured here). A longer hole is left a hole: the front end finds the symbols again by itself
// (move_window, or a new lock).
constexpr size_t kLostMost = 16 * 8192;

class FrontEnd {
 public:
  // A frame's picture rows row0 <= r < row1 (8 lines each, mode.rows in all), new and final: their cells, from row0's
  // first (mode.row_cells() a row; fewer than the rows have only where a fade cut the frame's stream short, at its
  // end). A whole frame at once (rows 0 to mode.rows: its picture stream), or in strips (set_strips).
  using FrameFn = std::function<void(const uint8_t *cells, size_t n_cells, const Mode &mode, int row0, int row1)>;
  // offset_hz: where the carrier sits in the input. antennas: 1, or 2 for the adapter's two paths
  // combined carrier by carrier (every push then takes the second antenna's samples too: the same count, of the same
  // instants).
  // band: the wide (every mode but one) or the narrow (540p60), as band.h tells it.
  // dc_corner_hz: the corner of the DC filter the samples came through, which its resamplers undo (resample.h: the
  // adapter's is kDcCornerHz); 0: none to undo (samples that never went through the adapter).
  explicit FrontEnd(double offset_hz, int antennas = 1, Band band = Band::Wide, double dc_corner_hz = 0);
  // on_frame gets one byte per cell, its four stream bits (thumb.stream_bits, XOR pattern applied; doubt.h kCellBits)
  // and above them which of those are to be doubted (doubt.h; set_doubt), only for frames whose preamble and whole
  // picture were received while locked, and the VTX's mode (mode.h), which says how the cells make a
  // picture. The symbols after each frame's header say its mode; the frames go by the settled mode (mode.h VtxMode),
  // and one whose symbols say another is not delivered (a header a fade has cut short reads as 720p60). A fresh front
  // end settles on its first few frames' mode; after that another takes a second or two, so a VTX set to another
  // mode while it is watched shows no picture for that long. And no frame is delivered while the VTX's status packet
  // names a mode the decoder does not take (mode.h undecoded_mode: the frames of such a mode read as one of the
  // decoder's, and decode to noise); those are counted (Status::held).
  void push(const int16_t *iq, size_t pairs, const FrameFn &on_frame, const int16_t *iq_b = nullptr);
  // `pairs` samples were lost here (as push counts them; kLostMost at most): placeholders stand in for them, so that
  // the symbols after them come when they are due. What the symbols in the placeholders say is not shown: their cells
  // are taken (the frame's cells keep their places), every one doubted, so that the Hide keeps the picture before in
  // their blocks; without the Hide (set_doubt), and until the frames' count is known (skip_count.h), the frame under
  // way ends at them.
  void push_lost(size_t pairs, const FrameFn &on_frame);
  // The same after the resampler: the band's samples (27 MS/s, 17 narrow) with the carrier at 0 Hz, as a Resampler of
  // the band writes them (so the resampler can run on another thread). A front end fed only this way never uses its
  // own resampler.
  void push_resampled(const Samples &y, const FrameFn &on_frame, const Samples *y_b = nullptr);
  // push_resampled's two halves, for two threads: push_sync does everything up to the channel window and appends
  // each symbol to `out` instead of equalizing it; equalize takes the batches in the same order (on one other
  // thread) and gives the frames. It reads a symbol's band again until kWindow more have come, so it keeps the batch until
  // then; the batches it is done with are appended to `done`, for reuse. equalize_gap: batches were lost on the way.
  // A front end fed by push_sync is only ever fed that way; status() belongs to push_sync's thread.
  // lost: which of the samples are placeholders for lost ones (push_lost; the caller made them, through its resampler).
  void push_sync(const Samples &y, std::vector<EqIn> &out, const Samples *y_b, LostSpan lost);
  int antennas() const { return ants_; }
  // Low latency: a frame's rows go to on_frame every `rows` of them, with the symbol that completes them, and what is
  // left with its last; 0 (the default): the whole frame then. A frame started on schedule (its header not seen) comes
  // whole, and a frame given up or dropped after some of its strips leaves those on the screen (but not in the Hide's
  // memory: blocks.h HideState). The equalizer's side.
  void set_strips(int rows) { strip_rows_ = rows; }
  // Each cell's doubts (doubt.h) worked out and given with it (on), or none (the default: blocks.h Hide is what takes
  // them, and they cost the equalizer about a fifth more). The equalizer's side, from the next picture symbol.
  void set_doubt(bool on) { doubt_ = on; }
  void equalize(std::vector<EqIn> &&batch, const FrameFn &on_frame, std::vector<std::vector<EqIn>> &done);
  void equalize_gap() { eq_apply(EqIn::Unlock); }
  Status status() const;
  // The data link's state. Belongs to the equalizer's side (push, push_resampled or equalize's thread). set_osd: before
  // the first samples, that of the front end before this one on the same VTX: each OSD row is sent about once a second, and
  // a screen begun empty was that long filling.
  const Osd &osd() const { return dl_.osd(); }
  void set_osd(const Osd &o) { dl_.set_osd(o); }
  const Profile &profile() const { return prof_; }

 private:
  using cf = std::complex<float>;
  // push_resampled, and what push_lost and push_sync's `lost` come to: the samples into the ring, placeholders noted
  void samples(const Samples &y, const FrameFn &on_frame, const Samples *y_b, LostSpan lost);
  void run(const FrameFn &on_frame);
  bool acquire();
  // (prefix.cpp from here to prefix_move)
  // ofdm.cp_start's sums of `syms` symbols of samples from `at` on (prefix_sums): per place in the symbol period, every
  // sample against the one N later (re, im), and the samples' power, summed
  // (the sums first and 16-byte aligned, as cp_start's arrays on the stack were)
  struct alignas(16) PrefixSums {
    float re[T] = {}, im[T] = {};
    double power = 0;
    int syms = 0;
    static constexpr uint64_t NONE = ~uint64_t(0);  // at: no samples
    uint64_t at = NONE;
    void add(const PrefixSums &next);  // with the sums of the symbols after these: the sums of both
    bool search(double line, int &best_i, std::complex<double> &best_w) const;  // ofdm.cp_start's search
  };
  PrefixSums prefix_sums(uint64_t at, int syms) const;
  bool cp_start(uint64_t a, int syms, int &best_i, std::complex<double> &best_w) const;
  bool acq_prefix(uint64_t a, int &best_i, std::complex<double> &best_w);  // acquire's cp_start, looked at first
  bool prefix_move(int &move) const;  // where the cyclic prefix puts the symbols' start from the window's (track)
  bool move_window(int move);
  void fresh_symbols();
  void track(const FrameFn &on_frame);
  double fft_symbol(double start);
  // where the VTX's centre sits in the samples (Status::carrier_hz): what the resampler and the carrier loop take out,
  // and a carrier (the transmitter's centre is one carrier above ours: ofdm.K)
  double carrier_hz() const { return offset_hz_ + cfo_ + sp_; }
  void equalize_in(const EqIn &in, const FrameFn &on_frame, bool timed);  // timed: its time goes to prof_
  struct Equalized {
    float err;       // of the cells every pilot phase carries: their squared error to the nearest point, summed ...
    SymbolKinds::Shares shares;  // ... and where they lie, which tells the symbol's kind
    Sequence sequence;           // the known symbol without cells it is, if it is one
  };
  void work_out_gains(const EqIn &last);
  Equalized equalize_symbol(const EqIn &in);  // into eq_: its cells as they were sent, their mean power 1
  // The share on the inner points by its own power of the symbol equalize_symbol left in eq_, for picture_cells, which
  // asks for it of few symbols
  float own_share() const;
  void count_unread(uint64_t s, const SymbolKinds::Shares &c);  // the equalizer's word to track(): s could not be read
  // What that symbol is to the frames: it may begin one (start_frame), say its mode, bring cells of its picture
  // (take_cells) and complete rows of it. Those of the frame's picture rows that are final with it and to be given:
  // from <= r < to (to == mode.rows: it completed the frame), or none (from == to).
  struct Rows {
    int from = 0, to = 0;
  };
  Rows frame_symbol(const EqIn &in, const Equalized &e);
  // frame_symbol's steps, for a symbol from the mode's picture_from on (k: which of its frame's): one the equalizer
  // read, its cells onto the frame's if it brings any; a lost one (not received), its cells taken and every one doubted
  // (false: the frame ends with it); and a frame that ends before its stream is whole
  void seen_cells(uint64_t s, int k, int ph, const Equalized &e, bool picture);
  bool lost_cells(int k, int ph, const Equalized &e);
  Rows end_short();
  // (frames.cpp from here to mode_changed)
  void start_frame(uint64_t s, bool header_ends);  // a frame begins, at its header or on schedule
  uint64_t own_span() const;                   // symbols after the frame's start within which a header is its own
  bool told_by_status();                       // the VTX's status packets name its mode
  void mode_changed();                         // the frames go by another mode (vtx_mode_'s) from now on
  template <bool DOUBT>
  void take_cells(int ph, float err);  // DOUBT: with each cell's doubts (set_doubt)
  // Room for the frame's cells: its stream's, and SLACK more until its count of symbols passed over is settled
  size_t room() const { return vtx_mode_.mode().stream() + SLACK; }
  // sync side: a lock, an unlock or a move (n: its number), to the equalizer in order with the symbols
  void eq_event(EqIn::Kind k, uint32_t n = 0);
  void eq_apply(EqIn::Kind k, uint32_t n = 0);
  void unlock();

  static constexpr uint64_t RING = 1 << 19;  // samples kept: 19 ms (31 narrow), more than the 200 symbols acquire reads ...
  // ... and the first of them again after the last: the most read in a row (prefix_sums)
  static constexpr uint64_t REACH = SymbolMath::kPrefix * T + N;
  static constexpr int BACK = 8;             // the FFT window starts this many samples inside the prefix
  static constexpr int ACQ_SYMS = 200;       // symbols a lock's cp_start averages (ofdm.symbols)
  // A symbol was not received when its samples are push_lost's, or when it has less signal than noise (its carriers'
  // mean power is under so many times that of the empty ones) because the signal fell (it is under so much of what the
  // symbols received lately had): it says nothing, and its pilots would only shrink the channel they are averaged into
  // (at a fade's edge, or beside samples that were lost). The empty carriers alone are not asked: another transmitter
  // on those few, a bare carrier 20 dB under the VTX, has them over the signal while every other carrier is clean.
  static constexpr float kHeard = 2, kFallen = 0.5f;
  static constexpr uint64_t NO_FRAME = 12800;  // symbols (0.5 s, 30 frames) locked without a picture: unlock

  const Band band_;
  const double fs_, sp_;         // its sample rate and carrier spacing, Hz
  const double offset_hz_;
  const int ants_;               // antennas: per-antenna state below is [antenna]
  Resampler rs_, rs_b_;
  const std::unique_ptr<SymbolMath> math_;  // (it keeps the symbol under way after its FFT)
  Samples rs_out_, rs_out_b_, ring_[2];
  uint64_t ny_ = 0;              // samples received (after the resampler)
  uint64_t acq_from_ = 0;        // where the next acquisition attempt reads from

  // tracking
  bool locked_ = false;
  double sym_t_ = 0;             // cyclic-prefix start of the next symbol, in samples
  double drift_ = 0;             // symbol period - T, samples per symbol
  double cfo_ = 0;               // Hz, removed after the resampler
  double nco_phase_ = 0;         // radians at sample nco_at_
  double nco_at_ = 0;
  double last_c_ = 0, last_w_ = 0;
  bool have_ref_ = false;
  std::vector<cf> pref_[2];      // continual pilots' reference (24)
  int bad_ = 0;                  // symbols in a row with incoherent pilots
  uint64_t sym_in_ = 0;          // symbols taken in since lock

  std::vector<EqIn> own_;        // without push_sync: the last kWindow symbols' EqIn
  float ph_votes_[4] = {};       // votes for the pilot cycle's offset
  float noise_[2] = {};          // power on the empty centre carriers, a running mean
  float level_[2] = {};          // power over the band of the symbols received, a running mean
  std::vector<cf> eq_;
  std::vector<double> pow_bins_;

  uint64_t last_frame_sym_ = 0;  // symbol that completed the last frame the sync side saw counted (or 0 at lock)
  uint64_t seen_frames_ = 0;     // frames_ then
  std::vector<EqIn> *eq_out_ = nullptr;  // push_sync: where the symbols go

  // the equalizer's side from here on (under push_sync, equalize's thread), with eq_ above
  // frames
  SymbolKinds kinds_;  // which symbols are picture symbols, which of the header's kind
  struct Seen {
    const EqIn *in;  // null: none (since a lock, an unlock or a gap)
    uint64_t sym;
  };
  Seen seen_[kWindow] = {};                 // the last kWindow symbols' EqIn, by sym: the channel window
  std::deque<std::vector<EqIn>> held_;      // equalize: the batches those are in
  uint64_t gains_to_ = 0;                   // the first symbol chan_ and gains_ are not for
  bool in_frame_ = false;
  bool doubt_ = false;                      // set_doubt (in what was padding: the members after it stay where they were)
  uint64_t frame_start_ = 0;
  bool have_start_ = false;  // frame_start_ is of this lock
  VtxMode vtx_mode_;         // the VTX's mode, as its frames settle it: every frame is laid out by it
  PictureStart picture_;     // where its frames' pictures begin
  unsigned cycle_ = 0x7f;   // the places in the cycle of the mode's long_every frames this frame can have, a bit each
  static constexpr unsigned any_cycle(const Mode &m) { return (1u << m.long_every) - 1; }  // ... nothing known: any
  int fly_ = 0;              // frames in a row started on schedule, their header not seen
  // frame_start_ is on the frames' rhythm: whole frames after the start before it (or after a header off the rhythm
  // that the next one agreed with). Only then is a header off it passed over (start_frame): a lock's first header is
  // often seen a symbol or more late (a real VTX's header runs on past the 13 that find it), and the frames after it
  // must not be judged by it.
  bool rhythm_ = false;
  bool have_odd_ = false;    // a header was seen off the frames' rhythm, and passed over ...
  uint64_t odd_start_ = 0;   // ... where its frame would have started (start_frame)
  bool frame_sched_ = false;             // this frame was started on schedule, and its header has not shown since
  int frame_syms_ = 0, frame_bad_ = 0;  // its picture symbols so far, and those that are noise ...
  int frame_noise_ = 0;                  // ... and those that are noise alone (SymbolKinds::noise_alone)
  uint64_t told_packets_ = 0;           // the data link's packets when the VTX's status was last looked at
  uint64_t last_start_ = 0;
  bool seen_start_ = false;
  // each antenna's channel and gains, kept between the symbols that share them (zeros until it is first heard)
  Channel chan_[2] = {};
  Gains gains_[2] = {};
  float share_[Channel::N] = {};  // how much of a symbol's noise each carrier's cells have (channel.h)
  std::vector<uint8_t> cells_;
  size_t n_cells_ = 0;
  // Cells past the stream's end a frame may hold until count_ has settled it: a symbol too many taken puts as many
  // cells over (about five symbols' fit; a frame further over loses its last cells, which then come as cells that
  // never came: blocks.cpp)
  static constexpr size_t SLACK = 4096;
  int strip_rows_ = 0;                    // set_strips
  int row_out_ = 0;                       // rows of the frame under way given out already, or passed over
  int strip_syms_ = 0, strip_noise_ = 0;  // its picture symbols since, and those of them that are noise alone
  DataLink dl_;

  // status
  Profile prof_;
  std::atomic<uint64_t> frames_{0}, dropped_{0}, frames_held_{0};  // atomic: the equalizer writes, the sync side reads
  std::atomic<double> evm_acc_{-1};               // < 0: none yet
  std::atomic<float> signal_[2] = {};             // per antenna: the channel's mean power, running (<= 0: none yet)
  std::atomic<const Mode *> shown_mode_;  // vtx_mode_'s, for status()

  // The equalizer's word to the sync side that it cannot read the symbols, so that the cyclic prefix is asked whether
  // the window is off them (track). (Here at the end, not with their sides' members above: FrontEnd's arrays keep
  // their places.)
  int unread_ = 0;                        // equalizer's side: symbols in a row whose cells lie as neither kind's
  std::atomic<uint32_t> prefix_asks_{0};  // the equalizer writes: the times it has asked; the sync side reads
  uint32_t asks_seen_ = 0;                // sync side: prefix_asks_ when it last looked
  // Moving the window instead of a new lock (move_window), and the equalizer's word that it reads the symbols after a
  // move (count_unread). Moves count from 1.
  uint32_t moves_ = 0, lock_moves_ = 0;  // sync side: the moves made, and how many there were at the last lock
  uint32_t eq_move_ = 0;                 // equalizer's side: the move it is to read 8 symbols in a row after (0: none)
  int read_run_ = 0;                     // ... and the symbols it has read in a row since
  uint64_t unread_from_ = 0;             // equalizer's side: the first symbol it says it cannot read
  std::atomic<uint32_t> moves_read_{0};  // the equalizer writes: the last move it read the symbols after; sync side reads
  // acq_prefix: the sums of the last try's second half, the next try's first, when that try found no prefix
  PrefixSums kept_;
  // set_doubt: the carriers' noise, for their doubts (equalizer's side; after everything else, and empty until the
  // doubts are first asked for: without them nothing is where it was not)
  CarrierNoise carriers_;
  // Two antennas: their weights, worked out with the gains (equalizer's side; here at the end, so that the members above
  // stay where they were), and the noise they share (sync side)
  Mrc mrc_;
  SharedNoiseMeter shared_;
  // The runs of placeholders lately pushed (samples()), in samples as ny_ counts them (sync side; here at the end, as
  // the two above)
  LostRuns lost_;
  // The frame's count of symbols passed over, which puts a misjudged symbol right before the frame is whole
  // (equalizer's side)
  SkipCount count_;
  float slope_ = 0;   // the slope the next symbol's continual pilots are expected to have (sync side; pilots.h)
};

}  // namespace hdz
