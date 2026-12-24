#include "frontend.h"

#include <algorithm>
#include <array>
#include <cassert>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <numeric>

#include "band.h"
#include "hdz.h"
#include "pilots.h"
#include "tables.h"

namespace hdz {

namespace {

using cf = std::complex<float>;
constexpr int SEARCH_SYMS = 64;           // symbols whose power lines the band up with the mask
constexpr int HOLD = 512;                 // symbols (20 ms) without pilot coherence before the lock is given up
constexpr int UNREAD = 8;                 // symbols in a row the equalizer cannot read before the cyclic prefix is asked ...
constexpr int UNREAD_EVERY = 64;          // ... and again every so many while that goes on
constexpr int MOVES_UNREAD = 3;           // window moves in a row the equalizer did not read after: then lock again
constexpr float BAD_SYM = 0.016f;         // constellation error (-18 dB) of a symbol that is noise: -16 dB, a good one -23
constexpr double KP = 0.1, KI = 0.0025, KF = 0.02;  // timing (proportional, integral) and carrier loop gains

// The band's first bin, in the tables' order, and past its last
constexpr int B0 = table_bin(-kEdge), END = B0 + EqIn::NB;

// Carrier sets of ofdm.py, as bin lists / masks in ofdm.K order.
struct Layout {
  int pil[24], pil_bin[24];  // the continual pilots, and their bins in the FFT's order
  int comb[112];   // ofdm.COMB: K = 4 mod 8, |K| <= 444, ascending
  uint8_t data[N], all_data[N], band[N];
  float all_data_f[N];  // the same as 0 / 1 multipliers (the per-symbol loops vectorise)
  int occupied[N], n_occupied = 0, hole[16], n_hole = 0, n_all_data = 0;
  uint8_t gx[4][N];    // per pilot phase: the XOR pattern as stream bits (thumb.stream_bits)
  uint16_t cell[4][N]; // per pilot phase: the carriers with a data cell, from the highest down
  int n_cell[4] = {};
  // The same as pieces of at most PIECE cells whose carriers are next to each other: with a symbol's decisions laid
  // out from the highest carrier down (carrier j at [END - 1 - j]: take_cells), piece i is [from, from + len) of them.
  static constexpr int PIECE = 32;
  struct Piece {
    uint16_t from;
    uint8_t len;
  };
  Piece piece[4][N];
  Layout() {
    for (int i = 0; i < 24; i++) pil[i] = table_bin(PILOTS[i]), pil_bin[i] = fft_bin(PILOTS[i]);
    int n = 0;
    for (int j = 0; j < N; j++) {
      const int k = j - table_bin(0);
      const bool is_pil = std::find(PILOTS.begin(), PILOTS.end(), k) != PILOTS.end();
      band[j] = std::abs(k) <= kEdge;
      if (band[j] && ((k % 8) + 8) % 8 == 4) comb[n++] = j;
      data[j] = band[j] && std::abs(k) >= 12 && !is_pil;          // ofdm.DATA
      all_data[j] = always_a_cell(j);
      if (band[j] && !(k >= -8 && k <= 3)) occupied[n_occupied++] = k;
      n_all_data += all_data[j], all_data_f[j] = all_data[j];
      if (k >= -8 && k <= 3 && k != 0) hole[n_hole++] = k;
    }
    for (int ph = 0; ph < 4; ph++)
      for (int j = N - 1; j >= 0; j--) {
        const int fi = XOR_PATTERN[ph][j] >> 2, fq = XOR_PATTERN[ph][j] & 3;  // 16QAM point: level index of I and of Q
        gx[ph][j] = uint8_t((fi >= 2) | (fq >= 2) << 1 | (fi == 0 || fi == 3) << 2 | (fq == 0 || fq == 3) << 3);
        if (DATA_CELL[ph][j] && band[j]) cell[ph][n_cell[ph]++] = uint16_t(j);
      }
    for (int ph = 0; ph < 4; ph++)
      for (int i = 0, n = 0; i < n_cell[ph]; n++) {
        int len = 1;
        while (i + len < n_cell[ph] && len < PIECE && cell[ph][i + len] == cell[ph][i] - len) len++;
        piece[ph][n] = {uint16_t(END - 1 - cell[ph][i]), uint8_t(len)};
        i += len;
      }
  }
};
const Layout LAY;

double now() { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); }

// A symbol's power over the band
float band_power(const cf *band) {
  float p = 0;
  for (int j = 0; j < EqIn::NB; j++) p += std::norm(band[j]);
  return p;
}

double wrap(double a) { return a - 2 * M_PI * std::floor((a + M_PI) / (2 * M_PI)); }

}  // namespace

FrontEnd::FrontEnd(double offset_hz, int antennas, Band band, double dc_corner_hz)
    : band_(band),
      fs_(msps(band_) * 1e6),
      sp_(fs_ / N),
      offset_hz_(offset_hz),
      ants_(antennas == 2 ? 2 : 1),
      rs_(offset_hz, band_, dc_corner_hz),
      rs_b_(offset_hz, band_, dc_corner_hz),
      math_(SymbolMath::make()),
      // (the second antenna's buffers are empty with one antenna)
      ring_{Samples(RING + REACH), Samples(ants_ == 2 ? RING + REACH : 0)},
      pref_{std::vector<cf>(24), std::vector<cf>(ants_ == 2 ? 24 : 0)},
      own_(kWindow),
      eq_(N),
      pow_bins_(N),
      kinds_(kLook),
      vtx_mode_(band_),
      picture_(vtx_mode_.mode()),
      cells_(MAX_STREAM + SLACK + Layout::PIECE),  // (take_cells writes whole pieces: up to a piece past the stream's end)
      shown_mode_(&vtx_mode_.mode()) {}

void FrontEnd::push(const int16_t *iq, size_t pairs, const FrameFn &on_frame, const int16_t *iq_b) {
  assert((iq_b != nullptr) == (ants_ == 2));
  while (pairs) {
    const size_t n = std::min<size_t>(pairs, 4096);
    const double t0 = now();
    rs_.process(iq, n, rs_out_);
    if (iq_b) rs_b_.process(iq_b, n, rs_out_b_), iq_b += 2 * n;  // the same count: the same state and input length
    prof_.resample += now() - t0;
    iq += 2 * n, pairs -= n;
    push_resampled(rs_out_, on_frame, iq_b ? &rs_out_b_ : nullptr);
  }
}

void placeholders(int16_t *iq, size_t n, uint32_t &seed) {
  for (size_t i = 0; i < n; i++) seed = seed * 1664525u + 1013904223u, iq[i] = int16_t(seed >> 31 ? 16 : -16);
}

void FrontEnd::push_lost(size_t pairs, const FrameFn &on_frame) {
  constexpr size_t PIECE = 1024;
  int16_t a[2 * PIECE], b[2 * PIECE];
  uint32_t seed = uint32_t(ny_);
  for (size_t n; pairs; pairs -= n) {
    n = std::min(pairs, PIECE);
    placeholders(a, 2 * n, seed);
    const LostSpan lost = rs_.process(a, n, rs_out_, true);
    if (ants_ == 2) placeholders(b, 2 * n, seed), rs_b_.process(b, n, rs_out_b_, true);
    samples(rs_out_, on_frame, ants_ == 2 ? &rs_out_b_ : nullptr, lost);
  }
}

void FrontEnd::push_resampled(const Samples &y, const FrameFn &on_frame, const Samples *y_b) {
  samples(y, on_frame, y_b, {});
}

void FrontEnd::samples(const Samples &y, const FrameFn &on_frame, const Samples *y_b, LostSpan lost) {
  assert((y_b != nullptr) == (ants_ == 2));
  if (lost.n) lost_.add(ny_ + lost.from, lost.n);  // placeholders (track() marks their symbols)
  // n of an antenna's from `from` on into its ring at `at`, what is within REACH of its start after its end as well
  const auto put = [](const Samples &y, size_t from, size_t n, Samples &ring, size_t at) {
    for (const auto part : {&Samples::re, &Samples::im}) {
      const uint16_t *const s = (y.*part).data() + from;
      uint16_t *const r = (ring.*part).data();
      std::copy(s, s + n, r + at);
      if (at < REACH) std::copy(s, s + std::min<size_t>(n, REACH - at), r + RING + at);
    }
  };
  for (size_t done = 0, m; done < y.size(); done += m) {  // in pieces, so the ring never laps what run() still needs
    m = std::min<size_t>(y.size() - done, 4096);
    const size_t at = ny_ & (RING - 1), first = std::min<size_t>(m, RING - at);
    for (int x = 0; x < ants_; x++) {
      const Samples &from = x ? *y_b : y;
      put(from, done, first, ring_[x], at), put(from, done + first, m - first, ring_[x], 0);
    }
    ny_ += m;
    run(on_frame);
  }
}

void FrontEnd::push_sync(const Samples &y, std::vector<EqIn> &out, const Samples *y_b, LostSpan lost) {
  static const FrameFn none = [](const uint8_t *, size_t, const Mode &, int, int) {};
  eq_out_ = &out;
  samples(y, none, y_b, lost);
  eq_out_ = nullptr;
}

void FrontEnd::run(const FrameFn &on_frame) {
  for (;;) {
    if (!locked_ && !acquire()) return;
    if (locked_) {
      track(on_frame);
      if (locked_) return;  // waiting for samples
    }
  }
}

// acq_prefix (cp_start over 200 symbols), then ofdm.symbols' whole-carrier search. True when locked.
bool FrontEnd::acquire() {
  const uint64_t need = uint64_t(ACQ_SYMS) * T + N + CP;
  if (ny_ > RING / 2 && acq_from_ < ny_ - RING / 2) acq_from_ = ny_ - RING / 2;  // stale: start from recent samples
  if (ny_ < acq_from_ + need) return false;
  const uint64_t a = acq_from_;
  std::complex<double> best_w;
  int best_i;
  if (!acq_prefix(a, best_i, best_w)) {  // no cyclic prefix: not an HDZero signal (at this offset)
    acq_from_ += uint64_t(ACQ_SYMS / 2) * T;
    return false;
  }
  const double fine = -std::arg(best_w) / (2 * M_PI) * fs_ / N;
  // power per FFT bin over SEARCH_SYMS symbols, then the whole-carrier shift that lines the occupied band and the
  // empty centre carriers up with the mask
  std::vector<double> &p = pow_bins_;
  std::fill(p.begin(), p.end(), 0.0);
  const double cfo_before = cfo_;
  std::array<int, N> every;
  std::iota(every.begin(), every.end(), 0);
  cfo_ = fine, nco_at_ = double(a), nco_phase_ = 0;  // fft_symbol takes `fine` out as it does the carrier when tracking
  for (int s = 0; s < SEARCH_SYMS; s++) {
    fft_symbol(double(a + best_i + uint64_t(s) * T));
    for (int x = 0; x < ants_; x++) {
      cf y[N];
      math_->bins(x, every, y);
      for (int n = 0; n < N; n++) p[n] += std::norm(y[n]);
    }
  }
  cfo_ = cfo_before;  // (a failed search leaves the status as it was)
  int best_d = 0;
  double best_score = -1e300, occ = 0;
  // the empty centre's power at shift d, without the carriers within `apart` of the adapter's DC
  const auto centre = [&, dc = -(offset_hz_ + fine) / sp_ - 1](int d, double apart) {
    double h = 0;
    int n = 0;
    for (int i = 0; i < LAY.n_hole; i++)
      if (const int k = LAY.hole[i] + d; tells_noise(k, dc, apart)) h += p[fft_bin(k)], n++;
    return h / n;
  };
  for (int d = -6; d <= 6; d++) {
    double o = 0;
    for (int i = 0; i < LAY.n_occupied; i++) o += p[fft_bin(LAY.occupied[i] + d)];
    o /= LAY.n_occupied;
    // (without the DC's own two bins, no more: it is the centre's ends that tell one shift from the next)
    if (const double score = o - centre(d, 1); score > best_score) best_score = score, best_d = d, occ = o;
  }
  const double hole = centre(best_d, kNearDc);
  if (!(hole < 0.25 * occ)) {  // no empty centre where the mask puts it: wrong offset, or not HDZero
    acq_from_ += uint64_t(ACQ_SYMS / 2) * T;
    return false;
  }
  locked_ = true;
  cfo_ = fine + best_d * sp_;
  sym_t_ = double(a + best_i);
  drift_ = 0;
  nco_at_ = double(a), nco_phase_ = 0;
  fresh_symbols();
  noise_[0] = noise_[1] = -1, level_[0] = level_[1] = 0;  // none yet
  lock_moves_ = moves_;
  eq_event(EqIn::Lock);
  return true;
}

// What the sync side learns of the symbols from the window's place on, started afresh (a lock, a move): the continual
// pilots' reference, the pilot cycle's votes, the count of symbols.
void FrontEnd::fresh_symbols() {
  have_ref_ = false;
  std::fill(ph_votes_, ph_votes_ + 4, 0.0f);
  bad_ = 0;
  sym_in_ = last_frame_sym_ = 0;
  seen_frames_ = frames_;
}

// Missing samples moved the symbols: the cyclic prefix puts their start `move` samples from the window's (more than the
// prefix's length). Nothing else changed: the VTX's carrier and clock (cfo_, drift_), the channel and its noise are as
// they were, so the window is put onto the symbols there and what goes with its place (fresh_symbols, and on the
// equalizer's side the frames: a Moved event, as a lock's) starts again, without the 200 symbols a lock reads, which
// is where the next missing samples fell when they came every few milliseconds, and the lock then sat on the side of
// them that held more of its symbols (MEASURED: docs/development.md, "Missing samples"). Not when the equalizer could
// not read the symbols after the last MOVES_UNREAD moves (since the lock): false, and the caller locks again, so a
// prefix that noise misleads is not followed for long. (Not after the last one alone: the banks the phone loses often
// come two or three within 10 to 25 symbols, before the equalizer can say that it reads the symbols after a move.)
bool FrontEnd::move_window(int move) {
  if (moves_ - std::max(lock_moves_, moves_read_.load()) >= uint32_t(MOVES_UNREAD)) return false;
  sym_t_ = std::floor(sym_t_) + move;
  fresh_symbols();
  eq_event(EqIn::Moved, ++moves_);
  return true;
}

void FrontEnd::eq_event(EqIn::Kind k, uint32_t n) {
  if (eq_out_) {
    EqIn &e = eq_out_->emplace_back();
    e.kind = k, e.sym = n;
  } else {
    eq_apply(k, n);
  }
}

void FrontEnd::eq_apply(EqIn::Kind k, uint32_t n) {
  if (k != EqIn::Lock && in_frame_) dropped_++;  // (a move: the frame the missing samples cut)
  in_frame_ = false, unread_ = 0;
  have_start_ = have_odd_ = rhythm_ = false, cycle_ = any_cycle(vtx_mode_.mode()), fly_ = 0;
  kinds_.reset(k == EqIn::Lock);
  vtx_mode_.stream_broken();  // (the mode stays, and the frames against it: while a new mode is not yet settled no
                              // frame comes, so the sync side unlocks every NO_FRAME symbols)
  for (Seen &s : seen_) s.in = nullptr;
  gains_to_ = 0;
  dl_.reset();
  if (k == EqIn::Lock) signal_[0] = signal_[1] = 0;
  // the equalizer's word that it cannot read the symbols: from a lock's 100th symbol on, from a move's first; and
  // after a move, that it reads them (count_unread)
  unread_from_ = k == EqIn::Moved ? 0 : ACQ_SYMS / 2;
  eq_move_ = n, read_run_ = 0;
}

void FrontEnd::unlock() {
  eq_event(EqIn::Unlock);
  locked_ = false;
  acq_from_ = uint64_t(std::max(0.0, sym_t_));
}

// The symbol whose cyclic prefix starts at `start`, carrier removed, to each antenna's carriers (math_ keeps them),
// before the window's phase ramp, whose slope per carrier is returned.
double FrontEnd::fft_symbol(double start) {
  const double w = start + CP - BACK;
  const uint64_t i = uint64_t(std::floor(w));
  const double frac = w - double(i);
  nco_phase_ = wrap(nco_phase_ + 2 * M_PI * cfo_ * (double(i) - nco_at_) / fs_);
  nco_at_ = double(i);
  const uint64_t at = i & (RING - 1);
  math_->rotation(N, -nco_phase_, -2 * M_PI * cfo_ / fs_);
  for (int x = 0; x < ants_; x++) math_->carriers(x, &ring_[x].re[at], &ring_[x].im[at]);
  return 2 * M_PI * (frac - BACK) / N;  // the window is `frac - BACK` samples off the prefix's end
}

void FrontEnd::track(const FrameFn &on_frame) {
  while (locked_) {
    const double w = sym_t_ + CP - BACK;
    if (double(ny_) < w + N + 1) return;
    const double t0 = eq_out_ ? 0 : now();  // (Profile: timed only when the equalizer follows on this thread)
    // carrier k is its bin of the FFT times exp(i wph (k + 1)), the window's ramp
    const double wph = fft_symbol(sym_t_);

    // common phase c and timing slope g from the continual pilots, against their running reference (pilots.h)
    // (two antennas: each pilot over its own antenna's reference, the two added. Phase and timing are the same for
    // both, so the fit holds while one of them is in a fade.)
    float zr[24] = {}, zi[24] = {};
    for (int x = 0; x < ants_; x++) {
      cf now_at[24];
      math_->bins(x, LAY.pil_bin, now_at);
      for (int i = 0; i < 24; i++) {
        if (!have_ref_) pref_[x][i] = now_at[i] * std::polar(1.0f, float(wph * (LAY.pil[i] - N / 2)));
        const cf z = now_at[i] * std::conj(pref_[x][i]);
        zr[i] += z.real(), zi[i] += z.imag();
      }
    }
    if (!have_ref_) have_ref_ = true, slope_ = 0;
    const PilotFit fit = fit_pilots(zr, zi, float(wph), slope_);
    const double c = fit.phase, g = fit.slope;
    // The pilots lose coherence with their running reference in two ways. In flight the channel changes faster than
    // the reference follows, or fades (3 to 4 times a second on a Quest; unlocking there cost the frame, 200 symbols
    // of re-lock and the next frame): the symbols still sit where the window is, so the loops hold and the symbols
    // go on to the equalizer. Or samples went missing and the window is off the symbols: the window onto them again
    // at once. The cyclic prefix tells which, whatever the channel: after 8 such symbols, and every 64 while it cannot
    // (no signal), where it puts the symbols' start. HOLD symbols without an answer is a lost signal.
    // The pilots do not show every window that is off the symbols. They are the same every symbol, on carriers that
    // are multiples of 4 (all but four of them of 8): a window 256 or 512 samples from a symbol's, the one before or
    // the one after, finds each turned by whole turns, and against the reference from before the samples went missing
    // they look coherent enough (MEASURED on made-up symbols: 0.90 at 256, 0.67 at 512, 0.64 at 128), so 8 in a row
    // under the line come by chance, if at all. And a reference taken with the window off (a lock found across missing
    // samples) holds wherever the window is. What the equalizer gets then lies as neither kind of symbol (count_unread),
    // and when it says so the cyclic prefix is asked as well: as the window is now, since the equalizer's word comes half
    // a channel window late, and under push_sync a queue's length. Not in a lock's or a move's first 8 symbols: the 8 the
    // prefix is read from would reach back before it, and a word then is about the window before.
    // The symbols elsewhere (by more than 8 samples; when only the equalizer asked, by more than the prefix's own
    // length: nearer, the timing loop and the equalizer take it): the window onto them there (move_window, else a new
    // lock). In place, when the pilots asked: the next symbol's pilots are the reference (bad_ stays: no carrier step
    // from it). No prefix: nothing changes. A picture the equalizer can read is never asked about.
    const bool good = fit.coherence >= 0.5f, was_good = bad_ == 0;
    bad_ = good ? 0 : bad_ + 1;
    const uint32_t asks = prefix_asks_;
    const bool pilots_ask = bad_ >= 8 && bad_ % 64 == 8, eq_asks = asks != asks_seen_ && sym_in_ >= 8;
    asks_seen_ = asks;
    int move;
    if ((pilots_ask || eq_asks) && prefix_move(move)) {
      if (std::abs(move) > (pilots_ask ? 8 : CP)) {  // the symbols start somewhere else
        if (move_window(move)) continue;
        unlock();
        return;
      }
      if (pilots_ask) have_ref_ = false;  // in place
    }
    if (bad_ >= HOLD) {
      unlock();
      return;
    }
    // the band, with the ramp and exp(-i (c + g K)) in one turn: exp(i (A + B j)). Straight into the equalizer's
    // EqIn; e, ex[antenna]: the same, bin j at [j - B0] (a pointer B0 before the band would be outside the array)
    EqIn &in = eq_out_ ? eq_out_->emplace_back() : own_[sym_in_ % own_.size()];
    in.kind = EqIn::Symbol, in.sym = sym_in_;
    cf *const e = in.band;
    cf *const ex[2] = {e, ants_ == 2 ? in.band_b : nullptr};
    const double B = wph - g, A = -wph * (N / 2) - c + g * table_bin(0);
    math_->rotation(EqIn::NB, A + B * B0, B);
    for (int x = 0; x < ants_; x++) math_->band(x, ex[x]);
    if (good)
      for (int x = 0; x < ants_; x++)
        for (int i = 0; i < 24; i++) pref_[x][i] += (ex[x][LAY.pil[i] - B0] - pref_[x][i]) * (1.0f / 64);
    // what each antenna's noise is, from the carriers that carry nothing: for the status, with two antennas the
    // equalizer's weights, and whether the symbol was received at all
    // (placeholders: more than a sixteenth of its samples)
    const bool placeholders = lost_.among(sym_t_ + N / 16, sym_t_ + N - N / 16);
    in.dc = float(-carrier_hz() / sp_);
    int quiet[std::size(LAY.hole)], n_quiet = 0;
    for (int i = 0; i < LAY.n_hole; i++)
      if (tells_noise(LAY.hole[i], in.dc)) quiet[n_quiet++] = LAY.hole[i] + kEdge;
    in.heard = 0, in.power = 0;
    float over_noise = 0;  // the antennas' signal over their noise, added up
    for (int x = 0; x < ants_; x++) {
      float pw = 0;
      for (int i = 0; i < n_quiet; i++) pw += std::norm(ex[x][quiet[i]]);
      pw /= float(n_quiet);
      noise_[x] = noise_[x] < 0 ? pw : noise_[x] + (pw - noise_[x]) * (1.0f / 64);
      in.noise[x] = noise_[x];
      const float p = band_power(ex[x]);
      const bool heard = !placeholders && (p > kHeard * EqIn::NB * noise_[x] || p > kFallen * level_[x]);
      if (heard) level_[x] = level_[x] > 0 ? level_[x] + (p - level_[x]) * (1.0f / 64) : p;
      in.heard |= uint8_t(heard) << x, in.power += p;
      over_noise += p / (EqIn::NB * noise_[x] + 1e-30f);
    }
    // the noise the antennas share, from one symbol in 4
    if (ants_ == 2 && sym_in_ % 4 == 0 && !placeholders && over_noise < SharedNoise::kClear) {
      cf empty[2][SharedNoiseMeter::kBins];
      for (int x = 0; x < 2; x++) math_->bins(x, SharedNoiseMeter::bins(), empty[x]);
      shared_.symbol(empty[0], empty[1], in.dc);
    }
    in.shared = shared_.now();

    // the transmitter's centre sits one carrier above ours (ofdm.K), so the pilots turn by 2 pi x (window advance)
    // / N per symbol even with the carrier exact: only what is left over is a carrier error
    if (sym_in_ > 0 && good && was_good) cfo_ += KF * wrap(c - last_c_ - 2 * M_PI * (w - last_w_) / N) / (2 * M_PI) * fs_ / T;
    if (good) last_c_ = c, last_w_ = w;

    // window timing loop: slope g = 2 pi delta / N, the window is delta samples late
    const double delta = good ? g * N / (2 * M_PI) : 0;
    drift_ -= KI * delta;  // late = the symbols come sooner than we predict
    sym_t_ += T + drift_ - KP * delta;
    if (good) slope_ = float((1 - KP) * g);  // (what this move of the window leaves of it)
    // ofdm.pilot_phase (the quarter of the comb whose median power is largest), as a vote only: the scattered
    // pilots step one quarter down the comb every symbol, so the phase follows that cycle and the votes pick its
    // offset (a single symbol's median can be wrong where ofdm.py's is taken as it comes)
    // (asked of every symbol for the first 64 after a lock, then of one in 8: the offset only moves when the
    // symbols' place does, and that unlocks)
    const bool ask = sym_in_ < 64 || sym_in_ % 8 == 0;
    int meas = 0;
    float best = -1;
    for (int b = 0; ask && b < 4; b++) {
      float pw[28], med = 0;  // the two middle values' sum, found by rank (counting vectorises, a sort does not)
      for (int n = 0; n < 28; n++) pw[n] = std::norm(e[LAY.comb[b + 4 * n] - B0]);
      if (ants_ == 2)
        for (int n = 0; n < 28; n++) pw[n] += std::norm(ex[1][LAY.comb[b + 4 * n] - B0]);
      for (int i = 0; i < 28; i++) {
        int rank = 0;
        for (int j = 0; j < 28; j++) rank += pw[j] < pw[i];  // (equal powers: the median may be off; it is only a vote)
        med += (rank == 13 || rank == 14) ? pw[i] : 0.0f;
      }
      if (med > best) best = med, meas = b;
    }
    const int off = int((meas + sym_in_) % 4);  // phase = (offset - symbol) mod 4
    if (good && ask)
      for (int o = 0; o < 4; o++) ph_votes_[o] = ph_votes_[o] * 0.98f + (o == off);
    const int best_off = int(std::max_element(ph_votes_, ph_votes_ + 4) - ph_votes_);
    const int ph = int(((best_off - int(sym_in_ % 4)) % 4 + 4) % 4);
    in.ph = uint8_t(ph);
    sym_in_++;
    const uint64_t out = sym_in_ > uint64_t(kLook) ? sym_in_ - kLook : 0;  // symbols given to the equalizer since lock
    if (!eq_out_) {
      prof_.sync_fft += now() - t0;
      equalize_in(in, on_frame, true);
    }
    // locked but no picture for 0.5 s: a lock taken across gaps in the samples can settle with the window off the
    // symbols while the continual pilots (the same every symbol) still look coherent; start over (since the equalizer
    // asks for the cyclic prefix, above, such a lock goes within some symbols: this is for what that does not find)
    // (by the frame count, which the equalizer may bump from another thread, a queue's length late)
    if (const uint64_t f = frames_; f != seen_frames_) seen_frames_ = f, last_frame_sym_ = out ? out - 1 : 0;
    if (out > last_frame_sym_ + NO_FRAME) {
      unlock();
      return;
    }
  }
}

void FrontEnd::equalize(std::vector<EqIn> &&batch, const FrameFn &on_frame, std::vector<std::vector<EqIn>> &done) {
  held_.push_back(std::move(batch));
  for (const EqIn &in : held_.back()) equalize_in(in, on_frame, false);
  // the next symbol's window holds the last kWindow - 1 of them: the batches before those are done with
  size_t n = 0, keep = held_.size();
  while (keep > 0 && n < size_t(kWindow - 1)) n += held_[--keep].size();
  for (; keep > 0; keep--) done.push_back(std::move(held_.front())), held_.pop_front();
}

// One EqIn: noted for later, and the symbol kLook before it equalized, by the window it completes, counted if it cannot
// be read (count_unread), then put to the frames.
void FrontEnd::equalize_in(const EqIn &in, const FrameFn &on_frame, bool timed) {
  if (in.kind != EqIn::Symbol) return eq_apply(in.kind, uint32_t(in.sym));
  seen_[in.sym % kWindow] = {&in, in.sym};
  kinds_.came(in.sym, in.power);
  if (in.sym < uint64_t(kLook)) return;
  const uint64_t s = in.sym - kLook;
  const Seen &then = seen_[s % kWindow];
  if (!then.in || then.sym != s) return;  // its band was lost on the way (equalize_gap)
  const double t0 = timed ? now() : 0;
  if (s >= gains_to_) work_out_gains(in), gains_to_ = s + kGainSymbols;
  const Equalized e = equalize_symbol(*then.in);
  count_unread(s, e.shares);
  const Rows rows = frame_symbol(*then.in, e);
  if (timed) prof_.equalize += now() - t0;
  if (told_by_status() || rows.from == rows.to) return;
  // a strip, or the frame whole (its last rows): given on, unless the VTX itself says it is in a mode the decoder does
  // not take
  const Mode &m = vtx_mode_.mode();
  const size_t from = rows.from * m.row_cells(), to = std::min(n_cells_, rows.to * m.row_cells());
  if (!undecoded_mode(dl_.osd())) on_frame(cells_.data() + from, to - from, m, rows.from, rows.to);
  else if (rows.to == m.rows) frames_held_++;
}

// Each antenna's channel, and with two their weights, from the window that `last` completes: its pilots gain and lose one
// per comb carrier in kGainSymbols symbols, and working the gains out was over half the equalizer's time. An antenna that
// was not heard in it has no say, and when none was the last gains stay.
void FrontEnd::work_out_gains(const EqIn &last) {
  for (int x = 0; x < ants_; x++) {
    std::array<PilotSymbol, kWindow> heard;
    size_t n = 0;
    for (const Seen &w : seen_)
      if (w.in && w.sym + kWindow > last.sym && w.in->heard >> x & 1) heard[n++] = {x ? w.in->band_b : w.in->band, w.in->ph};
    channel_from({heard.data(), n}, last.dc, chan_[x]);
    const float p = chan_[x].power, m = signal_[x];  // the antenna's signal, for the status
    signal_[x] = m <= 0 ? p : m + (p - m) * (1.0f / 64);
  }
  if (!(chan_[0].power + chan_[1].power > 0)) return;
  if (ants_ == 2) mrc_.weigh(chan_, last.noise, last.shared, gains_, share_);
  else gains_from(chan_[0], last.noise[0], gains_[0], share_);
}

FrontEnd::Equalized FrontEnd::equalize_symbol(const EqIn &in) {
  const float *const x = reinterpret_cast<const float *>(in.band);
  float *const o = reinterpret_cast<float *>(&eq_[B0]);
  const Gains &g = gains_[0], &h = gains_[1];
  if (ants_ == 1) {
    for (int j = 0; j < EqIn::NB; j++) {
      const float a = x[2 * j], b = x[2 * j + 1];
      o[2 * j] = a * g.re[j] - b * g.im[j], o[2 * j + 1] = a * g.im[j] + b * g.re[j];
    }
  } else {
    const float *const y = reinterpret_cast<const float *>(in.band_b);
    for (int j = 0; j < EqIn::NB; j++) {
      const float ar = x[2 * j], ai = x[2 * j + 1], br = y[2 * j], bi = y[2 * j + 1];
      o[2 * j] = ar * g.re[j] - ai * g.im[j] + br * h.re[j] - bi * h.im[j];
      o[2 * j + 1] = ar * g.im[j] + ai * g.re[j] + br * h.im[j] + bi * h.re[j];
    }
  }
  dl_.push(std::array{eq_[table_bin(-9)], eq_[table_bin(-10)], eq_[table_bin(-11)]}.data());  // the data link's cells
  // per symbol: inner-point share over the cells every phase carries (picture_symbols; ofdm.frame_starts' own
  // measure, the low-amplitude share, says the same less clearly in noise), error to the nearest point (the status's
  // evm)
  // (no branches, so it vectorises: the counts add the mask's 0 or 1 where a test holds, which a compiler makes a
  // select, where a test's bool times the mask was a chain of narrowing, widening and converting each time; the counts
  // are exact in any order. The error to the nearest level +-0.447 or +-0.894 is |x| minus the level of |x|, the same
  // square as the signed form)
  // and how the cells lie (SymbolKinds::Shares::axes: within 22.5 degrees of an axis, where z^4 is over the real axis,
  // the smaller of |re| and |im| is under tan 22.5 x the larger), both from |re| and |im| as the error has them. The
  // inner points, re and im in (-0.67, 0.67], are the larger of |re| and |im| up to 0.67 but for a part at -0.67
  // itself (with both within +-0.67, the smaller of re and im is -0.67 just when one of them is): the same count. The
  // share by the symbol's own power is not here: picture_cells asks for it of few symbols (own_share).
  const float *const all = &LAY.all_data_f[B0];
  float innerf = 0, err = 0, axesf = 0;
  for (int j = 0; j < EqIn::NB; j++) {
    const float re = o[2 * j], im = o[2 * j + 1], m = all[j];
    const float ar = std::abs(re), ai = std::abs(im), big = std::max(ar, ai), small = std::min(ar, ai);
    innerf += ((big <= 0.67f) & (std::min(re, im) != -0.67f)) ? m : 0.0f;  // level 1 or 2
    axesf += small < 0.41421356f * big ? m : 0.0f;
    const float er = ar - (ar > 0.67f ? 0.894f : 0.447f), ei = ai - (ai > 0.67f ? 0.894f : 0.447f);
    err += m * (er * er + ei * ei);
  }
  const float n = float(LAY.n_all_data);
  const SymbolKinds::Shares shares{innerf / n, 2 * axesf / n - 1};
  return {err, shares, SymbolKinds::plain_picture(shares) ? Sequence::None : sequence_of(o)};
}

// The share of the cells every phase carries on the inner points by the symbol's own power (picture_cells' own()), of
// the symbol equalize_symbol has just left in eq_. (A count over the 0 / 1 bytes, as exact as a float sum: g++ does not
// vectorise that sum when nothing else in the loop takes the multiplier.)
float FrontEnd::own_share() const {
  const float *const z = reinterpret_cast<const float *>(&eq_[B0]), *const all = &LAY.all_data_f[B0];
  const uint8_t *const cell = &LAY.all_data[B0];
  float power = 0;
  for (int j = 0; j < EqIn::NB; j++) power += all[j] * (z[2 * j] * z[2 * j] + z[2 * j + 1] * z[2 * j + 1]);
  const float inside = 0.67f * std::sqrt(power / float(LAY.n_all_data));
  int n = 0;
  for (int j = 0; j < EqIn::NB; j++) n += (std::max(std::abs(z[2 * j]), std::abs(z[2 * j + 1])) <= inside) & cell[j];
  return float(n) / float(LAY.n_all_data);
}

// Symbols the equalizer cannot read, one after the other (their cells lie as neither kind's): the signal is gone, or
// the sync side's window is off the symbols where the pilots do not show it. After UNREAD of them, and every
// UNREAD_EVERY while that goes on, it asks the sync side to ask the cyclic prefix which (track). Not of a lock's first
// symbols: a lock is found where most of acquire()'s symbols are, so when samples went missing early among them those
// before the break are off and those after it in place, and locking again there finds the same place again (MEASURED
// on the phone's recordings of 2026-12-06, a bank lost every 12 ms: counted from the lock's first symbol, 22 % more
// locks for 0.3 % more whole frames). After a move (move_window) from its first: its window was put by 8 symbols after
// the break, and when it is off, the sooner the sync side locks again the better. And after a move, 8 symbols it can
// read in a row are its word that the move was right.
void FrontEnd::count_unread(uint64_t s, const SymbolKinds::Shares &c) {
  const bool unread = SymbolKinds::neither(c);
  unread_ = s >= unread_from_ && unread ? unread_ + 1 : 0;
  if (unread_ % UNREAD_EVERY == UNREAD) prefix_asks_++;
  if (eq_move_ && (read_run_ = unread ? 0 : read_run_ + 1) == UNREAD) moves_read_ = eq_move_, eq_move_ = 0;
}

// The frame ends here, before its stream is whole: its cells are in place only up to n_cells_ (samples were lost
// before the frames' count was known, or the count could not be put right: SkipCount::settle). Given whole all the
// same once it has said its mode and has a row of cells: its units past n_cells_ come as cells that never came, every
// one doubted, and the Hide keeps the picture before in them (so a frame in strips still reaches the bottom: video.h
// Frame). Without the Hide it goes.
FrontEnd::Rows FrontEnd::end_short() {
  in_frame_ = false;
  const Mode &m = vtx_mode_.mode();
  if (!doubt_ || !vtx_mode_.frame_said() || n_cells_ < size_t(m.row_cells())) {
    dropped_++;
    return {};
  }
  frames_++;
  return {row_out_, m.rows};
}

FrontEnd::Rows FrontEnd::frame_symbol(const EqIn &in, const Equalized &e) {
  const uint64_t s = in.sym;
  const int ph = in.ph;
  // A lost symbol is placeholders (push_lost), or has less signal than noise (kHeard): nothing of it is judged, and it
  // teaches no rule its kind would (the line between the kinds, where pictures begin, the error). It passes for a
  // picture symbol: no header is found in it. (Judged like the others, one noise symbol in a fade that passed for the
  // header's kind, or the other way round, moved every cell after it by a symbol.)
  const auto [picture, lost, header_ends] = kinds_.tell(s, e.shares, e.sequence, in.heard != 0);
  if (picture && !lost) {  // the picture symbols' constellation error (ofdm.py's, of the symbols with inner-ring points)
    const double err = double(e.err) / LAY.n_all_data, a = evm_acc_;
    evm_acc_ = a >= 0 ? a + (err - a) / 256 : err;
  }

  // frames: each from its header (start_frame), then the picture symbols' cells, thumb.picture_symbols /
  // stream_bits, on into the next frame's picture symbols before its header (mode.h TAIL_END)
  start_frame(s, header_ends);
  // A frame whose header was seen says its mode by its symbol 26 or 50 (mode.h): one that says another mode than the
  // VTX's is given up there
  if (in_frame_ && !frame_sched_ && !vtx_mode_.symbol(int(s - frame_start_), picture)) in_frame_ = false, dropped_++;
  const Mode &m = vtx_mode_.mode();
  if (!in_frame_ || s < frame_start_ + m.picture_from) return {};
  const int k = int(s - frame_start_);
  if (!lost) seen_cells(s, k, ph, e, picture);
  else if (!lost_cells(k, ph, e)) return end_short();
  // The frame's own symbols are all in: its count of symbols passed over puts a misjudged one right, or leaves the
  // cells in place only up to n_cells_; and a frame with no doubtful symbol teaches its count (skip_count.h)
  if (!count_.settled() && k >= m.frame - 1 &&
      !count_.settle(cells_.data(), n_cells_, room(), rhythm_, !frame_sched_))
    return end_short();
  // The frame is whole when its stream is, normally in the next frame's symbol TAIL_END (in a long frame's next
  // frame one later). One whose cells a fade cut short goes when that later one is past (after a frame that is not
  // long it is the next header's, which carries no cells), the rest of its stream zero.
  if ((n_cells_ < m.stream() || !count_.settled()) && s != frame_start_ + m.frame + TAIL_END + 1) {
    // Strips (set_strips): the rows whose cells are all here, once there are enough of them and the frame has said its
    // mode (one that says another is given up there; one started without a header says none: whether that one is a
    // picture is known at its end only). Without the Hide (set_doubt), a strip whose symbols were mostly noise alone
    // is passed over: the picture before stays in its rows (kepyur's, 66ecb98). With it none is: the Hide keeps the
    // picture before in the blocks of noise, whose cells are doubted, as in a frame given whole, and the strips give the
    // same pictures as whole frames (blocks.h HideState).
    // Cells the frame's count may yet move, or doubt, are held (SkipCount::firm): the rows before them go as they
    // come. (Where the count gives up a frame whose start is not confirmed, the strips given stay, as a frame dropped
    // partway leaves them; holding every such frame's strips to its end cost 7 ms in 13 % of a weak 720p60
    // recording's frames as recorded, in 85 % at 14 dB.)
    const int rows = std::min<int>(m.rows, int(count_.firm(n_cells_) / m.row_cells()));
    if (strip_rows_ <= 0 || !vtx_mode_.frame_said() || rows - row_out_ < strip_rows_) return {};
    const bool passed_over = !doubt_ && 2 * strip_noise_ > strip_syms_;
    strip_syms_ = strip_noise_ = 0;
    // (whole strips: after a hold more than one may be in; the rest goes with the next, or the last)
    const int to = row_out_ + (rows - row_out_) / strip_rows_ * strip_rows_;
    const int from = std::exchange(row_out_, to);
    return passed_over ? Rows{} : Rows{from, to};
  }
  in_frame_ = false;
  // started without a header and mostly noise (an input too strong gives whole frames of it), or noise alone with a
  // header (the signal went after it): the last picture stays instead
  if ((frame_sched_ && 2 * frame_bad_ > frame_syms_) || 2 * frame_noise_ > frame_syms_) {
    dropped_++;
    return {};
  }
  frames_++;
  return {row_out_, m.rows};
}

void FrontEnd::seen_cells(uint64_t s, int k, int ph, const Equalized &e, bool picture) {
  const Mode &m = vtx_mode_.mode();
  const bool noise = SymbolKinds::noise_alone(e.shares);
  frame_syms_++, frame_bad_ += e.err > BAD_SYM * LAY.n_all_data, frame_noise_ += noise;
  strip_syms_++, strip_noise_ += noise;
  // whether its picture has begun, and where: learned from a frame begun at its header, in a clean signal
  picture_.symbol(k, picture, kinds_.quiet());
  // Cells from a picture symbol (SymbolKinds::brings_cells), and, told by how it lies, from one a fade has pushed under
  // the line (faded_picture): that only inside the frame's own picture once it has begun, where the symbols around it
  // are picture symbols (720p60's symbols 17 and 18 are of the header's kind, and the next frame's 0 and 1). None before
  // the symbol the mode's pictures are taken from (PictureStart: noise can take the header's last symbols for picture;
  // from that one on, in a frame whose picture begins later, a symbol whose points lie on the axes is the header's
  // until the picture has begun: Place::Before).
  using Place = SymbolKinds::Place;
  const Place at = !picture_.begun() ? Place::Before : s + 2 < frame_start_ + m.frame ? Place::Inside : Place::End;
  const bool take = s >= frame_start_ + picture_.from() && kinds_.brings_cells(s, e.shares, at, [&] { return own_share(); });
  // Among the frame's own symbols a doubtful one (SymbolKinds::doubtful) goes to the frame's count with its cells,
  // which are worked out for that even when it is passed over: the count may take it back (skip_count.h)
  const bool mid = k < m.frame, doubtful = kinds_.doubtful(e.shares, take);
  const uint32_t before = uint32_t(n_cells_);
  if (take || (mid && doubtful)) doubt_ ? take_cells<true>(ph, e.err) : take_cells<false>(ph, e.err);
  if (mid && doubtful)
    count_.doubtful({k, take ? SkipCount::Took::Cells : SkipCount::Took::None, e.shares.axes, kinds_.loudness(s), before,
                     uint32_t(n_cells_) - before},
                    cells_.data() + before);
  else if (mid)
    count_.sure(take);
  if (!take) n_cells_ = before;
}

// Its cells are taken where they belong, every one doubted, so that the cells after it keep their places and the Hide
// keeps the picture before in its blocks. Only once the frames' count is known (it may be one of the symbols without
// cells: SkipCount), and with the Hide on: else the picture ends here (false).
bool FrontEnd::lost_cells(int k, int ph, const Equalized &e) {
  frame_syms_++, frame_bad_++, frame_noise_++;  // (a frame mostly lost is not given: frame_symbol)
  strip_syms_++, strip_noise_++;
  if (!doubt_ || !count_.known()) return false;
  const uint32_t before = uint32_t(n_cells_);
  take_cells<true>(ph, e.err);
  for (size_t i = before; i < n_cells_; i++) cells_[i] |= kAllDoubts;
  if (k < vtx_mode_.mode().frame)
    count_.doubtful({k, SkipCount::Took::Lost, 0.5f, -1, before, uint32_t(n_cells_) - before}, cells_.data() + before);
  return true;
}

// The symbol in eq_ is a picture symbol: its cells onto the frame's. Decisions (ofdm.decide) as the four stream bits
// of thumb.stream_bits, XORed with the pattern, for every carrier (no branches: vectorises), with set_doubt each cell's
// doubts above its bits (err: the symbol's squared error to the nearest points, summed over its LAY.n_all_data cells,
// as equalize_symbol gives it); then this pilot phase's data cells of them, from the highest carrier down.
// (DOUBT, a template: without the doubts the function is as it was, which a call after its loop changed on arm64.)
// The decisions are written from the highest carrier down, so the cells of carriers next to each other lie as the
// stream has them and go over a piece at a time, each a whole PIECE bytes of which the next piece overwrites what was
// not its own. (A cell at a time through the carrier list costs ~6 cycles a cell on an LG G7, more than the
// decisions.) g++ for plain x86-64 leaves the decisions' loop scalar, bytes being turned end for end there by SSSE3's
// pshufb alone: the desktop tools' equalizer is the dearer for it (by a seventh), the app's and clang's are not.
template <bool DOUBT>
void FrontEnd::take_cells(int ph, float err) {
  const float *z = reinterpret_cast<const float *>(eq_.data());
  uint8_t c[EqIn::NB + Layout::PIECE];  // carrier j's at [END - 1 - j]; the last piece is read on past them
  std::memset(c + EqIn::NB, 0, Layout::PIECE);
  const uint8_t *gx = LAY.gx[ph];
  for (int j = B0; j < END; j++) {
    const float re = z[2 * j], im = z[2 * j + 1];
    c[END - 1 - j] = uint8_t((re > 0) | (im > 0) << 1 | ((re <= -0.67f) | (re > 0.67f)) << 2 | ((im <= -0.67f) | (im > 0.67f)) << 3) ^ gx[j];
  }
  if constexpr (DOUBT) {  // each cell's doubts above its stream bits (doubt.h), by the symbol's noise
    // (with s2 = err / n / 2, n cells of two coordinates each: u = a / 2 s2 = a n / err), then by its carrier's
    const float inv_mean = float(LAY.n_all_data) / std::max(err, 1e-9f), u = 0.447f * inv_mean;
    add_doubts(z + 2 * B0, EqIn::NB, u, share_, c);
    carriers_.add_doubts(z + 2 * B0, DATA_CELL[ph] + B0, inv_mean, u, share_, c);
  }
  const size_t n = std::min<size_t>(LAY.n_cell[ph], room() - n_cells_);
  uint8_t *const out = cells_.data() + n_cells_;
  const Layout::Piece *p = LAY.piece[ph];
  for (size_t done = 0; done < n; done += p++->len) std::memcpy(out + done, c + p->from, Layout::PIECE);
  n_cells_ += n;
}

Status FrontEnd::status() const {
  const double evm = evm_acc_;
  Status st{locked_, carrier_hz(), drift_ / T * 1e6, evm >= 0 ? 10 * std::log10(evm) : 0.0,
            frames_, dropped_, frames_held_, {}, ants_, shown_mode_};
  for (int x = 0; x < ants_; x++) {
    const float sg = signal_[x], n = noise_[x];
    st.ant_snr_db[x] = locked_ && sg > n && n > 0 ? 10 * std::log10(sg / n) : 0.0f;
  }
  return st;
}

}  // namespace hdz
