// Two-antenna video (path A and path B combined): see combine.h. From Play RX
// (github.com/scerstt/PlayRX, GPL-2.0).
#include "combine.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <iterator>
#include <optional>
#include <utility>

#include "bank_paths.h"
#include "combine_half.h"
#include "vec.h"

namespace kp {

namespace {
// The time offset between the paths starts at the one last measured at the same sample rate, else at none: see
// combine.h for why not wifi-sdr's 146 ns.
// Measuring the offset: kSlices stretches of kSlice samples, one from the start of each process() (a bank from
// the radio: 13 ms in all at 40 MS/s, 26 ms at 20 MS/s, so most of a video field or more and every part of the
// picture gets a say), again every kLagEvery s.
constexpr size_t kSlice = 1024;
constexpr size_t kSpan = kSlice + 2 * Combiner::kMaxLag;  // of A, so that every lag has kSlice samples of B to meet
constexpr int kSlices = 64;
constexpr double kLagEvery = 0.5;
// A measurement counts when the paths are this coherent at the best lag (squared: 0.2 as an amplitude; two
// unrelated noises give about 0.001) ...
constexpr double kLagMinCoh2 = 0.04;
// ... and no lag kLagApart or more away from it comes within this of it. Video with its colour on a flat area
// repeats every subcarrier cycle (9 to 11 samples at 40 MS/s, half that at 20), and a bare carrier correlates
// the same at every lag: neither says which lag is the right one.
constexpr int kLagApart = 4;
constexpr double kLagClear = 0.8;
// The offset in use stays while it is nearer than kLagStay to where the correlation is centred. kLagBeside: one of the
// noise's this near to that is believed.
constexpr double kLagStay = 0.75, kLagBeside = 1.75;

// Each path's samples summed over the first n, for its DC: A's real and imaginary parts, then B's.
// This and the other steps taken once a block (tally() in either mode, follow() and phase() in select mode) are
// always_inline: left to the compiler, which calls them, the combiner took up to 4 % longer on the PC (g++).
__attribute__((always_inline)) inline std::array<float, 4> sums(const float *x, const float *y, size_t n) {
  float ar = 0, ai = 0, br = 0, bi = 0;
  for (size_t i = 0; i < n; i++) ar += x[2 * i], ai += x[2 * i + 1], br += y[2 * i], bi += y[2 * i + 1];
  return {ar, ai, br, bi};
}
}  // namespace

Combiner::Combiner(Stream s) : _weights(s.fs, s.carrier_hz), _fs(s.fs), _lag(0) {}

void Combiner::reset(Stream s, bool select) {
  const Kept kept = _kept;
  *this = Combiner(s);
  _kept = kept;
  _kept.select = select;
  for (const KnownLag &k : _kept.lags)
    if (k.fs > 0 && std::abs(k.fs - _fs) < 1) {
      _lag = k.lag;
      _lag_measured = true;
      _lag_by_noise = k.by_noise;
    }
}

// The lag in use, as the one measured at this sample rate: in that rate's entry, else in a free one, else in
// the first (more rates than entries: only if the radio ever streams at more than four).
void Combiner::remember_lag() {
  KnownLag *slot = nullptr;
  for (KnownLag &k : _kept.lags)
    if (k.fs > 0 && std::abs(k.fs - _fs) < 1) slot = &k;
  for (KnownLag &k : _kept.lags)
    if (!slot && k.fs <= 0) slot = &k;
  if (!slot) slot = &_kept.lags[0];
  slot->fs = _fs;
  slot->lag = _lag;
  slot->by_noise = _lag_by_noise;
}

void Combiner::cut() { _cut = true; }

// After a cut (the start, reset(), cut()) there is nothing to delay the leading path with for the first few
// samples of a call. a0, b0: the call's first sample of each path.
//  - Where nothing has been combined yet (the start, reset()): its first sample held. Not zeros: the carrier
//    has a constant envelope, and a step up from nothing reads as noise on that path.
//  - After a cut() on a running combiner: zeros. The weights are already at their values there, and a held
//    sample would be added to the other path at full weight and the wrong phase (the carrier turns by up to
//    36 degrees a sample at 40 MS/s, twice that at 20): the sum collapses, a click the demodulator turns
//    into a damaged line. With zeros those few samples are the other path alone at its own weight and the
//    right phase, and the estimates do not notice a step that short.
void Combiner::follow_on(cf a0, cf b0) {
  std::fill(std::begin(_tail_a), std::end(_tail_a), _init ? cf{} : a0);
  std::fill(std::begin(_tail_b), std::end(_tail_b), _init ? cf{} : b0);
  _cut = false;
}

void Combiner::process(cf *a, const cf *b, size_t n, BankHoles holes) {
  if (n == 0) return;
  // A quarter of a bank is a block but for a dozen samples at its ends, which are too few to be minded.
  static_assert(BankHoles::kBank == 4 * kBlock);
  const auto hole = [&](size_t at) { return (holes.bits >> (at / kBlock) & 1) != 0; };
  if (_cut) follow_on(a[0], b[0]);
  if (slice_due(n) && !hole(0)) measure_lag(a, b);
  // the last kMaxLag samples of each path up to the end of this call, as they came in (a is overwritten below)
  cf ta[kMaxLag], tb[kMaxLag];
  for (size_t j = 0; j < static_cast<size_t>(kMaxLag); j++) {
    const size_t back = kMaxLag - j;  // this many samples before the end
    ta[j] = back <= n ? a[n - back] : _tail_a[j + n];
    tb[j] = back <= n ? b[n - back] : _tail_b[j + n];
  }
  const size_t m0 = std::min(n, kBlock);
  if (_lag > 0) {
    // B is early: combine A with B from _lag samples back. The first block's B starts with the end of the last
    // call's; the later blocks read straight from b, _lag samples behind A.
    const size_t lag = _lag, old = std::min(lag, m0);
    cf head[kBlock];
    std::copy(_tail_b + kMaxLag - lag, _tail_b + kMaxLag - lag + old, head);
    std::copy(b, b + (m0 - old), head + old);
    block(a, head, m0, hole(0));
    for (size_t at = m0; at < n; at += kBlock) block(a + at, b + at - lag, std::min(n - at, kBlock), hole(at));
  } else {
    if (_lag < 0) {
      // A is early (Play RX once measured -1 at 20 MS/s on a 0bda:b812): delay A itself, in place
      const size_t lag = -_lag, old = std::min(lag, n);
      std::memmove(static_cast<void *>(a + old), a, (n - old) * sizeof(cf));
      std::copy(_tail_a + kMaxLag - lag, _tail_a + kMaxLag - lag + old, a);
    }
    for (size_t at = 0; at < n; at += kBlock) block(a + at, b + at, std::min(n - at, kBlock), hole(at));
  }
  std::copy(ta, ta + kMaxLag, _tail_a);
  std::copy(tb, tb + kMaxLag, _tail_b);
}

void Combiner::process(const uint8_t *words, size_t n, bool halves, IqBlock &out) {
  if (n == 0) return void(out.as_floats(0));
  if (_cut) {
    cf a0, b0;
    unpack_path(0, words, 1, &a0), unpack_path(1, words, 1, &b0);
    follow_on(a0, b0);
  }
  if (slice_due(n)) {
    float xa[2 * kSpan], xb[2 * kSpan];  // (floats: nothing fills them first, as it would samples)
    cf *const a = reinterpret_cast<cf *>(xa), *const b = reinterpret_cast<cf *>(xb);
    unpack_path(0, words, kSpan, a);
    unpack_path(1, words + 8 * kMaxLag, kSlice, b + kMaxLag);
    measure_lag(a, b);
  }
  if (halves && !_kept.select && n % 8 == 0) out.as_halves(n);
  else out.as_floats(n), out.dc = false;
  from_words(words, n, out);
  keep_tails(words, n);
}

// The call's blocks, each path's samples of a block unpacked from its own place in the words (a, b).
void Combiner::from_words(const uint8_t *words, size_t n, IqBlock &out) {
  // With an offset between the paths, the one that leads is read so many words back: for a call's first block, words made
  // of the last call's end and that block's own.
  const size_t late_a = static_cast<size_t>(std::max(-_lag, 0)), late_b = static_cast<size_t>(std::max(_lag, 0));
  uint64_t first[kMaxLag + kBlock];
  if (_lag != 0) {
    for (int k = 0; k < kMaxLag; k++) first[k] = word_of(_tail_a[k], _tail_b[k]);
    std::memcpy(first + kMaxLag, words, 8 * std::min(n, kBlock));
  }
  for (size_t at = 0; at < n; at += kBlock) {
    const size_t m = std::min(n - at, kBlock);
    const uint8_t *const x = _lag != 0 && at == 0 ? reinterpret_cast<const uint8_t *>(first + kMaxLag) : words + 8 * at;
    const uint8_t *const a = x - 8 * late_a, *const b = x - 8 * late_b;
#if defined(__aarch64__)
    if (out.half) {
      const Ramp w = weigh(a, b, m, false);
      const auto weighted = a == b ? combine_half::weighted<false> : combine_half::weighted<true>;
      follow_dc(weighted(a, b, m, w, &out.r[at], &out.i[at]), m);
      continue;
    }
#endif
    float room[2 * kBlock];  // (floats: nothing fills them first, as it would samples)
    cf *const xa = &out.iq[at], *const xb = reinterpret_cast<cf *>(room);
    if (_kept.select) {
      // the first kStat samples of both paths for the statistics, then the rest of the one in use alone
      const size_t ns = std::min(m, kStat);
      unpack_path(0, a, ns, xa), unpack_path(1, b, ns, xb);
      select_look(xa, xb, ns);
      cf *const in = _sel ? xb : xa;
      unpack_path(_sel, (_sel ? b : a) + 8 * ns, m - ns, in + ns);
      select_out(xa, in, m);
    } else {
      unpack_path(0, a, m, xa), unpack_path(1, b, m, xb);
      combine_block(xa, xb, m, false);
    }
  }
}

// The last kMaxLag samples of each path up to the end of a call: `last` of its own after the call before's.
void Combiner::keep_tails(const uint8_t *words, size_t n) {
  const size_t last = std::min<size_t>(n, kMaxLag);
  std::copy(_tail_a + last, _tail_a + kMaxLag, _tail_a);
  std::copy(_tail_b + last, _tail_b + kMaxLag, _tail_b);
  unpack_path(0, words + 8 * (n - last), last, _tail_a + kMaxLag - last);
  unpack_path(1, words + 8 * (n - last), last, _tail_b + kMaxLag - last);
}

// A call of n samples begins: true when the measurement of the time offset between the paths takes its next slice
// from it.
bool Combiner::slice_due(size_t n) {
  if (_lag_wait > 0) {
    _lag_wait -= static_cast<int64_t>(n);
    return false;
  }
  return n >= kSpan;
}

// One more slice of the measurement of the time offset between the paths, from the first kSpan samples of a call's
// path A and the kSlice in the middle of them of its path B; after the last, the verdict.
void Combiner::measure_lag(const cf *a, const cf *b) {
  // Each path without its mean over the slice: the adapter's DC line is on both and would correlate at every lag.
  float xr[kSpan], xi[kSpan], yr[kSlice], yi[kSlice];
  cf ma{}, mb{};
  for (size_t i = 0; i < kSpan; i++) ma += a[i];
  for (size_t i = 0; i < kSlice; i++) mb += b[kMaxLag + i];
  ma /= static_cast<float>(kSpan);
  mb /= static_cast<float>(kSlice);
  for (size_t i = 0; i < kSpan; i++) xr[i] = a[i].real() - ma.real(), xi[i] = a[i].imag() - ma.imag();
  float pa = 0, pb = 0;
  for (size_t i = 0; i < kSlice; i++) {
    yr[i] = b[kMaxLag + i].real() - mb.real(), yi[i] = b[kMaxLag + i].imag() - mb.imag();
    pa += xr[kMaxLag + i] * xr[kMaxLag + i] + xi[kMaxLag + i] * xi[kMaxLag + i];
    pb += yr[i] * yr[i] + yi[i] * yi[i];
  }
  // sum of a[i + lag] * conj(b[i]) for every lag at once: where B leads A by L samples it peaks at lag L
  float cr[kLags] = {}, ci[kLags] = {};
  for (size_t i = 0; i < kSlice; i++) {
    const float br = yr[i], bi = yi[i];
    const float *ar = xr + i, *ai = xi + i;  // lag k - kMaxLag is at index k
    for (int k = 0; k < kLags; k++) {
      cr[k] += ar[k] * br + ai[k] * bi;
      ci[k] += ai[k] * br - ar[k] * bi;
    }
  }
  // Slices add up as powers: the phase between the antennas may turn from one slice to the next (a moving
  // transmitter), the lag does not.
  for (int k = 0; k < kLags; k++) _q[k] += static_cast<double>(cr[k]) * cr[k] + static_cast<double>(ci[k]) * ci[k];
  _qp += static_cast<double>(pa) * pb;
  if (++_slices < kSlices) return;
  pick_lag();
  std::fill(std::begin(_q), std::end(_q), 0.0);
  _qp = 0;
  _slices = 0;
  _lag_wait = static_cast<int64_t>(kLagEvery * _fs);
}

// The offset as the signal has it: where the measured correlation has its peak, if it has a clear one.
std::optional<double> Combiner::lag_by_signal() const {
  const int best = static_cast<int>(std::max_element(_q, _q + kLags) - _q);
  // Not at the end of the range (the true peak may lie beyond it), on a signal both paths have, and alone.
  if (best == 0 || best == kLags - 1 || _q[best] <= kLagMinCoh2 * _qp) return std::nullopt;
  for (int k = 0; k < kLags; k++)
    if (std::abs(k - best) >= kLagApart && _q[k] > kLagClear * _q[best]) return std::nullopt;
  // That is where it is centred, not where it is highest: the middle of what is more than half way up, about the highest.
  // Noise the paths share is in it at the one lag that is right: a signal it stands against is cancelled there, and the
  // highest are the two beside it. And a picture's correlation has a flat top. (MEASURED on three flights and eight older
  // recordings, 0 the offset by the noise: more than half a sample off 7 times in 149, where a centre taken over all of
  // the lags about it was 14 times.)
  const double floor = *std::min_element(_q, _q + kLags), half = floor + 0.5 * (_q[best] - floor);
  double sum = 0, turned = 0;
  for (int k = std::max(best - kLagApart, 0); k <= std::min(best + kLagApart, kLags - 1); k++) {
    const double over = std::max(_q[k] - half, 0.0);
    sum += over, turned += over * k;
  }
  return turned / sum - kMaxLag;
}

void Combiner::pick_lag() {
  const std::optional<double> signal = lag_by_signal();
  // The noise the paths share, where that can be read, has the adapter's offset and nothing else. The signal reaches the
  // two antennas by reflections too, each in its own way. MEASURED on two weak flights with an offset of 2 ns all through
  // (by the noise): by the signal -1 to 2 samples by turns, and the stream 1.4 to 3.6 dB worse for it. So the noise is
  // believed where the signal is not far from it, or once it has been. (In select mode the weights have learned nothing of
  // it: what combining found is kept.)
  std::optional<double> noise = _weights.delay_left();
  if (noise) *noise = _lag - *noise;
  // A true offset half way between two samples would have the two take turns: stay with the one in use while that is
  // about as near (or, known by the noise, unless the signal says another altogether). Only with one measured: the 0 a
  // stream starts from is nobody's verdict.
  const auto stays = [&](double at, double within) { return _lag_measured && std::abs(at - _lag) < within; };
  if (noise && std::abs(*noise) < kMaxLag &&
      (!signal || std::abs(*noise - *signal) < kLagBeside || (_lag_by_noise && stays(*noise, kLagStay))))
    return take_lag(stays(*noise, kLagStay) ? _lag : static_cast<int>(std::lround(*noise)), true);
  if (!signal || stays(*signal, _lag_by_noise ? kLagApart : kLagStay)) return;  // (nothing to go by: it stays what it was)
  take_lag(static_cast<int>(std::lround(*signal)), false);
}

void Combiner::take_lag(int lag, bool by_noise) {
  if (lag != _lag) _weights.delayed_by(lag - _lag);
  _lag = lag;
  _lag_measured = true;
  _lag_by_noise = by_noise;
  remember_lag();
}

void Combiner::block(cf *a, const cf *b, size_t n, bool hole) {
  if (n == 0) return;
  if (_kept.select) {
    if (!hole) select_look(a, b, std::min(n, kStat));
    select_out(a, _sel ? b : a, n);
  } else {
    combine_block(a, b, n, hole);
  }
}

// Select: the moments of n samples, each path without its DC (dc: as _dc).
Combiner::Moments Combiner::moments(const float *x, const float *y, size_t n, const float *dc) {
  const float dcar = dc[0], dcai = dc[1], dcbr = dc[2], dcbi = dc[3];
  float s2a = 0, s4a = 0, s2b = 0, s4b = 0, scr = 0, sci = 0;
  for (size_t i = 0; i < n; i++) {
    const float xr = x[2 * i] - dcar, xi = x[2 * i + 1] - dcai;
    const float yr = y[2 * i] - dcbr, yi = y[2 * i + 1] - dcbi;
    const float pa = xr * xr + xi * xi, pb = yr * yr + yi * yi;
    s2a += pa;
    s4a += pa * pa;
    s2b += pb;
    s4b += pb * pb;
    scr += xr * yr + xi * yi;  // a * conj(b)
    sci += xi * yr - xr * yi;
  }
  Moments m = {s2a, s4a, s2b, s4b, scr, sci};
  m.m2a /= n, m.m4a /= n, m.m2b /= n, m.m4b /= n, m.cr /= n, m.ci /= n;
  return m;
}

// A path's signal and noise by the moments of its samples: M2M4, as it is known and as Play RX has it. An FM carrier has a
// constant envelope and noise has not, so a path's carrier power S and noise power N can be told apart by the 2nd and 4th
// moments of its samples (the means of |x|^2 and |x|^4, the DC taken out first). On Gaussian noise
//     M2 = S + N   and   M4 = S^2 + 4 S N + 2 N^2,   so   S = sqrt(2 M2^2 - M4),
// none where M4 is twice M2^2 or more. (The noise floored at the 12-bit quantisation and 40 dB SNR.)
static inline void split(double m2, double m4, double &s, double &nz) {
  s = std::min(std::sqrt(std::max(0.0, 2 * m2 * m2 - m4)), m2);
  nz = std::max({m2 - s, 1e-4 * m2, 0.5});
}

// One more block's moments. The receiver's noise hardly changes at a fixed gain, while each block's estimate of it is jumpy
// when the signal is strong (a small difference of two big numbers): it is averaged slowly, while the signal itself is
// followed over ~2 blocks (~200 us at 20 MS/s), far quicker than a fade. The noise is the mean of all blocks so far until
// there are 50, then over ~50 (2.6 ms at 40 MS/s): the first blocks' DC is the least sure (see kDcSamples), and so is their
// noise, which then took longer than that to wear off (the first block's read 20 times the true noise on the tests' signal).
__attribute__((always_inline)) inline double Combiner::Envelope::follow(double block_m2, double block_m4) {
  const double k = blocks > 0 ? 0.5 : 1;
  m2 += (block_m2 - m2) * k, m4 += (block_m4 - m4) * k;
  double signal, now;
  split(m2, m4, signal, now);
  noise += (now - noise) / static_cast<double>(std::min<size_t>(++blocks, 50));
  return signal / noise;
}

// The phase of A against B (unit size; none while they do not correlate at all): B turned by it is in step with A.
__attribute__((always_inline)) inline std::complex<double> Combiner::phase() const {
  const double ca = std::abs(_c);
  return ca > 0 ? _c / ca : std::complex<double>(1, 0);
}

// The block in take_stats(): each path's SNR, the stream out's (snrc), and B's share of that.
__attribute__((always_inline)) inline void Combiner::tally(double snra, double snrb, double snrc, double share,
                                                                    double coherence) {
  _sa += snra;
  _sb += snrb;
  _sc += snrc;
  _share += share;
  _coh += coherence;
  const double thr = std::pow(10.0, kFadeDb / 10);
  if (snra < thr) {
    _fade++;
    if (snrc >= thr) _resc++;
  }
  _nb++;
}

// Combining: each path's DC, by one more block of n samples, which add up to `sum`: the mean of all so far until there are
// kDcOver, then over about as many.
__attribute__((always_inline)) inline void Combiner::follow_dc(const std::array<float, 4> &sum, size_t n) {
  _dc_over = std::min(_dc_over + n, kDcOver);
  for (int j = 0; j < 4; j++) _dc[j] += (sum[j] - static_cast<float>(n) * _dc[j]) / static_cast<float>(_dc_over);
}

// One of the stretches the weights go by, of path 0 (A) or 1 (B), from sample `at` of a block.
static void stretch_of(int, const cf *x, size_t at, cf *out) { std::copy_n(x + at, antenna_look::kPoints, out); }
#if defined(__aarch64__)
static void stretch_of(int path, const uint8_t *words, size_t at, cf *out) {
  unpack_path(path, words + 8 * at, antenna_look::kPoints, out);
}
#endif

// Combining a stream with no room for noise by itself beside the carrier: each path's signal to noise and the stream's,
// by the envelopes of the samples looked at.
template <class S>
void Combiner::read_envelopes(const S *a, const S *b, size_t n, AntennaWeights::Reading &r) {
  const AntennaWeights::Pair &w = _weights.now();
  const cf dc_a(_dc[0], _dc[1]), dc_b(_dc[2], _dc[3]);
  double m2[3] = {}, m4[3] = {};
  for (size_t s = 0; s < antenna_look::kStretches; s++) {
    cf xa[antenna_look::kPoints], xb[antenna_look::kPoints];
    stretch_of(0, a, antenna_look::stretch_at(s, n), xa), stretch_of(1, b, antenna_look::stretch_at(s, n), xb);
    for (size_t i = 0; i < antenna_look::kPoints; i++) {
      const cf ya = xa[i] - dc_a, yb = xb[i] - dc_b;
      const double p[3] = {std::norm(ya), std::norm(yb), std::norm(w.a * ya + w.b * yb)};
      for (int j = 0; j < 3; j++) m2[j] += p[j], m4[j] += p[j] * p[j];
    }
  }
  double *const to[3] = {&r.snr_a, &r.snr_b, &r.snr};
  for (int j = 0; j < 3; j++) *to[j] = _envelopes[j].follow(m2[j] / AntennaWeights::kLeast, m4[j] / AntennaWeights::kLeast);
}

// Combining: what a block of n samples is weighed by: in a line from the last block's weights to those after a look at this
// one, which goes into the statistics too. (Nothing is learned from a hole, nor from a block too short to look at, which
// only a call's last can be: the weights stay.) What the DCs come to is such a line as well, and goes in as one number a
// sample.
template <class S>
inline Combiner::Ramp Combiner::weigh(const S *a, const S *b, size_t n, bool hole) {
  _init = true;
  const AntennaWeights::Pair was = _weights.now();
  if (!hole && n >= AntennaWeights::kLeast) {
    _weights.next(a, b, n);
    AntennaWeights::Reading r = _weights.reading();
    if (!_weights.hears_noise()) read_envelopes(a, b, n, r);
    tally(r.snr_a, r.snr_b, r.snr, r.b_share, r.coherence);
  }
  const AntennaWeights::Pair &now = _weights.now();
  const float per = 1 / static_cast<float>(n);
  const cf ca(_dc[0], _dc[1]), cb(_dc[2], _dc[3]), da = (now.a - was.a) * per, db = (now.b - was.b) * per;
  return {was.a, was.b, -(was.a * ca + was.b * cb), da, db, -(da * ca + db * cb)};
}

// Combining: both paths, each without its DC, by the weights (Ramp). The block's own DC counts from the next one on. (hole:
// nothing is learned from the block.)
void Combiner::combine_block(cf *a, const cf *b, size_t n, bool hole) {
  float *x = reinterpret_cast<float *>(a);  // (real, imaginary, real, ...)
  const float *y = reinterpret_cast<const float *>(b);
  const Ramp w = weigh(a, b, n, hole);
  const std::array<float, 4> dc = sums(x, y, n);
  for (size_t from = 0; from < n; from += kStill) {
    const Ramp v = w.at(static_cast<float>(from) + 0.5f * (kStill + 1));
    const float ar = v.a.real(), ai = v.a.imag(), br = v.b.real(), bi = v.b.imag(), kr = v.k.real(), ki = v.k.imag();
    const size_t end = std::min(from + kStill, n);
    size_t i = from;
    for (; i + 4 <= end; i += 4) {  // (written out: the compilers made less of the samples one by one)
      const v4f x0 = load4(x + 2 * i), x1 = load4(x + 2 * i + 4), y0 = load4(y + 2 * i), y1 = load4(y + 2 * i + 4);
      const v4f xr = __builtin_shufflevector(x0, x1, 0, 2, 4, 6), xi = __builtin_shufflevector(x0, x1, 1, 3, 5, 7);
      const v4f yr = __builtin_shufflevector(y0, y1, 0, 2, 4, 6), yi = __builtin_shufflevector(y0, y1, 1, 3, 5, 7);
      const v4f re = kr + ar * xr - ai * xi + br * yr - bi * yi, im = ki + ar * xi + ai * xr + br * yi + bi * yr;
      store4(x + 2 * i, __builtin_shufflevector(re, im, 0, 4, 1, 5));  // real, imaginary, real, ...
      store4(x + 2 * i + 4, __builtin_shufflevector(re, im, 2, 6, 3, 7));
    }
    for (; i < end; i++) a[i] = v.a * a[i] + v.b * b[i] + v.k;
  }
  if (!hole) follow_dc(dc, n);
}

// Select: the statistics over the block's first kStat samples (a, b: those ns of each path), and the change of path they
// may call for.
void Combiner::select_look(const cf *a, const cf *b, size_t ns) {
  const float *x = reinterpret_cast<const float *>(a), *y = reinterpret_cast<const float *>(b);
  // DC: over kDcSamples (see there), the mean of all so far until the first of them is whole
  const std::array<float, 4> s = sums(x, y, ns);
  for (int j = 0; j < 4; j++) _ds[j] += s[j];
  _dn += ns;
  const bool whole = _dn >= kDcSamples;
  if (!_dc_settled || whole) {
    const float k = _dc_settled ? 0.5f : 1.f;
    for (int j = 0; j < 4; j++) _dc[j] += (static_cast<float>(_ds[j] / _dn) - _dc[j]) * k;
  }
  if (whole) {
    _dc_settled = true;
    std::fill(std::begin(_ds), std::end(_ds), 0.0);
    _dn = 0;
  }
  const Moments m = moments(x, y, ns, _dc);
  const double snra = _envelopes[0].follow(m.m2a, m.m4a), snrb = _envelopes[1].follow(m.m2b, m.m4b);
  _c += (std::complex<double>(m.cr, m.ci) - _c) * (_init ? 0.5 : 1);  // (as the envelopes' moments)
  _init = true;
  // The other path, when it is clearly the cleaner; the angle turned on by the phase between them (a = rot b, in
  // phase: onto B by rot, back onto A by its opposite; with no correlation at all there is no phase, and no turn).
  // Not before the first kDcSamples are in: until then the DC, and with it both SNRs, are not sure enough to go by.
  const double q[2] = {std::min(snra, kSnrCap), std::min(snrb, kSnrCap)};
  if (_dc_settled && q[1 - _sel] > kSwitch * q[_sel]) {
    const cf rot(phase());
    _turn *= _sel ? std::conj(rot) : rot;
    _turn /= std::abs(_turn);
    _sel = 1 - _sel;
    _switches++;
  }
  const double both = std::sqrt(_envelopes[0].m2 * _envelopes[1].m2);
  tally(snra, snrb, _sel ? snrb : snra, _sel, both > 0 ? std::abs(_c) / both : 0);
}

// Select: the block's n samples of the path in use (from: where they are), without its DC and turned, as the stream
// out. Two samples at a time (real, imaginary, real, imaginary): path A is written in place, each group read before
// it is written.
void Combiner::select_out(cf *out, const cf *from, size_t n) {
  float *x = reinterpret_cast<float *>(out);
  const float *in = reinterpret_cast<const float *>(from);
  const float dr = _dc[2 * _sel], di = _dc[2 * _sel + 1], wr = _turn.real(), wi = _turn.imag();
  const v4f dc = {dr, di, dr, di}, w = {wr, wr, wr, wr}, v = {-wi, wi, -wi, wi};
  size_t i = 0;
  // Not turned at all: the path less its DC is the stream as it is. Turning it by 1 + 0j below gives the same to
  // the bit, but for making 0 of a -0, and a sample less a DC that is not 0 is never -0. The turn is 1 + 0j while
  // path A has been in use ever since reset(), and not again after the first change of path. So this is for a
  // signal that stays clean on antenna A (read above kSnrCap / kSwitch, 13 dB, path A is never left) or is the
  // cleaner there throughout, and it does nothing for a weak one (MEASURED on 35 two-antenna recordings: 4 never
  // changed path, 26 did in their first 13 ms). Where it holds, it is two thirds of this pass's work for nothing
  // (MEASURED on an LG G7: 3.1 cycles a sample turned, 1.5 not).
  if (wr == 1 && wi == 0 && dr != 0 && di != 0) {
    for (; i + 2 <= n; i += 2) store4(x + 2 * i, load4(in + 2 * i) - dc);
    for (; i < n; i++) x[2 * i] = in[2 * i] - dr, x[2 * i + 1] = in[2 * i + 1] - di;
    return;
  }
  for (; i + 2 <= n; i += 2) {
    const v4f u = load4(in + 2 * i) - dc;
    store4(x + 2 * i, w * u + v * __builtin_shufflevector(u, u, 1, 0, 3, 2));  // (re, im) * (wr + j wi)
  }
  for (; i < n; i++) {
    const float pr = in[2 * i] - dr, pi = in[2 * i + 1] - di;
    x[2 * i] = wr * pr - wi * pi;
    x[2 * i + 1] = wr * pi + wi * pr;
  }
}

Combiner::Stats Combiner::take_stats() {
  Stats s;
  s.lag = _lag;
  s.lag_measured = _lag_measured;
  s.active = _sel;
  s.switches = _switches;
  _switches = 0;
  if (_nb == 0) return s;
  auto db = [](double v) { return static_cast<float>(10 * std::log10(std::max(v, 1e-10))); };
  s.snr_a_db = db(_sa / _nb);
  s.snr_b_db = db(_sb / _nb);
  s.snr_c_db = db(_sc / _nb);
  s.b_share = static_cast<float>(_share / _nb);
  s.coherence = static_cast<float>(_coh / _nb);
  s.a_fade = static_cast<float>(static_cast<double>(_fade) / _nb);
  s.rescued = _fade ? static_cast<float>(static_cast<double>(_resc) / _fade) : 0.f;
  _sa = _sb = _sc = _share = _coh = 0;
  _nb = _fade = _resc = 0;
  return s;
}

}  // namespace kp
