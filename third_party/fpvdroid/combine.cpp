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

#include "combine_half.h"
#include "vec.h"

namespace kp {

namespace {
// The time offset between the paths starts at the one last measured at the same sample rate, else at none: see
// combine.h for why not wifi-sdr's 146 ns.
// Measuring the offset: kSlices stretches of kSlice samples, one from the start of each process() (a bank from
// the radio: 13 ms in all at 40 MS/s, 26 ms at 20 MS/s, so most of a video field or more and every part of the
// picture gets a say), again every kLagEvery s.
constexpr size_t kSlice = Combiner::kBlock;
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
// Sums over a block are kept as this many partial sums side by side, one per position in a group of samples: the
// compiler can then do a group at a time without being allowed to reorder float additions (-ffast-math).
constexpr size_t kLanes = 8;

float sum(const float *s) {
  float t = 0;
  for (size_t j = 0; j < kLanes; j++) t += s[j];
  return t;
}

// Each path's samples summed over the first n, for its DC: A's real and imaginary parts, then B's. (Each group of
// kLanes samples is added to the partial sums as it lies, real and imaginary parts in turn: taken apart first, a
// phone's compiler spent more on that than on the adding.)
// This and the other steps taken once a block (tally() in either mode, estimate() and phase() in select mode) are
// always_inline: left to the compiler, which calls them, the combiner took up to 4 % longer on the PC (g++).
__attribute__((always_inline)) inline std::array<float, 4> sums(const float *x, const float *y, size_t n) {
  const size_t whole = n - n % kLanes;
  float sa[2 * kLanes] = {}, sb[2 * kLanes] = {};
  for (size_t i = 0; i < whole; i += kLanes)
    for (size_t j = 0; j < 2 * kLanes; j++) {
      sa[j] += x[2 * i + j];
      sb[j] += y[2 * i + j];
    }
  float sar[kLanes], sai[kLanes], sbr[kLanes], sbi[kLanes];
  for (size_t j = 0; j < kLanes; j++) sar[j] = sa[2 * j], sai[j] = sa[2 * j + 1], sbr[j] = sb[2 * j], sbi[j] = sb[2 * j + 1];
  for (size_t i = whole; i < n; i++)
    sar[0] += x[2 * i], sai[0] += x[2 * i + 1], sbr[0] += y[2 * i], sbi[0] += y[2 * i + 1];
  return {sum(sar), sum(sai), sum(sbr), sum(sbi)};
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

void Combiner::process(cf *a, const cf *b, size_t n) {
  if (n == 0) return;
  if (_cut) follow_on(a[0], b[0]);
  if (slice_due(n)) measure_lag(a, b);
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
    block(a, head, m0);
    for (size_t at = m0; at < n; at += kBlock) block(a + at, b + at - lag, std::min(n - at, kBlock));
  } else {
    if (_lag < 0) {
      // A is early (Play RX once measured -1 at 20 MS/s on a 0bda:b812): delay A itself, in place
      const size_t lag = -_lag, old = std::min(lag, n);
      std::memmove(static_cast<void *>(a + old), a, (n - old) * sizeof(cf));
      std::copy(_tail_a + kMaxLag - lag, _tail_a + kMaxLag - lag + old, a);
    }
    for (size_t at = 0; at < n; at += kBlock) block(a + at, b + at, std::min(n - at, kBlock));
  }
  std::copy(ta, ta + kMaxLag, _tail_a);
  std::copy(tb, tb + kMaxLag, _tail_b);
}

void Combiner::process(Paths &paths, size_t n, bool halves, IqBlock &out) {
  if (n == 0) return void(out.as_floats(0));
  if (_cut) {
    cf a0, b0;
    if (!_init) paths.fetch(0, 0, 1, &a0), paths.fetch(1, 0, 1, &b0);
    follow_on(a0, b0);
  }
  if (slice_due(n)) {
    float xa[2 * kSpan], xb[2 * kSpan];  // (floats: nothing fills them first, as it would samples)
    cf *const a = reinterpret_cast<cf *>(xa), *const b = reinterpret_cast<cf *>(xb);
    paths.fetch(0, 0, kSpan, a);
    paths.fetch(1, kMaxLag, kSlice, b + kMaxLag);
    measure_lag(a, b);
  }
#if defined(__aarch64__)
  if (halves && !_kept.select && n % 8 == 0) {
    out.as_halves(n);
    from_paths(paths, out.r.data(), out.i.data(), n);
    return;
  }
#else
  (void)halves;  // (no core but an arm64 one counts in them)
#endif
  from_paths(paths, out.as_floats(n).data(), n);
}

void Combiner::from_paths(Paths &paths, cf *out, size_t n) {
  // The samples at .. at + m of a path as process(a, b, n) has them: `lag` samples late where the path is the
  // leading one (B: _lag > 0; A: _lag < 0), the call's first of those the end of the last call's.
  const size_t lags[2] = {_lag < 0 ? static_cast<size_t>(-_lag) : 0, _lag > 0 ? static_cast<size_t>(_lag) : 0};
  const auto stretch = [&](int path, size_t at, size_t m, cf *to) {
    const size_t lag = lags[path], old = at < lag ? std::min(lag - at, m) : 0;
    const cf *tail = path ? _tail_b : _tail_a;
    if (old) std::copy(tail + kMaxLag - lag + at, tail + kMaxLag - lag + at + old, to);
    if (old < m) paths.fetch(path, at + old - lag, m - old, to + old);
  };
  float yb[2 * kBlock];
  cf *const b = reinterpret_cast<cf *>(yb);
  for (size_t at = 0; at < n; at += kBlock) {
    const size_t m = std::min(n - at, kBlock);
    cf *const a = out + at;
    if (_kept.select) {
      // the first kStat samples of both paths for the statistics, then the rest of the one in use alone
      const size_t ns = std::min(m, kStat);
      stretch(0, at, ns, a);
      stretch(1, at, ns, b);
      select_look(a, b, ns);
      cf *const in = _sel ? b : a;
      stretch(_sel, at + ns, m - ns, in + ns);
      select_out(a, in, m);
    } else {
      stretch(0, at, m, a);
      stretch(1, at, m, b);
      combine_block(a, b, m);
    }
  }
  // the last kMaxLag samples of each path up to the end of this call: `last` of its own after the call before's
  const size_t last = std::min<size_t>(n, kMaxLag);
  std::copy(_tail_a + last, _tail_a + kMaxLag, _tail_a);
  std::copy(_tail_b + last, _tail_b + kMaxLag, _tail_b);
  paths.fetch(0, n - last, last, _tail_a + kMaxLag - last);
  paths.fetch(1, n - last, last, _tail_b + kMaxLag - last);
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

void Combiner::block(cf *a, const cf *b, size_t n) {
  if (n == 0) return;
  if (_kept.select) {
    select_look(a, b, std::min(n, kStat));
    select_out(a, _sel ? b : a, n);
  } else {
    combine_block(a, b, n);
  }
}

// Select: the moments of n samples, each path without its DC (dc: as _dc).
Combiner::Moments Combiner::moments(const float *x, const float *y, size_t n, const float *dc) {
  const size_t whole = n - n % kLanes;
  const float dcar = dc[0], dcai = dc[1], dcbr = dc[2], dcbi = dc[3];
  float s2a[kLanes] = {}, s4a[kLanes] = {}, s2b[kLanes] = {}, s4b[kLanes] = {}, scr[kLanes] = {}, sci[kLanes] = {};
  const auto add = [&](size_t i, size_t j) {
    const float xr = x[2 * i] - dcar, xi = x[2 * i + 1] - dcai;
    const float yr = y[2 * i] - dcbr, yi = y[2 * i + 1] - dcbi;
    const float pa = xr * xr + xi * xi, pb = yr * yr + yi * yi;
    s2a[j] += pa;
    s4a[j] += pa * pa;
    s2b[j] += pb;
    s4b[j] += pb * pb;
    scr[j] += xr * yr + xi * yi;  // a * conj(b)
    sci[j] += xi * yr - xr * yi;
  };
  for (size_t i = 0; i < whole; i += kLanes)
    for (size_t j = 0; j < kLanes; j++) add(i + j, j);
  for (size_t i = whole; i < n; i++) add(i, 0);
  Moments m = {sum(s2a), sum(s4a), sum(s2b), sum(s4b), sum(scr), sum(sci)};
  m.m2a /= n, m.m4a /= n, m.m2b /= n, m.m4b /= n, m.cr /= n, m.ci /= n;
  return m;
}

// Select: the block's moments into the running estimates, and each path's signal and noise from those: M2M4, as it is
// known and as Play RX has it. An FM carrier has a constant envelope and noise has not, so a path's carrier power S and
// noise power N can be told apart by the 2nd and 4th moments of its samples (the means of |x|^2 and |x|^4, the DC taken
// out first). On Gaussian noise
//     M2 = S + N   and   M4 = S^2 + 4 S N + 2 N^2,   so   S = sqrt(2 M2^2 - M4),
// none where M4 is twice M2^2 or more. (The noise floored at the 12-bit quantisation and 40 dB SNR.)
// kn: how far each path's noise goes toward this block's. The receiver noise hardly changes at a fixed gain, while each
// block's estimate of it is jumpy when the signal is strong (a small difference of two big numbers): it is averaged
// slowly, while the signal itself is tracked fast.
__attribute__((always_inline)) inline Combiner::Power Combiner::estimate(const Moments &m, double kn) {
  const double k = _init ? 0.3 : 1.0;  // ~3 blocks (~150 us at 20 MS/s): far quicker than a fade
  _m2a += (m.m2a - _m2a) * k;
  _m4a += (m.m4a - _m4a) * k;
  _m2b += (m.m2b - _m2b) * k;
  _m4b += (m.m4b - _m4b) * k;
  _c += (std::complex<double>(m.cr, m.ci) - _c) * k;
  const auto split = [](double m2, double m4, double &s, double &nz) {
    s = std::min(std::sqrt(std::max(0.0, 2 * m2 * m2 - m4)), m2);
    nz = std::max({m2 - s, 1e-4 * m2, 0.5});
  };
  Power p;
  split(_m2a, _m4a, p.sa, p.na);
  split(_m2b, _m4b, p.sb, p.nb);
  _noise_a += (p.na - _noise_a) * kn;
  _noise_b += (p.nb - _noise_b) * kn;
  p.na = _noise_a;
  p.nb = _noise_b;
  _init = true;
  return p;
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

// Combining: each path's DC (the adapter's DC line; mean: the block's own), smoothed across blocks as the demodulator
// does.
__attribute__((always_inline)) inline void Combiner::follow_dc(const std::array<float, 4> &mean) {
  for (int j = 0; j < 4; j++) {
    if (!_init) _dc[j] = mean[j];
    _dc[j] += (mean[j] - _dc[j]) * 0.3f;
  }
}

// Combining: how the block's n samples are combined, by a look at them; the DC known. at(i): sample i of both paths, as
// AntennaWeights::Look has them. Over the block the weights move in a line from the last block's to this one's; what the
// DCs come to is such a line too, and goes in as one number a sample. (A block too short to look at keeps the last ones:
// only a call's last can be.)
template <class At>
inline Combiner::Ramp Combiner::weigh(size_t n, At at) {
  _init = true;
  const AntennaWeights::Pair was = _weights.now();
  if (n >= AntennaWeights::kLeast) {
    AntennaWeights::Look look;
    for (size_t s = 0; s < AntennaWeights::kStretches; s++) {
      const size_t from = AntennaWeights::stretch_at(s, n);
      for (size_t i = 0; i < AntennaWeights::kPoints; i++) look[s][i] = at(from + i);
    }
    _weights.next(look);
    const AntennaWeights::Reading r = _weights.reading();
    tally(r.snr_a, r.snr_b, r.snr, r.b_share, r.coherence);
  }
  const AntennaWeights::Pair &now = _weights.now();
  const float per = 1 / static_cast<float>(n);
  const cf ca(_dc[0], _dc[1]), cb(_dc[2], _dc[3]), da = (now.a - was.a) * per, db = (now.b - was.b) * per;
  return {was.a, was.b, -(was.a * ca + was.b * cb), da, db, -(da * ca + db * cb)};
}

// Combining: both paths, each without its DC, by the weights (Ramp).
void Combiner::combine_block(cf *a, const cf *b, size_t n) {
  float *x = reinterpret_cast<float *>(a);  // (real, imaginary, real, ...)
  const float *y = reinterpret_cast<const float *>(b);
  const std::array<float, 4> s = sums(x, y, n);
  follow_dc({s[0] / n, s[1] / n, s[2] / n, s[3] / n});
  const Ramp w = weigh(n, [&](size_t i) { return v4f{x[2 * i], x[2 * i + 1], y[2 * i], y[2 * i + 1]}; });
  // Four samples at a time, written out: as plain arithmetic over the samples the compiler counted them in integers and
  // made a float of every count (a fifth of this loop on a phone's middle cores). t: how far into the block each of the
  // four is, whole numbers up to kBlock, so exact as floats.
  v4f t = {1, 2, 3, 4};
  size_t i = 0;
  for (; i + 4 <= n; i += 4, t += 4.f) {
    const v4f x0 = load4(x + 2 * i), x1 = load4(x + 2 * i + 4), y0 = load4(y + 2 * i), y1 = load4(y + 2 * i + 4);
    const v4f xr = __builtin_shufflevector(x0, x1, 0, 2, 4, 6), xi = __builtin_shufflevector(x0, x1, 1, 3, 5, 7);
    const v4f yr = __builtin_shufflevector(y0, y1, 0, 2, 4, 6), yi = __builtin_shufflevector(y0, y1, 1, 3, 5, 7);
    const v4f ar = w.a.real() + t * w.da.real(), ai = w.a.imag() + t * w.da.imag();
    const v4f br = w.b.real() + t * w.db.real(), bi = w.b.imag() + t * w.db.imag();
    const v4f re = w.k.real() + t * w.dk.real() + ar * xr - ai * xi + br * yr - bi * yi;
    const v4f im = w.k.imag() + t * w.dk.imag() + ar * xi + ai * xr + br * yi + bi * yr;
    store4(x + 2 * i, __builtin_shufflevector(re, im, 0, 4, 1, 5));  // real, imaginary, real, ...
    store4(x + 2 * i + 4, __builtin_shufflevector(re, im, 2, 6, 3, 7));
  }
  for (; i < n; i++) {
    const float u = static_cast<float>(i + 1);
    a[i] = (w.a + u * w.da) * a[i] + (w.b + u * w.db) * b[i] + (w.k + u * w.dk);
  }
}

#if defined(__aarch64__)
// combine_block() in 16-bit floats. x: A's I and Q, then B's, as the ADC's integers.
void Combiner::combine_block(const int16_t *const x[4], size_t n, uint16_t *r, uint16_t *i) {
  using combine_half::mean;
  follow_dc({mean(x[0], n), mean(x[1], n), mean(x[2], n), mean(x[3], n)});
  const Ramp w = weigh(n, [&](size_t k) {
    return v4f{static_cast<float>(x[0][k]), static_cast<float>(x[1][k]), static_cast<float>(x[2][k]), static_cast<float>(x[3][k])};
  });
  combine_half::weighted(x, n, w, r, i);
}

void Combiner::from_paths(Paths &paths, uint16_t *r, uint16_t *i, size_t n) {
  // each path's I and Q, the block at hand behind the last kMaxLag samples before it, from which the path that leads is
  // taken its `lag` samples late
  int16_t x[4][kMaxLag + kBlock];
  for (int j = 0; j < kMaxLag; j++) {
    x[0][j] = static_cast<int16_t>(_tail_a[j].real()), x[1][j] = static_cast<int16_t>(_tail_a[j].imag());
    x[2][j] = static_cast<int16_t>(_tail_b[j].real()), x[3][j] = static_cast<int16_t>(_tail_b[j].imag());
  }
  int16_t *const to[4] = {x[0] + kMaxLag, x[1] + kMaxLag, x[2] + kMaxLag, x[3] + kMaxLag};
  const int late_a = std::max(-_lag, 0), late_b = std::max(_lag, 0);
  const int16_t *const from[4] = {to[0] - late_a, to[1] - late_a, to[2] - late_b, to[3] - late_b};
  for (size_t at = 0; at < n; at += kBlock) {
    const size_t m = std::min(n - at, kBlock);
    paths.fetch_both(at, m, to);
    combine_block(from, m, r + at, i + at);
    for (int16_t *p : x) std::memmove(p, p + m, kMaxLag * sizeof(int16_t));
  }
  for (int j = 0; j < kMaxLag; j++) _tail_a[j] = cf(x[0][j], x[1][j]), _tail_b[j] = cf(x[2][j], x[3][j]);
}
#endif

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
  // The noise the mean of all blocks so far until there are 100, then over ~100 blocks (2.6 ms at 40 MS/s): the first
  // blocks' DC is the least sure (see kDcSamples), and so is their noise, which then took longer than that to wear off
  // (the first block's read 20 times the true noise on the tests' signal).
  const Moments m = moments(x, y, ns, _dc);
  const Power p = estimate(m, 1.0 / std::min<double>(++_stat_blocks, 100));
  const double snra = p.sa / p.na, snrb = p.sb / p.nb;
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
  const double both = std::sqrt(_m2a * _m2b);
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
