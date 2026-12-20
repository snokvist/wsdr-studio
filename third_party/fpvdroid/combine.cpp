// Two-antenna video (maximal-ratio combining of path A and path B): see combine.h. From Play RX
// (github.com/scerstt/PlayRX, GPL-2.0).
#include "combine.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <iterator>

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
// This and the other steps both modes take once a block (estimate(), phase(), tally()) are always_inline: left to
// the compiler, which calls them, the combiner took up to 4 % longer on the PC (g++).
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

Combiner::Combiner(double fs) : _fs(fs), _lag(0) {}

void Combiner::reset(double fs, bool select) {
  const Kept kept = _kept;
  *this = Combiner(fs);
  _kept = kept;
  _kept.select = select;
  for (const KnownLag &k : _kept.lags)
    if (k.fs > 0 && std::abs(k.fs - fs) < 1) {
      _lag = k.lag;
      _lag_measured = true;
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
}

void Combiner::cut() { _cut = true; }

// After a cut (the start, reset(), cut()) there is nothing to delay the leading path with for the first few
// samples of a call. a0, b0: the call's first sample of each path.
//  - Where nothing has been combined yet (the start, reset()): its first sample held. Not zeros: the carrier
//    has a constant envelope, and a step up from nothing reads as noise on that path (on a strong signal it
//    lost a third of its weight for the first 10 ms). The weights start at A alone and come in over the
//    first blocks, so the held sample itself, whose phase is wrong, carries next to no weight.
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

void Combiner::process(Paths &paths, cf *out, size_t n) {
  if (n == 0) return;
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

void Combiner::pick_lag() {
  const int best = static_cast<int>(std::max_element(_q, _q + kLags) - _q);
  // Not at the end of the range (the true peak may lie beyond it), on a signal both paths have, and alone.
  bool clear = best > 0 && best < kLags - 1 && _q[best] > kLagMinCoh2 * _qp;
  for (int k = 0; k < kLags && clear; k++)
    if (std::abs(k - best) >= kLagApart && _q[k] > kLagClear * _q[best]) clear = false;
  if (!clear) return;  // nothing to go by this time: the offset stays what it was
  int lag = best - kMaxLag;
  // A true offset half way between two samples would have the two take turns: stay with the one in use while it
  // is next to the best and about as good. Only with one measured: the 0 a stream starts from is nobody's verdict.
  if (_lag_measured && std::abs(lag - _lag) == 1 && _q[_lag + kMaxLag] > 0.95 * _q[best]) lag = _lag;
  _lag = lag;
  _lag_measured = true;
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

// The block's moments over its first n samples, each path without its DC (dc: as _dc). keep(i, ar, ai, br, bi) is
// handed each of those samples so, A's real and imaginary parts and B's.
template <class Keep>
Combiner::Moments Combiner::moments(const float *x, const float *y, size_t n, const float *dc, Keep keep) {
  const size_t whole = n - n % kLanes;
  const float dcar = dc[0], dcai = dc[1], dcbr = dc[2], dcbi = dc[3];
  float s2a[kLanes] = {}, s4a[kLanes] = {}, s2b[kLanes] = {}, s4b[kLanes] = {}, scr[kLanes] = {}, sci[kLanes] = {};
  const auto add = [&](size_t i, size_t j) {
    const float xr = x[2 * i] - dcar, xi = x[2 * i + 1] - dcai;
    const float yr = y[2 * i] - dcbr, yi = y[2 * i + 1] - dcbi;
    keep(i, xr, xi, yr, yi);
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

// The block's moments into the running estimates, and each path's signal and noise from those (M2M4; the noise
// floored at the 12-bit quantisation and 40 dB SNR). kn: how far each path's noise goes toward this block's. The
// receiver noise hardly changes at a fixed gain, while each block's estimate of it is jumpy when the signal is
// strong (a small difference of two big numbers): it is averaged slowly, while the signal itself is tracked fast.
__attribute__((always_inline)) inline Combiner::Power Combiner::estimate(const Moments &m, double kn) {
  const double k = _init ? 0.3 : 1.0;  // ~3 blocks (~150 us at 20 MS/s): far quicker than a fade
  _m2a += (m.m2a - _m2a) * k;
  _m4a += (m.m4a - _m4a) * k;
  _m2b += (m.m2b - _m2b) * k;
  _m4b += (m.m4b - _m4b) * k;
  _c += (std::complex<double>(m.cr, m.ci) - _c) * k;
  const auto split = [](double m2, double m4, double &s, double &nz) {
    s = m2m4_signal(m2, m4);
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
__attribute__((always_inline)) inline void Combiner::tally(double snra, double snrb, double snrc, double share) {
  _sa += snra;
  _sb += snrb;
  _sc += snrc;
  _share += share;
  _coh += std::sqrt(_m2a * _m2b) > 0 ? std::abs(_c) / std::sqrt(_m2a * _m2b) : 0;
  const double thr = std::pow(10.0, kFadeDb / 10);
  if (snra < thr) {
    _fade++;
    if (snrc >= thr) _resc++;
  }
  _nb++;
}

// Combining: the statistics over the whole block, and both paths weighted by them.
void Combiner::combine_block(cf *a, const cf *b, size_t n) {
  // The samples as plain floats (real, imaginary, real, ...), and every sum over the block in float, made double
  // once per block: this runs on every sample of both paths.
  float *x = reinterpret_cast<float *>(a);
  const float *y = reinterpret_cast<const float *>(b);
  // DC (the adapter's DC line), smoothed across blocks like the demodulator does
  const std::array<float, 4> s = sums(x, y, n);
  for (int j = 0; j < 4; j++) {
    const float mean = s[j] / n;
    if (!_init) _dc[j] = mean;
    _dc[j] += (mean - _dc[j]) * 0.3f;
  }
  // The moments, and each sample without its DC, the real and the imaginary parts apart, kept for the combining
  // below (which then has neither to take the DC off nor to take the samples apart again: on a phone's middle cores
  // both passes are held up by nothing but the number of float operations). A block is kBlock samples at most:
  // process() deals them out.
  float ar[kBlock], ai[kBlock], br[kBlock], bi[kBlock];
  const Moments m = moments(x, y, n, _dc, [&](size_t i, float xr, float xi, float yr, float yi) {
    ar[i] = xr, ai[i] = xi, br[i] = yr, bi[i] = yi;
  });
  const Power p = estimate(m, _init ? 0.01 : 1.0);  // the noise over ~5 ms
  const std::complex<double> rot = phase();         // turns B into step with A
  double wa = std::sqrt(p.sa) / p.na, wb = std::sqrt(p.sb) / p.nb;
  // Neither estimate reads a signal: one path alone, by the paths' weak readings (combine.h). The readings are
  // kept up on every block, and the path follows the weights while there are any.
  _weak[0].block(m.m2a, m.m4a, _m2a, _m4a, n, _fs);
  _weak[1].block(m.m2b, m.m4b, _m2b, _m4b, n, _fs);
  const bool read = wa + wb > 0;
  if (read) {
    _alone = wb > wa;
  } else {
    if (_weak[1 - _alone].snr() > kSwitch * _weak[_alone].snr()) _alone = 1 - _alone;
    wa = 1 - _alone, wb = _alone;
  }
  const double tot = wa + wb;
  const float wa_new = static_cast<float>(wa / tot);
  const float wbr_new = static_cast<float>(wb / tot * rot.real()), wbi_new = static_cast<float>(wb / tot * rot.imag());
  // combine, the weights moving linearly from the last block's to this one's
  {
    const float wa0 = _wa, wbr0 = _wbr, wbi0 = _wbi;
    const float dwa = (wa_new - wa0) / n, dwbr = (wbr_new - wbr0) / n, dwbi = (wbi_new - wbi0) / n;
    // Four samples at a time, written out: as plain arithmetic over the samples the compiler counted them in
    // integers and made a float of every count (a fifth of this loop on a phone's middle cores), and put as
    // groups like the sums above it made half-width work of it. t: how far into the block each of the four is,
    // whole numbers up to kBlock, so exact as floats.
    v4f t = {1, 2, 3, 4};
    size_t i = 0;
    for (; i + 4 <= n; i += 4, t += 4.f) {
      const v4f ua = wa0 + t * dwa, ubr = wbr0 + t * dwbr, ubi = wbi0 + t * dwbi;
      const v4f xr = load4(ar + i), xi = load4(ai + i), yr = load4(br + i), yi = load4(bi + i);
      const v4f re = ua * xr + ubr * yr - ubi * yi;  // ua * x + ub * y
      const v4f im = ua * xi + ubr * yi + ubi * yr;
      store4(x + 2 * i, __builtin_shufflevector(re, im, 0, 4, 1, 5));  // real, imaginary, real, ...
      store4(x + 2 * i + 4, __builtin_shufflevector(re, im, 2, 6, 3, 7));
    }
    for (; i < n; i++) {
      const float ts = static_cast<float>(i + 1);
      const float ua = wa0 + ts * dwa, ubr = wbr0 + ts * dwbr, ubi = wbi0 + ts * dwbi;
      x[2 * i] = ua * ar[i] + ubr * br[i] - ubi * bi[i];
      x[2 * i + 1] = ua * ai[i] + ubr * bi[i] + ubi * br[i];
    }
  }
  _wa = wa_new;
  _wbr = wbr_new;
  _wbi = wbi_new;
  const double snra = p.sa / p.na, snrb = p.sb / p.nb, snrc = snra + snrb;
  tally(snra, snrb, snrc, read ? snrb / snrc : _alone);  // no signal read: the path used alone
}

// Select: the statistics as combining takes them, but over the block's first kStat samples only (a, b: those ns of
// each path), and the change of path they may call for.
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
  // The noise the mean of all blocks so far until there are 100, then over the same ~100 blocks (2.6 ms at 40 MS/s)
  // as combining: the first blocks' DC is the least sure (see kDcSamples), and so is their noise, which then took
  // longer than that to wear off (the first block's read 20 times the true noise on the tests' signal).
  const Moments m = moments(x, y, ns, _dc, [](size_t, float, float, float, float) {});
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
  tally(snra, snrb, _sel ? snrb : snra, _sel);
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
