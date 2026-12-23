// fpvDROID decoder: the luma and colour paths. See picture_filters.h.
#include "picture_filters.h"

#include <algorithm>
#include <cmath>
#include <utility>

namespace kp {

PictureFilters::PictureFilters(double fs, bool colour) : _fs(fs), _colour(colour) {
  for (Biquad *b : {&_cl_r1, &_cl_i1}) b->design(1.2e6, fs, 0.54);
  for (Biquad *b : {&_cl_r2, &_cl_i2}) b->design(1.2e6, fs, 1.31);
  _lp_luma.design(3.0e6, fs, 0.54);
  _lp_luma2.design(3.0e6, fs, 1.31);
  _sync.lp.design(1.0e6, fs);
  _sync_four.design(_sync.lp);
}

void PictureFilters::set_std(const VideoStd &s) {
  const double a = 2 * M_PI * s.fsc / _fs;
  _lo_step = cf(static_cast<float>(std::cos(a)), static_cast<float>(std::sin(a)));
  _lo_rad = a;
  _luma_notch.notch(s.fsc, _fs, 1.5);  // the subcarrier out of the picture (also the B/W herringbone)
}

void PictureFilters::skip(uint64_t cnt) {
  _lo *= std::polar(1.f, static_cast<float>(std::remainder(_lo_rad * static_cast<double>(cnt), 2 * M_PI)));
}

std::optional<Burst> PictureFilters::burst(const SampleRings &R, double ls) const {
  const double us = 1e-6 * _fs;
  const int64_t i0 = static_cast<int64_t>(ls + 6.0 * us), i1 = static_cast<int64_t>(ls + 7.8 * us);
  if (!R.has(i0, i1)) return std::nullopt;
  cf b{};
  for (int64_t i = i0; i < i1; i++) b += R.chroma[i & R.mask];
  b /= static_cast<float>(i1 - i0);
  float nv = 0;
  for (int64_t i = i0; i < i1; i++) nv += std::norm(R.chroma[i & R.mask] - b);
  return Burst{b, nv / static_cast<float>(i1 - i0)};
}

// The chain: the two sections of luma, U and V, and the notch on luma behind them.
//
// What a sample costs here, on a phone's cores above all, is less the filters' arithmetic than the number of
// instructions around it: a sample's work is a chain of filters, and a core has only so many instructions in hand
// at once, so it gets little of the next sample started before this one is done. So the samples go in runs that
// lie in one stretch of the ring; the first sections of luma, U and V go in one vector with the notch in its fourth
// lane (NotchState::a), their second sections in another (b), one step of each per sample; and the stages are a
// step apart, each taking what the step before left, so that nothing in a step waits for anything else in it and
// the core runs the steps of several samples at once: in one step the first sections are at sample t, the second
// at t - 1 and the notch at t - 2. (Stepped together on the same sample, a vector waits for the slowest thing that
// feeds any of its lanes, and a sample costs as much as with the sections one after the other.) Each lane's
// arithmetic is Biquad::run's, on the same numbers in the same order as when the sections ran one after the other.
// At the two ends of a run a stage has no sample: its lanes are stepped on nothing and put back as they were. The
// loop is compiled with colour and without, and takes several steps to a pass. The second vector's fourth lane is
// the sync path's low-pass (kepyur's), on the sample itself, a step behind as the second sections are.
namespace {

struct NotchState {
  Biquad4 a;  // lanes 0-2: the first sections of luma, U, V; lane 3: the notch
  Biquad4 b;  // lanes 0-2: their second sections; lane 3: the sync path's low-pass
  std::complex<float> osc;
};

struct NotchIn {  // a run of samples
  const float *x;
  float *lr;                // where they go: brightness ...
  std::complex<float> *cr;  // ... and colour
  float *lp;                // ... and the sync path's low-pass
  size_t n;
  size_t renorm;            // the sample at which the oscillator is brought back to length 1 (none: >= n)
  std::complex<float> step;
};

// Lanes [from, to) of a section's state as they were in `was`.
inline void put_back(Biquad4 &q, const Biquad4 &was, int from, int to) {
  for (int i = from; i < to; i++) {
    q.z1[i] = was.z1[i];
    q.z2[i] = was.z2[i];
  }
}

template <bool kCol> void notch_run(NotchState &st, const NotchIn &r) {
  using cf = std::complex<float>;
  Biquad4 a = st.a, b = st.b;
  cf osc = st.osc;
  const cf step = r.step;
  const size_t n = r.n;
  v4f ya_was{}, yb_was{};  // the two vectors' outputs of the step before
  // One step, t = 0 .. n + 1. A: the first sections have a sample (t); B: the second have one (t - 1); N: the
  // notch has one (t - 2).
  const auto one = [&](size_t t, bool A, bool B, bool N) __attribute__((always_inline)) {
    v4f in{};
    if (A) {
      const float x = r.x[t];
      cf c{};
      if (kCol) {
        c = x * std::conj(osc);
        osc *= step;
        if (t == r.renorm) osc /= std::abs(osc);
      }
      in = v4f{x, c.real(), c.imag(), 0.f};
    }
    if (N) in[3] = yb_was[0];
    const Biquad4 a_was = a;
    const v4f ya = a.run(in);
    if (!A) put_back(a, a_was, 0, 3);
    if (!N) put_back(a, a_was, 3, 4);
    if (N) r.lr[t - 2] = ya[3];
    if (B) {
      v4f xb = ya_was;
      xb[3] = r.x[t - 1];  // (the sync path's low-pass takes the sample itself)
      const v4f yb = b.run(xb);
      if (kCol) r.cr[t - 1] = cf(yb[1], yb[2]);
      r.lp[t - 1] = yb[3];
      yb_was = yb;
    }
    ya_was = ya;
  };
  // (both in line: left as a function of its own, this one would have the loop's filters kept in memory for it)
  const auto edge = [&](size_t t) __attribute__((always_inline)) { one(t, t < n, t >= 1 && t <= n, t >= 2); };
  size_t t = 0;
  for (; t < 2 && t < n + 2; t++) edge(t);
  // (several steps to a pass: what a step hands on then stays where it is from one to the next)
  for (; t + 4 <= n; t += 4) {
    one(t, true, true, true);
    one(t + 1, true, true, true);
    one(t + 2, true, true, true);
    one(t + 3, true, true, true);
  }
  for (; t < n; t++) one(t, true, true, true);
  for (; t < n + 2; t++) edge(t);
  st.a = a;
  st.b = b;
  st.osc = osc;
}

// The middle one of three by value: max(min(a, b), min(max(a, b), s)), each choice the one std::min / max makes,
// down to which of two equal values. (Through std::min and max on an array the compilers made branches of it, taken
// by the noise, which cost more than the filters; kepyur's.)
inline float median3(float a, float b, float s) {
  const float lo = b < a ? b : a, hi = a < b ? b : a, t = s < hi ? s : hi;
  return lo < t ? t : lo;
}

}  // namespace

// The sync path's low-pass into lp, behind the two before (through the notch chain, or without it in a loop of its
// own), then the median of each three of those, a loop of straight arrays that the compilers make vectors of. (On a
// phone's cores that is quicker than the median in the low-pass's loop.)
void PictureFilters::run(SampleRings &R, const float *d, size_t cnt, float *sync, bool raw, bool rings) {
  float lp[kPiece + 2];
  lp[0] = _sync.b, lp[1] = _sync.a;
  if (raw) {
    Biquad ls = _sync.lp;
    _sync_four.run(ls, d, cnt, lp + 2, R.w);
    _sync.lp = ls;
    if (rings) R.put_raw(d, cnt);
    else R.w += cnt;
    _stood += cnt;
  } else {
    notch(R, d, cnt, lp + 2);
  }
  for (size_t k = 0; k < cnt; k++) sync[k] = median3(lp[k + 1], lp[k], lp[k + 2]);
  _sync.b = lp[cnt], _sync.a = lp[cnt + 1];
}

void PictureFilters::notch(SampleRings &R, const float *d, size_t cnt, float *lp) {
  // (switched on after the comb filter: the oscillator stood still while the samples went by raw. Left there, the
  // bursts jumped by as much, 78 degrees on one switch, and the colours were wrong until the burst lock had
  // followed.)
  if (_stood > 0) skip(std::exchange(_stood, 0));
  NotchState st{{}, {}, _lo};
  st.a.load(0, _lp_luma);
  st.a.load(1, _cl_r1);
  st.a.load(2, _cl_i1);
  st.a.load(3, _luma_notch);
  st.b.load(0, _lp_luma2);
  st.b.load(1, _cl_r2);
  st.b.load(2, _cl_i2);
  st.b.load(3, _sync.lp);
  const bool col = _colour;
  const size_t mask = R.mask;
  NotchIn in{};
  in.step = _lo_step;
  uint64_t idx = R.w;
  while (cnt > 0) {  // (the stretches of the rings they lie in)
    const size_t at = idx & mask;
    const size_t n = std::min(cnt, mask + 1 - at);
    in.x = d;
    in.lr = R.luma.data() + at;
    in.cr = R.chroma.data() + at;
    in.lp = lp;
    in.n = n;
    in.renorm = static_cast<size_t>((4096 - (idx & 4095)) & 4095);
    if (col) notch_run<true>(st, in);
    else notch_run<false>(st, in);
    d += n;
    lp += n;
    idx += n;
    cnt -= n;
  }
  R.w = idx;
  st.b.store(3, _sync.lp);
  st.a.store(0, _lp_luma);
  st.b.store(0, _lp_luma2);
  st.a.store(3, _luma_notch);
  if (col) {  // without colour its filters stay as they were (only ever fed zeros here)
    st.a.store(1, _cl_r1);
    st.a.store(2, _cl_i1);
    st.b.store(1, _cl_r2);
    st.b.store(2, _cl_i2);
    _lo = st.osc;
  }
}

}  // namespace kp
