// fpvDROID front end: demod()'s 40 MS/s half in 16-bit floats. See half_demod.h.
#if defined(__aarch64__)
#include "half_demod.h"

#include <algorithm>
#include <cmath>
#include <cstring>

#include "half.h"

namespace kp {

namespace {
using namespace half;

// Sample i of a chunk in 32-bit floats, and the eight pairs of samples from sample i on in 16-bit ones: the first of
// each pair (xr, xi), and the second (zr, zi).
cf sample(FloatSamples in, int i) { return in.x[i]; }
cf sample(HalfSamples in, int i) { return {to32(in.r[i]), to32(in.q[i])}; }
struct Pairs8 {
  float16x8_t xr, xi, zr, zi;
};
KP_HALF_INLINE Pairs8 pairs8(FloatSamples in, int i) {
  const float *p = reinterpret_cast<const float *>(in.x + i);
  const float32x4x4_t u = vld4q_f32(p), v = vld4q_f32(p + 16);  // (lanes: I even, Q even, I odd, Q odd)
  return {vcvt_high_f16_f32(vcvt_f16_f32(u.val[0]), v.val[0]), vcvt_high_f16_f32(vcvt_f16_f32(u.val[1]), v.val[1]),
          vcvt_high_f16_f32(vcvt_f16_f32(u.val[2]), v.val[2]), vcvt_high_f16_f32(vcvt_f16_f32(u.val[3]), v.val[3])};
}
KP_HALF_INLINE Pairs8 pairs8(HalfSamples in, int i) {
  const uint16x8x2_t r = vld2q_u16(in.r + i), q = vld2q_u16(in.q + i);
  return {vreinterpretq_f16_u16(r.val[0]), vreinterpretq_f16_u16(q.val[0]), vreinterpretq_f16_u16(r.val[1]),
          vreinterpretq_f16_u16(q.val[1])};
}

// The mixer for `pairs` (a multiple of 8) pairs of the chunk's samples from sample `at` on (an even place, then the
// odd one after it), less (dr, di): the even ones by (pr, pi) step^i into (ar, ai), the odd ones by half that into
// (br, bi). The rotation table's entries for the pairs' even and odd samples: (ter, tei), (tor, toi).
template <class In>
KP_HALF_CODE void mix_half(In in, int at, int pairs, const uint16_t *__restrict ter,
                           const uint16_t *__restrict tei, const uint16_t *__restrict tor,
                           const uint16_t *__restrict toi, float dr, float di, float pr, float pi,
                           uint16_t *__restrict ar, uint16_t *__restrict ai, uint16_t *__restrict br,
                           uint16_t *__restrict bi) {
  const float16x8_t vdr = dup8h(dr), vdi = dup8h(di), vpr = dup8h(pr), vpi = dup8h(pi);
  const float16x8_t vhr = dup8h(0.5f * pr), vhi = dup8h(0.5f * pi);
  for (int p = 0; p < pairs; p += 8) {
    const Pairs8 v = pairs8(in, at + 2 * p);
    const float16x8_t xr = vsubq_f16(v.xr, vdr), xi = vsubq_f16(v.xi, vdi);
    const float16x8_t zr = vsubq_f16(v.zr, vdr), zi = vsubq_f16(v.zi, vdi);
    const float16x8_t ur = load8h(ter + p), ui = load8h(tei + p), wr = load8h(tor + p), wi = load8h(toi + p);
    const float16x8_t c = vfmsq_f16(vmulq_f16(vpr, ur), vpi, ui), s = vfmaq_f16(vmulq_f16(vpr, ui), vpi, ur);
    store8h(ar + p, vfmsq_f16(vmulq_f16(xr, c), xi, s));
    store8h(ai + p, vfmaq_f16(vmulq_f16(xr, s), xi, c));
    const float16x8_t c1 = vfmsq_f16(vmulq_f16(vhr, wr), vhi, wi), s1 = vfmaq_f16(vmulq_f16(vhr, wi), vhi, wr);
    store8h(br + p, vfmsq_f16(vmulq_f16(zr, c1), zi, s1));
    store8h(bi + p, vfmaq_f16(vmulq_f16(zr, s1), zi, c1));
  }
}

// The halfband: f[j] (16-bit) for j < ny (and on to the next multiple of 32: the arrays have room), from the even
// places e (output j's window: e[j .. j + 11]) and the halved odd ones c (its centre: c[j]), with h its EVEN taps at
// the even places. 32 outputs a pass, four vectors of eight side by side: 36 loads of e for 32 outputs.
template <int EVEN>
KP_HALF_CODE void halfband_half(const uint16_t *__restrict e, const uint16_t *__restrict c, uint16_t *__restrict f,
                                int ny, const uint16_t *h) {
  float16x8_t hv[EVEN];
  for (int t = 0; t < EVEN; t++) hv[t] = dup8h_bits(h[t]);
  for (int j = 0; j < ny; j += 32) {
    float16x8_t a0 = load8h(c + j), a1 = load8h(c + j + 8), a2 = load8h(c + j + 16), a3 = load8h(c + j + 24);
    for (int t = 0; t < EVEN; t++) {
      a0 = vfmaq_f16(a0, hv[t], load8h(e + j + t));
      a1 = vfmaq_f16(a1, hv[t], load8h(e + j + 8 + t));
      a2 = vfmaq_f16(a2, hv[t], load8h(e + j + 16 + t));
      a3 = vfmaq_f16(a3, hv[t], load8h(e + j + 24 + t));
    }
    store8h(f + j, a0);
    store8h(f + j + 8, a1);
    store8h(f + j + 16, a2);
    store8h(f + j + 24, a3);
  }
}

// The discriminator: out[i] = the angle from sample i - 1 to sample i of (r, q), times k, and centre, for i < n (r[-1]
// and q[-1] are the sample before; r and q may be read, and out is not written, past n). atan2_bf()'s steps, with the
// divide by the reciprocal's estimate and one step, and the last one (the turn into MHz) in 32-bit. least: what the
// larger of a product's two parts is taken to be at the least.
struct Disc16 {
  float16x8_t p3, p2, p1, half_pi, pi, least;
  uint16x8_t sign;
};
KP_HALF_INLINE float16x8_t disc8(const uint16_t *r, const uint16_t *q, const Disc16 &c) {
  const float16x8_t a = load8h(r), b = load8h(q), a0 = load8h(r - 1), b0 = load8h(q - 1);
  const float16x8_t re = vfmaq_f16(vmulq_f16(a, a0), b, b0), im = vfmsq_f16(vmulq_f16(b, a0), a, b0);
  const float16x8_t ax = vabsq_f16(re), ay = vabsq_f16(im);
  const float16x8_t mx = vmaxq_f16(vmaxq_f16(ax, ay), c.least), mn = vminq_f16(ax, ay);
  const float16x8_t e = vrecpeq_f16(mx), t = vmulq_f16(vmulq_f16(mn, e), vrecpsq_f16(mx, e)), s = vmulq_f16(t, t);
  const float16x8_t p = vmulq_f16(vfmaq_f16(c.p1, vfmaq_f16(c.p2, c.p3, s), s), s);
  float16x8_t w = vfmaq_f16(t, t, p);
  w = vbslq_f16(vcgtq_f16(ay, ax), vsubq_f16(c.half_pi, w), w);
  w = vbslq_f16(vcltzq_f16(re), vsubq_f16(c.pi, w), w);
  return vbslq_f16(c.sign, im, w);
}
KP_HALF_INLINE void in_mhz(float *out, float16x8_t w, float32x4_t k, float32x4_t centre) {
  vst1q_f32(out, vfmaq_f32(centre, vcvt_f32_f16(vget_low_f16(w)), k));
  vst1q_f32(out + 4, vfmaq_f32(centre, vcvt_high_f32_f16(w), k));
}
KP_HALF_CODE void discriminate16(const uint16_t *__restrict r, const uint16_t *__restrict q, int n,
                                 float *__restrict out, float k, float centre) {
  const Disc16 c = {dup8h(-0.0464964749f), dup8h(0.15931422f), dup8h(-0.327622764f), dup8h(1.57079637f),
                    dup8h(3.14159274f), dup8h(1.f / 16384), vdupq_n_u16(0x8000)};
  const float32x4_t kv = vdupq_n_f32(k), cv = vdupq_n_f32(centre);
  int i = 0;
  for (; i + 16 <= n; i += 16) {
    const float16x8_t a = disc8(r + i, q + i, c), b = disc8(r + i + 8, q + i + 8, c);
    in_mhz(out + i, a, kv, cv);
    in_mhz(out + i + 8, b, kv, cv);
  }
  for (; i < n; i += 8) {
    float last[8];
    in_mhz(last, disc8(r + i, q + i, c), kv, cv);
    std::memcpy(out + i, last, static_cast<size_t>(std::min(8, n - i)) * sizeof(float));
  }
}
}  // namespace

FrontEnd::HalfDemod::HalfDemod(const float *h, ChannelFilter *chan, CarrierTrack *track) : _chan(chan), _track(track) {
  // (a chunk's outputs, the halfband's reach, a pass's overrun of 32; and after the output, what run16 reads past it)
  const size_t len = kTab / 2 + 2 * kHb + 32;
  for (auto *v : {&_er, &_ei, &_cr, &_ci}) v->assign(len, 0);
  for (auto *v : {&_yr, &_yi}) v->assign(len + ChannelFilter::kRun16Over, 0);
  for (int t = 0; t < kEven; t++) _h[t] = to16(h[2 * t]);
  if (!_chan) return;
  for (auto *v : {&_past_r, &_past_q}) *v = WithHistory<uint16_t, kPast>(kTab / 2 + 16);
  for (auto &v : _wide) v.assign(kPast + kTab / 2 + 16, 0.f);
}

void FrontEnd::HalfDemod::tune(double hz, double fs_in) {
  for (auto *v : {&_te_r, &_te_i, &_to_r, &_to_i}) v->resize(kTab / 2);
  for (int p = 0; p < kTab / 2; p++)
    for (int o = 0; o < 2; o++) {
      const double b = -2 * M_PI * hz / fs_in * (2 * p + o);
      (o ? _to_r : _te_r)[p] = to16(std::cos(b));
      (o ? _to_i : _te_i)[p] = to16(std::sin(b));
    }
}

template <class In>
int FrontEnd::HalfDemod::run(In in, int m, int &phase, cf dc, cf rot, const float *tr, const float *ti, float k,
                             float centre, float follow, float *out) {
  const int ny = halve(in, m, phase, dc, rot * kScale, tr, ti);
  if (ny == 0) return 0;
  ChannelFilter::Stream16 y = {_yr.data() + kRoom, _yi.data() + kRoom};
  if (_chan) {
    _chan->look16(y.r, y.q, ny);
    y = _chan->run16(_yr.data(), _yi.data(), ny);
    y = {_past_r.take(y.r, ny), _past_q.take(y.q, ny)};
    if (follow > 0) {  // (as FrontEnd::demod in 32-bit floats has it)
      constexpr int kThen = kRoom - ChannelFilter::kHistory / 2;
      to_floats(y.r - kPast, kPast + ny, _wide[0].data()), to_floats(y.q - kPast, kPast + ny, _wide[1].data());
      to_floats(_yr.data() + kThen, ny, _wide[2].data()), to_floats(_yi.data() + kThen, ny, _wide[3].data());
      _track->demod(_wide[0].data() + kPast, _wide[1].data() + kPast, _wide[2].data(), _wide[3].data(), ny, follow,
                    _chan->taps(), centre, out);
      return ny;
    }
    discriminate16(y.r - CarrierTrack::kDelay, y.q - CarrierTrack::kDelay, ny, out, k, centre);
    return ny;
  }
  y.r[-1] = _prev_r, y.q[-1] = _prev_i;
  discriminate16(y.r, y.q, ny, out, k, centre);
  _prev_r = y.r[ny - 1], _prev_i = y.q[ny - 1];
  return ny;
}

// (64 samples at a time in 16-bit floats, those added up in 32-bit ones)
KP_HALF_CODE cf FrontEnd::HalfDemod::mean(HalfSamples in, int m) {
  float32x4_t sr = vdupq_n_f32(0), sq = sr;
  int i = 0;
  while (i + 8 <= m) {
    float16x8_t a = dup8h(0), b = a;
    for (const int end = std::min(m & ~7, i + 64); i < end; i += 8) {
      a = vaddq_f16(a, load8h(in.r + i));
      b = vaddq_f16(b, load8h(in.q + i));
    }
    sr = vaddq_f32(sr, halves_added(a));
    sq = vaddq_f32(sq, halves_added(b));
  }
  cf sum = {vaddvq_f32(sr), vaddvq_f32(sq)};
  for (; i < m; i++) sum += sample(in, i);
  return sum / static_cast<float>(m);
}

template <class In>
int FrontEnd::HalfDemod::halve(In in, int m, int &phase, cf dc, cf rot, const float *tr, const float *ti) {
  constexpr int E = kHb / 2;
  const float dr = dc.real(), di = dc.imag(), pr = rot.real(), pi = rot.imag();
  const int j0 = phase;
  uint16_t *er = _er.data(), *ei = _ei.data(), *cr = _cr.data(), *ci = _ci.data();
  const float hr = 0.5f * pr, hi = 0.5f * pi;
  // (one sample in 32-bit floats, rounded at the end: where a chunk starts or ends between pairs, and the last few)
  const auto mix1 = [=](int i, float rr, float ri, uint16_t &r, uint16_t &q) {
    const cf x = sample(in, i);
    const float xr = x.real() - dr, xi = x.imag() - di;
    const float c = rr * tr[i] - ri * ti[i], s = rr * ti[i] + ri * tr[i];
    r = to16(xr * c - xi * s);
    q = to16(xr * s + xi * c);
  };
  if (j0) mix1(0, hr, hi, cr[E - 1], ci[E - 1]);
  const int pairs = (m - j0) / 2, whole = pairs & ~7;
  // the table's entries for the pairs' even samples and their odd ones (j0 = 1: the even samples are the table's odd
  // places, the odd ones its even places from the next on)
  const uint16_t *ter = j0 ? _to_r.data() : _te_r.data(), *tei = j0 ? _to_i.data() : _te_i.data();
  const uint16_t *tor = j0 ? _te_r.data() + 1 : _to_r.data(), *toi = j0 ? _te_i.data() + 1 : _to_i.data();
  mix_half(in, j0, whole, ter, tei, tor, toi, dr, di, pr, pi, er + E, ei + E, cr + E, ci + E);
  for (int p = whole; p < pairs; p++) {
    mix1(j0 + 2 * p, pr, pi, er[E + p], ei[E + p]);
    mix1(j0 + 2 * p + 1, hr, hi, cr[E + p], ci[E + p]);
  }
  if ((m - j0) & 1) mix1(m - 1, pr, pi, er[E + pairs], ei[E + pairs]);
  const int ny = (m - j0 + 1) / 2;
  halfband_half<kEven>(er, cr + kHb / 4, _yr.data() + kRoom, ny, _h);
  halfband_half<kEven>(ei, ci + kHb / 4, _yi.data() + kRoom, ny, _h);
  phase = j0 + 2 * ny - m;
  for (uint16_t *v : {er, ei, cr, ci}) std::memmove(v, v + ny, E * sizeof(uint16_t));
  return ny;
}

template int FrontEnd::HalfDemod::run(FloatSamples, int, int &, cf, cf, const float *, const float *, float, float,
                                      float, float *);
template int FrontEnd::HalfDemod::run(HalfSamples, int, int &, cf, cf, const float *, const float *, float, float,
                                      float, float *);

}  // namespace kp
#endif
