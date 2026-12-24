// fpvDROID front end: the adapter's DC filter undone. See dc_restore.h.
// Block-wise, and branch-free inside a step, so that the compiler vectorises it: a sample costs a dozen multiplies
// and no square root. The mean moves with the samples themselves, one by one (their running sum over the time
// constant); what holds that sum in place, the carrier's one size, goes into it a step of 1.6 us at a time (the
// mean's own time is 4 to 6 us): see step(). What the samples say about the stream (its size, whether it is
// clipped, steps of the chip's gain) is taken from a quarter of them; on a weak signal, where nothing is put back,
// from one block in eight and nothing else is done.
#include "dc_restore.h"

#include <algorithm>
#include <cmath>

#include "log.h"
#include "vec.h"

namespace kp {

namespace {
constexpr int kBlock = 256;        // samples to a block: the carrier's size, how even it is, the easing in and out
constexpr double kStepS = 1.6e-6;  // a step: 32 samples at 20 MS/s, 64 at 40
constexpr int kThin = 4;           // what a block's samples say is taken from a kThin-th of them
constexpr int kMost = kBlock / kThin;
constexpr int kMaxSteps = kBlock / 32;
constexpr int kMostStep = 64;     // samples to a step at the most
constexpr int kIdle = 8;           // on a weak signal: a look at one block in this many
constexpr int kStat = 16384;       // samples to a reading of the clipping measure
constexpr float kOwnRate = 1.f / 2048;  // the stream's own offset: a mean over this many blocks looked at (26 ms)
constexpr int kOwnKnown = 256;     // ... known well enough after this many (3 ms)
constexpr float kClipOn = -0.002f, kClipOff = -0.001f;  // the measure less 3/4: clipped under, clear over
constexpr float kDiag2 = 0.36f;    // I^2 and Q^2 both over this much of the sample's power: 8 degrees about a diagonal
constexpr float kNear = 0.93f;     // a component over this much of the chip's limit, while clipped: cut
constexpr float kStrongOn = 0.15f, kStrongOff = 0.21f;  // the size's spread (sd / size): strong under, weak over
constexpr float kStep = 0.36f;     // a step of the chip's gain: the power under this much of the carrier's, or
                                   // over 1 / it
constexpr float kPlain2 = 0.5f;    // ... in samples that turn together (a carrier, not noise): 0.7 of the way, squared
constexpr double kAwayHz = 0.5e6;  // ... and turn this fast at the least: a carrier away from the DC point
constexpr double kQuietS = 0.02;   // ... and nothing is put back until the gain has kept still this long
constexpr float kSizeRate = 1.f / 16;  // the carrier's size: a mean over this many blocks looked at (0.2 ms)
constexpr int kSizeKnown = 16;     // ... known well enough after this many
constexpr float kEaseFast = 1.f / 16;  // the mean is eased out by this much a block on a signal that is plainly weak:
constexpr float kWeakNow = 0.3f;   // the size's spread over this
constexpr float kTiny = 1e-12f;
// The time constant's measurement.
constexpr int kStretch = 5;        // blocks to a stretch at 20 MS/s (64 us, a line), the first not counted: the
                                   // three start from the same mean and have to come apart
constexpr int kEvery = 128;        // blocks from one stretch's start to the next's (the three cost an eighth more)
constexpr int kLook = 64;          // usable stretches to a look at the three (a tenth of a second at best)
constexpr double kApart = 0.08;    // the outer two's time constants: this much either side
constexpr double kCurve = 0.004;   // the three bend at least this much (of the middle one's): a lowest point
constexpr double kSlope = 0.02;    // or the outer two differ by this much: a way to go
constexpr double kLeast = 1e-5;    // ... and either by this much a stretch at the least: more than nothing at all
                                   // (a recording that says something: 1e-4 and over)
constexpr double kGain = 0.5;      // of the way to where they say the most even one is, a look

// A vector's sum (vec.h's vectors: NEON on a phone, SSE on a PC).
inline float sum(v4f v) { return (v[0] + v[1]) + (v[2] + v[3]); }
typedef int v4i __attribute__((vector_size(16)));  // what comparing two v4f gives: all ones where true

// For two samples in one (I, Q, I, Q): the first sample where the second is and nothing where it was; the two
// samples' sum, twice over; each sample's I and Q changed over; the first samples of two such vectors; the larger
// and the smaller of two vectors' values, place by place.
inline v4f first_as_second(v4f v) { return __builtin_shufflevector(v4f{}, v, 0, 1, 4, 5); }
inline v4f sum_twice(v4f v) { return v + __builtin_shufflevector(v, v, 2, 3, 0, 1); }
inline v4f changed_over(v4f v) { return __builtin_shufflevector(v, v, 1, 0, 3, 2); }
inline v4i changed_over(v4i v) { return __builtin_shufflevector(v, v, 1, 0, 3, 2); }
inline v4f firsts(v4f a, v4f b) { return __builtin_shufflevector(a, b, 0, 1, 4, 5); }
inline v4f larger(v4f a, v4f b) {
  v4f r;
  for (int k = 0; k < 4; k++) r[k] = a[k] > b[k] ? a[k] : b[k];
  return r;
}
inline v4f smaller(v4f a, v4f b) {
  v4f r;
  for (int k = 0; k < 4; k++) r[k] = a[k] < b[k] ? a[k] : b[k];
  return r;
}

}  // namespace

namespace dc {

// The circle the carrier runs on, as of the blocks before the one in hand: its size, about the stream's own
// offset. That offset is no part of the carrier: it is taken off the samples before anything else (and left in the
// samples themselves).
struct Circle {
  float a, own_r, own_i;
};

// What a block's samples say as they came: for the clipping measure (s4, p2, the largest I^2 and Q^2) and the
// carrier near the diagonals (its power's sum and sum of squares, and how many samples), from the block's first
// quarter; and each step's mean power (pw: steps of them).
// (Both measures go by where the samples are round the circle, so they want samples that follow each other: every
// fourth of a carrier 1.25 MHz from the DC point, where the porch is, is the same four places over and over.)
// All of it on the samples less the stream's own offset; and for that offset, the mean of the block's samples as
// they came (mr, mi: of all of them, since every fourth of a carrier a quarter of the rate from the DC point is
// one place, and its mean the carrier).
struct Seen {
  float s4, p2, tr, ti, ds, d2, dn, mr, mi;
  float pw[kMaxSteps];
  int steps;
};

}  // namespace dc

using dc::Mean;
using dc::Seen;
using dc::Circle;

namespace {
// A block's m samples looked at (Seen). Each step's mean power is from eight of its samples: steps of `step`
// samples, two samples at each of four places along it; a last one cut short by the block's end counts for what
// it has.
inline Seen look(const float *f, int m, int step, const Circle &cir) {
  const v4f own = {cir.own_r, cir.own_i, cir.own_r, cir.own_i}, diag = all4(kDiag2);
  // the first quarter, two samples to a vector (an odd one left over is not looked at); each sample's power, and
  // whether it is near a diagonal, come out twice over
  const int n = std::min(m, kMost) & ~1;
  v4f s4v{}, p2v{}, most{}, dsv{}, d2v{};
  v4i dnv{};
  for (int j = 0; j < 2 * n; j += 4) {
    const v4f y = load4(f + j) - own, sq = y * y, qs = changed_over(sq), power = sq + qs;
    s4v += sq * sq;
    p2v += power * power;
    most = larger(most, sq);
    const v4i near = smaller(sq, qs) > diag * power;
    const v4f d = (v4f)((v4i)power & near);
    dsv += d;
    d2v += d * d;
    dnv -= near;
  }
  const float s4 = sum(s4v), p2 = 0.5f * sum(p2v), tr = std::max(most[0], most[2]), ti = std::max(most[1], most[3]);
  const float ds = 0.5f * sum(dsv), d2 = 0.5f * sum(d2v);
  const float dn = 0.5f * static_cast<float>(dnv[0] + dnv[1] + dnv[2] + dnv[3]);
  // the block's mean: eight sums side by side, so that no add waits for more than a few before it
  v4f acc[8] = {};
  int j = 0;
  for (; j + 32 <= 2 * m; j += 32)
    for (int a = 0; a < 8; a++) acc[a] += load4(f + j + 4 * a);
  const v4f all8 = ((acc[0] + acc[1]) + (acc[2] + acc[3])) + ((acc[4] + acc[5]) + (acc[6] + acc[7]));
  float mr = all8[0] + all8[2], mi = all8[1] + all8[3];
  for (; j < 2 * m; j += 2) mr += f[j], mi += f[j + 1];
  mr /= static_cast<float>(m);
  mi /= static_cast<float>(m);
  Seen s{s4, p2, tr, ti, ds, d2, dn, mr, mi, {}, 0};
  for (int at = 0; at < m; at += step) {
    v4f p{};
    int pairs = 0;
    for (int i = at; pairs < 4 && i + 2 <= m; i += step / 4, pairs++) {
      const v4f y = load4(f + 2 * i) - own;
      p += y * y;
    }
    float pw;
    if (pairs) {
      pw = sum(p) / static_cast<float>(2 * pairs);
    } else {  // one sample left
      const float r = f[2 * at] - cir.own_r, q = f[2 * at + 1] - cir.own_i;
      pw = r * r + q * q;
    }
    s.pw[s.steps++] = pw;
  }
  return s;
}

// What a block's steps hand on from one to the next: the mean, which each moves on, and the circle, which none
// changes. (One struct by value, into every step and out of it: its seven floats stay in registers that way. A
// mean handed on by itself, four floats, g++ packs into a vector, stores, and reads back float by float at every
// step: the stage took 7 % longer on a PC. clang makes the same code of both.)
struct Carried {
  Mean mean;
  Circle cir;
};

// A step of N samples at f (N: 32 or 64), g = 1 / (tau fs); c: the mean as of the step's start, and what the step
// before was short or over, which is not in it yet. The chip's mean moves by what the chip let through,
// mean' = y / tau: at each sample it is the mean at the step's start plus g times the samples before it, and that
// is put back (Whole: all of it; or w of it). Sample by sample: the part of the mean that turns with the carrier
// goes back in step with the carrier, where a piece of it held over some samples would have the carrier's place of
// one moment in it, a different one every time, as a faint pattern all over the picture. (The mean as of a
// sample's start, not its middle: the half sample between is g / 2 of the sample itself, which only makes it that
// much larger.) What holds the sum in place is the carrier's one size: what every other sample, with the mean put
// back, is short of that size or over it, in its own direction, is summed too (it stands for the sample after it
// as well) and goes into the mean with the next step's end: a step later, so that no step's work waits for the
// step before it (the mean itself moves on by the samples' sum alone).
// (Without a square root: a sample x short of the size a by little is short by x (1 - |x|^2 / a^2) / 2; one over
// 1.7 times the size counts as that much over. Every other sample, not two in four: a carrier a quarter of the rate
// from the DC point is at the same four places over and over, and two that are not opposite each other would push
// the mean one way for as long as the carrier is not quite the size it is taken to be.)
template <int N, bool Whole>
inline Carried step(float *f, float g, float w, Carried c) {
  const Mean &s = c.mean;
  const Circle &cir = c.cir;
  const v4f m = {s.r, s.i, s.r, s.i}, own = {cir.own_r, cir.own_i, cir.own_r, cir.own_i}, gv = all4(g), wv = all4(w);
  const v4f half = all4(0.5f), hv = all4(0.5f / (cir.a * cir.a + kTiny)), least = all4(-1.f);
  v4f before{}, d{};  // the samples so far; what they are short or over
  for (int j = 0; j < 2 * N; j += 8) {
    const v4f f0 = load4(f + j), f1 = load4(f + j + 4);
    const v4f y0 = f0 - own, y1 = f1 - own;
    const v4f mid = before + sum_twice(y0);
    const v4f mean0 = m + gv * (before + first_as_second(y0));
    const v4f mean1 = m + gv * (mid + first_as_second(y1));
    const v4f z0 = y0 + mean0, z1 = y1 + mean1;
    const v4f z = firsts(z0, z1), p = z * z;
    d += z * larger(half - hv * (p + changed_over(p)), least);
    store4(f + j, Whole ? z0 + own : f0 + wv * mean0);
    store4(f + j + 4, Whole ? z1 + own : f1 + wv * mean1);
    before = mid + sum_twice(y1);
  }
  return {{s.r + g * (before[0] + 2 * s.dr), s.i + g * (before[1] + 2 * s.di), d[0] + d[2], d[1] + d[3]}, cir};
}

// The same without touching the samples: how even the carrier would be with this mean put back (the samples'
// power with it, over the carrier's, less 1: its sum and its squares' sum go to s1 and s2; every other sample's).
template <int N>
inline Carried step_try(const float *f, float g, Carried c, float &s1, float &s2) {
  const Mean &s = c.mean;
  const Circle &cir = c.cir;
  const v4f m = {s.r, s.i, s.r, s.i}, own = {cir.own_r, cir.own_i, cir.own_r, cir.own_i}, gv = all4(g);
  const v4f half = all4(0.5f), one = all4(1.f), hv = all4(0.5f / (cir.a * cir.a + kTiny)), least = all4(-1.f);
  v4f before{}, d{}, t1{}, t2{};
  for (int j = 0; j < 2 * N; j += 8) {
    const v4f y0 = load4(f + j) - own, y1 = load4(f + j + 4) - own;
    const v4f mid = before + sum_twice(y0);
    const v4f z0 = y0 + (m + gv * (before + first_as_second(y0)));
    const v4f z1 = y1 + (m + gv * (mid + first_as_second(y1)));
    const v4f z = firsts(z0, z1), p = z * z, q = hv * (p + changed_over(p));
    d += z * larger(half - q, least);
    const v4f e = q + q - one;
    t1 += e;
    t2 += e * e;
    before = mid + sum_twice(y1);
  }
  s1 += t1[0] + t1[2];  // (each sample's is there twice)
  s2 += t2[0] + t2[2];
  return {{s.r + g * (before[0] + 2 * s.dr), s.i + g * (before[1] + 2 * s.di), d[0] + d[2], d[1] + d[3]}, cir};
}

// n samples at f, less the stream's own offset (or_, oi), summed up as they go: at pp, for each sample, the ones
// before it (I and Q by turns, as the samples are).
inline void sum_up(const float *f, int n, float or_, float oi, float *pp) {
  const v4f own = {or_, oi, or_, oi};
  v4f before{};
  int j = 0;
  for (; j + 4 <= 2 * n; j += 4) {
    const v4f y = load4(f + j) - own;
    store4(pp + j, before + first_as_second(y));
    before += sum_twice(y);
  }
  if (j < 2 * n) pp[j] = before[0], pp[j + 1] = before[1];
}

// What is left of a block cut short by the end of its samples, n of them (fewer than a step): the same as step().
inline Carried step_short(float *f, int n, float g, float w, Carried c) {
  const Mean &s = c.mean;
  const Circle &cir = c.cir;
  const float h = 0.5f / (cir.a * cir.a + kTiny);
  float pp[2 * kMostStep];
  sum_up(f, n, cir.own_r, cir.own_i, pp);
  float tr = 0, ti = 0, dr = 0, di = 0;
  for (int i = 0; i < n; i++) {
    const float yr = f[2 * i] - cir.own_r, yi = f[2 * i + 1] - cir.own_i;
    const float mr = s.r + g * pp[2 * i], mi = s.i + g * pp[2 * i + 1];
    const float r = yr + mr, q = yi + mi;
    const float e = i & 1 ? 0.f : std::max(0.5f - h * (r * r + q * q), -1.f);
    tr += yr;
    ti += yi;
    dr += r * e;
    di += q * e;
    f[2 * i] += w * mr;
    f[2 * i + 1] += w * mi;
  }
  return {{s.r + g * (tr + 2 * s.dr), s.i + g * (ti + 2 * s.di), dr, di}, cir};
}

// A clipped stream's samples made whole, a step's N of them, ahead of step(): a component at the chip's limit (over
// nr for I, ni for Q), in a sample that is short of the carrier's size with the mean put back, made up to that size
// from the other one. The mean as step() takes it, from the samples as they are (the cut ones are short, one way
// and then the other as the carrier turns: next to nothing in their sum). Two samples to a vector, and no branches.
template <int N>
inline void make_whole(float *f, float g, float nr, float ni, const Carried &c) {
  const Mean &s = c.mean;
  const Circle &cir = c.cir;
  const v4f m = {s.r, s.i, s.r, s.i}, own = {cir.own_r, cir.own_i, cir.own_r, cir.own_i}, gv = all4(g);
  const v4f limit = {nr, ni, nr, ni};
  const v4f size = all4(cir.a), a2 = all4(cir.a * cir.a), ia2 = all4(1.f / (cir.a * cir.a + kTiny));
  const v4f one = all4(1.f), half = all4(0.5f), eighth = all4(0.125f), sixteenth = all4(0.0625f);
  const v4i sign = {-2147483647 - 1, -2147483647 - 1, -2147483647 - 1, -2147483647 - 1};
  v4f before{};
  for (int j = 0; j < 2 * N; j += 4) {
    const v4f f0 = load4(f + j), y = f0 - own;
    const v4f p = m + gv * (before + first_as_second(y));
    const v4f x = y + p, xx = x * x, other = changed_over(xx);  // each component's square, and the other one's
    const v4i low = (xx + other) < a2;                          // the sample is short of the carrier
    const v4i cut = (v4f)((v4i)y & ~sign) > limit;              // this component is at its limit
    const v4i mend = low & cut & ~changed_over(cut);            // ... and the other one is not
    // the cut component made up: a sqrt(1 - t), t = the other's square over a^2 (under 0.4 where one is cut: the
    // series is right to 2 in 1000 there), with the sign it has
    const v4f t = smaller(other * ia2, one);
    const v4f made = size * (one - t * (half + t * (eighth + sixteenth * t)));
    const v4f whole = (v4f)((v4i)made | ((v4i)y & sign)) - p;
    store4(f + j, f0 + (v4f)((v4i)(whole - y) & mend));
    before += sum_twice(y);
  }
}

// The same for what is left of a block cut short, n samples (fewer than a step).
inline void make_whole_short(float *f, int n, float g, float nr, float ni, const Carried &c) {
  const Mean &s = c.mean;
  const Circle &cir = c.cir;
  float pp[2 * kMostStep];
  sum_up(f, n, cir.own_r, cir.own_i, pp);
  const float a2 = cir.a * cir.a, ia2 = 1.f / (a2 + kTiny);
  for (int i = 0; i < n; i++) {
    const float yr = f[2 * i] - cir.own_r, yi = f[2 * i + 1] - cir.own_i;
    const float pr = s.r + g * pp[2 * i], pi = s.i + g * pp[2 * i + 1];
    const float xr = yr + pr, xi = yi + pi;
    const float low = xr * xr + xi * xi < a2 ? 1.f : 0.f;
    const float cr = std::fabs(yr) > nr ? 1.f : 0.f, ci = std::fabs(yi) > ni ? 1.f : 0.f;
    const float tr = std::min(xi * xi * ia2, 1.f), ti = std::min(xr * xr * ia2, 1.f);
    const float mr = cir.a * (1.f - tr * (0.5f + tr * (0.125f + 0.0625f * tr)));
    const float mi = cir.a * (1.f - ti * (0.5f + ti * (0.125f + 0.0625f * ti)));
    f[2 * i] += low * cr * (1.f - ci) * (std::copysign(mr, yr) - pr - yr);
    f[2 * i + 1] += low * ci * (1.f - cr) * (std::copysign(mi, yi) - pi - yi);
  }
}

// The mean put back into a block's m samples and moved on with them, a step of N at a time: the mean as it is
// after them. w0, dw: how much of it, at the first step and more each step. While the stream is clipped:
// make_whole() first, on the components within kNear of the chip's limits.
template <int N>
inline Mean put_back(float *f, int m, float g, float w0, float dw, const dc::Clipping &clip, const Circle &cir,
                     Mean from) {
  Carried c{from, cir};
  const float nr = kNear * clip.lim_r, ni = kNear * clip.lim_i;
  int k = 0;
  for (int i = 0; i < m; i += N, k++) {
    const float w = w0 + dw * static_cast<float>(k);
    const int n = std::min(N, m - i);
    if (clip.on) {
      if (n == N) make_whole<N>(f + 2 * i, g, nr, ni, c);
      else make_whole_short(f + 2 * i, n, g, nr, ni, c);
    }
    if (n < N) c = step_short(f + 2 * i, n, g, w, c);
    else c = w == 1.f ? step<N, true>(f + 2 * i, g, w, c) : step<N, false>(f + 2 * i, g, w, c);
  }
  return c.mean;
}

// ... and moved on through them without touching them (the time constant's measurement).
template <int N>
inline Mean try_out(const float *f, int m, float g, const Circle &cir, Mean from, float &s1, float &s2, int &used) {
  Carried c{from, cir};
  for (int i = 0; i + N <= m; i += N) {
    c = step_try<N>(f + 2 * i, g, c, s1, s2);
    used += N / 2;
  }
  return c.mean;
}
}  // namespace

// ---- what is kept of the stream, part by part (dc_restore.h)

void dc::Own::follow(const Seen &s) {
  const float rate = std::max(kOwnRate, 1.f / static_cast<float>(n + 1));
  r += (s.mr - r) * rate;
  i += (s.mi - i) * rate;
  if (n < kOwnKnown) n++;
}

bool dc::Own::known() const { return n >= kOwnKnown; }

// From the samples near the diagonals; a block with too few of them there says nothing.
void dc::Size::follow(const Seen &s) {
  if (s.dn < 4) return;
  const float pwr = s.ds / s.dn;  // the mean power there
  const float var = std::max(s.d2 / s.dn / (pwr * pwr) - 1.f, 0.f);  // its variance, over its square
  const bool first = a <= 0;
  // (never one block's alone, which may have a sync tip in it: the mean of what there is, then of the last 16)
  a += (std::sqrt(pwr) - a) * std::max(kSizeRate, 1.f / static_cast<float>(n + 1));
  if (n < kSizeKnown) n++;
  spread += (0.5f * std::sqrt(var) - spread) * (first ? 1.f : 0.1f);  // (the size's spread is half the power's)
  strong = strong ? spread < kStrongOff : spread < kStrongOn;
}

bool dc::Size::known() const { return n >= kSizeKnown; }

// A block's m samples into the reading under way; at its end, whether the stream is clipped, and the largest I and
// Q of the reading: the chip's limits, while it clips.
void dc::Clipping::add(const Seen &s, int m) {
  s4 += s.s4;
  p2 += s.p2;
  tr = std::max(tr, s.tr);
  ti = std::max(ti, s.ti);
  n += m;
  if (n < kStat) return;
  if (p2 > 0) shape += (static_cast<float>(s4 / p2) - 0.75f - shape) * 0.25f;
  on = on ? shape < kClipOff : shape < kClipOn;
  lim_r += (std::sqrt(tr) - lim_r) * (lim_r > 0 ? 0.25f : 1.f);
  lim_i += (std::sqrt(ti) - lim_i) * (lim_i > 0 ? 0.25f : 1.f);
  restart();
}

void dc::Clipping::restart() {
  s4 = p2 = 0;
  tr = ti = 0;
  n = 0;
}

void dc::Measurement::restart() {
  for (auto &p : probe) p.uneven = 0;
  stretches = 0;
  usable = false;
}

// ---- the stage

void DcRestore::reset(double fs) {
  _fs = fs;
  _sub = fs * kStepS < 48 ? 32 : 64;
  _quiet_for = static_cast<int>(kQuietS * fs / kBlock);
  const double away = std::sin(2 * M_PI * kAwayHz / fs);
  _away2 = static_cast<float>(away * away);
  _mean = {};
  _own = {};
  _size = {};
  _clip = {};
  _measurement = {};
  _w = 0;
  _idle = _quiet = 0;
  _seen = _put = _cut = _steps = 0;
  ease_over(_ease_s);  // (a block's share of it, and a sample's share of the time constant, go by the rate)
  set_tau(_tau);
}

void DcRestore::ease_over(double s) {
  _ease_s = s;
  _ease = static_cast<float>(kBlock / (s * _fs));
}

void DcRestore::at_gain(double db) {
  if (db == _gain_db) return;
  // which of _tau_at is a gain's: the whole dB nearest it (-1: the gain is not known, or past the last)
  const auto slot = [](double g) { return g >= 0 && g < kGains - 0.5 ? static_cast<int>(std::lround(g)) : -1; };
  if (const int was = slot(_gain_db); was >= 0) _tau_at[was] = _tau;
  _gain_db = db;
  if (const int now = slot(db); now >= 0 && _tau_at[now] > 0) set_tau(_tau_at[now]);
  _measurement.restart();
}

void DcRestore::set_tau(double s) {
  _tau = std::clamp(s, kTauLoS, kTauHiS);
  _g = static_cast<float>(1 / (_tau * _fs));
  // the three it is measured with: this one, and kApart either side of it
  for (int k = 0; k < dc::Measurement::kProbes; k++)
    _measurement.probe[k].g = static_cast<float>(1 / (_tau * (1 + (k - 1) * kApart) * _fs));
}

DcRestore::Stats DcRestore::stats() const {
  Stats s;
  s.tau_us = _tau * 1e6;
  s.measured = _measured;
  s.seen = _seen;
  s.put_back = _put;
  s.clipped = _cut;
  s.gain_steps = _steps;
  s.stepping = _quiet > 0;
  return s;
}

void DcRestore::run(std::complex<float> *x, size_t n) {
  // (std::complex<float> is two floats, real then imaginary, by the standard)
  float *f = reinterpret_cast<float *>(x);
  for (size_t at = 0; at < n; at += kBlock) block(f + 2 * at, static_cast<int>(std::min<size_t>(kBlock, n - at)));
}

// A step of the chip's gain: a step of the mean whose samples are well under the carrier's size, or well over it,
// while they are plainly a carrier and plainly away from the DC point. f: the block's m samples; s: each step's
// power from a few of them (look()). True: there was one.
// The stream's size alone does not say it. Where the carrier comes near the DC point (a sync tip there, a dark
// stretch) the chip's filter takes it away: the size sags to a quarter in power within two steps, and is back when
// the carrier moves off, with what the filter gathered on top. That is the filter this undoes, 3,000 times a
// second on some signals, not the gain. So a step whose power is out of bounds is looked at again by all its
// samples, a half at a time: their power, and how they turn from one to the next. Noise does not turn together;
// what is left of a carrier at the DC point turns slowly; a carrier with the filter's leavings on top is not over
// 2.8 times its size; and a step that straddles a sync tip's end has one half of each kind. (The chip's gain stays
// stepped for 12 us: seven steps of the mean, of which five lie wholly inside.)
bool DcRestore::find_steps(const float *f, int m, const Circle &cir, const Seen &s) {
  const float a2 = cir.a * cir.a, own_r = cir.own_r, own_i = cir.own_i;
  if (a2 <= 0) return false;
  bool any = false;
  for (int k = 0; k < s.steps; k++) {
    if (s.pw[k] >= kStep * a2 && s.pw[k] * kStep <= a2) continue;  // nothing like one
    const int at = k * _sub, half = _sub / 2;
    if (at + _sub > m) continue;  // (a block's cut-off end: too few to say)
    bool all = true, under = false, over = false;
    for (int h = 0; h < 2 && all; h++) {
      const int from = at + h * half;
      float r0 = f[2 * from] - own_r, i0 = f[2 * from + 1] - own_i;
      float p = r0 * r0 + i0 * i0, turn_r = 0, turn_i = 0;  // sum of each sample times the one before, conjugated
      for (int j = from + 1; j < from + half; j++) {
        const float r1 = f[2 * j] - own_r, i1 = f[2 * j + 1] - own_i;
        p += r1 * r1 + i1 * i1;
        turn_r += r1 * r0 + i1 * i0;
        turn_i += i1 * r0 - r1 * i0;
        r0 = r1;
        i0 = i1;
      }
      const float power = p / static_cast<float>(half), turn2 = turn_r * turn_r + turn_i * turn_i;
      const bool low = power < kStep * a2, high = power * kStep > a2;
      const bool plain = turn2 > kPlain2 * p * p, away = turn_i * turn_i > _away2 * turn2;
      all = (low || high) && plain && away;
      under = under || low;
      over = over || high;
    }
    if (all && under != over) {
      _steps++;
      any = true;
    }
  }
  return any;
}

// The time constant's measurement: a stretch of the stream every kEvery blocks, put back three times over without
// being touched, each of the three from the mean as it is at the stretch's start. usable: this block is one to go
// by (strong, not clipped, the mean in full, no step of the gain).
void DcRestore::probe(const float *f, int m, const Circle &cir, bool usable) {
  dc::Measurement &t = _measurement;
  const int scale = _sub / 32;  // (as long in time at 40 MS/s)
  if (t.blocks == 0) {
    for (auto &p : t.probe) p.mean = _mean, p.s1 = p.s2 = p.n = 0;
    t.usable = true;
  }
  if (t.blocks < kStretch * scale) {
    t.usable = t.usable && usable;
    if (t.usable) {
      for (auto &p : t.probe) {
        float s1 = 0, s2 = 0;
        int used = 0;
        p.mean = _sub == 32 ? try_out<32>(f, m, p.g, cir, p.mean, s1, s2, used)
                            : try_out<64>(f, m, p.g, cir, p.mean, s1, s2, used);
        if (t.blocks >= scale) p.s1 += s1, p.s2 += s2, p.n += used;
      }
    }
    if (t.blocks == kStretch * scale - 1 && t.usable) {
      for (auto &p : t.probe) {
        const double mean = p.s1 / p.n;
        p.uneven += (p.s2 / p.n - mean * mean) / ((1 + mean) * (1 + mean));
      }
      if (++t.stretches >= kLook) judge();
    }
  }
  if (++t.blocks >= kEvery * scale) t.blocks = 0;
}

// The three as a parabola over the time constant's logarithm: its lowest point is the most even one. Far from it
// they bend too little to say where it is, but one of the outer two is plainly the more even: that way, then.
void DcRestore::judge() {
  const dc::Probe *p = _measurement.probe;
  const double lo = p[0].uneven, mid = p[1].uneven, hi = p[2].uneven;
  _measurement.restart();
  KP_LOGD("dc restore: uneven %.6f %.6f %.6f a stretch at %.2f us", lo / kLook, mid / kLook, hi / kLook, _tau * 1e6);
  if (!_measure || !(mid > 0)) return;
  const double curve = lo - 2 * mid + hi, least = kLeast * kLook;
  double at;  // where to, in steps of kApart
  if (curve >= std::max(kCurve * mid, least)) at = std::clamp(0.5 * (lo - hi) / curve, -1.0, 1.0);
  else if (std::fabs(lo - hi) >= std::max(kSlope * mid, least)) at = lo < hi ? -1 : 1;
  else return;  // as even with any of the three: nothing to go by
  set_tau(_tau * std::exp(kGain * kApart * at));
  _measured++;
}

void DcRestore::block(float *f, int m) {
  _seen += static_cast<uint64_t>(m);
  // a weak signal, or the chip's gain stepping: nothing kept, nothing put back, and one block in kIdle looked at
  const bool idle = (!_size.strong || _quiet > 0) && _w <= 0;
  if (idle && ++_idle < kIdle) return;
  _idle = 0;
  // The stream's own offset (its DC line: what the chip adds after its filter, a hundredth or two of a strong
  // carrier) is no part of the carrier: everything below is done on the samples less it. Left in, the mean would
  // settle on a share of it that goes with the carrier's size, 0.7 to 1.5 times it, and a real picture, whose
  // carrier is not one size at every brightness, would get a faint beat all over.
  const Circle cir{_size.a, _own.r, _own.i};
  const Seen s = look(f, m, _sub, cir);
  _own.follow(s);
  // A step of the chip's gain (dc_restore.h): from here on the stream is left as it came, until the gain has kept
  // still for kQuietS. Looked for on a strong signal only: a weak one's power goes up and down by itself.
  const bool stepped = _size.strong && _size.known() && find_steps(f, m, cir, s);
  if (stepped) {
    _quiet = _quiet_for;
    _measurement.restart();  // (what it has gathered is the gain's before the step)
  } else if (_quiet > 0) {
    _quiet -= std::min(_quiet, idle ? kIdle : 1);
  }
  if (idle || stepped) {
    _mean = {};
    _w = 0;
    _clip.restart();  // (the clipping measure starts over when there is something to put back again)
  } else {
    if (_mend) _clip.add(s, m);
    probe(f, m, cir, _size.strong && !_clip.on && _w >= 1);

    // The mean put back: eased in on a strong signal (once the stream's own offset and the carrier's size are
    // known), out on a weak one. Slowly (kEaseS): put back or not, the sync's level reads a little differently,
    // and on a signal at the edge of strong the picture's brightness would move with it from one picture to the
    // next. Quickly out when the signal is plainly weak, where a mean rebuilt from noise is only in the way.
    const bool go = _size.strong && _size.known() && _own.known();
    const float ease = go ? _ease : _size.spread > kWeakNow ? -kEaseFast : -_ease;
    const float w0 = _w, w1 = std::clamp(_w + ease, 0.f, 1.f);
    const float dw = (w1 - w0) / static_cast<float>(s.steps);
    _mean = _sub == 32 ? put_back<32>(f, m, _g, w0, dw, _clip, cir, _mean)
                       : put_back<64>(f, m, _g, w0, dw, _clip, cir, _mean);
    _put += static_cast<uint64_t>(m);
    if (_clip.on) _cut += static_cast<uint64_t>(m);
    _w = w1;
  }
  // (a block with a step of the gain in it has two sizes)
  if (!stepped) _size.follow(s);
}

}  // namespace kp
