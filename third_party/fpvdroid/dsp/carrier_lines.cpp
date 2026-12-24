// fpvDROID front end: where a weak signal's carrier is, by the lines before. See carrier_lines.h.
#include "carrier_lines.h"

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstring>

#include "discriminator.h"
#include "turns.h"

namespace kp {

namespace {
// The products are of samples two apart, so half of an angle is the turn a sample, in turns
constexpr float kTurnsPerRad = 0.5f / 6.28318531f;
int64_t floor_div(int64_t a, int64_t b) { return a >= 0 ? a / b : -((-a + b - 1) / b); }

// 1 / sqrt(v), to 1 part in 60 000
inline v4f over_root(v4f v) {
#if defined(__aarch64__)
  const v4f e = vrsqrteq_f32(v);
  return e * vrsqrtsq_f32(v * e, e);
#else
  return v4f{1 / std::sqrt(v[0]), 1 / std::sqrt(v[1]), 1 / std::sqrt(v[2]), 1 / std::sqrt(v[3])};
#endif
}

// The sums of cnt points, four samples apart, y being the first one's first sample: every second sample times the
// conjugate of the one two before it (0.1 us), 2 span + 1 of them about each point, less of_noise. (Up to 7 points more
// than cnt are worked out, of whatever follows, and nobody reads those.)
template <class N, int kSpan, int kPiece>
void point_sums(IqAt<typename N::T> y, int cnt, float of_noise, float *sr, float *sq) {
  using V = typename N::V;
  constexpr int kN = N::kN;
  static_assert(kSpan == 4);
  N::run([=]() KP_LANE_FN {
    // the products in twos (the points are two apart), I and Q; and the first of each two
    typename N::T twos[2][kPiece + 32], firsts[2][kPiece + 32];
    V r0 = N::every_second(y.r - 2 * kN), q0 = N::every_second(y.q - 2 * kN);
    for (int j = 0; j < cnt + kSpan; j += kN) {
      V re[2], im[2];
      for (int v = 0; v < 2; v++) {
        const V r1 = N::every_second(y.r + 4 * j + 2 * kN * v), q1 = N::every_second(y.q + 4 * j + 2 * kN * v);
        const V rb = N::before(r0, r1), qb = N::before(q0, q1);
        re[v] = r1 * rb + q1 * qb, im[v] = q1 * rb - r1 * qb;
        r0 = r1, q0 = q1;
      }
      const V fr = N::evens(re[0], re[1]), fq = N::evens(im[0], im[1]);
      N::store(firsts[0] + j, fr), N::store(twos[0] + j, fr + N::odds(re[0], re[1]));
      N::store(firsts[1] + j, fq), N::store(twos[1] + j, fq + N::odds(im[0], im[1]));
    }
    const V noise[2] = {N::all(of_noise), V{}};
    float *const to[2] = {sr, sq};
    for (int c = 0; c < 2; c++)
      for (int i = 0; i < cnt; i += kN) {
        const typename N::T *t = twos[c] + i;
        const V sum = (N::load(t) + N::load(t + 1)) + (N::load(t + 2) + N::load(t + 3)) +
                      (N::load(firsts[c] + i + kSpan) - noise[c]);
        N::wide(sum, [&](int at, v4f v) KP_LANE_FN { store4(to[c] + i + at, v); });
      }
  });
}
}  // namespace

CarrierLines::CarrierLines() : _sr(2 * kRing + kSpare), _sq(2 * kRing + kSpare), _f(2 * kRing + kSpare) {}

void CarrierLines::begin() {
  _at = 0;
  _next = floor_div(-kAhead, kGrid);
  _points = 0;
  _along = _by_itself[0] = _by_itself[1] = 0;
}

template <class N>
void CarrierLines::take(IqAt<typename N::T> y, int n, double period, const CarrierStrength &s,
                        typename N::Whole *steps) {
  constexpr int kSums = 2 * kSpan + 1;
  _own = static_cast<float>(s.carrier() * kSums);
  _sure = ramp(s.db(), kSureDb[0], kSureDb[1]);
  // The points the samples in hand reach
  const int64_t last = floor_div(_at + n - 1 - 2 * kSpan, kGrid);
  while (_next <= last) {
    const int cnt = piece(last), k = static_cast<int>(_next & (kRing - 1));
    point_sums<N, kSpan, kPiece>(y.back(static_cast<int>(_at - kGrid * _next) + 2 * kSpan), cnt,
                                 static_cast<float>(s.noise_beside() * kSums), &_sr[k], &_sq[k]);
    lines_before(cnt, period);
    put(cnt);
  }
  // The frequency at the samples kAhead back: a straight line from point to point. Where the chunk does not begin on the
  // grid (one of another length, samples lost), the line from the point before it goes over up to three steps of the
  // chunk before, which are put back.
  const int64_t t0 = _at - kAhead, k0 = floor_div(t0, kGrid);
  const int skip = static_cast<int>(t0 - k0 * kGrid), spans = (skip + n + kGrid - 1) / kGrid;
  static_assert(kMost / kGrid + 2 <= kRing && kGrid == 4);  // (so many points a chunk reaches, all in the ring at once)
  using Whole = typename N::Whole;
  using W = typename Turns<N>::W;
  constexpr int kN = N::kN;
  typedef Whole Four __attribute__((vector_size(4 * sizeof(Whole))));
  typedef int32_t Wide __attribute__((vector_size(16)));
  Whole points[kMost / kGrid + 2 * kSpare];  // (multiples of 8: what lies between two of them is a whole number, too)
  for (int i = 0; i <= spans; i += 4) {
    const v4f f = load4(&_f[static_cast<size_t>(k0 & (kRing - 1)) + static_cast<size_t>(i)]);
    const Four p = __builtin_convertvector(__builtin_convertvector(f * all4(Turns<N>::kTurn / 8), Wide) * 8, Four);
    std::memcpy(points + i, &p, sizeof p);
  }
  Whole before[kGrid];
  std::memcpy(before, steps - kGrid, sizeof before);
  for (int i = 0; i < spans; i += kN) {  // (from the middle of a step to that of the next: 1, 3, 5 and 7 eighths on)
    W a, b;
    std::memcpy(&a, points + i, sizeof a), std::memcpy(&b, points + i + 1, sizeof b);
    const W eighth = reinterpret_cast<W>(reinterpret_cast<typename Turns<N>::S>(b - a) >> 3);
    each_of<4>([&](auto v) KP_LANE_FN {
      constexpr int I = decltype(v)::value;
      const W four = Turns<N>::template each_four_times<I>(a) + Turns<N>::template each_four_times<I>(eighth) * Turns<N>::kOdd;
      std::memcpy(steps - skip + kGrid * i + kN * I, &four, sizeof four);
    });
  }
  std::memcpy(steps - kGrid, before, sizeof before);
  _at += n;
}

template void CarrierLines::take<Lanes32>(IqAt<float>, int, double, const CarrierStrength &, uint32_t *);
#if defined(__aarch64__)
template void CarrierLines::take<Lanes16>(IqAt<uint16_t>, int, double, const CarrierStrength &, uint16_t *);
#endif

// How many points to work out next, up to `last`: a piece's, in one piece in the ring.
int CarrierLines::piece(int64_t last) const {
  return static_cast<int>(std::min({last - _next + 1, int64_t{kPiece}, kRing - (_next & (kRing - 1))}));
}

// The next cnt points' sums are in the ring: their frequencies as well, and all of it the second time.
void CarrierLines::put(int cnt) {
  const Angle<Lanes32> of;
  const size_t k = static_cast<size_t>(_next & (kRing - 1));
  for (size_t i = k; i < k + static_cast<size_t>(cnt); i += 8) {
    v4f a[2];
    for (size_t v = 0; v < 2; v++) {
      const v4f x = load4(&_sr[i + 4 * v]), y = load4(&_sq[i + 4 * v]);
      a[v] = of.angle(of.ratio(y, x), y, x) * all4(kTurnsPerRad);
    }
    store4(&_f[i], a[0]), store4(&_f[i + 4], a[1]);
  }
  for (auto *v : {&_sr, &_sq, &_f}) std::copy_n(&(*v)[k], cnt, &(*v)[k + kRing]);
  _next += cnt, _points += cnt;
}

// The points the hole has, and those that have samples of either side of it in their sums, are as the line before had
// them; and what that had counts for less by every whole line that is lost.
void CarrierLines::lost(uint64_t n, double period) {
  if (n == 0) return;
  const double lines = std::floor(static_cast<double>(n) / period);
  _at += std::llround(static_cast<double>(n) - lines * period);
  if (const float left = std::pow(kLines, static_cast<float>(lines)); lines > 0)
    for (auto *v : {&_sr, &_sq})
      for (float &x : *v) x *= left;
  const int64_t whole = floor_div(_at + 2 * kSpan + 2 + kGrid - 1, kGrid);  // the first point of samples after it alone
  while (_next < whole) {
    const int cnt = piece(whole - 1);
    for (auto *v : {&_sr, &_sq}) std::fill_n(&(*v)[static_cast<size_t>(_next & (kRing - 1))], cnt, 0.f);
    lines_before(cnt, period);
    put(cnt);
  }
}

void CarrierLines::moved(double by) {
  const auto turn = std::polar(1.f, static_cast<float>(-2 * M_PI * 2 * by));  // (products of samples two apart)
  const auto turned = [turn](float &r, float &q) {
    const std::complex<float> v = std::complex<float>(r, q) * turn;
    r = v.real(), q = v.imag();
  };
  for (size_t i = 0; i < _sr.size(); i++) turned(_sr[i], _sq[i]);
  for (float &f : _f) f -= static_cast<float>(by);
  turned(_by_itself[0], _by_itself[1]);
}

// What the lines before had at the cnt points from _next on, onto their sums.
void CarrierLines::lines_before(int cnt, double period) {
  // (a line back lies between two points of the grid: the one `whole` back and the one before that)
  const double back = period / kGrid;
  const int whole = static_cast<int>(back);
  if (whole + 1 + kPiece > kRing || _points <= whole + 2) return;
  const float part = static_cast<float>(back - whole);
  const v4f k0 = all4(kLines * (1 - part)), k1 = all4(kLines * part);
  const size_t now = static_cast<size_t>(_next & (kRing - 1)), then = static_cast<size_t>((_next - whole - 1) & (kRing - 1));
  float *const sr = &_sr[now], *const sq = &_sq[now];
  const float *const r = &_sr[then], *const q = &_sq[then];
  // (another frequency than theirs: kAnew. Sixteen points at a time, the last few points' sums moved on at every fourth;
  // where a piece ends within four they count as four, with nothing in the others)
  const bool anew = _sure > 0 && _own > 0;
  constexpr float kKeep = 1 - 4.f / kAnewPoints, kFrom = kAnew[0] / (kAnew[1] - kAnew[0]);
  const float full = anew ? 1 / (_own * kAnewPoints * (kAnew[1] - kAnew[0])) : 0;
  const auto running = [=](const v4f *points, float &last, int fours) {
    const v4f s = Lanes32::fours(points), t = s + all4(kKeep) * __builtin_shufflevector(v4f{}, s, 0, 4, 5, 6);
    const v4f sums = t + all4(kKeep * kKeep) * __builtin_shufflevector(v4f{}, t, 0, 1, 4, 5) +
                     all4(last) * v4f{kKeep, kKeep * kKeep, kKeep * kKeep * kKeep, kKeep * kKeep * kKeep * kKeep};
    last = sums[fours - 1];
    return sums;
  };
  std::fill(sr + cnt, sr + ((cnt + 15) & ~15), 0.f), std::fill(sq + cnt, sq + ((cnt + 15) & ~15), 0.f);
  for (int i = 0; i < cnt; i += 16) {
    v4f hr[4], hq[4], x[4], y[4], along[4], g = all4(1);
    for (int v = 0; v < 4; v++) {
      const int at = i + 4 * v;
      hr[v] = k0 * load4(r + at + 1) + k1 * load4(r + at), hq[v] = k0 * load4(q + at + 1) + k1 * load4(q + at);
      x[v] = load4(sr + at), y[v] = load4(sq + at);
    }
    if (anew) {
      for (int v = 0; v < 4; v++)
        along[v] = (x[v] * hr[v] + y[v] * hq[v]) * over_root(hr[v] * hr[v] + hq[v] * hq[v] + all4(1e-20f));
      const int fours = std::min((cnt - i + 3) / 4, 4);
      const v4f a = running(along, _along, fours);
      const v4f b = running(x, _by_itself[0], fours), c = running(y, _by_itself[1], fours);
      const v4f all = b * b + c * c + all4(1e-20f), short_by = all * over_root(all) - a;
      g -= all4(_sure) * vmin(vmax(short_by * all4(full) - all4(kFrom), v4f{}), all4(1));
    }
    each_of<4>([&](auto four) KP_LANE_FN {
      constexpr int v = decltype(four)::value;
      store4(sr + i + 4 * v, x[v] + hr[v] * Lanes32::splat<v>(g));
      store4(sq + i + 4 * v, y[v] + hq[v] * Lanes32::splat<v>(g));
    });
  }
}

}  // namespace kp
