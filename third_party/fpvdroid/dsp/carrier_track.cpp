// fpvDROID front end: a weak signal's carrier followed ahead of the discriminator. See carrier_track.h.
#include "carrier_track.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <type_traits>

#include "turns.h"

namespace kp {

namespace {
// Adds `by` times a low-pass cut at mhz to the taps h.
void add_lowpass(float h[kFirTaps], double mhz, double by, double fs) {
  constexpr int n = kFirTaps;
  double v[n], sum = 0;
  const double fc = mhz * 1e6 / fs;
  for (int i = 0; i < n; i++) {
    const double k = i - n / 2, a = 2 * M_PI * (i + 1) / (n + 1);
    v[i] = (k == 0 ? 2 * fc : std::sin(2 * M_PI * fc * k) / (M_PI * k)) * (0.5 - 0.5 * std::cos(a));
    sum += v[i];
  }
  for (int i = 0; i < n; i++) h[i] += static_cast<float>(by * v[i] / sum);
}
}  // namespace

template <class N>
CarrierTrack<N>::CarrierTrack(double fs)
    : _fs(fs), _strength(fs, kTrackDelay), _zr(kMost + kOver), _zq(kMost + kOver), _steps(kMost + kOver),
      _fr(kMost + 2 * kOver), _fq(kMost + 2 * kOver), _taken(kMost / 4 + kOver) {
  for (int k = 0; k < kFilters; k++) {
    const float db = static_cast<float>(kFromDb + k) + 0.5f, open = ramp(db, kOpenDb, kOpenAllDb);
    const float colour = std::max(kLeastColour + (1 - kLeastColour) * ramp(db, kColourDb[0], kColourDb[1]), open);
    float *const h = _bank[k].taps;
    add_lowpass(h, 0.7 + 0.5 * ramp(db, 0, 6), 1 - open, fs);
    add_lowpass(h, 2.8, open - colour, fs);
    add_lowpass(h, 4.5 + 2.5 * ramp(db, 8, 12), colour, fs);
  }
}

template <class N> void CarrierTrack<N>::tuned(double by, const float taps[kFirTaps]) {
  _lines.moved(by);
  std::copy_n(taps, kFirTaps, _channel);
  for (Narrower &f : _bank) {
    float both[2 * kFirTaps - 1] = {};  // (what it takes off, behind the channel filter)
    for (int i = 0; i < kFirTaps; i++)
      for (int j = 0; j < kFirTaps; j++) both[i + j] += taps[i] * ((j == kFirTaps / 2 ? 1 : 0) - f.taps[j]);
    f.takes = 0;
    for (const float t : both) f.takes += t * t;
  }
}

// n samples from y on, each turned back by all the steps up to its own, into (zr, zq). (Four vectors side by side, as the
// discriminator has them.)
template <class N>
void CarrierTrack<N>::turn_back(IqAt<T> y, int n, const typename N::Whole *steps, T *zr, T *zq) {
  using V = typename N::V;
  using W = typename Turns<N>::W;
  using S = typename Turns<N>::S;
  constexpr int kN = N::kN, kSide = 4, kPass = kSide * kN;
  static_assert(kPass <= kOver);
  typename N::Whole ends[kPass];  // the last pass's turns
  N::run([=, from = _phase, end = ends]() KP_LANE_FN {
    const V s1 = N::all(1.570796f), s3 = N::all(-0.64357f), s5 = N::all(0.072775f);
    const V one = N::all(1), c2 = N::all(-1.22556f), c4 = N::all(0.225564f);
    const W half = W{} + Angle<N>::kSign, quarter = half / 2;
    W at = W{} + from;
    for (int i = 0; i < n; i += kPass) {
      W p[kSide], size[kSide];
      V y1[kSide], s[kSide], c[kSide];
      std::memcpy(p, steps + i, sizeof p);
      for (int v = 0; v < kSide; v++) p[v] = Turns<N>::running(p[v], at), at = Turns<N>::last(p[v]);
      // each turn's sine and cosine: folded to a quarter either side, two short polynomials (to 1e-3), and their signs
      for (int v = 0; v < kSide; v++) {
        size[v] = reinterpret_cast<S>(p[v]) < 0 ? -p[v] : p[v];
        const W rest = half - size[v];
        y1[v] = Turns<N>::quarters(size[v] < rest ? size[v] : rest);
      }
      for (int v = 0; v < kSide; v++) {
        const V y2 = y1[v] * y1[v];
        s[v] = Angle<N>::signed_as(y1[v] * (s1 + y2 * (s3 + y2 * s5)), reinterpret_cast<V>(p[v]));
        c[v] = Angle<N>::signed_as(one + y2 * (c2 + y2 * c4), reinterpret_cast<V>(quarter - size[v]));
      }
      for (int v = 0; v < kSide; v++) {
        const V r = N::load(y.r + i + kN * v), q = N::load(y.q + i + kN * v);
        N::store(zr + i + kN * v, r * c[v] + q * s[v]);
        N::store(zq + i + kN * v, q * c[v] - r * s[v]);
      }
      if (i + kPass >= n) std::memcpy(end, p, sizeof p);
    }
  });
  _phase = ends[(n - 1) % kPass];
}

// From here on it is followed: until now the stream was as it came, turned back by nothing.
template <class N> void CarrierTrack<N>::begin(IqAt<T> y) {
  _following = true;
  _phase = 0;
  _strength.begin();
  _lines.begin();
  constexpr int kSeen = EvenFir<N>::kFront + kEdge;  // (what the narrower filter reads)
  static_assert(kSeen + CarrierLines::kAhead <= kKept);
  std::copy_n(y.r - CarrierLines::kAhead - kSeen, kSeen, _zr.anew() - kSeen);
  std::copy_n(y.q - CarrierLines::kAhead - kSeen, kSeen, _zq.anew() - kSeen);
  std::fill_n(_steps.anew() - kKept, kKept, typename N::Whole{0});
}

// The n samples in _fr and _fq are what the narrower filter has made of those at z (from kInto on: z is on a vector's
// boundary). Where it took more off than noise they become the signal as it was: four samples at a time, by what was
// taken of those and of the four either side. takes: that filter's; steps: what the first sample was turned back by;
// sync: SignalLines's, as such a step.
//
// The noise is that of the place: held against the whole chunk's, a burst of interference is all strokes. (MEASURED on
// a signal 8 dB over the noise, in bursts of 6 dB more: 1.85 MHz off by the chunk's, 1.11 so, 1.10 without strokes().)
//
// Not in the sync pulses. Nothing thin is there, but their edges are more than noise as well, and with what those let in
// one line in 200 was not found.
// MEASURED (the ten clips of carrier_track.h, a still scene / a moving one): of 100 of their contrast the OSD's
// letters keep, under 2 dB, from 2 to 6 and from 6 to 10, 27 59 77 / 27 55 74, for 23 46 69 / 24 47 67 without;
// likeness to the scene 72.6 / 64.6, for 72.1 / 64.6. Beside a transmitter 35 dB stronger, whose leaks come in
// bursts, 12 dB over the noise: letters 88 / 86, for 81 / 81; likeness 71.7 / 73.3, for 73.3 / 75.7. (All of the
// signal from 4.5 times the noise on: a few more of the letters' contrast, and so much more grain in the moving scene
// that it is further off.)
template <class N>
void CarrierTrack<N>::strokes(IqAt<T> z, int n, float takes, const typename N::Whole *steps, float sync) {
  using V = typename N::V;
  using W = typename Turns<N>::W;
  using S = typename Turns<N>::S;
  constexpr int kN = N::kN, kSide = 4, kPass = kSide * kN;
  using Row = typename N::template Windows<kSide + kInto / kN + 1>;
  // (a signal that is upside down has them at the high end: both sides of the comparison turned over)
  const W over_end = W{} - static_cast<typename N::Whole>(sync < 0 ? 0 : 1);
  const S pulses = S{} + static_cast<std::make_signed_t<typename N::Whole>>(sync);
  static_assert(kPass / 2 == kEdge - kStrokeAhead);  // (the middle of a pass from i on is output i: its noise is taken)
  N::run([=, noise = _strength.noise(), taken = _taken.data(), fr = _fr.data(), fq = _fq.data()]() KP_LANE_FN {
    for (int i = 0; i < n; i += kPass) {
      const Row r(z.r + i), q(z.q + i);
      V power[kSide];
      for (int v = 0; v < kSide; v++) {
        const V dr = r.template from<kInto>(v) - N::load(fr + i + kN * v);
        const V dq = q.template from<kInto>(v) - N::load(fq + i + kN * v);
        power[v] = dr * dr + dq * dq;
      }
      N::store(taken + i / 4, N::fours(power));
    }
    for (int i = kN; i < n; i += kPass) {
      // (what noise alone would have, and something where the stream is all zeros)
      const float alone = std::max(kStroke * takes * noise[i / CarrierStrength::kBlock], 1e-4f);
      const T *t = taken + i / 4;
      const V over = N::load(t - 1) + N::load(t) + N::load(t + 1) - N::all(kSignal[0] * alone);
      if (!any_over(over, V{})) continue;
      const V share = over * N::all(1 / ((kSignal[1] - kSignal[0]) * alone));
      V s[kSide];
      std::memcpy(s, steps + i + 2, sizeof s);
      const W step = reinterpret_cast<W>(N::evens(N::evens(s[0], s[1]), N::evens(s[2], s[3])));
      const S in_pulse = reinterpret_cast<S>(step ^ over_end) < (pulses ^ reinterpret_cast<S>(over_end));
      const W by = reinterpret_cast<W>(vmax(vmin(share, N::all(1)), V{})) & ~reinterpret_cast<W>(in_pulse);
      const Row r(z.r + i), q(z.q + i);
      each_of<kSide>([&](auto four) KP_LANE_FN {
        constexpr int v = decltype(four)::value;
        const V w = reinterpret_cast<V>(Turns<N>::template each_four_times<v>(by));
        const V a = N::load(fr + i + kN * v), b = N::load(fq + i + kN * v);
        N::store(fr + i + kN * v, a + w * (r.template from<kInto>(v) - a));
        N::store(fq + i + kN * v, b + w * (q.template from<kInto>(v) - b));
      });
    }
  });
}

template <class N>
void CarrierTrack<N>::demod(IqAt<T> y, IqAt<T> x, int n, SignalLines lines, float centre, float *out) {
  if (!_following) begin(y);
  _strength.measure<N>(y, x, n, _channel);
  typename N::Whole *steps = _steps.next(n);
  T *zr = _zr.next(n), *zq = _zq.next(n);
  _lines.take<N>(y, n, lines.period, _strength, steps);
  turn_back(y.back(CarrierLines::kAhead), n, steps, zr, zq);
  const float k = static_cast<float>(_fs / (2 * M_PI) / 1e6);
  if (_strength.none()) {
    const IqAt<T> late = y.back(kTrackDelay);
    return discriminate<N>(late.r, late.q, n, k, [=](int) KP_LANE_FN { return all4(centre); }, out);
  }
  const Narrower &f = _bank[static_cast<size_t>(std::clamp(_strength.db() - kFromDb, 0.f, kFilters - 1.f))];
  _narrow.set(f.taps);
  // (those of kEdge as this chunk's filter makes them, as well)
  _narrow.run(zr - kEdge, n + kEdge, _fr.data());
  _narrow.run(zq - kEdge, n + kEdge, _fq.data());
  const float mhz = static_cast<float>(_fs / 1e6 / Turns<N>::kTurn);
  const typename N::Whole *back = steps - kFirHistory / 2 - kEdge;  // (each to where the filter has put its sample)
  constexpr int kFirst = kEdge - kStrokeAhead;                      // (the first of those that are given out now)
  if (_strength.db() < kOpenAllDb) {
    const float sync = std::clamp((lines.sync - centre) / mhz, -0.4f * Turns<N>::kTurn, 0.4f * Turns<N>::kTurn);
    strokes({zr - kEdge - 16, zq - kEdge - 16}, n + kEdge, f.takes, back, sync);
  }
  // what was taken off goes back on
  typedef std::make_signed_t<typename N::Whole> Four __attribute__((vector_size(4 * sizeof(typename N::Whole))));
  back += kFirst;
  discriminate<N>(_fr.data() + kFirst, _fq.data() + kFirst, n, k, [=](int i) KP_LANE_FN {
    Four by;
    std::memcpy(&by, back + i, sizeof by);
    return __builtin_convertvector(by, v4f) * all4(mhz) + all4(centre);
  }, out);
}

template class CarrierTrack<Lanes32>;
#if defined(__aarch64__)
template class CarrierTrack<Lanes16>;
#endif

}  // namespace kp
