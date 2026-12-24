#include "resample.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <cstring>
#include <vector>

#include "eight.h"

namespace hdz {

namespace {

double bessel_i0(double x) {
  double s = 1, t = 1;
  for (int k = 1; k < 40; k++) t *= (x / (2 * k)) * (x / (2 * k)), s += t;
  return s;
}

// v's eight numbers added up, in 32-bit floats
template <class N> KP_LANE_FN inline float total(typename N::V v) {
  f4 sum = {};
  N::wide(v, [&](int, f4 four) KP_LANE_FN { sum += four; });
  return sum4(sum);
}

}  // namespace

void ramp(float *__restrict cr, float *__restrict ci, int n, double a, double b) {
  const std::complex<double> w = std::polar(1.0, b), w2 = w * w, w4 = w2 * w2, w8 = w4 * w4, w16 = w8 * w8;
  std::complex<double> r = std::polar(1.0, a);
  for (int l = 0; l < 8; l++, r *= w) cr[l] = float(r.real()), ci[l] = float(r.imag());
  const auto extend = [&](int from, int to, int d, std::complex<double> s) {  // each value: the one d before, times s
    const float sr = float(s.real()), si = float(s.imag());
    for (int i = from; i < to; i++) cr[i] = cr[i - d] * sr - ci[i - d] * si, ci[i] = cr[i - d] * si + ci[i - d] * sr;
  };
  extend(8, 16, 8, w8), extend(16, 32, 16, w16), extend(32, n, 32, w16 * w16);
}

// Kaiser-windowed sinc at UP x 40 MS/s, cutoff 12.9 MHz: at least 46 dB down from 15.25 MHz, which is where
// what would alias onto the occupied band starts (27 - 11.75 MHz, the outermost carrier and the carrier's own
// offset). The passband is flat to 10 MHz and droops to -0.8 dB at 11.5 MHz and -1.3 dB at the outermost carrier:
// the equalizer takes that out with the channel (signal and noise droop alike), and it buys 24 taps for 40.
// (32 taps at 13.15 MHz, beta 5.1 gave 55 dB and -0.5 dB: a third more work in the two fullest threads of a Quest
// with two antennas, for 9 dB on what is noise unless another transmitter sits 15 to 20 MHz away.) The narrow band's
// in proportion: UP 17, cutoff 8.12 MHz (kepyur's, bd401c4).
// Each output's taps, of the UP a group of DOWN inputs has.
static std::vector<double> taps_of(int up, Band band) {
  constexpr int TAPS = Resampler::TAPS;
  const int len = up * TAPS;
  const double fs = 40e6 * up, fc = (band == Band::Narrow ? 8.12e6 : 12.9e6) / fs, beta = 4.0, mid = (len - 1) / 2.0;
  std::vector<double> p(len);
  double sum = 0;
  for (int j = 0; j < len; j++) {
    const double t = j - mid, r = t / mid;
    p[j] = (t == 0 ? 2 * fc : std::sin(2 * M_PI * fc * t) / (M_PI * t)) * bessel_i0(beta * std::sqrt(std::max(0.0, 1 - r * r))) / bessel_i0(beta);
    sum += p[j];
  }
  // output k's branch is k DOWN % up, whose tap for the input t before the newest is p[branch + up t]; oldest input
  // first; gain up (zero stuffing)
  std::vector<double> taps(p.size());
  for (int k = 0; k < up; k++)
    for (int t = 0; t < TAPS; t++) taps[size_t(k * TAPS + (TAPS - 1 - t))] = p[size_t(k * Resampler::DOWN % up + up * t)] * up / sum;
  return taps;
}

// A BLOCK's work: its LANES groups of DOWN inputs side by side, a group to a lane. Row n of the mixed samples has input
// n of every group, so every load and store is a whole vector in its place, and the outputs of a group, UP of them, are
// each the same sum of the same taps in every lane: nothing is added up across a vector. (One output at a time, its
// 24 products added up across three vectors, took a Cortex-A75 26 cycles where this takes 7, with 16-bit floats either
// way: docs/development.md.)
template <class N, int UP>
struct Resampler::Lanes final : Resampler::Work {
  using T = typename N::T;
  using V = typename N::V;
  static constexpr int PAST = TAPS;           // rows above a group's own: the last of the group before (TAPS - 1 are read)
  static constexpr int MEAN = 64 * 4096 / BLOCK;  // the BLOCKs in the running mean of the input's offset, at most ...
  static constexpr int SURE = 4096 / BLOCK;       // ... and those it takes to be good enough for the DC filter's inverse

  alignas(64) T taps[UP * TAPS];              // each output's, oldest input first
  T osc_r[BLOCK], osc_i[BLOCK];               // the oscillator, exp(2 pi i cycles n), laid out as the rows
  T mix_r[(PAST + DOWN) * LANES] = {}, mix_i[(PAST + DOWN) * LANES] = {};  // the mixed samples / 2048: full scale 16
  T out_r[UP * LANES], out_i[UP * LANES];
  const double cycles;                        // the oscillator's turn an input
  // an offset of whole 125 kHz, as every channel's is from the radio's tuning (MHz both): the oscillator is the same in
  // every BLOCK. At another it is made anew for each (half as much time again).
  const bool steady;
  uint64_t n = 0;                             // BLOCKs so far
  // The input's I and Q, / 2048: their offset, which comes off: its mean over so many BLOCKs (none of lost samples)
  float mean[2] = {};
  int means = 0;
  // The adapter's DC filter undone. It is a high pass of one pole (corner a): with y the samples as they come, those
  // before it were x = y + m, where m follows y, m' = (a - l) y - l m; l, a far lower corner, lets go of what m has
  // wrong. An input adds `gather` of itself to m, and from group to group a little of m goes (`fade`, below). taken: m
  // after each group of the last BLOCK, as it is halfway through the group after. by[i]: what group i's sum adds to
  // each of those from its own on; by[LANES]: what is left there of the m before the BLOCK.
  // (l: the lower, the more of the signal comes back and the more is made of what the adapter adds after its filter: at 0
  // Hz a / l times. Its own noise there is that big at low gain: docs/development.md, "The adapter's DC filter, undone".)
  static constexpr double DC_KEPT = 3e3;  // l, Hz
  // m at most, 5/8 of full scale. (A bare carrier within a few kHz of the DC, as strong as the ADC takes, would have it at
  // 9 times full scale, and the FFT's sums past what a 16-bit float holds: not numbers any more, and what learned from them
  // learned nothing again.)
  static constexpr float MOST = 10;
  float gather;
  T taken[2][LANES] = {}, by[LANES + 1][LANES];

  Lanes(double offset_hz, Band band, double dc_corner_hz)
      : cycles(-offset_hz / 40e6),
        steady(std::fabs(cycles * BLOCK - std::round(cycles * BLOCK)) < 1e-9),
        gather(dc_corner_hz > 0 ? float(2 * M_PI * (dc_corner_hz - DC_KEPT) / 40e6) : 0) {
    const double fade = std::exp(-2 * M_PI * DC_KEPT * DOWN / 40e6);
    for (int j = 0; j < LANES; j++) {
      for (int i = 0; i < LANES; i++) by[i][j] = N::from(j < i ? 0 : gather * (1 + fade) / 2 * std::pow(fade, j - i));
      by[LANES][j] = N::from(std::pow(fade, j + 1));
    }
    const std::vector<double> h = taps_of(UP, band);
    for (size_t i = 0; i < h.size(); i++) taps[i] = N::from(h[i]);
    oscillator();
  }

  // the oscillator for BLOCK n, from the exact phase (it does not drift)
  void oscillator() {
    float r[BLOCK], i[BLOCK];
    ramp(r, i, BLOCK, 2 * M_PI * std::fmod(cycles * double(n * BLOCK), 1.0), 2 * M_PI * cycles);
    for (int row = 0; row < DOWN; row++)
      for (int j = 0; j < LANES; j++) {
        osc_r[LANES * row + j] = N::from(r[DOWN * j + row]);
        osc_i[LANES * row + j] = N::from(i[DOWN * j + row]);
      }
  }

  // The mixer: iq / 2048, less the offset, with what the DC filter took put back (undo), times the oscillator, into the
  // rows; and the rows above: a group's PAST last are the group after it's, one lane on. Returns each of I's and Q's sum,
  // less the offset.
  std::array<float, 2> mix(const int16_t *iq, bool undo) {
    alignas(64) T rows[2][BLOCK];
    std::array<float, 2> sums;
    float *const sum_i = &sums[0], *const sum_q = &sums[1];
    const float off_i = mean[0], off_q = mean[1], add = undo ? gather : 0;
    T *const i = rows[0], *const q = rows[1], *const taken_i = taken[0], *const taken_q = taken[1];
    const T *const cr = osc_r, *const ci = osc_i, *const after = by[0];
    T *const xr = mix_r + LANES * PAST, *const xi = mix_i + LANES * PAST;
    N::run([=]() KP_LANE_FN {
      // each group by itself: its rows of I and of Q, each with what the inputs before it in the group add to m ...
      const V di = N::all(off_i), dq = N::all(off_q), g = N::all(add);
      V si = N::all(0), sq = si;
      for (int row = 0; row < DOWN; row += 4) {
        w8 v[8];  // four pairs of each group, then four rows of I and of Q by turns
        for (int j = 0; j < LANES; j++) v[j] = load8w(iq + 2 * (DOWN * j + row));
        turn8(v);
        for (int k = 0; k < 4; k++) {
          const V a = N::ints(v[2 * k]) - di, b = N::ints(v[2 * k + 1]) - dq;
          N::store(i + LANES * (row + k), a + si * g), N::store(q + LANES * (row + k), b + sq * g);
          si = si + a, sq = sq + b;
        }
      }
      *sum_i = total<N>(si), *sum_q = total<N>(sq);
      // ... then what the groups before it have ...
      const auto before = [&](T *taken, V sum) KP_LANE_FN {
        const V last = N::load(taken);
        V m = N::template splat<LANES - 1>(last) * N::load(after + LANES * LANES);
        kp::each_of<LANES>([&](auto j) KP_LANE_FN { m = m + N::template splat<j>(sum) * N::load(after + LANES * j); });
        m = N::held(m, MOST);
        N::store(taken, m);
        return N::before(last, m);
      };
      const V none = N::all(0), mi = undo ? before(taken_i, si) : none, mq = undo ? before(taken_q, sq) : none;
      if (!undo) N::store(taken_i, none), N::store(taken_q, none);
      // ... and the oscillator
      const auto turned = [&](int from, int to, auto kept) KP_LANE_FN {  // kept: they are the next group's rows above too
        const auto put = [&](T *x, int row, V v) KP_LANE_FN {
          T *const at = x + LANES * row;
          if (kept) N::store(at - LANES * DOWN, N::before(N::load(at), v));
          N::store(at, v);
        };
        for (int row = from; row < to; row++) {
          const V a = N::load(i + LANES * row) + mi, b = N::load(q + LANES * row) + mq;
          const V c = N::load(cr + LANES * row), s = N::load(ci + LANES * row);
          put(xr, row, a * c - b * s), put(xi, row, a * s + b * c);
        }
      };
      turned(0, DOWN - PAST, std::false_type()), turned(DOWN - PAST, DOWN, std::true_type());
    });
    return sums;
  }

  // Outputs k, k + 1 ... of every group side by side, one for each of FROM: they read nearly the same rows, so each is
  // loaded once for all of them. An output's newest input is the group's newest(k); output k + s reads the rows from
  // FROM[s] on after output k's first. (That is all the code depends on: a few patterns of FROM serve every k.)
  static constexpr int newest(int k) { return k * DOWN / UP; }
  template <int... FROM> void outputs(int k) {
    const T *const h = taps + TAPS * k, *const xr = mix_r + LANES * (newest(k) + 1), *const xi = mix_i + LANES * (newest(k) + 1);
    T *const yr = out_r + LANES * k, *const yi = out_i + LANES * k;
    static_assert(PAST - (TAPS - 1) == 1);  // (the rows above)
    N::run([=]() KP_LANE_FN {
      static constexpr int SIDE = sizeof...(FROM), from[SIDE] = {FROM...};
      V tap[SIDE][TAPS / 8], re[SIDE], im[SIDE];
      for (int s = 0; s < SIDE; s++) {
        for (int i = 0; i < TAPS / 8; i++) tap[s][i] = N::load(h + TAPS * s + 8 * i);
        re[s] = im[s] = N::all(0);
      }
      // (from both ends to the middle: the small taps' products first, while the sums are small and lose little)
      static constexpr int ROWS = TAPS + from[SIDE - 1];
      kp::each_of<ROWS>([&](auto i) KP_LANE_FN {
        constexpr int r = i % 2 ? ROWS - 1 - i / 2 : i / 2;
        const V a = N::load(xr + LANES * r), b = N::load(xi + LANES * r);
        kp::each_of<SIDE>([&](auto s) KP_LANE_FN {
          constexpr int t = r - from[s];
          if constexpr (t >= 0 && t < TAPS) {
            const V w = N::template splat<t % 8>(tap[s][t / 8]);
            re[s] = re[s] + a * w, im[s] = im[s] + b * w;
          }
        });
      });
      for (int s = 0; s < SIDE; s++) N::store(yr + LANES * s, re[s]), N::store(yi + LANES * s, im[s]);
    });
  }
  void filter() {
    static constexpr int SIDE = N::kSide;
    kp::each_of<(UP + SIDE - 1) / SIDE>([&](auto i) {
      constexpr int k = SIDE * i;
      [&]<int... S>(std::integer_sequence<int, S...>) {
        outputs<newest(k + S) - newest(k)...>(k);
      }(std::make_integer_sequence<int, std::min(SIDE, UP - k)>());
    });
  }

  // The lanes' outputs one group after the other: eight rows at a time, the last eight from UP - 8 on
  static void in_order(const T *y, uint16_t *out) {
    N::run([=]() KP_LANE_FN {
      for (int k = 0; k < UP; k += 8) {
        const int at = std::min(k, UP - 8);
        w8 v[8];
        for (int i = 0; i < 8; i++) v[i] = N::bits(N::load(y + LANES * (at + i)));
        turn8(v);
        for (int j = 0; j < LANES; j++) store8w(out + UP * j + at, v[j]);
      }
    });
  }

  void block(const int16_t *iq, bool lost, uint16_t *re, uint16_t *im) override {
    if (!steady && n) oscillator();
    n++;
    // Placeholders for lost samples say nothing of the offset, nor of what the DC filter took: m is gathered anew after
    // them, and at the start once the offset is known (what is wrong of it m would make 9 times as much).
    const std::array<float, 2> sums = mix(iq, gather > 0 && !lost && means >= SURE);
    if (!lost) {
      means = std::min(means + 1, MEAN);
      for (int c = 0; c < 2; c++) mean[c] += sums[c] / float(BLOCK * means);
    }
    filter();
    in_order(out_r, re), in_order(out_i, im);
  }
};

Resampler::Resampler(double offset_hz, Band band, double dc_corner_hz, Arithmetic arithmetic)
    : up_(size_t(msps(band))),
      arithmetic_(arithmetic == Arithmetic::Half && has_half() ? Arithmetic::Half : Arithmetic::Float),
      work_([&]() -> std::unique_ptr<Work> {
        const auto made = [&]<class N>() -> std::unique_ptr<Work> {
          if (band == Band::Narrow) return std::make_unique<Lanes<N, msps(Band::Narrow)>>(offset_hz, band, dc_corner_hz);
          return std::make_unique<Lanes<N, msps(Band::Wide)>>(offset_hz, band, dc_corner_hz);
        };
        return arithmetic_ == Arithmetic::Half ? made.template operator()<Eight16>() : made.template operator()<Eight32>();
      }()) {}

LostSpan Resampler::process(const int16_t *iq, size_t pairs, Samples &out, bool lost) {
  const size_t n_out = LANES * up_, before = waiting();
  out.resize((held_n_ + pairs) / BLOCK * n_out);
  for (size_t at = 0; pairs;) {
    // (Every BLOCK by way of held_, whether it comes in one piece or not: the mixer reads it in eight places at a time,
    // which no small core's prefetching follows from memory: a Cortex-A55 took twice as long over a recording.)
    const size_t m = std::min(pairs, BLOCK - held_n_);
    std::copy(iq, iq + 2 * m, held_ + 2 * held_n_);
    iq += 2 * m, pairs -= m, held_n_ += m, held_lost_ |= lost;
    if (held_n_ < BLOCK) break;
    work_->block(held_, held_lost_, &out.re[at], &out.im[at]);
    at += n_out, held_n_ = 0, held_lost_ = false;
  }
  return lost ? LostSpan{before, out.size() + waiting() - before} : LostSpan{};
}

}  // namespace hdz
