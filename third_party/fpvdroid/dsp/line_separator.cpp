// fpvDROID decoder: a colour separator that works on whole lines. See line_separator.h.
//
// The passes over a line are written out a vector at a time (lanes.h: four samples, or eight in 16-bit floats): every
// one of them is a plain sum of products with nothing carried from one sample to the next, which is what the
// per-sample chains of picture_filters.cpp cannot be.
#include "line_separator.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <complex>

#include "colour_cells.h"
#include "frame_comb.h"
#include "lanes.h"
#include "noise_filter.h"
#include "pixels.h"

namespace kp {

namespace {

double bessel_i0(double x) {
  double s = 1, t = 1;
  for (int k = 1; k < 60; k++) {
    t *= (x / (2 * k)) * (x / (2 * k));
    s += t;
    if (t < 1e-14 * s) break;
  }
  return s;
}

double sinc(double x) { return x == 0 ? 1.0 : std::sin(M_PI * x) / (M_PI * x); }

// A tap of a Kaiser-windowed sinc low-pass, -6 dB at fc cycles a sample: the one tau samples from the middle of a
// kernel that reaches `half` samples either side.
double tap(double tau, double half, double fc, double beta) {
  const double r = tau / half;
  return 2 * fc * sinc(2 * fc * tau) * bessel_i0(beta * std::sqrt(std::max(0.0, 1 - r * r))) / bessel_i0(beta);
}

// n taps as floats, scaled to add up to 1 (a gain of 1 at 0).
void normalised(const double *v, float *h, int n) {
  double sum = 0;
  for (int i = 0; i < n; i++) sum += v[i];
  for (int i = 0; i < n; i++) h[i] = static_cast<float>(v[i] / sum);
}

// The gain of n taps at w rad a sample.
double gain_at(const float *h, int n, double w) {
  std::complex<double> g{};
  for (int t = 0; t < n; t++) g += static_cast<double>(h[t]) * std::polar(1.0, -w * t);
  return std::abs(g);
}

// An odd-length low-pass of such taps, the one in the middle first and the others from there out: tap t is the one for
// the samples t either side.
std::vector<float> lowpass(int taps, double fc) {
  const int half = taps / 2;
  std::vector<double> v(static_cast<size_t>(taps));
  for (int i = 0; i < taps; i++) v[i] = tap(i - half, half, fc, 5.0);
  std::vector<float> h(v.size());
  normalised(v.data(), h.data(), taps);
  h.erase(h.begin(), h.begin() + half);
  return h;
}

// The picture's row of pixels: px(x) gives pixels x .. x + 2 kN - 1.
template <typename N, typename F> inline void fill_row(uint32_t *row, F px) {
  constexpr int kPass = 2 * N::kN;
  static_assert(kPictureWidth % kPass == 0);
  N::run([=]() KP_LANE_FN {
    for (int x = 0; x < kPictureWidth; x += kPass) {
      const std::array<typename N::Px, 2> p = px(x);
      N::store_px(row + x, p[0]);
      N::store_px(row + x + N::kN, p[1]);
    }
  });
}

// The separator in N's arithmetic (Lanes32, Lanes16).
template <typename N> class Separator final : public LineSeparator {
  using T = typename N::T;
  using V = typename N::V;
  static constexpr int kN = N::kN;

public:
  explicit Separator(const FilterColour &filter) : _filter(filter) {}
  void set_std(const VideoStd &s) override;
  void sync_snr(float snr) override { set_luma_mhz(roll_off(snr)); }
  void forget() override;
  int lag() const override { return _lag; }
  std::optional<Burst> take(const SampleRings &R, double ls, Place at, const BrightnessScale &scale) override;
  void refer(const LineColour &c) override;
  void pass(Place at) override { next(at); }
  bool draw(uint32_t *row, BlackWhite bw) override;
  void lost_row(int field, int64_t k) override { _drawn.lost(field, k); }

private:
  // A line on the pixel grid, as take() and refer() leave it. What is low-passed of it, to a megahertz and a bit, is
  // kept at every second pixel, the even ones.
  struct Line {
    Place at;
    std::vector<T> s[2];        // the line's even pixels and its odd ones: 0 blanking, 1 white (from s[.][kPad] on,
                                // their ends held either side)
    std::vector<T> qr, qi;      // its colour band: as it is (take), at baseband on the burst's reference (refer)
    std::vector<T> yl;          // its brightness below the colour band
                                // (a line that is not in colour: no yl, and of qr, qi the burst alone)
    double ph0 = 0;             // the oscillator's phase at the line's first sample, rad
    float mhz = 0;              // its colour band in MHz as the signal had it, over what it is here
    BrightnessScale scale{};    // what it was taken against
    // The turn from the oscillator onto the reference: (r, i) there is (r rr - i ri, v (r ri + i rr)) here. v is 1, and
    // -1 on a PAL line whose V is switched: its colour band is mirrored back with the turn, so that every line's colour
    // is kept the same way round.
    float rr = 1, ri = 0, v = 1;
    float k_uv = 0;             // colour to U/V in black-to-white units
    bool calm = false;          // its colour is a noisy signal's, and drawn in cells (BurstLock::calm)
    LineNoise noise;            // how noisy, its power in black to white squared, and how far that is filtered away
    bool col = false;           // in colour
    bool have = false;          // its samples were in the ring
  };

  // The picture window (video_std.h) was set on pictures the notch chain drew, whose brightness comes out of its
  // filters this much after the signal (two sections of low-pass and the notch): a picture said to begin 8.85 us
  // after the hsync begins this much sooner in the samples. The separator's filters have no delay, so it takes
  // its lines that much sooner, and the picture lies in the window where it did (measured on the test card: 2.25
  // pixels).
  static constexpr double kLateUs = 0.17;
  static constexpr int kPre = 56, kPost = 24;     // margin pixels either side of the picture: before it the burst
  static constexpr int kEntries = (kPre + kPictureWidth + kPost) / 2;  // a line's even pixels, as many as its odd ones
  static_assert(kPre % 2 == 0 && kEntries % 8 == 0);
  static constexpr double kStep = kSamplesPerPixel;
  static constexpr int kTaps = 16, kPhases = 64;  // the resampler: taps a point, and points between two samples
  static constexpr int kCT = 25, kYT = 17, kLT = 15;  // taps: colour low-pass, brightness below the band, roll-off
  static constexpr int kPad = 16;  // room either side of a line for the widest of those, and for a vector
  static constexpr float kFull = 0.10f, kNone = 0.30f;  // brightness mismatch (of black to white): comb whole, none
  static constexpr float kNear = 0.03f;  // colour bands this near (at baseband, of black to white) are alike
  // A line is scaled by no less from blanking to white than this (MHz; transmitters have 3.5 and more), and is no noisier
  // than that. A signal that is all but gone has next to no levels: by them its lines were hundreds of times white, and
  // ran over in 16-bit floats, in the comb and in the noise filter. What comes of that is no number, and goes from row to
  // row and from field to field with a noisy signal's colour and the noise filter, for good.
  static constexpr float kLeastSpan = 0.5f, kMostNoise = 1;
  // lines kept: the one that ended last, the one draw() draws lag() lines before it, the one that far before that
  static constexpr int kKept = 5;

  void set_luma_mhz(float mhz);
  static void put(T *h, const std::vector<float> &taps) {
    for (size_t t = 0; t < taps.size(); t++) h[t] = N::from(taps[t]);
  }
  Line &next(Place at);
  // How many threes of samples a line's pixels are made from (onto_grid): one for every two of them, and as many more
  // as the last pixel's taps reach on. And how many are read: whole vectors of them.
  static constexpr int kThrees = kEntries + (kTaps + 1) / 3, kThreesRead = (kThrees + kN - 1) & ~(kN - 1);
  // The line that ended so many lines before the last one.
  const Line &back(int lines) const { return _line[(_last + kKept - lines) % kKept]; }
  // take()'s passes
  void onto_grid(Line &l, const float *ring, double between);
  template <bool LOW> void bands(Line &l, int x0, int x1);
  Burst burst_of(const Line &l) const;
  // draw()'s passes
  static void fir(const T *in, T *out, const T *h, int n);
  void grey(uint32_t *row, const Line &l, BlackWhite bw);
  void separate(const Line *up, const Line &mid, const Line *dn);
  void mean_with_above(bool there);
  void size_by_brightness(const Line &l);
  const T *rolled_off();
  const T *at_every_pixel(const T *yl);
  // A line's pixels into y: two(x) gives its even ones and its odd ones, a vector of each from entry x on.
  template <typename F> static void by_turns(T *y, F two) {
    N::each(kEntries, two, [=](int x, const std::array<V, 2> &p) KP_LANE_FN {
      N::store(y + 2 * x, N::turns(p[0], p[1]));
      N::store(y + 2 * x + kN, N::turns_on(p[0], p[1]));
    });
  }
  void paint(uint32_t *row, const T *y, float k_uv, BlackWhite bw);

  const FilterColour &_filter;
  bool _pal = false;
  int _lag = 1;  // rows between a line and each of the two it is combed with
  int _rows = 0;  // a field's
  double _a0 = 0, _wsc = 0;             // picture start after the line's (samples; less kLateUs), rad a sample
  struct Entries {
    int begin = 0, end = 0;
  };
  Entries _burst, _burst_level;         // the burst on a line's colour band, and the part of it that is level (set_std)
  float _kept = 1;                      // how much of the subcarrier the resampler keeps (burst_of, refer)
  std::vector<std::array<float, kTaps>> _h;  // the resampler's taps for each of kPhases + 1 points
  std::vector<T> _ec[2], _es[2];        // the subcarrier along a line, cos and sin, at its even pixels and its odd ones
  // The filters, from their middle taps out (lowpass); the colour's times the subcarrier's cos and -sin (bands)
  T _hr[16] = {}, _hi[16] = {}, _hy[16] = {}, _hl[8] = {}, _h3[8] = {};
  static_assert(kCT / 2 < 16 && kYT / 2 < 16 && kLT / 2 < 8);
  bool _roll = false;    // the brightness is rolled off ...
  float _roll_mhz = 0;   // ... from here
  Line _line[kKept];     // the lines kept ...
  int _last = 0;         // ... the one that ended last, and the others before it in turn (back)
  // A line's colour band and low brightness are made whole only if it is in colour (take, bands). Whether the line
  // refer() had last was: take() takes the next to be so too, and refer() makes them whole after all where it was
  // not and the line is.
  bool _was_col = false;
  std::vector<float> _in;                 // take(): the ring's stretch where it wraps ...
  std::vector<T> _thirds[3];              // ... by threes (onto_grid)
  std::vector<T> _y, _u, _v;              // draw(): the row, its colour at every second pixel ...
  std::vector<T> _ar, _ai;                // ... and that as the line has it (separate)
  std::vector<T> _yr, _yw;                // ... its brightness rolled off (rolled_off), and that below the colour band
                                          // (at_every_pixel)
  std::vector<T> _pu, _pv;                // ... PAL: the row above's colour (mean_with_above)
  struct Drawn : DrawnRow {
    bool filtered = false;  // ... and its noise was filtered
  };
  Drawn _drawn;  // the row drawn last
  FrameComb<N> _frame_comb;  // refer()
  NoiseFilter<N> _noise_filter;
  ColourCells<N> _cells;
};

}  // namespace

std::unique_ptr<LineSeparator> LineSeparator::make(const FilterColour &filter, [[maybe_unused]] bool half) {
#if defined(__aarch64__)
  if (half) return std::make_unique<Separator<Lanes16>>(filter);
#endif
  return std::make_unique<Separator<Lanes32>>(filter);
}

namespace {

template <typename N> void Separator<N>::set_std(const VideoStd &s) {
  constexpr double us = kDecoderFs * 1e-6;  // samples
  _pal = &s == &kPal;
  _lag = _pal ? 2 : 1;
  _a0 = (s.window.start_us - kLateUs) * us;
  _wsc = 2 * M_PI * s.fsc / kDecoderFs;
  const double fg = kDecoderFs / kStep;  // the grid's rate
  // The burst, which cameras send from 5.2-5.5 to 7.2-7.7 us after the sync's edge: its mean over what of it the colour
  // low-pass leaves at nearly its size, and the noise over what that leaves level. (With the burst's end in it a clean
  // signal's noise read half as large again, and with a short burst's four times.)
  constexpr auto place = [](const VideoStd &v, double at_us) {
    return kPre / 2 + (at_us + kLateUs - v.window.start_us) * us / (2 * kStep);
  };
  const auto entries = [&](double from_us, double to_us) {
    return Entries{static_cast<int>(std::ceil(place(s, from_us))), static_cast<int>(std::floor(place(s, to_us))) + 1};
  };
  constexpr double kFromUs = 5.55;
  static_assert(place(kNtsc, kFromUs) >= 0 && place(kPal, kFromUs) >= 0);  // (it is in the margin)
  _burst = entries(kFromUs, 7.2), _burst_level = entries(5.8, 7.0);
  // The resampler: a low-pass with its edge at kEdgeMhz (the grid's Nyquist is 6.8: what lies above would fold back
  // into the picture, and an FM signal's noise is strongest there), for each of kPhases + 1 points between two
  // samples. And how much of the subcarrier it keeps, the mean over those points (flat across them): 0.92 of PAL's,
  // its edge not far above; 0.997 of NTSC's.
  const double fc = kEdgeMhz * 1e6 / kDecoderFs, half = kTaps / 2;
  _h.resize(kPhases + 1);
  double kept = 0;
  for (int ph = 0; ph <= kPhases; ph++) {
    double v[kTaps];
    for (int t = 0; t < kTaps; t++) v[t] = tap(t - (half - 1) - static_cast<double>(ph) / kPhases, half, fc, 6.0);
    float h[kTaps];
    normalised(v, h, kTaps);
    kept += gain_at(h, kTaps, _wsc);
    std::copy_n(h, kTaps, _h[ph].data());
  }
  _kept = static_cast<float>(kept / (kPhases + 1));
  for (int odd = 0; odd < 2; odd++) {
    _ec[odd].resize(kEntries), _es[odd].resize(kEntries);
    for (int x = 0; x < kEntries; x++) {
      const double a = _wsc * kStep * (2 * x + odd);
      _ec[odd][x] = N::from(std::cos(a)), _es[odd][x] = N::from(std::sin(a));
    }
  }
  put(_hy, lowpass(kYT, 1.0e6 / fg));  // brightness below the colour band, line against line
  put(_h3, lowpass(kLT, 3.0e6 / fg));  // a line without colour: the notch chain's 3 MHz
  const std::vector<float> hc = lowpass(kCT, 1.3e6 / fg);  // colour: the U / V bandwidth
  for (size_t t = 0; t < hc.size(); t++) {
    const double a = _wsc * kStep * static_cast<double>(t);
    _hr[t] = N::from(hc[t] * std::cos(a)), _hi[t] = N::from(-hc[t] * std::sin(a));
  }
  const size_t padded = static_cast<size_t>(kEntries + 2 * kPad);
  for (auto *a : {&_ar, &_ai}) a->assign(padded, 0);
  for (auto *a : {&_y, &_yr, &_yw}) a->assign(2 * padded, 0);
  for (auto *a : {&_u, &_v, &_pu, &_pv}) a->assign(kEntries, 0);
  _in.assign(static_cast<size_t>(3 * kThreesRead), 0.f);
  for (auto &a : _thirds) a.assign(static_cast<size_t>(kThreesRead + kPad), 0);
  _noise_filter.set_std(2 * kEntries, static_cast<float>(s.fsc * 1e-6));
  _cells.set_width(kPictureWidth);
  _rows = s.window.lines;
  _frame_comb.set((_pal ? 4 : 2) * _rows, kPictureWidth);
  for (Line &l : _line) {
    for (auto &a : l.s) a.assign(padded, 0);
    for (auto *a : {&l.qr, &l.qi}) a->assign(kEntries, 0);
    l.yl.assign(static_cast<size_t>(kEntries + 1), 0);  // (an entry more: at_every_pixel)
  }
  forget();
  // (the roll-off's kernel is in pixels of this grid)
  _roll = false;
  set_luma_mhz(_roll_mhz);
}

template <typename N> void Separator<N>::set_luma_mhz(float mhz) {
  // (a new kernel only once it has moved a tenth of a MHz: the noise reading wanders a little all the time)
  if (mhz > 0 && _roll && std::fabs(mhz - _roll_mhz) < 0.1f) return;
  _roll = mhz > 0;
  _roll_mhz = mhz;
  if (_roll) put(_hl, lowpass(kLT, mhz * 1e6 / (kDecoderFs / kStep)));
}

template <typename N> void Separator<N>::forget() {
  for (Line &l : _line) {
    l.at = Place{};
    l.have = l.col = false;
  }
  _frame_comb.forget();
  _drawn = {};
}

// The oldest of the lines kept makes room for the one that has ended, at `at`: nothing of it yet.
template <typename N> typename Separator<N>::Line &Separator<N>::next(Place at) {
  _last = (_last + 1) % kKept;
  Line &l = _line[_last];
  l.at = at;
  l.have = l.col = false;
  return l;
}

template <typename N>
std::optional<Burst> Separator<N>::take(const SampleRings &R, double ls, Place at, const BrightnessScale &scale) {
  Line &l = next(at);
  l.scale = {scale.sign, scale.blank, std::max(scale.span, kLeastSpan)};
  l.mhz = l.scale.span / _kept;
  const double base = ls + _a0 - kPre * kStep;  // the line's first pixel, in samples
  const int64_t before = static_cast<int64_t>(std::floor(base)), first = before - (kTaps / 2 - 1);
  const size_t span = 3 * kThreesRead, from = static_cast<size_t>(first) & SampleRings::mask;
  if (first < 0 || !R.has(first, first + 3 * kThrees - 1) || scale.span <= 0) return std::nullopt;
  // the ring's stretch in one piece: as it lies in the ring, or a copy of it where it runs over the ring's end
  const float *in = R.luma.data() + from;
  if (from + span > SampleRings::kSize) {
    R.read(first, _in.data(), span);
    in = _in.data();
  }
  onto_grid(l, in, base - static_cast<double>(before));
  // Whole, the colour band and the brightness below it are for the comb, which a line that is drawn grey never
  // comes to: of such a line only the burst is read. Whether a line is in colour the burst lock says once it has
  // that burst (refer). So a line after one in colour gets them whole here, and a line after one that was not gets
  // its colour band over the burst and no more: refer() makes the rest for the few of those that are in colour after
  // all. (A grey picture then takes a fifth less of the decoder's time, measured on an LG G7.)
  if (_was_col) bands<true>(l, 0, kEntries);
  else bands<false>(l, _burst.begin & ~(kN - 1), (_burst.end + kN - 1) & ~(kN - 1));
  l.ph0 = std::remainder(_wsc * base, 2 * M_PI);
  l.have = true;
  return burst_of(l);
}

// The line's colour band and, LOW, its brightness below that band, at the even pixels: entries [x0, x1) of each,
// multiples of kN.
// The colour at baseband would be the line against the subcarrier, low-passed: the sum of h[t] s[x + t] e^(-jw(x + t)).
// e^(-jwx) comes out of the sum, a turn that is left to refer(), which has another to make; and what is in it is two
// filters of the line as it is, h[t] cos wt and -h[t] sin wt. The first is the same from either end and the second the
// other way round, so the pixels t either side are one sum for the one, which the brightness's filter wants as well, and
// one difference for the other.
template <typename N> template <bool LOW> void Separator<N>::bands(Line &l, int x0, int x1) {
  const T *even = l.s[0].data() + kPad, *odd = l.s[1].data() + kPad;
  T *qr = l.qr.data(), *qi = l.qi.data(), *yl = l.yl.data();
  const T *tr = _hr, *ti = _hi, *ty = _hy;
  N::run([=]() KP_LANE_FN {
    constexpr int kVectors = 16 / kN;
    V hr[kVectors], hi[kVectors], hy[kVectors];
    for (int i = 0; i < kVectors; i++)
      hr[i] = N::load(tr + i * kN), hi[i] = N::load(ti + i * kN), hy[i] = N::load(ty + i * kN);
    const auto pass = [&]<int VECTORS>(int x) KP_LANE_FN {
      V r[VECTORS], i[VECTORS], y[VECTORS];
      for (int g = 0; g < VECTORS; g++) {
        const V v = N::load(even + x + kN * g);
        r[g] = N::template splat<0>(hr[0]) * v, i[g] = N::all(0.f), y[g] = N::template splat<0>(hy[0]) * v;
      }
      // (the pixels an odd number on from an even one are odd ones)
      each_of<kCT / 2>([&](auto tap) KP_LANE_FN {
        constexpr int k = decltype(tap)::value + 1, v = k / kN, e = k % kN;
        const T *after = (k % 2 ? odd : even) + k / 2 + x, *before = (k % 2 ? odd - 1 : even) - k / 2 + x;
        for (int g = 0; g < VECTORS; g++) {
          const V a = N::load(after + kN * g), b = N::load(before + kN * g), sum = a + b;
          r[g] += N::template splat<e>(hr[v]) * sum;
          i[g] += N::template splat<e>(hi[v]) * (a - b);
          if constexpr (LOW && k <= kYT / 2) y[g] += N::template splat<e>(hy[v]) * sum;
        }
      });
      for (int g = 0; g < VECTORS; g++) {
        N::store(qr + x + kN * g, r[g]);
        N::store(qi + x + kN * g, i[g]);
        if constexpr (LOW) N::store(yl + x + kN * g, y[g]);
      }
    };
    int x = x0;
    for (; x + 3 * kN <= x1; x += 3 * kN) pass.template operator()<3>(x);
    for (; x < x1; x += kN) pass.template operator()<1>(x);
  });
}

// The stream's samples at `ring` onto the pixel grid, 0 at blanking and 1 at white: each pixel kTaps of them round it,
// by the weights for where between two samples it falls. between: how far after a sample, the one that is
// ring[kTaps / 2 - 1], the line's first pixel is.
// A pixel is a sample and a half. So two pixels on is three samples on, and falls in the same place between two: the
// line's even pixels have one set of weights and its odd ones another. And with the samples in three rows, every third of
// them from the first on, from the second and from the third, a row of pixels is a sum of such rows, each at an offset
// and times one weight: every instruction makes a vector of pixels, with no sum across one. (On a grid of 1.503 samples a
// pixel each has weights of its own, to be looked up, and its products to be added up by themselves: MEASURED, LG G7, a
// Cortex-A75, a tenth more of decode()'s time.)
// The rows' ends are held, for the filters that read them in place (bands, grey).
template <typename N> void Separator<N>::onto_grid(Line &l, const float *ring, double between) {
  T *t0 = _thirds[0].data(), *t1 = _thirds[1].data(), *t2 = _thirds[2].data();
  N::each(
      kThreesRead, [=](int j) KP_LANE_FN { return N::thirds(ring + 3 * j); },
      [=](int j, const std::array<V, 3> &t) KP_LANE_FN {
        N::store(t0 + j, t[0]);
        N::store(t1 + j, t[1]);
        N::store(t2 + j, t[2]);
      });
  // The weights for a place so far between two samples, times what makes MHz black to white
  const float kn = l.scale.sign / l.scale.span, zero = -l.scale.at(0) * kn;
  const auto weights = [&](double place) {
    const double p = place * kPhases;
    const int i = std::min(static_cast<int>(p), kPhases - 1);
    const float share = static_cast<float>(p - i);
    std::array<T, kTaps> h;
    for (int t = 0; t < kTaps; t++) h[t] = N::from((_h[i][t] + share * (_h[i + 1][t] - _h[i][t])) * kn);
    return h;
  };
  // An odd pixel is a sample and a half after the even one: its samples begin one after that one's, or two.
  const std::array<T, kTaps> even = weights(between), odd = weights(between < 0.5 ? between + 0.5 : between - 0.5);
  T *s0 = l.s[0].data() + kPad, *s1 = l.s[1].data() + kPad;
  const auto rows = [=]<int ODD_ON>() KP_LANE_FN {
    constexpr int kVectors = kTaps / kN;
    V he[kVectors], ho[kVectors];
    for (int i = 0; i < kVectors; i++) he[i] = N::load(even.data() + i * kN), ho[i] = N::load(odd.data() + i * kN);
    // So many vectors of even pixels side by side, and as many of the odd ones after them: sample by sample, each row
    // of samples read once for both
    const auto pass = [&]<int VECTORS>(int x) KP_LANE_FN {
      V a[VECTORS], b[VECTORS];
      for (int g = 0; g < VECTORS; g++) a[g] = b[g] = N::all(zero);
      each_of<kTaps + ODD_ON>([&](auto sample) KP_LANE_FN {
        constexpr int K = decltype(sample)::value;
        const T *in = (K % 3 == 0 ? t0 : K % 3 == 1 ? t1 : t2) + K / 3 + x;
        for (int g = 0; g < VECTORS; g++) {
          const V v = N::load(in + kN * g);
          if constexpr (K < kTaps) a[g] += N::template splat<K % kN>(he[K / kN]) * v;
          if constexpr (constexpr int k = K - ODD_ON; k >= 0 && k < kTaps)
            b[g] += N::template splat<k % kN>(ho[k / kN]) * v;
        }
      });
      for (int g = 0; g < VECTORS; g++) N::store(s0 + x + kN * g, a[g]), N::store(s1 + x + kN * g, b[g]);
    };
    int x = 0;
    for (; x + 4 * kN <= kEntries; x += 4 * kN) pass.template operator()<4>(x);
    for (; x < kEntries; x += kN) pass.template operator()<1>(x);
  };
  if (between < 0.5) N::run([=]() KP_LANE_FN { rows.template operator()<1>(); });
  else N::run([=]() KP_LANE_FN { rows.template operator()<2>(); });
  hold_ends(s0, kEntries, kPad);
  hold_ends(s1, kEntries, kPad);
}

// The line's burst as the burst lock takes it: against an oscillator whose phase is 0 at sample 0 of the stream
// (the line's own starts at ph0), in MHz, at its size in the signal (Burst): the resampler kept _kept of it.
template <typename N> Burst Separator<N>::burst_of(const Line &l) const {
  // (against the oscillator, which is left to do: bands)
  const auto at = [&](int x) {
    const std::complex<float> z(N::value(l.qr[x]), N::value(l.qi[x]));
    return z * std::complex<float>(N::value(_ec[0][x]), -N::value(_es[0][x]));
  };
  const auto mean = [&](Entries p) {
    std::complex<float> sum;
    for (int x = p.begin; x < p.end; x++) sum += at(x);
    return sum / static_cast<float>(p.end - p.begin);
  };
  const std::complex<float> burst = mean(_burst), level = mean(_burst_level);
  // (The spread about a stretch's own mean falls short of the noise's, the more the shorter it is: 0.65 of it here. All
  // that goes by the noise was measured with what it was over 1.6 us, 0.73 of it.)
  constexpr float kShort = 0.73f / 0.65f;
  float var = 0;
  for (int x = _burst_level.begin; x < _burst_level.end; x++) var += std::norm(at(x) - level);
  var *= kShort / static_cast<float>(_burst_level.end - _burst_level.begin);
  const float c = static_cast<float>(std::cos(l.ph0)), sn = static_cast<float>(std::sin(l.ph0));
  const float mhz = l.mhz;
  return Burst{burst * std::complex<float>(c, -sn) * mhz, var * mhz * mhz};
}

template <typename N> void Separator<N>::refer(const LineColour &c) {
  Line &l = _line[_last];
  l.col = c.on && l.have;
  l.calm = c.calm.share > 0;
  l.noise = {c.noise.filter, std::min(c.noise.power / (l.mhz * l.mhz), kMostNoise)};
  const double a = -(l.ph0 + c.phase);
  l.rr = static_cast<float>(std::cos(a));
  l.ri = static_cast<float>(std::sin(a));
  l.v = c.v_switched ? -1.f : 1.f;  // (a line whose V is switched is mirrored back with the turn: Line)
  // (the burst's size is the signal's, in MHz; the line is in black to white, and its colour, as the burst was, is
  // what the resampler kept)
  l.k_uv = 0.215f * l.scale.span / std::max(_kept * c.size, 1e-6f);
  const bool whole = _was_col;  // (as take() found it for this line)
  _was_col = l.col;
  if (!l.col) return;
  if (!whole) bands<true>(l, 0, kEntries);  // (take() made the burst alone)
  // Two turns in one: off the subcarrier to baseband (bands), and from the oscillator onto the reference
  const V rr = N::all(l.rr), ri = N::all(l.ri), v = N::all(l.v);
  const T *ec = _ec[0].data(), *es = _es[0].data();
  T *qr = l.qr.data(), *qi = l.qi.data();
  N::each(
      kEntries,
      [=](int x) KP_LANE_FN {
        const V r = N::load(qr + x), i = N::load(qi + x), oc = N::load(ec + x), os = N::load(es + x);
        const V tc = oc * rr + os * ri, ts = os * rr - oc * ri;
        return std::array<V, 2>{r * tc + i * ts, (i * tc - r * ts) * v};
      },
      [=](int x, const std::array<V, 2> &q) KP_LANE_FN {
        N::store(qr + x, q[0]);
        N::store(qi + x, q[1]);
      });
  // Against the last line on that row of that field, or in PAL, whose detail takes two frames to turn over, the last but
  // one: every other frame's lines are kept apart.
  const int field = l.at.field + (_pal ? 2 * static_cast<int>(l.at.nth / 2 % 2) : 0);
  const int at = field * _rows + static_cast<int>(l.at.k);
  _frame_comb.line(at, qr + kPre / 2, qi + kPre / 2, l.yl.data() + kPre / 2, l.noise.power);
}

template <typename N> bool Separator<N>::draw(uint32_t *row, BlackWhite bw) {
  const Line &cur = back(0), &mid = back(_lag), &up = back(2 * _lag);
  if (mid.at.field != cur.at.field || mid.at.k != cur.at.k - _lag) return false;
  // (what runs on from the row above, if that is the row drawn last: PAL's mean if it was in colour too, calm
  // colour if its colour was calm too, the noise filter if it was filtered too, and for its colour if that was not
  // drawn calm instead)
  const bool calm = mid.col && mid.calm, filter = mid.col && mid.noise.filter > 0;
  const bool above = _drawn.above(mid.at.field, mid.at.k);
  const bool colour_above = above && _drawn.colour, runs_on = above && _drawn.calm;
  const bool filter_on = above && _drawn.filtered, colour_on = filter_on && !_drawn.calm;
  _drawn = {{mid.at.field, mid.at.k, mid.col, calm}, filter};
  if (!mid.have) {
    std::fill(row, row + kPictureWidth, 0xff000000u);
  } else if (!mid.col) {
    grey(row, mid, bw);
  } else {
    // A line to comb with: in colour as this one is, in row k of its field, on the same side of any jump in the
    // stream. (One whose own burst was off still counts: the reference is the lock's, smoothed over lines.)
    const auto beside = [&](const Line &x, int64_t k) {
      return x.col && x.at.field == mid.at.field && x.at.k == k && x.at.epoch == mid.at.epoch ? &x : nullptr;
    };
    separate(beside(up, mid.at.k - _lag), mid, beside(cur, mid.at.k + _lag));
    if (_pal) mean_with_above(colour_above);
    // (One or the other. With the noise filter's pass ahead of the cells a weak signal's colours were a tenth of a level
    // nearer to the scene's, of 8 to 9, and a little noisier, for 4 to 6 % more of the decoder's time on a PC.)
    if (calm)
      _cells.smooth(_u.data() + kPre / 2, _v.data() + kPre / 2, mid.k_uv, mid.noise.power, mid.at.nth, mid.at.k, runs_on);
    else if (filter)
      _noise_filter.colour(_u.data(), _v.data(), mid.yl.data(), mid.noise, colour_on);
    if (_filter.on()) size_by_brightness(mid);
    const T *y = rolled_off();
    const float edge = _roll ? _roll_mhz : kEdgeMhz;
    if (filter) y = _noise_filter.brightness(y, at_every_pixel(mid.yl.data()), mid.noise, edge, filter_on);
    paint(row, y, mid.k_uv, bw);
  }
  return true;
}

// out[x] = sum of h[|t|] in[x + t], t up to kLT / 2 either way and x in [0, n), n a multiple of kN: in has as many
// entries before in[0] and after in[n - 1].
template <typename N> void Separator<N>::fir(const T *in, T *out, const T *h, int n) {
  constexpr int k = kLT / 2;
  const auto pass = [=]<int VECTORS>(const V *hv, int x) KP_LANE_FN {
    V a[VECTORS];
    for (int g = 0; g < VECTORS; g++) a[g] = hv[0] * N::load(in + x + kN * g);
    for (int t = 1; t <= k; t++)
      for (int g = 0; g < VECTORS; g++) a[g] += hv[t] * (N::load(in + x + kN * g - t) + N::load(in + x + kN * g + t));
    for (int g = 0; g < VECTORS; g++) N::store(out + x + kN * g, a[g]);
  };
  N::run([=]() KP_LANE_FN {
    constexpr int kMost = N::kFirVectors;
    V hv[k + 1];
    for (int t = 0; t <= k; t++) hv[t] = N::all(N::value(h[t]));
    int x = 0;
    for (; x + kN * kMost <= n; x += kN * kMost) pass.template operator()<kMost>(hv, x);
    for (; x < n; x += kN) pass.template operator()<1>(hv, x);
  });
}

// A line without colour: through 3 MHz, grey.
template <typename N> void Separator<N>::grey(uint32_t *row, const Line &l, BlackWhite bw) {
  T *y = _y.data() + kPad;
  const T *even = l.s[0].data() + kPad, *odd = l.s[1].data() + kPad;
  by_turns(y, [=](int x) KP_LANE_FN { return std::array<V, 2>{N::load(even + x), N::load(odd + x)}; });
  hold_ends(y, 2 * kEntries, kPad);
  fir(y, _yr.data(), _h3, 2 * kEntries);
  const T *yp = _yr.data() + kPre;
  const V b = N::all(bw.black), g = N::all(bw.gain() * N::kFull);
  fill_row<N>(row, [=](int x) KP_LANE_FN {
    return std::array<typename N::Px, 2>{N::grey((N::load(yp + x) - b) * g), N::grey((N::load(yp + x + kN) - b) * g)};
  });
}

// The 3-line comb: mid with up and dn where they are given (the lines lag() rows above and below it). Its brightness
// into _y, and its colour, on the reference, into _u and _v.
template <typename N> void Separator<N>::separate(const Line *up, const Line &mid, const Line *dn) {
  const T *qr = mid.qr.data(), *qi = mid.qi.data(), *yl = mid.yl.data();
  // (a neighbour that is not there: the line itself, at no weight)
  const T *uyl = up ? up->yl.data() : yl, *uqr = up ? up->qr.data() : qr, *uqi = up ? up->qi.data() : qi;
  const T *dyl = dn ? dn->yl.data() : yl, *dqr = dn ? dn->qr.data() : qr, *dqi = dn ? dn->qi.data() : qi;
  // (a neighbour's weight, (kNone - |difference|) / (kNone - kFull): from 0 to 1, or to 0 for one that is not there)
  constexpr float kSlope = 1.f / (kNone - kFull);
  const V top = N::all(kNone * kSlope), slope = N::all(kSlope);
  const V gu = N::all(up ? 1.f : 0.f), gd = N::all(dn ? 1.f : 0.f);
  const V zero = N::all(0.f), one = N::all(1.f), half = N::all(0.5f), tiny = N::all(N::kTiny);
  const V near2 = N::all(kNear * kNear);
  // (the turn back, twice as large: the colour is taken off the line twice)
  const V rr = N::all(2 * mid.rr), ri = N::all(2 * mid.ri);
  const V vr = N::all(2 * mid.v * mid.ri), vi = N::all(2 * mid.v * mid.rr);
  T *ar = _ar.data() + kPad, *ai = _ai.data() + kPad, *u = _u.data(), *v = _v.data();
  const bool calm = mid.calm;
  // a vector of even pixels from entry x on: their colour turned off the reference again, and on it
  const auto comb = [=](int x) KP_LANE_FN {
    const V l = N::load(yl + x), cr = N::load(qr + x), ci = N::load(qi + x);
    // each neighbour as far as its brightness below the colour band matches the line's
    const V wu = vmin(vmax(top - vabs(l - N::load(uyl + x)) * slope, zero), gu);
    const V wd = vmin(vmax(top - vabs(l - N::load(dyl + x)) * slope, zero), gd);
    const V m = vmax(wu, wd);
    // ... and of the two, more of the one whose colour band is nearer to this line's the same way round (the same
    // colour) or the other way round (the same brightness detail). Where the colour changes from one line to the
    // next and the brightness does not, that is the neighbour on this line's side of the change: the other one's
    // colour would leave a row of dots in the brightness. (kNear: within that of each other they count alike.)
    const V ur = N::load(uqr + x), ui = N::load(uqi + x), dr = N::load(dqr + x), di = N::load(dqi + x);
    const V eu = vmin((cr - ur) * (cr - ur) + (ci - ui) * (ci - ui), (cr + ur) * (cr + ur) + (ci + ui) * (ci + ui));
    const V ed = vmin((cr - dr) * (cr - dr) + (ci - di) * (ci - di), (cr + dr) * (cr + dr) + (ci + di) * (ci + di));
    const V pu = wu * (ed + near2), pd = wd * (eu + near2), ws = N::over(vmax(pu + pd, tiny));
    const V nr = (pu * ur + pd * dr) * ws, ni = (pu * ui + pd * di) * ws;
    const V hr = cr - half * m * (cr - nr), hi = ci - half * m * (ci - ni);
    // (the colour drawn, faded where neither neighbour matches: a calm line's is not, it is smoothed, _cells)
    const V g = calm ? one : m;
    return std::array<V, 4>{hi * vr + hr * rr, hi * vi - hr * ri, hr * g, hi * g};
  };
  N::each(kEntries, comb, [=](int x, const std::array<V, 4> &p) KP_LANE_FN {
    N::store(ar + x, p[0]);
    N::store(ai + x, p[1]);
    N::store(u + x, p[2]);
    N::store(v + x, p[3]);
  });
  // The brightness, at every pixel: the line less that colour put back on the subcarrier. At an odd one the colour is
  // between those of the pixels beside it, by the four about it: to a twentieth of it at the filter's edge, 1.3 MHz.
  hold_ends(ar, kEntries, 2);
  hold_ends(ai, kEntries, 2);
  const T *s0 = mid.s[0].data() + kPad, *s1 = mid.s[1].data() + kPad;
  const T *c0 = _ec[0].data(), *c1 = _ec[1].data(), *e0 = _es[0].data(), *e1 = _es[1].data();
  const V near = N::all(9.f / 16), far = N::all(1.f / 16);
  by_turns(_y.data() + kPad, [=](int x) KP_LANE_FN {
    const auto between = [=](const T *a) KP_LANE_FN {
      return near * (N::load(a + x) + N::load(a + x + 1)) - far * (N::load(a + x - 1) + N::load(a + x + 2));
    };
    return std::array<V, 2>{N::load(s0 + x) - N::load(ar + x) * N::load(c0 + x) + N::load(ai + x) * N::load(e0 + x),
                            N::load(s1 + x) - between(ar) * N::load(c1 + x) + between(ai) * N::load(e1 + x)};
  });
}

// PAL: the colour drawn (_u, _v) is the mean of this line's and the line above's. V is switched on one of the two,
// so an error of hue turns their colours opposite ways and falls out of the mean (a little saturation with it).
// there: the line above is at hand (the row drawn last, in colour); else this line's colour is drawn as it is.
template <typename N> void Separator<N>::mean_with_above(bool there) {
  T *u = _u.data(), *v = _v.data(), *pu = _pu.data(), *pv = _pv.data();
  const V share = N::all(there ? 0.5f : 0.f);
  N::each(
      kEntries,
      [=](int x) KP_LANE_FN {
        const V nu = N::load(u + x), nv = N::load(v + x);
        return std::array<V, 4>{nu + share * (N::load(pu + x) - nu), nv + share * (N::load(pv + x) - nv), nu, nv};
      },
      [=](int x, const std::array<V, 4> &c) KP_LANE_FN {
        N::store(u + x, c[0]);
        N::store(v + x, c[1]);
        N::store(pu + x, c[2]);
        N::store(pv + x, c[3]);
      });
}

// Behind the channel filter: the picture's colour in _u and _v sized for the brightness it lies on, a stretch at a
// time, as filter_colour.h has it. Of the burst, which k_uv goes by, the filter let through what it lets through of
// a colour at blanking; of a stretch's colour, what it lets through at the stretch's brightness: the line's below
// the colour band, its mean over the stretch, in MHz the way the stream had it (the line is 0 at blanking and 1
// at white, the right way up). What _cells keeps for the rows below is the colour as the filter left it.
template <typename N> void Separator<N>::size_by_brightness(const Line &l) {
  constexpr int kStretch = FilterColour::kStretch / 2;  // (entries)
  static_assert(kStretch == 8 && kPictureWidth / 2 % kStretch == 0);
  const BrightnessScale scale = l.scale;
  const float k = 1 / _filter.gain(scale.at(0));
  const T *yl = l.yl.data() + kPre / 2;
  T *u = _u.data() + kPre / 2, *v = _v.data() + kPre / 2;
  const FilterColour *filter = &_filter;
  N::run([=]() KP_LANE_FN {
    for (int x = 0; x < kPictureWidth / 2; x += kStretch) {
      const v4f sum = N::load_wide(yl + x) + N::load_wide(yl + x + 4);
      const float y = ((sum[0] + sum[1]) + (sum[2] + sum[3])) * (1.f / kStretch);
      const V size = N::all(k * filter->gain(scale.at(y)));
      for (int i = 0; i < kStretch; i += kN) {
        N::store(u + x + i, N::load(u + x + i) * size);
        N::store(v + x + i, N::load(v + x + i) * size);
      }
    }
  });
}

// The brightness separate() left, rolled off by how clean the sync reads (sync_snr): where it then is.
template <typename N> const typename N::T *Separator<N>::rolled_off() {
  T *y = _y.data() + kPad;
  if (!_roll) return y;
  hold_ends(y, 2 * kEntries, kPad);
  fir(y, _yr.data(), _hl, 2 * kEntries);
  return _yr.data();
}

// A line's brightness below the colour band, at the odd pixels too: between those beside them. (Past the last, which is
// far out in the margin, it reads one entry more.)
template <typename N> const typename N::T *Separator<N>::at_every_pixel(const T *yl) {
  const V half = N::all(0.5f);
  by_turns(_yw.data(), [=](int x) KP_LANE_FN {
    const V a = N::load(yl + x);
    return std::array<V, 2>{a, half * (a + N::load(yl + x + 1))};
  });
  return _yw.data();
}

// The picture's pixels: brightness y by the picture's black and white points, and the colour in _u and _v by k_uv, at
// the odd pixels between those of the pixels beside them.
template <typename N> void Separator<N>::paint(uint32_t *row, const T *y, float k_uv, BlackWhite bw) {
  const float k = -std::min(k_uv, N::kMost) * N::kFull;
  const V b = N::all(bw.black), g = N::all(bw.gain() * N::kFull), half = N::all(0.5f);
  const V rv = N::all(k * kRv), gu = N::all(k * kGu), gv = N::all(k * kGv), bu = N::all(k * kBu);
  const T *yp = y + kPre, *up = _u.data() + kPre / 2, *vp = _v.data() + kPre / 2;
  fill_row<N>(row, [=](int x) KP_LANE_FN {
    const int e = x / 2;
    const V u = N::load(up + e), v = N::load(vp + e);
    const V u1 = half * (u + N::load(up + e + 1)), v1 = half * (v + N::load(vp + e + 1));
    // what the colour puts on red and blue, and takes off green
    const V r = rv * v, gr = gu * u + gv * v, bl = bu * u, r1 = rv * v1, gr1 = gu * u1 + gv * v1, bl1 = bu * u1;
    const V l0 = (N::load(yp + x) - b) * g, l1 = (N::load(yp + x + kN) - b) * g;
    return std::array<typename N::Px, 2>{
        N::rgb(l0 + N::turns(r, r1), l0 - N::turns(gr, gr1), l0 + N::turns(bl, bl1)),
        N::rgb(l1 + N::turns_on(r, r1), l1 - N::turns_on(gr, gr1), l1 + N::turns_on(bl, bl1))};
  });
}

}  // namespace

}  // namespace kp
