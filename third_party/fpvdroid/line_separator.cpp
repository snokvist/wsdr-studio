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
#include <cstring>

#include "colour_cells.h"
#include "frame_comb.h"
#include "lanes.h"
#include "noise_filter.h"
#include "pixels.h"

namespace kp {

namespace {

// Two doubles at a time, and two 64-bit integers (onto_grid).
typedef double v2d __attribute__((vector_size(16)));
typedef int64_t v2l __attribute__((vector_size(16)));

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

// An odd-length low-pass of such taps, in N's arithmetic.
template <typename N> void lowpass(typename N::T *h, int taps, double fc, double beta = 5.0) {
  double v[64];
  float f[64];
  for (int i = 0; i < taps; i++) v[i] = tap(i - taps / 2, taps / 2, fc, beta);
  normalised(v, f, taps);
  for (int i = 0; i < taps; i++) h[i] = N::from(f[i]);
}

// A row of w pixels: px(x) gives pixels x .. x + kN - 1 (for the last ones it may read past the row's end, by less than
// a vector, which are not stored).
template <typename N, typename F> inline void fill_row(uint32_t *row, int w, F px) {
  const int whole = w & ~(N::kN - 1);
  N::each(whole, px, [=](int x, const typename N::Px &p) KP_LANE_FN { N::store_px(row + x, p); });
  if (whole == w) return;
  uint32_t last[N::kN];
  uint32_t *to = last;
  N::run([=]() KP_LANE_FN { N::store_px(to, px(whole)); });
  std::memcpy(row + whole, last, static_cast<size_t>(w - whole) * sizeof(uint32_t));
}

// The separator in N's arithmetic (Lanes32, Lanes16).
template <typename N> class Separator final : public LineSeparator {
  using T = typename N::T;
  using V = typename N::V;
  static constexpr int kN = N::kN;

public:
  Separator(double fs, int width, const FilterColour &filter)
      : _fs(fs), _w(width), _n((kPre + width + kPost + 7) & ~7), _filter(filter) {}
  void set_std(const VideoStd &s) override;
  void sync_snr(float snr) override { set_luma_mhz(roll_off(snr)); }
  void forget() override;
  int lag() const override { return _lag; }
  std::optional<Burst> take(const SampleRings &R, double ls, Place at, float sign, LevelPair lv) override;
  void refer(const LineColour &c) override;
  void pass(Place at) override { next(at); }
  bool draw(uint32_t *row, BlackWhite bw) override;
  void lost_row(int field, int64_t k) override {
    if (!_pal && field == _drawn.field && k == _drawn.k + 1) _drawn.k = k;
  }

private:
  // A line on the pixel grid, as take() and refer() leave it.
  struct Line {
    Place at;
    std::vector<T> s;           // the line: 0 blanking, 1 white (from s[kPad] on, its ends held either side)
    std::vector<T> qr, qi;      // its colour band at baseband: against the oscillator (take), on the burst's
                                // reference (refer)
    std::vector<T> yl;          // its brightness below the colour band
                                // (a line that is not in colour: no yl, and of qr, qi the burst alone)
    double ph0 = 0;             // the oscillator's phase at the line's first sample, rad
    float mhz = 0;              // its colour band in MHz as the signal had it, over what it is here
    float depth = 0;            // the sync depth it was taken against, MHz ...
    float sign = 1, blank = 0;  // ... the polarity, and blanking where the stream has it (sign * the level)
    // The turn from the oscillator onto the reference: (r, i) there is (r rr - i ri, r vr + i vi) here. (vr, vi) is
    // (ri, rr), and the other way round on a PAL line whose V is switched: its colour band is mirrored back with
    // the turn, so that every line's colour is kept the same way round.
    float rr = 1, ri = 0, vr = 0, vi = 1;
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
  static constexpr int kPre = 72, kPost = 24;     // margin pixels either side of the picture
  static constexpr int kTaps = 16, kPhases = 64;  // the resampler: taps a point, and points between two samples
  static constexpr int kCT = 25, kYT = 17, kLT = 15;  // taps: colour low-pass, brightness below the band, roll-off
  static constexpr int kPad = 16;  // room either side of a line for the widest of those
  static constexpr float kFull = 0.10f, kNone = 0.30f;  // brightness mismatch (of black to white): comb whole, none
  static constexpr float kNear = 0.03f;  // colour bands this near (at baseband, of black to white) are alike
  static_assert(FilterColour::kStretch <= kPost);  // (size_by_brightness: the last stretch reaches into the margin)
  // lines kept: the one that ended last, the one draw() draws lag() lines before it, the one that far before that
  static constexpr int kKept = 5;

  void set_luma_mhz(float mhz);
  Line &next(Place at);
  // The line that ended so many lines before the last one.
  const Line &back(int lines) const { return _line[(_last + kKept - lines) % kKept]; }
  // take()'s passes
  void onto_grid(Line &l, const float *ring, size_t span, double base, int64_t first);
  template <int TAPS> static void fir(const T *in, T *out, const T *h, int n);
  void colour_band(Line &l, int x0, int x1);
  void bands(Line &l);
  Burst burst_of(const Line &l) const;
  // draw()'s passes
  void grey(uint32_t *row, const Line &l, BlackWhite bw);
  void separate(const Line *up, const Line &mid, const Line *dn);
  void mean_with_above(bool there);
  void size_by_brightness(const Line &l);
  const T *rolled_off();
  void paint(uint32_t *row, const T *y, float k_uv, BlackWhite bw);

  double _fs;
  int _w, _n;  // the picture's pixels, and a line's with its margins (a multiple of 8)
  const FilterColour &_filter;
  bool _pal = false;
  int _lag = 1;  // rows between a line and each of the two it is combed with
  double _a0 = 0, _step = 1, _wsc = 0;  // picture start after the line's (samples; less kLateUs), samples a pixel,
                                        // rad a sample
  int _b0 = 0, _b1 = 0;                 // the burst, pixels [_b0, _b1) of a line
  float _kept = 1;                      // how much of the subcarrier the resampler keeps (burst_of, refer)
  std::vector<std::array<T, kTaps>> _h;  // the resampler's taps for each of kPhases + 1 points
  std::vector<T> _ec, _es;              // the subcarrier along a line: cos, sin of _wsc * _step * x
  T _hc[kCT] = {}, _hy[kYT] = {}, _hl[kLT] = {}, _h3[kLT] = {};
  bool _roll = false;    // the brightness is rolled off ...
  float _roll_mhz = 0;   // ... from here
  Line _line[kKept];     // the lines kept ...
  int _last = 0;         // ... the one that ended last, and the others before it in turn (back)
  // A line's colour band and low brightness are made whole only if it is in colour (take, bands). Whether the line
  // refer() had last was: take() takes the next to be so too, and refer() makes them whole after all where it was
  // not and the line is.
  bool _was_col = false;
  std::vector<float> _in;                 // take(): the ring's stretch where it wraps ...
  std::vector<T> _in16, _mr, _mi;         // ... in 16-bit floats (onto_grid: Lanes16 only), and the mix
  std::vector<T> _y, _u, _v;              // draw(): the row ...
  std::vector<T> _yr;                     // ... its brightness rolled off (rolled_off)
  std::vector<T> _pu, _pv;                // ... PAL: the row above's colour (mean_with_above)
  // The row drawn last, for what runs on from it into the row below: where it is, whether it was in colour (PAL's
  // mean), whether that colour was drawn calm, and whether its noise was filtered.
  struct Drawn {
    int field = -1;
    int64_t k = -1;
    bool col = false, calm = false, filtered = false;
  };
  Drawn _drawn;
  FrameComb<N> _frame_comb;  // NTSC: refer()
  NoiseFilter<N> _noise_filter;
  ColourCells<N> _cells;
};

}  // namespace

std::unique_ptr<LineSeparator> LineSeparator::make(double fs, int width, const FilterColour &filter,
                                                   [[maybe_unused]] bool half) {
#if defined(__aarch64__)
  if (half) return std::make_unique<Separator<Lanes16>>(fs, width, filter);
#endif
  return std::make_unique<Separator<Lanes32>>(fs, width, filter);
}

namespace {

template <typename N> void Separator<N>::set_std(const VideoStd &s) {
  const double us = _fs * 1e-6;
  _pal = &s == &kPal;
  _lag = _pal ? 2 : 1;
  _a0 = (s.window.start_us - kLateUs) * us;
  _step = s.window.width_us * us / _w;
  _wsc = 2 * M_PI * s.fsc / _fs;
  const double fg = _fs / _step;  // the grid's rate
  // the burst (5.3 to 7.8 us after the sync's edge), less what the colour low-pass takes to settle at its ends
  _b0 = kPre + static_cast<int>(std::lround((5.8 + kLateUs - s.window.start_us) / s.window.width_us * _w));
  _b1 = kPre + static_cast<int>(std::lround((7.4 + kLateUs - s.window.start_us) / s.window.width_us * _w));
  // The resampler: a low-pass with its edge at kEdgeMhz (the grid's Nyquist is 6.8: what lies above would fold back
  // into the picture, and an FM signal's noise is strongest there), for each of kPhases + 1 points between two
  // samples. And how much of the subcarrier it keeps, the mean over those points (flat across them): 0.92 of PAL's,
  // its edge not far above; 0.997 of NTSC's.
  const double fc = kEdgeMhz * 1e6 / _fs, half = kTaps / 2;
  _h.resize(kPhases + 1);
  double kept = 0;
  for (int ph = 0; ph <= kPhases; ph++) {
    double v[kTaps];
    for (int t = 0; t < kTaps; t++) v[t] = tap(t - (half - 1) - static_cast<double>(ph) / kPhases, half, fc, 6.0);
    float h[kTaps];
    normalised(v, h, kTaps);
    kept += gain_at(h, kTaps, _wsc);
    for (int t = 0; t < kTaps; t++) _h[ph][t] = N::from(h[t]);
  }
  _kept = static_cast<float>(kept / (kPhases + 1));
  _ec.resize(_n);
  _es.resize(_n);
  for (int x = 0; x < _n; x++) {
    const double a = _wsc * _step * x;
    _ec[x] = N::from(std::cos(a));
    _es[x] = N::from(std::sin(a));
  }
  lowpass<N>(_hc, kCT, 1.3e6 / fg);  // colour: the U / V bandwidth
  lowpass<N>(_hy, kYT, 1.0e6 / fg);  // brightness below the colour band, line against line
  lowpass<N>(_h3, kLT, 3.0e6 / fg);  // a line without colour: the notch chain's 3 MHz
  const size_t padded = static_cast<size_t>(_n + 2 * kPad);
  for (auto *a : {&_yr, &_mr, &_mi, &_y}) a->assign(padded, 0);
  for (auto *a : {&_u, &_v, &_pu, &_pv}) a->assign(_n, 0);
  _in.assign(static_cast<size_t>(_n * _step) + 4 * kTaps, 0.f);
  _noise_filter.set_std(_n, static_cast<float>(s.fsc * 1e-6));
  _cells.set_width(_w);
  _frame_comb.set(_pal ? 0 : s.window.lines, _w);
  for (Line &l : _line) {
    l.s.assign(padded, 0);
    for (auto *a : {&l.qr, &l.qi, &l.yl}) a->assign(_n, 0);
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
  if (_roll) lowpass<N>(_hl, kLT, mhz * 1e6 / (_fs / _step));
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
std::optional<Burst> Separator<N>::take(const SampleRings &R, double ls, Place at, float sign, LevelPair lv) {
  Line &l = next(at);
  // (The levels are the signal's the right way up, sync_levels.h. In the stream an upside-down signal's blanking,
  // its sync at the high-frequency end, is at minus the level: taken against the level itself its picture came out
  // darker by twice that, most of it black.)
  l.depth = lv.blank - lv.tip;
  l.mhz = 2.5f * l.depth / _kept;
  l.sign = sign;
  l.blank = sign * lv.blank;
  const int n = _n;
  const double base = ls + _a0 - kPre * _step;  // the line's first sample
  const int64_t first = static_cast<int64_t>(std::floor(base)) - (kTaps / 2 - 1);
  const int64_t last = static_cast<int64_t>(std::floor(base + (n - 1) * _step)) + kTaps / 2 + 1;
  if (first < 0 || !R.has(first, last) || l.depth <= 0) return std::nullopt;
  // the ring's stretch in one piece: as it lies in the ring, or a copy of it where it runs over the ring's end
  const size_t span = static_cast<size_t>(last - first + 1), from = static_cast<size_t>(first) & SampleRings::mask;
  const float *in = R.luma.data() + from;
  if (from + span > SampleRings::kSize) {
    if (_in.size() < span) _in.resize(span);
    R.read(first, _in.data(), span);
    in = _in.data();
  }
  onto_grid(l, in, span, base, first);
  // Whole, the colour band and the brightness below it are for the comb, which a line that is drawn grey never
  // comes to: of such a line only the burst is read. Whether a line is in colour the burst lock says once it has
  // that burst (refer). So a line after one in colour gets them whole here, and a line after one that was not gets
  // its colour band over the burst and no more (and of the mix what the low-pass reaches from there): refer()
  // makes the rest for the few of those that are in colour after all. (A grey picture then takes a fifth less of
  // the decoder's time, measured on an LG G7.)
  if (_was_col) bands(l);
  else colour_band(l, std::max(_b0, 0) & ~(kN - 1), std::min((_b1 + kN - 1) & ~(kN - 1), n));
  l.ph0 = std::remainder(_wsc * base, 2 * M_PI);
  l.have = true;
  return burst_of(l);
}

// out[x] = sum of h[t] in[x + t - TAPS / 2], x in [0, n), n a multiple of kN: in has TAPS / 2 entries before in[0]
// and after in[n - 1]. h is the same from either end, so each pair of taps is one product.
template <typename N> template <int TAPS> void Separator<N>::fir(const T *in, T *out, const T *h, int n) {
  constexpr int k = TAPS / 2;
  // One or more vectors of outputs from x on: the second's entries are the first's, a vector further on, so side by
  // side all but one vector of them are read once for both.
  const auto pass = [=]<int VECTORS>(const V *hv, int x) KP_LANE_FN {
    V a[VECTORS];
    for (int g = 0; g < VECTORS; g++) a[g] = hv[k] * N::load(in + x + kN * g);
    for (int t = 0; t < k; t++)
      for (int g = 0; g < VECTORS; g++)
        a[g] += hv[t] * (N::load(in + x + kN * g - k + t) + N::load(in + x + kN * g + k - t));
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

// The line's colour band at baseband, pixels [x0, x1) of it (multiples of kN): the line against the subcarrier, over
// what the low-pass reaches from there, low-passed. The rows' ends are held for the low-pass (an end the stretch does
// not reach holds what it had, which a low-pass kept to the stretch does not come to).
template <typename N> void Separator<N>::colour_band(Line &l, int x0, int x1) {
  constexpr int reach = (kCT / 2 + kN - 1) & ~(kN - 1);
  const int from = std::max(x0 - reach, 0), to = std::min(x1 + reach, _n);
  const T *s = l.s.data() + kPad + from, *ec = _ec.data() + from, *es = _es.data() + from;
  T *mr = _mr.data() + kPad, *mi = _mi.data() + kPad, *r = mr + from, *i = mi + from;
  N::each(
      to - from,
      [=](int x) KP_LANE_FN {
        const V sv = N::load(s + x);
        return std::array<V, 2>{sv * N::load(ec + x), -sv * N::load(es + x)};
      },
      [=](int x, const std::array<V, 2> &m) KP_LANE_FN {
        N::store(r + x, m[0]);
        N::store(i + x, m[1]);
      });
  hold_ends(mr, _n, kPad);
  hold_ends(mi, _n, kPad);
  fir<kCT>(mr + x0, l.qr.data() + x0, _hc, x1 - x0);
  fir<kCT>(mi + x0, l.qi.data() + x0, _hc, x1 - x0);
}

// The line's colour band at baseband, whole, and its brightness below the colour band.
template <typename N> void Separator<N>::bands(Line &l) {
  colour_band(l, 0, _n);
  fir<kYT>(l.s.data() + kPad, l.yl.data(), _hy, _n);
}

// The stream's samples at `ring` (span of them, from its sample `first` on) onto the pixel grid, 0 at blanking and 1
// at white: each pixel kTaps of the stream's samples round it, by the weights for where between two samples it falls.
// The row's ends are held, for the filters that read it in place (bands, grey).
template <typename N>
void Separator<N>::onto_grid(Line &l, const float *ring, [[maybe_unused]] size_t span, double base, int64_t first) {
  const float kn = l.sign / (2.5f * l.depth), off = l.blank;
  // The samples are put against the levels as pixels in 32-bit floats, and in 16-bit ones on their way into those: a
  // 16-bit float then keeps a quarter of an 8-bit level at white, and finer the darker.
  const T *in;
  if constexpr (N::kHalf) {
    _in16.resize(std::max(_in16.size(), span));
    T *to = _in16.data();
    for (size_t i = 0; i < span; i++) to[i] = N::from((ring[i] - off) * kn);
    in = to;
  } else {
    in = ring;
  }
  T *s = l.s.data() + kPad;
  const std::array<T, kTaps> *tab = _h.data();
  const int n = _n;
  // Where two pixels (x: their numbers) are in the stream: the entry of `in` each one's taps begin at, and which
  // of the kPhases + 1 sets of taps is for where between two samples it falls. (off0: the stream sample that is
  // in[0], and the taps before a point.)
  const v2d basev = {base, base}, stepv = {_step, _step};
  const v2l off0 = {first + (kTaps / 2 - 1), first + (kTaps / 2 - 1)};
  struct Places {
    v2l i, ph;
  };
  const auto places = [=](v2d x) KP_LANE_FN {
    const v2d p = basev + x * stepv;
    const v2l i0 = __builtin_convertvector(p, v2l);
    const v2d between = p - __builtin_convertvector(i0, v2d);
    return Places{i0 - off0, __builtin_convertvector(between * static_cast<double>(kPhases) + 0.5, v2l)};
  };
  // a pixel's kTaps products, added up to a vector of sums
  const auto point = [=](int64_t i, int64_t ph) KP_LANE_FN {
    const T *h = tab[ph].data(), *x = in + i;
    V sum = N::load(h) * N::load(x);
    for (int t = kN; t < kTaps; t += kN) sum += N::load(h + t) * N::load(x + t);
    return sum;
  };
  // Eight pixels a pass, x .. x + 7 as four pairs (xa .. xd), each one's sums then added up side by side (N::sums).
  // (One pixel a pass, its place worked out by itself and its sums added one after the other, was 33 instructions a
  // pixel on arm64 where this is 22, and an eighth of the decoder's time on an LG G7. Four a pass are 21 and take 2 %
  // more of the decoder's time than eight: a pixel's steps hang on one another from its place to its sum, and the
  // phone's core gets through eight such chains side by side sooner than through four and then four.)
  N::run([=]() KP_LANE_FN {
    v2d xa = {0, 1}, xb = {2, 3}, xc = {4, 5}, xd = {6, 7};
    for (int x = 0; x < n; x += 8, xa += 8.0, xb += 8.0, xc += 8.0, xd += 8.0) {
      const Places a = places(xa), b = places(xb), c = places(xc), d = places(xd);
      const V p[8] = {point(a.i[0], a.ph[0]), point(a.i[1], a.ph[1]), point(b.i[0], b.ph[0]), point(b.i[1], b.ph[1]),
                      point(c.i[0], c.ph[0]), point(c.i[1], c.ph[1]), point(d.i[0], d.ph[0]), point(d.i[1], d.ph[1])};
      for (int o = 0; o < 8; o += kN) {
        if constexpr (N::kHalf) N::store(s + x + o, N::sums(p + o));
        else N::store(s + x + o, (N::sums(p + o) - N::all(off)) * N::all(kn));
      }
    }
  });
  hold_ends(s, n, kPad);
}

// The line's burst as the burst lock takes it: against an oscillator whose phase is 0 at sample 0 of the stream
// (the line's own starts at ph0), in MHz, at its size in the signal (Burst): the resampler kept _kept of it.
template <typename N> Burst Separator<N>::burst_of(const Line &l) const {
  float br = 0, bi = 0;
  const T *qr = l.qr.data(), *qi = l.qi.data();
  for (int x = _b0; x < _b1; x++) br += N::value(qr[x]), bi += N::value(qi[x]);
  const float cnt = static_cast<float>(_b1 - _b0);
  br /= cnt, bi /= cnt;
  float var = 0;
  for (int x = _b0; x < _b1; x++) {
    const float r = N::value(qr[x]) - br, i = N::value(qi[x]) - bi;
    var += r * r + i * i;
  }
  const float c = static_cast<float>(std::cos(l.ph0)), sn = static_cast<float>(std::sin(l.ph0));
  const float mhz = l.mhz;
  return Burst{std::complex<float>(br * c + bi * sn, bi * c - br * sn) * mhz, var / cnt * mhz * mhz};
}

template <typename N> void Separator<N>::refer(const LineColour &c) {
  Line &l = _line[_last];
  l.col = c.on && l.have;
  l.calm = c.calm.share > 0;
  l.noise = {c.noise.filter, c.noise.power / (l.mhz * l.mhz)};
  const double a = -(l.ph0 + c.phase);
  l.rr = static_cast<float>(std::cos(a));
  l.ri = static_cast<float>(std::sin(a));
  l.vr = c.v_switched ? -l.ri : l.ri;  // (a line whose V is switched is mirrored back with the turn: Line)
  l.vi = c.v_switched ? -l.rr : l.rr;
  // (the burst's size is the signal's, in MHz; the line is in black to white, and its colour, as the burst was, is
  // what the resampler kept)
  l.k_uv = 0.215f * 2.5f * l.depth / std::max(_kept * c.size, 1e-6f);
  const bool whole = _was_col;  // (as take() found it for this line)
  _was_col = l.col;
  if (!l.col) return;
  if (!whole) bands(l);  // (take() made the burst alone)
  const V rr = N::all(l.rr), ri = N::all(l.ri), vr = N::all(l.vr), vi = N::all(l.vi);
  T *qr = l.qr.data(), *qi = l.qi.data();
  N::each(
      _n,
      [=](int x) KP_LANE_FN {
        const V r = N::load(qr + x), i = N::load(qi + x);
        return std::array<V, 2>{r * rr - i * ri, r * vr + i * vi};
      },
      [=](int x, const std::array<V, 2> &q) KP_LANE_FN {
        N::store(qr + x, q[0]);
        N::store(qi + x, q[1]);
      });
  if (!_pal) _frame_comb.line(l.at.field, static_cast<int>(l.at.k), qr + kPre, qi + kPre, l.noise.power);
}

template <typename N> bool Separator<N>::draw(uint32_t *row, BlackWhite bw) {
  const Line &cur = back(0), &mid = back(_lag), &up = back(2 * _lag);
  if (mid.at.field != cur.at.field || mid.at.k != cur.at.k - _lag) return false;
  // (what runs on from the row above, if that is the row drawn last: PAL's mean if it was in colour too, calm
  // colour if its colour was calm too, the noise filter if it was filtered too, and for its colour if that was not
  // drawn calm instead)
  const bool calm = mid.col && mid.calm, filter = mid.col && mid.noise.filter > 0;
  const bool below = mid.at.field == _drawn.field && mid.at.k == _drawn.k + 1;
  const bool above_col = below && mid.col && _drawn.col, runs_on = below && calm && _drawn.calm;
  const bool filter_on = below && _drawn.filtered, colour_on = filter_on && !_drawn.calm;
  _drawn = {mid.at.field, mid.at.k, mid.col, calm, filter};
  if (!mid.have) {
    std::fill(row, row + _w, 0xff000000u);
  } else if (!mid.col) {
    grey(row, mid, bw);
  } else {
    // A line to comb with: in colour as this one is, in row k of its field, on the same side of any jump in the
    // stream. (One whose own burst was off still counts: the reference is the lock's, smoothed over lines.)
    const auto beside = [&](const Line &x, int64_t k) {
      return x.col && x.at.field == mid.at.field && x.at.k == k && x.at.epoch == mid.at.epoch ? &x : nullptr;
    };
    separate(beside(up, mid.at.k - _lag), mid, beside(cur, mid.at.k + _lag));
    if (_pal) mean_with_above(above_col);
    // (One or the other. With the noise filter's pass ahead of the cells a weak signal's colours were a tenth of a level
    // nearer to the scene's, of 8 to 9, and a little noisier, for 4 to 6 % more of the decoder's time on a PC.)
    if (calm)
      _cells.smooth(_u.data() + kPre, _v.data() + kPre, mid.k_uv, mid.noise.power, mid.at.nth, mid.at.k, runs_on);
    else if (filter)
      _noise_filter.colour(_u.data(), _v.data(), mid.yl.data(), mid.noise, colour_on);
    if (_filter.on()) size_by_brightness(mid);
    const T *y = rolled_off();
    const float edge = _roll ? _roll_mhz : kEdgeMhz;
    if (filter) y = _noise_filter.brightness(y, mid.yl.data(), mid.noise, edge, filter_on);
    paint(row, y, mid.k_uv, bw);
  }
  return true;
}

// A line without colour: through 3 MHz, grey.
template <typename N> void Separator<N>::grey(uint32_t *row, const Line &l, BlackWhite bw) {
  T *y = _y.data() + kPad;
  fir<kLT>(l.s.data() + kPad, y, _h3, _n);
  const T *yp = y + kPre;
  const V b = N::all(bw.black), g = N::all(bw.gain() * N::kFull);
  fill_row<N>(row, _w, [=](int x) KP_LANE_FN { return N::grey((N::load(yp + x) - b) * g); });
}

// The 3-line comb: mid with up and dn where they are given (the lines lag() rows above and below it). Its brightness
// into _y, and its colour, on the reference, into _u and _v.
template <typename N> void Separator<N>::separate(const Line *up, const Line &mid, const Line *dn) {
  const T *s = mid.s.data() + kPad, *qr = mid.qr.data(), *qi = mid.qi.data(), *yl = mid.yl.data();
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
  const V rr = N::all(2 * mid.rr), ri = N::all(2 * mid.ri), vr = N::all(2 * mid.vr), vi = N::all(2 * mid.vi);
  const T *ec = _ec.data(), *es = _es.data();
  T *y = _y.data() + kPad, *u = _u.data(), *v = _v.data();
  const bool calm = mid.calm;
  // a vector of pixels from x on: their brightness, and their colour on the reference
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
    // brightness: the line less that colour put back on the subcarrier (turned off the reference again first)
    const V ar = hi * vr + hr * rr, ai = hi * vi - hr * ri;
    const V yv = N::load(s + x) - ar * N::load(ec + x) + ai * N::load(es + x);
    // colour, faded where neither neighbour matches (a calm line's is not: it is smoothed, _cells)
    const V g = calm ? one : m;
    return std::array<V, 3>{yv, hr * g, hi * g};
  };
  N::each(_n, comb, [=](int x, const std::array<V, 3> &p) KP_LANE_FN {
    N::store(y + x, p[0]);
    N::store(u + x, p[1]);
    N::store(v + x, p[2]);
  });
}

// PAL: the colour drawn (_u, _v) is the mean of this line's and the line above's. V is switched on one of the two,
// so an error of hue turns their colours opposite ways and falls out of the mean (a little saturation with it).
// there: the line above is at hand (the row drawn last, in colour); else this line's colour is drawn as it is.
template <typename N> void Separator<N>::mean_with_above(bool there) {
  T *u = _u.data(), *v = _v.data(), *pu = _pu.data(), *pv = _pv.data();
  const V share = N::all(there ? 0.5f : 0.f);
  N::each(
      _n,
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
  constexpr int kStretch = FilterColour::kStretch;
  const float white = 2.5f * l.depth * l.sign, blank = l.blank;
  const float k = 1 / _filter.gain(blank);
  const T *yl = l.yl.data() + kPre;
  T *u = _u.data() + kPre, *v = _v.data() + kPre;
  const FilterColour *filter = &_filter;
  const int w = _w;
  N::run([=]() KP_LANE_FN {
    for (int x = 0; x < w; x += kStretch) {
      v4f sum = N::load_wide(yl + x);
      for (int i = 4; i < kStretch; i += 4) sum += N::load_wide(yl + x + i);
      const float y = ((sum[0] + sum[1]) + (sum[2] + sum[3])) * (1.f / kStretch);
      const V size = N::all(k * filter->gain(blank + y * white));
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
  hold_ends(y, _n, kPad);
  fir<kLT>(y, _yr.data(), _hl, _n);
  return _yr.data();
}

// The picture's pixels: brightness y by the picture's black and white points, and the colour in _u and _v by k_uv.
template <typename N> void Separator<N>::paint(uint32_t *row, const T *y, float k_uv, BlackWhite bw) {
  const V k = N::all(-std::min(k_uv, N::kMost) * N::kFull), b = N::all(bw.black), g = N::all(bw.gain() * N::kFull);
  const V rv = N::all(kRv), gu = N::all(kGu), gv = N::all(kGv), bu = N::all(kBu);
  const T *yp = y + kPre, *up = _u.data() + kPre, *vp = _v.data() + kPre;
  fill_row<N>(row, _w, [=](int x) KP_LANE_FN {
    const V l = (N::load(yp + x) - b) * g, u = N::load(up + x) * k, v = N::load(vp + x) * k;
    return N::rgb(l + rv * v, l - gu * u - gv * v, l + bu * u);
  });
}

}  // namespace

}  // namespace kp
