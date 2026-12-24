// fpvDROID front end: demod()'s half. See demodulator.h.
#include "demodulator.h"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <vector>

#include "carrier_track.h"
#include "channel_filter.h"
#include "discriminator.h"
#include "even_fir.h"
#include "half.h"
#include "history.h"
#include "lanes.h"
#include "log.h"
#include "unfold.h"

namespace kp {

namespace {
// A chunk's samples: in 32-bit floats, and the DC to take off them; or in 16-bit ones, which come without it.
struct FloatSamples {
  const cf *x;
  cf dc;
};
using HalfSamples = IqAt<uint16_t>;

// N::kN samples of a chunk from sample i on, I and Q; and one in 32-bit floats.
template <class N> struct Singles {
  typename N::V r, q;
};
template <class N> KP_LANE_FN inline Singles<N> singles(FloatSamples in, int i) {
  const float *p = reinterpret_cast<const float *>(in.x + i);
  const typename N::V a = N::from_floats(p), b = N::from_floats(p + N::kN);
  return {N::evens(a, b) - N::all(in.dc.real()), N::odds(a, b) - N::all(in.dc.imag())};
}
cf single(FloatSamples in, int i) { return in.x[i] - in.dc; }
#if defined(__aarch64__)
template <class N> KP_LANE_FN inline Singles<N> singles(HalfSamples in, int i) {
  return {N::load(in.r + i), N::load(in.q + i)};
}
cf single(HalfSamples in, int i) { return {half::to32(in.r[i]), half::to32(in.q[i])}; }
#endif

constexpr int kTab = 4096;  // the mixer's table's entries, and a chunk's samples at the most
// The halfband's taps: so many, those at its even places as here; at the odd ones they are 0, but for the middle's
// 0.5. Fitted (Lawson's method) for the least there is of 13 to 20 MHz, which folds onto the signal: -54 dB. Up to
// 7 MHz it is flat to 0.02 dB.
constexpr int kHb = 19;
constexpr float kHbEven[kHb / 2 + 1] = {0.0049797f, -0.0153659f, 0.0378224f,  -0.0885354f, 0.3120722f,
                                        0.3120722f, -0.0885354f, 0.0378224f,  -0.0153659f, 0.0049797f};

// Any stream but a folded one: chunk by chunk of up to kTab samples through its stages, in N's arithmetic.
template <class N> class Stages final : public Demodulator {
  using T = typename N::T;
  using V = typename N::V;
  static constexpr int kN = N::kN;

public:
  Stages(double fs_in, double shift_hz, double full_scale, ChannelFilter *chan)
      : _fs_in(fs_in), _shift(shift_hz), _scale(kFullScale / full_scale), _decimate(fs_in > kDecoderFs),
        _k(static_cast<float>(kDecoderFs / (2 * M_PI) / 1e6)), _chan(chan), _track(kDecoderFs) {
    const int outputs = _decimate ? kTab / 2 : kTab;
    for (int t = 0; t <= kHb / 2; t++) _h[t] = N::from(kHbEven[t]);
    if (_decimate)
      for (auto &places : _x)
        for (auto &v : places) v = WithHistory<T, kFront>(outputs + kPass);
    for (auto &v : _y) v = WithHistory<T, kBefore>(outputs + kPast);
    if (chan)
      for (auto &v : _f) v = WithHistory<T, CarrierTrack<N>::kKept>(outputs + kPast);
    tune();
  }

  void demod(const IqSamples &x, Demodulated &out, const StreamCut &cut, SignalLines lines) override {
    assert(!x.half || N::kHalf);  // (takes_halves())
    begin(x.n, out, cut, lines);
    size_t done = 0;  // outputs so far
    for (size_t from = 0; from < x.n; from += kTab) {
      const int m = static_cast<int>(std::min<size_t>(x.n - from, kTab));
      const int n = chunk(x, from, m, out.d.data() + done);
      mark(done, n, out);
      done += static_cast<size_t>(n);
    }
  }

  bool takes_halves() const override { return N::kHalf; }
  size_t outputs(size_t n) const override { return _decimate ? (n + 1) / 2 : n; }
  // At 40 MS/s output j's halfband window is the input's 2j - 18 to 2j (from where the stream's first window began, 0 or
  // 1): a sample reaches from its own half place to kHb / 2 outputs after it. The channel filter's window is the
  // kFirHistory outputs before each and the output itself, the discriminator's the one before, and what follows a weak
  // signal's carrier between the two has a reach of its own (kTrackReach).
  Demodulated::Stretch reached(size_t from, size_t to) const override {
    const size_t k = _decimate ? 2 : 1;
    return {from / k, (to + k - 1) / k + (_decimate ? kHb / 2 : 0) + (_chan ? kFirHistory : 0) + 1 +
                          (_chan ? kTrackReach : 0)};
  }
  double late_s() const override { return 0; }

private:
  // The mixer brings the samples to a size of its own (in its table): the ADC's full scale (2048 on I and on Q) to this.
  // In 16-bit floats that is 64 times smaller, so that the products of two of them, and nine of those added up
  // (carrier_lines.cpp), are 16-bit floats as well: a product of a carrier at full scale is 2048, and of one half an ADC
  // step large still 2^-14, the smallest a 16-bit float holds with all its bits. (A power of two: no bit of a sample
  // changes, nor in 32-bit floats, where the ADC's counts are left as they are.)
  static constexpr double kFullScale = N::kHalf ? 32 : 2048;
  // Vectors of outputs side by side in the halfband's pass, and so how far past a chunk it writes
  static constexpr int kVectors = 3, kPass = kVectors * kN;
  // Samples kept in front of a chunk, in whole vectors, so that a chunk's own lie on 16-byte boundaries (a Cortex-A75
  // takes twice as long over a store that is not on 8): ahead of the halfband what its windows reach back, behind it
  // what is read of the stream as it is, late by half the channel filter's length and by what follows the carrier
  static constexpr int kFront = 16, kLate = kFirHistory / 2;
  static constexpr int kBefore = 80, kPast = CarrierTrack<N>::kOver;  // (and kPast after it, whatever they are)
  static_assert(kFront >= kHb / 2 && kBefore >= kLate + std::max(CarrierTrack<N>::kKept, kTrackDelay + kN));
  static_assert(kTab <= CarrierTrack<N>::kMost);

  // The mixer brings the carrier to 0, or the channel filter's middle while that is in: the nearest frequency that turns
  // a whole number of times in its table (at 40 MS/s they are 9.8 kHz apart), so that the table goes round for good and
  // is all a sample is turned by. How far over the carrier that is goes back onto the discriminator's output (_zero_mhz).
  void tune() {
    const double hz = _shift + (_chan ? _chan->centre() : 0.f) * 1e6, turns = std::round(hz / _fs_in * kTab);
    _zero_mhz = static_cast<float>((turns / kTab * _fs_in - _shift) / 1e6);
    const int places = _decimate ? 2 : 1, n = kTab / places;
    for (int o = 0; o < places; o++) {
      for (auto &v : _table[o]) v.resize(static_cast<size_t>(2 * n));
      for (int p = 0; p < n; p++) {
        const double a = -2 * M_PI * std::remainder(turns * (places * p + o), kTab) / kTab;
        const std::complex<double> v = std::polar(o ? 0.5 * _scale : _scale, a);
        _table[o][0][p] = _table[o][0][p + n] = N::from(v.real());
        _table[o][1][p] = _table[o][1][p + n] = N::from(v.imag());
      }
    }
    if (_chan) {
      _fir.set(_chan->taps());
      _track.tuned((turns - _turns) * places / kTab, _chan->taps());
    }
    _turns = turns;
  }

  // A demod() of n samples begins. The channel filter is as decode() last wanted it: its middle goes to 0 (tune).
  // The output is sized once, and not emptied first: a vector that comes in this long, as the radio's blocks do (their
  // buffers go round, analog_queue.h), is then not filled with zeros ahead of the discriminator's own writes. (Grown
  // chunk by chunk from nothing, it would be 16 KiB of zeros a bank.)
  void begin(size_t n, Demodulated &out, const StreamCut &cut, SignalLines lines) {
    if (_chan && _chan->retune()) tune();
    // One output a sample, or at 40 MS/s one for each at an even place of the mixer's table
    const size_t made = _decimate ? (n + 1 - static_cast<size_t>(_at % 2)) / 2 : n;
    out.d.resize(made);
    out.noisy.clear();
    out.holes.clear();
    out.cut = cut;
    out.t_end = 0;
    _follow = _chan && _chan->in() ? lines : SignalLines{};
    if (_follow.period > 0) {
      out.noisy.assign((made + Demodulated::kMark - 1) / Demodulated::kMark, 0);
      _track.lost(cut.lost, _follow.period);
    } else {
      _track.stop();
    }
  }

  // The marks of the n outputs from `at` on, by the one in the middle of each kMark.
  void mark(size_t at, int n, Demodulated &out) const {
    constexpr size_t kMark = Demodulated::kMark;
    if (_follow.period <= 0) return;
    const uint8_t *noisy = _track.noisy();
    const size_t end = at + static_cast<size_t>(n);
    for (size_t m = at / kMark; m < out.noisy.size() && m * kMark + kMark / 2 < end; m++)
      if (const size_t i = m * kMark + kMark / 2; i >= at) out.noisy[m] = noisy[i - at];
  }

  // The m samples of x from `from` on, into out; the DC line off them where it is still in. Returns how many outputs.
  int chunk(const IqSamples &x, size_t from, int m, float *out) {
    if constexpr (N::kHalf)
      if (x.half) return chunk(HalfSamples{x.halves.r + from, x.halves.q + from}, m, out);
    const cf *in = x.iq + from;
    if (!x.dc) return chunk(FloatSamples{in, {}}, m, out);
    float r = 0, q = 0;
    for (int i = 0; i < m; i++) {
      r += in[i].real();
      q += in[i].imag();
    }
    _dc.take(cf(r, q), static_cast<size_t>(m));
    return chunk(FloatSamples{in, _dc.at}, m, out);
  }
  // (a function of its own: as a part of demod() the 32-bit mixer's loop is a twelfth longer, for want of registers)
  template <class In> [[gnu::noinline]] int chunk(In in, int m, float *out) {
    const int at = _at, n = _decimate ? (m + 1 - at % 2) / 2 : m;
    _at = (at + m) % kTab;
    T *r = _y[0].next(n), *q = _y[1].next(n);
    if (_decimate) halve(in, m, at, n, r, q);
    else mix(in, m, at, r, q);
    if (n > 0) detect({r, q}, n, out);
    return n;
  }

  // Sample i of a chunk through the mixer, by entry t of its table's places `o`: where a chunk starts or ends between
  // vectors
  template <class In> void mix_one(In in, int i, int o, int t, T &r, T &q) const {
    const cf v = single(in, i) * cf(N::value(_table[o][0][t]), N::value(_table[o][1][t]));
    r = N::from(v.real()), q = N::from(v.imag());
  }

  // The mixer at 20 MS/s
  template <class In> void mix(In in, int m, int at, T *r, T *q) const {
    const int whole = m - m % kN;
    const T *const c = _table[0][0].data() + at, *const s = _table[0][1].data() + at;
    N::run([=]() KP_LANE_FN {
      for (int i = 0; i < whole; i += kN) {
        const Singles<N> x = singles<N>(in, i);
        const V ci = N::load(c + i), si = N::load(s + i);
        N::store(r + i, x.r * ci - x.q * si);
        N::store(q + i, x.r * si + x.q * ci);
      }
    });
    for (int i = whole; i < m; i++) mix_one(in, i, 0, at + i, r[i], q[i]);
  }

  // The mixer at 40 MS/s, and the halfband /2: n outputs, one for each sample at an even place of the mixer's table.
  // The filter is zero at its odd places but the middle one (0.5), so the samples at the even places and those at the
  // odd ones are arrays of their own, which the mixer fills, the odd ones at half their size, which is all that is ever
  // done with them.
  template <class In> void halve(In in, int m, int at, int n, T *yr, T *yq) {
    T *const er = _x[0][0].next(n), *const eq = _x[0][1].next(n);
    T *const mr = _x[1][0].next(n), *const mq = _x[1][1].next(n);
    // the pairs of an even place and the odd one after it: the first of them is j0 samples in, at entry `first` of either
    // table
    const int j0 = at % 2, first = (at + j0) / 2, pairs = (m - j0) / 2, whole = pairs - pairs % kN;
    if (j0) mix_one(in, 0, 1, first - 1, mr[-1], mq[-1]);
    {
      const T *const ec = _table[0][0].data() + first, *const es = _table[0][1].data() + first;
      const T *const mc = _table[1][0].data() + first, *const ms = _table[1][1].data() + first;
      N::run([=]() KP_LANE_FN {
        for (int p = 0; p < whole; p += kN) {
          const Singles<N> a = singles<N>(in, j0 + 2 * p), b = singles<N>(in, j0 + 2 * p + kN);
          const V xr = N::evens(a.r, b.r), xq = N::evens(a.q, b.q), zr = N::odds(a.r, b.r), zq = N::odds(a.q, b.q);
          const V c = N::load(ec + p), s = N::load(es + p), c1 = N::load(mc + p), s1 = N::load(ms + p);
          N::store(er + p, xr * c - xq * s);
          N::store(eq + p, xr * s + xq * c);
          N::store(mr + p, zr * c1 - zq * s1);
          N::store(mq + p, zr * s1 + zq * c1);
        }
      });
    }
    for (int p = whole; p < pairs; p++) {
      mix_one(in, j0 + 2 * p, 0, first + p, er[p], eq[p]);
      mix_one(in, j0 + 2 * p + 1, 1, first + p, mr[p], mq[p]);
    }
    if ((m - j0) % 2) mix_one(in, m - 1, 0, first + pairs, er[pairs], eq[pairs]);
    halfband(er, mr, n, yr);
    halfband(eq, mq, n, yq);
  }

  // Output j's window is the kHb / 2 + 1 even places up to e[j], its middle the odd place half of that back.
  void halfband(const T *e, const T *middle, int n, T *out) const {
    constexpr int kEven = kHb / 2 + 1;
    const T *const taps = _h;
    N::run([=]() KP_LANE_FN {
      V h[(kEven + kN - 1) / kN];
      for (size_t i = 0; i < std::size(h); i++) h[i] = N::load(taps + kN * i);
      for (int j = 0; j < n; j += kPass) {
        const typename N::template Windows<kFront / kN + kVectors> w(e + j - kFront), c(middle + j - kFront);
        V a[kVectors];
        for (int v = 0; v < kVectors; v++) a[v] = c.template from<kFront - kEven / 2>(v);
        each_of<kEven>([&](auto tap) KP_LANE_FN {
          constexpr int t = decltype(tap)::value;
          for (int v = 0; v < kVectors; v++)
            a[v] += N::template splat<t % kN>(h[t / kN]) * w.template from<kFront + 1 - kEven + t>(v);
        });
        for (int v = 0; v < kVectors; v++) N::store(out + j + kN * v, a[v]);
      }
    });
  }

  // From the mixed stream at 20 MS/s to its frequency: n samples at y, with kBefore of what came before them in front.
  // With a channel filter to come in, the output is late by as much as that and what follows the carrier behind it make
  // it, whether they are in or not: so the picture does not step sideways when they come in.
  void detect(IqAt<T> y, int n, float *out) {
    const float zero_mhz = _zero_mhz;
    const auto plain = [=, this](IqAt<T> x) {
      discriminate<N>(x.r, x.q, n, _k, [=](int) KP_LANE_FN { return all4(zero_mhz); }, out);
    };
    if (!_chan) return plain(y);
    _chan->look(y.r, y.q, n);  // (now and then, the spectrum: where the carrier goes)
    const IqAt<T> late = y.back(kLate);
    if (!_chan->in()) {
      _filtered = false;
      return plain(late.back(kTrackDelay));
    }
    if (!_filtered) {  // (it comes in: before the chunk is the stream without it)
      constexpr int kKept = CarrierTrack<N>::kKept;
      std::copy_n(late.r - kKept, kKept, _f[0].anew() - kKept);
      std::copy_n(late.q - kKept, kKept, _f[1].anew() - kKept);
      _filtered = true;
    }
    T *fr = _f[0].next(n), *fq = _f[1].next(n);
    _fir.run(y.r, n, fr);
    _fir.run(y.q, n, fq);
    const IqAt<T> f = {fr, fq};
    if (_follow.period > 0) _track.demod(f, late, n, _follow, zero_mhz, out);
    else plain(f.back(kTrackDelay));
  }

  const double _fs_in, _shift;
  const double _scale;  // of the mixer's table
  const bool _decimate;
  const float _k;  // the discriminator's output, rad a sample, in MHz
  ChannelFilter *const _chan;
  // The mixer's table, I and Q of each entry: at 20 MS/s all of them, at 40 MS/s those at the even places and those at
  // the odd ones (at half their size). Twice over, for a chunk that starts anywhere in it.
  std::vector<T> _table[2][2];
  double _turns = 0;    // how often it turns
  int _at = 0;          // the next sample's place in it
  float _zero_mhz = 0;  // the frequency that it brings to 0, MHz over the carrier
  DcMean _dc;           // of one antenna's samples
  SignalLines _follow;  // for one block, those by which the carrier is followed (without a period: it is not)
  WithHistory<T, kFront> _x[2][2];  // at 40 MS/s: the mixed samples at the even and at the odd places, I and Q
  T _h[16] = {};                    // kHbEven
  WithHistory<T, kBefore> _y[2];    // the mixed stream at 20 MS/s
  WithHistory<T, CarrierTrack<N>::kKept> _f[2];  // ... through the channel filter
  bool _filtered = false;                        // that is in, and _f goes back to the chunk before
  EvenFir<N> _fir;
  CarrierTrack<N> _track;
};

// A USB 2 link's folded stream.
class Unfolding final : public Demodulator {
public:
  explicit Unfolding(double shift_hz) : _shift_mhz(static_cast<float>(shift_hz / 1e6)), _unfold(shift_hz / 1e6) {}

  // Samples lost are stood in for here: the unfolder is late, and where they were comes out some blocks on, a hole in
  // its output. After a cut nothing runs on over, it starts anew.
  void demod(const IqSamples &x, Demodulated &out, const StreamCut &cut, SignalLines) override {
    out.d.clear(), out.noisy.clear(), out.holes.clear();
    out.cut = {}, out.t_end = 0;
    const bool torn = cut.torn();
    if (torn) _unfold.restart(), out.cut = cut;
    _unfold.push(x.iq, x.n, torn ? 0 : cut.lost / Unfolder::kUp, out.d, out.holes);
    for (float &d : out.d) d -= _shift_mhz;
  }

  bool takes_halves() const override { return false; }
  size_t outputs(size_t n) const override { return n * Unfolder::kUp; }
  Demodulated::Stretch reached(size_t from, size_t to) const override { return Unfolder::reached(from, to); }
  double late_s() const override { return Unfolder::kLateS; }

private:
  const float _shift_mhz;
  Unfolder _unfold;
};
}  // namespace

std::unique_ptr<Demodulator> Demodulator::make(double fs_in, double shift_hz, double full_scale, bool half,
                                               ChannelFilter *chan) {
  if (fs_in == Unfolder::kFs) {
    KP_LOGI("video: the front end unfolds a USB 2 link's stream");
    return std::make_unique<Unfolding>(shift_hz);
  }
  half = half && half::cpu_has_fp16();
  KP_LOGI("video: the front end in %s floats", half ? "16-bit" : "32-bit");
#if defined(__aarch64__)
  if (half) return std::make_unique<Stages<Lanes16>>(fs_in, shift_hz, full_scale, chan);
#endif
  return std::make_unique<Stages<Lanes32>>(fs_in, shift_hz, full_scale, chan);
}

}  // namespace kp
