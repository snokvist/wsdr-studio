// From Play RX (github.com/scerstt/PlayRX, GPL-2.0, src/radio/combine.*), where it was tuned on RTL8812BU
// adapters; namespace kp here instead of arx. Changed here: the two paths are lined up in time first, and the
// per-sample loops are plain float arithmetic.
//
// Two-antenna video: path A and path B of the 8812BU combined into one stream before FM demodulation
// (maximal-ratio combining).
//
// One chip and one clock, but the two paths need not come out of it in step, and not by the same time on every
// board. wifi-sdr FINDINGS.md ("8822B dual-path tap") has path B leading path A by ~146 ns (6 samples at 40 MS/s),
// from Wi-Fi frames on one 8812BU. On Realtek 0bda:b812 adapters receiving video it comes out near none: Play RX
// measured 0 samples at 40 MS/s and -1 at 20; fpvDROID on a Pixel 8 Pro, 0 (now and then +1) at 40 MS/s and 0 at
// 20. A time offset is a phase that grows with frequency, which the one phase per block below cannot undo: added
// as they come, the paths would cancel 3.4 MHz either side of the carrier, where the colour is. So the leading
// path is delayed by a whole number of samples first. That number is measured from the paths' own correlation at
// each lag (once at the start, then again every half second) and taken when one lag stands out clearly; a
// measurement where none does keeps the lag in use. Before the first measurement at a sample rate the paths are
// taken as they come (no delay). No figure suits every board, and a wrong one costs: starting from 146 ns on a
// 0bda:b812, the coherence of the paths fell from 0.97 to 0.75 at 40 MS/s, and a picture with little in it (a flat
// grey screen with an OSD) may never let a lag stand out. The offset belongs to the adapter, not to the signal, so
// it is measured once per sample rate and kept: reset() (a new carrier, a fallback to 20 MS/s, combining switched
// on again) starts from the one last measured at the new rate.
//
// Then, every block of kBlock samples: each path's signal and noise power (the M2M4 estimator: the FM carrier has
// a constant envelope, so  S = sqrt(2 M2^2 - M4),  N = M2 - S), and the phase of B relative to A (from their
// cross-correlation). B is turned into step with A, and each path is weighted by its amplitude / noise
// (sqrt(S) / N), so a faded or missing antenna drops out by itself and two good ones add up (~3 dB more SNR,
// and far fewer of the deep fades that make sparkles). Weights move smoothly from block to block.
//
// On a weak signal both estimates can read no signal at all for long stretches although one path carries the
// picture (m2m4.h has why). There the stream is one path alone: the one whose weak reading (WeakReading: its SNR
// with the path's own noise kurtosis in the estimate) is the higher, changed over as Select changes path, when the
// other's is kSwitch times that of the one in use. While a signal is read, the path in use is the one weighted
// the more, so that a fall-back starts from there. Falling back to A alone lost a picture that only B had (the
// recordings ant4-232836, ant3-225940); keeping the last weights stayed on the wrong path where the two take
// turns (ant3-225917, cap2-152510); using the weak reading for the weights themselves was worse still: two weak
// paths added lose to one alone, and a dead path's noise read as a little signal.
//
// Select (Diversity "Best", as kepyur has it): the cleaner path alone instead of the weighted sum, for less work.
// The same sums, but over the first kStat samples of each block only, and the stream out is one path without its
// DC, turned by one angle. It changes over at the start of a block, when the other path's SNR (each counted up to
// kSnrCap, so that two clean paths count alike and nothing changes between them) is kSwitch times the one in use;
// the angle then turns by the phase between the two paths, so the carrier's phase runs on through the change and
// the demodulator sees no step. The time offset between the paths is measured and undone as for combining, so a
// change does not move the picture in time either. A stream starts on A, and stays on it for its first kDcSamples.
#pragma once
#include <complex>
#include <cstddef>
#include <cstdint>

#include "m2m4.h"

namespace kp {

using cf = std::complex<float>;

class Combiner {
public:
  static constexpr size_t kBlock = 1024;
  static constexpr int kMaxLag = 12;  // the largest time offset between the paths looked for, in samples

  // Select: the statistics are over this many samples of each block; a change of path wants the other path's SNR
  // this many times the one in use (1.5 dB), each counted up to kSnrCap (15 dB) at most. Combining's one path alone
  // on a weak signal changes at kSwitch too, by the paths' weak readings.
  static constexpr size_t kStat = kBlock / 8;
  static constexpr double kSwitch = 1.41, kSnrCap = 30;
  // Select: each path's DC is the mean of this many of those samples (64 blocks: 1.6 ms at 40 MS/s, 26 lines of
  // video), not of one block's. Over 128 samples the carrier is far from averaging out (a picture area whose
  // frequency sits near 0 Hz is near a mean itself), and taking that out as DC takes part of the carrier with it:
  // on the tests' signal, both paths' SNR then read 16 dB where they are 27 and 21, and the choice wandered.
  static constexpr size_t kDcSamples = 64 * kStat;

  // fs: the stream's sample rate (the paths are combined without a time offset until one has been measured).
  explicit Combiner(double fs = 40e6);
  // Start afresh: a new carrier, another sample rate, or combining switched on. The time offset last measured at
  // each sample rate is kept, and the stream at fs starts from the one measured at fs (none yet: 0). An adapter's
  // offset does not change with the carrier, and a picture with little in it may not let it be measured again.
  // The Radio keeps one Combiner for the process, so this lasts through a reopen of the adapter; another adapter
  // with another offset has it replaced at its first clear measurement.
  // select: the cleaner path alone (as above) from here on, or combining (false, as a Combiner starts); without
  // it, the one in use.
  void reset(double fs, bool select);
  void reset(double fs) { reset(fs, _kept.select); }
  bool select() const { return _kept.select; }
  // The samples of the next process() do not follow on from the last one's (banks lost in between, or the stream
  // restarted): what was kept of the last ones for the delay is dropped. Everything else stays.
  void cut();
  // a: path A, replaced by the combined stream; b: path B (DSP thread only, like take_stats). Call it with a
  // bank at a time: the time offset is measured on the start of each call, and only on calls of at least
  // kBlock + 2 * kMaxLag samples.
  void process(cf *a, const cf *b, size_t n);  // in blocks of kBlock (a shorter last block is fine)
  // The two paths of a call where the caller has them in another form than laid out whole (the radio: the bank's
  // words). fetch() is asked for the samples from .. from + n of path A (0) or path B (1) as process() gets to
  // them, a block at a time and in rising order: combining, every sample of both; in select mode the first kStat
  // of each path's block and the rest of the block of the path in use alone. A few are asked for a second time (a
  // call's first sample and its last kMaxLag, a slice for the time offset's measurement).
  class Paths {
  public:
    virtual void fetch(int path, size_t from, size_t n, cf *out) = 0;

  protected:
    ~Paths() = default;
  };
  // The same stream as process(a, b, n) makes of the two paths laid out, to the bit, into out. Each block's samples
  // are fetched, combined and done with while they are in the nearest cache, and select mode leaves seven eighths
  // of the path it does not use unfetched (what that is worth on a phone: Radio::watch_from_words).
  void process(Paths &paths, cf *out, size_t n);

  struct Stats {
    float snr_a_db = -99, snr_b_db = -99, snr_c_db = -99;  // per path and combined (sum), wideband, dB
    // B's part of the combined signal-to-noise (0 = A only, 0.5 = equal, 1 = B only; where neither path reads a
    // signal, the one used alone)
    float b_share = 0;
    float a_fade = 0;       // fraction of the time A alone was below kFadeDb ...
    float rescued = 0;      // ... of which the combined stream was back above it
    float coherence = 0;    // |correlation| of A and B (1 = the same signal, 0 = no relation)
    int lag = 0;            // samples path B leads path A by, as now compensated (B delayed; negative: A is)
    // true: measured, on this signal or on an earlier one at this sample rate (reset()); false: none measured at
    // this rate yet (lag is 0)
    bool lag_measured = false;
    // select: snr_c_db is the path in use's, b_share the time on B; and
    int active = 0;          // the path in use now (0 = A, 1 = B)
    unsigned switches = 0;   // changes of path
  };
  // averages since the last call (call ~1/s)
  Stats take_stats();
  static constexpr float kFadeDb = 6;  // wideband SNR below which the picture starts to sparkle (roughly)

private:
  static constexpr int kLags = 2 * kMaxLag + 1;
  // A block's moments over the samples its statistics are taken on, each path without its DC: the 2nd and 4th of
  // A's and of B's, and the cross-correlation a * conj(b), as means.
  struct Moments {
    double m2a, m4a, m2b, m4b, cr, ci;
  };
  struct Power {
    double sa, na, sb, nb;  // each path's signal and noise
  };
  void block(cf *a, const cf *b, size_t n);  // one block, in the mode in use:
  void combine_block(cf *a, const cf *b, size_t n);
  void select_look(const cf *a, const cf *b, size_t ns);
  void select_out(cf *out, const cf *from, size_t n);
  // what the two have in common
  template <class Keep>
  static Moments moments(const float *x, const float *y, size_t n, const float *dc, Keep keep);
  Power estimate(const Moments &m, double kn);
  std::complex<double> phase() const;
  void tally(double snra, double snrb, double snrc, double share);
  void follow_on(cf a0, cf b0);
  bool slice_due(size_t n);
  void measure_lag(const cf *a, const cf *b);
  void pick_lag();
  void remember_lag();
  bool _init = false;
  float _dc[4] = {};  // each path's DC: A's real and imaginary parts, then B's
  double _m2a = 0, _m4a = 0, _m2b = 0, _m4b = 0;
  std::complex<double> _c{};
  double _noise_a = 0, _noise_b = 0;  // noise power of each path, averaged slowly
  // the weights in effect at the end of the last block (A's is real: B is the one that is turned)
  float _wa = 1, _wbr = 0, _wbi = 0;
  // combining where neither estimate reads a signal
  WeakReading _weak[2];  // each path's weak reading: A's, B's
  int _alone = 0;        // the path used alone (0 = A, 1 = B); while a signal is read, the one weighted the more
  // time offset between the paths
  double _fs;
  int _lag;                    // B leads A by this many samples
  bool _lag_measured = false;
  cf _tail_a[kMaxLag] = {}, _tail_b[kMaxLag] = {};  // each path's last samples of the previous process()
  bool _cut = true;            // there was no previous one to follow on from (the start, or cut())
  double _q[kLags] = {};       // the measurement under way: |correlation|^2 at each lag, summed over its slices,
  double _qp = 0;              // and (power of A) * (power of B) likewise: the two paths' coherence is _q / _qp
  int _slices = 0;
  int64_t _lag_wait = 0;       // samples until the next measurement starts
  // What reset() keeps: the mode, and the offset last measured at each sample rate (fs 0: an unused entry).
  struct KnownLag {
    double fs = 0;
    int lag = 0;
  };
  static constexpr int kKnownRates = 4;
  struct Kept {
    bool select = false;
    KnownLag lags[kKnownRates] = {};
  } _kept;
  // select
  int _sel = 0;          // the path in use (0 = A, 1 = B)
  cf _turn{1, 0};        // the angle it is turned by (unit size)
  double _ds[4] = {};    // DC: the sums of A's and B's samples (as _dc) since the last kDcSamples ...
  size_t _dn = 0;        // ... over this many
  bool _dc_settled = false;  // one whole kDcSamples has gone into the DC (before: the mean of all so far)
  size_t _stat_blocks = 0;   // blocks since the start (the noise's average)
  // stats
  double _sa = 0, _sb = 0, _sc = 0, _share = 0, _coh = 0;
  size_t _nb = 0, _fade = 0, _resc = 0;
  unsigned _switches = 0;
};

}  // namespace kp
