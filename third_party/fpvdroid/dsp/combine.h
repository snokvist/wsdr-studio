// From Play RX (github.com/scerstt/PlayRX, GPL-2.0, src/radio/combine.*), where it was tuned on RTL8812BU
// adapters; namespace kp here instead of arx. Changed here: the two paths are lined up in time first, and the
// per-sample loops are plain float arithmetic.
//
// Two-antenna video: path A and path B of the 8812BU combined into one stream before FM demodulation.
//
// One chip and one clock, but the two paths need not come out of it in step, and not by the same time on every
// board. wifi-sdr FINDINGS.md ("8822B dual-path tap") has path B leading path A by ~146 ns (6 samples at 40 MS/s),
// from Wi-Fi frames on one 8812BU. On Realtek 0bda:b812 adapters receiving video it comes out near none: Play RX
// measured 0 samples at 40 MS/s and -1 at 20; fpvDROID on a Pixel 8 Pro, 0 (now and then +1) at 40 MS/s and 0 at
// 20. A time offset is a phase that grows with frequency, which the one phase per block below cannot undo: added
// as they come, the paths would cancel 3.4 MHz either side of the carrier, where the colour is. So the leading
// path is delayed by a whole number of samples first. That number is measured, once at the start and then again
// every half second: by the noise the paths share, where that can be read (antenna_weights.h), else from the paths'
// correlation at each lag, where that has one clear peak. A measurement without either keeps the lag in use. Before
// the first measurement at a sample rate the paths are taken as they come (no delay). No figure suits every board,
// and a wrong one costs: starting from 146 ns on a 0bda:b812, the coherence of the paths fell from 0.97 to 0.75 at
// 40 MS/s, and a picture with little in it (a flat grey screen with an OSD) may never let a lag stand out. The
// offset belongs to the adapter, not to the signal, so it is measured once per sample rate and kept: reset() (a new
// carrier, a fallback to 20 MS/s, combining switched on again) starts from the one last measured at the new rate.
//
// Then, every block of kBlock samples, both paths are multiplied by a weight each and added: the weights with the most
// signal for the noise that comes out with it, by a noise the two paths partly share (antenna_weights.h). A faded or
// missing antenna adds next to nothing by itself, and two good ones add up (~3 dB more SNR, and far fewer of the deep
// fades that make sparkles). The weights move smoothly from block to block.
//
// Select (Diversity "Best", as kepyur has it): the cleaner path alone instead of the weighted sum, for less work.
// Each path's signal and noise power come from the first kStat samples of each block (the M2M4 estimator, combine.cpp), the
// phase between the paths from their cross-correlation there, and the stream out is one path without its DC, turned by
// one angle. It changes over at the start of a block, when the other path's SNR (each counted up to
// kSnrCap, so that two clean paths count alike and nothing changes between them) is kSwitch times the one in use;
// the angle then turns by the phase between the two paths, so the carrier's phase runs on through the change and
// the demodulator sees no step. The time offset between the paths is measured and undone as for combining, so a
// change does not move the picture in time either. A stream starts on A, and stays on it for its first kDcSamples.
#pragma once
#include <array>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <optional>

#include "antenna_weights.h"
#include "bank_holes.h"
#include "iq_block.h"

namespace kp {

class Combiner {
public:
  // A block has one look at the paths and one set of weights: 51 us at 40 MS/s. (Fades are followed as well as by blocks
  // half as long: what the weights go by is averaged over more than a block either way.)
  static constexpr size_t kBlock = 2048;
  static constexpr int kMaxLag = 12;  // the largest time offset between the paths looked for, in samples

  // Select: the statistics are over this many samples of each block; a change of path wants the other path's SNR
  // this many times the one in use (1.5 dB), each counted up to kSnrCap (15 dB) at most.
  static constexpr size_t kStat = kBlock / 8;
  static constexpr double kSwitch = 1.41, kSnrCap = 30;
  // Select: each path's DC is the mean of this many of those samples (32 blocks: 1.6 ms at 40 MS/s, 26 lines of
  // video), not of one block's. Over 256 samples the carrier is far from averaging out (a picture area whose
  // frequency sits near 0 Hz is near a mean itself), and taking that out as DC takes part of the carrier with it:
  // on the tests' signal, both paths' SNR then read 16 dB where they are 27 and 21, and the choice wandered.
  static constexpr size_t kDcSamples = 32 * kStat;

  // The stream the paths make: its sample rate, and where in it the carrier is, from its middle.
  struct Stream {
    double fs, carrier_hz;
  };
  // (The paths are combined without a time offset until one has been measured.)
  explicit Combiner(Stream s = {40e6, 0});
  // Start afresh: a new carrier, another sample rate, or combining switched on. The time offset last measured at
  // each sample rate is kept, and the stream starts from the one measured at its rate (none yet: 0). An adapter's
  // offset does not change with the carrier, and a picture with little in it may not let it be measured again.
  // The Radio keeps one Combiner for the process, so this lasts through a reopen of the adapter; another adapter
  // with another offset has it replaced at its first clear measurement (new_adapter).
  // select: the cleaner path alone (as above) from here on, or combining (false, as a Combiner starts); without
  // it, the one in use.
  void reset(Stream s, bool select);
  void reset(Stream s) { reset(s, _kept.select); }
  bool select() const { return _kept.select; }
  // An adapter has been opened, maybe another one: the offsets kept are where its streams start from, but the noise the
  // last one's paths shared does not speak for them any more (pick_lag). Before the reset() for its first stream.
  void new_adapter() {
    for (KnownLag &k : _kept.lags) k.by_noise = false;
  }
  // The samples of the next process() do not follow on from the last one's (banks lost in between, or the stream
  // restarted): what was kept of the last ones for the delay is dropped. Everything else stays.
  void cut();
  // a: path A, replaced by the combined stream; b: path B (DSP thread only, like take_stats). Call it with a
  // bank at a time: the time offset is measured on the start of each call, and only on calls of at least
  // 1024 + 2 * kMaxLag samples.
  // In blocks of kBlock (a shorter last block is fine). holes: the bank's quarters that never came (n is a whole bank then).
  // What stands in their place is combined as any samples are, but nothing is learned from it: the weights, the paths' DC
  // and Best's choice stay as the last block had them.
  void process(cf *a, const cf *b, size_t n, BankHoles holes = {});
  // The same stream as process(a, b, n) makes of the two paths laid out, to the bit, of n of a bank's words (bank_paths.h),
  // into out. Each block's samples are unpacked, combined and done with while they are in the nearest cache, and select
  // mode leaves seven eighths of the path it does not use as they are.
  // halves: whoever takes the stream takes it in 16-bit floats too (FrontEnd::takes_halves(): only ever on an arm64 core
  // that has them). Combining a multiple of 8 samples is then done in those as well (combine_half.h), and the stream is
  // the same but for their rounding. out says which kind it holds, and that no DC line is in it; the kinds may take turns
  // from one call to the next.
  void process(const uint8_t *words, size_t n, bool halves, IqBlock &out);

  // How a block's samples are combined: by the weights a and b, with k added, which takes the paths' DCs out. The three
  // move in a line over the block, in steps: kStill samples have the ones of their middle (at: t samples into the block).
  static constexpr size_t kStill = 32;
  struct Ramp {
    cf a, b, k, da, db, dk;
    Ramp at(float t) const { return {a + t * da, b + t * db, k + t * dk, {}, {}, {}}; }
  };

  struct Stats {
    float snr_a_db = -99, snr_b_db = -99, snr_c_db = -99;  // per path and of the stream out, wideband, dB
    // B's part of the combined signal (0 = A only, 0.5 = equal, 1 = B only)
    float b_share = 0;
    float a_fade = 0;       // fraction of the time A alone was below kFadeDb ...
    float rescued = 0;      // ... of which the combined stream was back above it
    float coherence = 0;    // |correlation| of A and B (1 = the same signal, 0 = no relation); combining, in the
                            // carrier's band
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
  void block(cf *a, const cf *b, size_t n, bool hole);  // one block, in the mode in use:
  void combine_block(cf *a, const cf *b, size_t n, bool hole);
  void select_look(const cf *a, const cf *b, size_t ns);
  void select_out(cf *out, const cf *from, size_t n);
  static Moments moments(const float *x, const float *y, size_t n, const float *dc);
  std::complex<double> phase() const;
  // combining
  void follow_dc(const std::array<float, 4> &sum, size_t n);
  void from_words(const uint8_t *words, size_t n, IqBlock &out);
  void keep_tails(const uint8_t *words, size_t n);
  template <class S>
  Ramp weigh(const S *a, const S *b, size_t n, bool hole);
  template <class S>
  void read_envelopes(const S *a, const S *b, size_t n, AntennaWeights::Reading &r);
  void tally(double snra, double snrb, double snrc, double share, double coherence);
  void follow_on(cf a0, cf b0);
  bool slice_due(size_t n);
  void measure_lag(const cf *a, const cf *b);
  std::optional<double> lag_by_signal() const;
  void pick_lag();
  void take_lag(int lag, bool by_noise);
  void remember_lag();
  bool _init = false;
  float _dc[4] = {};  // each path's DC: A's real and imaginary parts, then B's
  size_t _dc_over = 0;  // combining: the samples it is the mean of, up to kDcOver
  AntennaWeights _weights;  // combining
  // A signal's envelope over the blocks so far: its samples' 2nd and 4th moments (without its DC), and the noise by them.
  struct Envelope {
    double m2 = 0, m4 = 0, noise = 0;
    size_t blocks = 0;
    double follow(double block_m2, double block_m4);  // one more block's: the signal to noise after it
  };
  // Select: A's and B's, for the choice. Combining a stream with no room for noise by itself beside the carrier
  // (AntennaWeights::hears_noise): A's, B's and the stream's, for the stats alone.
  Envelope _envelopes[3];
  std::complex<double> _c{};  // select: the paths' running cross-correlation
  // time offset between the paths
  double _fs;
  int _lag;                    // B leads A by this many samples
  bool _lag_measured = false;
  bool _lag_by_noise = false;  // ... by the noise the paths share, not by the signal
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
    bool by_noise = false;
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
  // stats
  double _sa = 0, _sb = 0, _sc = 0, _share = 0, _coh = 0;
  size_t _nb = 0, _fade = 0, _resc = 0;
  unsigned _switches = 0;
};

}  // namespace kp
