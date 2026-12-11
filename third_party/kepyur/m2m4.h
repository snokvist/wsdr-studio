// kepyur: M2M4, the estimate of signal and noise the two-antenna combiner goes by (combine.h), and the
// reading it takes of a signal too weak for that estimate. fpvDROID's (f565441, #42), as it is.
//
// An FM carrier has a constant envelope and noise has not, so a path's carrier power S and noise power N can be
// told apart by the 2nd and 4th moments of its samples (M2 and M4: the means of |x|^2 and |x|^4, the DC taken out
// first). On noise whose own kurtosis (M4 / M2^2 of the noise alone) is k:
//     M2 = S + N   and   M4 = S^2 + 4 S N + k N^2,   so   (3 - k) S^2 + (2k - 4) M2 S = k M2^2 - M4.
// Gaussian noise has k = 2, which gives M2M4 as it is known and as Play RX has it: S = sqrt(2 M2^2 - M4).
//
// The adapter's own noise is a little heavier-tailed than Gaussian: M4 / M2^2 from 2.02 to 2.2 on the antenna
// recordings. With k = 2 that reads as less than no signal, so a carrier below about -4 to -7 dB over the whole
// stream reads as none, for long stretches, although the picture is there. WeakReading is a path's SNR with the
// path's own k in place of the 2, found as the stream runs. The combiner goes by it for one thing only: which path
// to use alone where neither path's estimate reads a signal. The estimates, and the weights made of them, stay
// with k = 2 (combine.h has what else was tried).
#pragma once
#include <algorithm>
#include <cmath>
#include <cstddef>

namespace kp {

// The carrier's power in a path of moments m2 and m4, on Gaussian noise: M2M4 as it is known. None (0) where the
// path's own kurtosis is 2 or more, and never more than m2.
inline double m2m4_signal(double m2, double m4) { return std::min(std::sqrt(std::max(0.0, 2 * m2 * m2 - m4)), m2); }

// The same on noise of kurtosis k (under 3): the equation above solved for S. With k = 2 it is the number above, by
// more operations: the combiner's estimates, made on every block in both of its modes, go by the short form.
inline double m2m4_signal(double m2, double m4, double k) {
  const double d = k - 2, rhs = k * m2 * m2 - m4;
  if (rhs <= 0 || m2 <= 0) return 0;
  return std::min((-d * m2 + std::sqrt(d * d * m2 * m2 + (1 - d) * rhs)) / (1 - d), m2);
}

// One path's SNR as it reads with the path's own noise kurtosis in place of the Gaussian 2.
//
// That kurtosis is found from the path itself. A carrier only lowers a path's kurtosis, so the highest the path
// has shown is where it had least of one: the noise's own. Each block's own kurtosis goes into a mean over the
// last ~kKurtBlocks blocks (a block of kKurtBurst or more is left out: the edge of a burst of interference), and
// the noise's is the highest that mean has been, let down by kKurtDecay a second and kept within 2 .. kKurtMax.
// Until half of kKurtBlocks are in it is taken as 2. Both paths are measured alike, so where the figure comes out a
// little high it does so on both, and a comparison between them holds.
// The SNR with it is smoothed by kSmooth a block (~330 blocks: 17 ms at 20 MS/s).
// Measured on the 34 two-path antenna recordings, the combiner changing path at Combiner::kSwitch: a 100-block
// mean, or a change at 2 times, lost the gain on cap2-152510; 400 blocks, a decay of 0.02 or smoothing of 0.01
// kept it.
class WeakReading {
public:
  static constexpr size_t kKurtBlocks = 200;
  static constexpr double kKurtBurst = 3, kKurtMax = 2.4, kKurtDecay = 0.005, kSmooth = 0.003;

  // The path's next block, n samples at fs: the block's own moments (m2, m4), and the running ones the combiner's
  // estimate of the path is made from (run_m2, run_m4).
  void block(double m2, double m4, double run_m2, double run_m4, size_t n, double fs) {
    const double k = m2 > 0 ? m4 / (m2 * m2) : kKurtBurst;  // an empty block is left out too
    if (k < kKurtBurst) {
      _blocks++;
      _mean += (k - _mean) / static_cast<double>(std::min(_blocks, kKurtBlocks));
    }
    if (_blocks >= kKurtBlocks / 2)
      _kurt = std::clamp(std::max(_kurt - kKurtDecay * static_cast<double>(n) / fs, _mean), 2.0, kKurtMax);
    const double s = m2m4_signal(run_m2, run_m4, _kurt);
    const double snr = run_m2 > 0 ? s / std::max(run_m2 - s, 1e-4 * run_m2) : 0;
    _snr += (snr - _snr) * kSmooth;
  }
  double snr() const { return _snr; }

private:
  double _mean = 2;    // the mean of the blocks' own kurtosis over the last ~kKurtBlocks of them ...
  size_t _blocks = 0;  // ... of this many so far
  double _kurt = 2;    // the noise's kurtosis as found: the highest of that mean, let down slowly
  double _snr = 0;     // the SNR with it, smoothed
};

}  // namespace kp
