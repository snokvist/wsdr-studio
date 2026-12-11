// kepyur: two antennas of one receiver (the RTL8812BU's path A and path B, both in every sample word) -> one
// stream for FrontEnd::demod. Each antenna's DC out, B delayed to line up with A (no delay on the adapters
// measured so far), then the two added in phase, each weighted by how clean it is (maximal-ratio combining).
//
// How clean: an FM carrier has a constant envelope, noise does not, so each antenna's signal and noise powers
// follow from its own 2nd and 4th moments (s^2 = 2 M2^2 - M4). That needs no assumption about the two
// antennas' gains or noise floors being alike (the chip's AGC sets them per path). The phase between them:
// their cross-correlation. Both per BLOCK of samples, smoothed over a few; the weights move in a straight line
// through each block, so a new weight never steps the phase the discriminator sees. A pair of weights means the
// same turned by any common angle: each new pair is turned to lie nearest the one in use, so an antenna without
// a carrier (whose phase against the other is noise) cannot turn the output.
//
// On a weak signal both estimates can read no carrier at all for long stretches although one antenna has the
// picture (m2m4.h has why). There the stream is one antenna alone: the one whose weak reading (WeakReading) is the
// higher, changed over when the other's is kSwitch times that of the one in use. While a carrier is read, the
// antenna in use is the one weighted the more, so that a fall-back starts from there. (fpvDROID f565441; A alone,
// as it was, lost a picture that only B had.)
//
// select: the cleaner antenna alone instead of the weighted sum, for less work: the sums are taken over
// each block's first kStat samples only, and the output is one antenna, its DC out, turned by one fixed angle.
// It changes over when the other is kSwitch times cleaner, at a block's end, and the angle then turns by the
// phase between the two, so the carrier's phase runs on through the change.
//
// Single-threaded, like the rest of the front end.
#pragma once
#include <cmath>
#include <complex>
#include <cstddef>
#include <vector>

#include "m2m4.h"

namespace kp {

class Combiner {
 public:
  using cf = std::complex<float>;
  // Samples B leads A. MEASURED: none (-0.2 samples at 40 MS/s, |correlation| 0.97-0.998 at lag 0) on a T3U Plus
  // with kepyur's settings (2026-11-30, rec/ab-still); wifi-sdr FINDINGS had 146 ns, and a 6-sample delay
  // made the combined picture worse than either antenna's. kp_replay --b prints what a recording shows.
  static constexpr double kLeadNs = 0;
  static int skew_for(double fs) { return static_cast<int>(std::lround(kLeadNs * 1e-9 * fs)); }
  // fs: the sample rate (what the weak reading's slow decay is timed by)
  explicit Combiner(int skew, bool select = false, double fs = 40e6);
  int selected() const { return _sel; }           // select: the antenna in use (0 = A, 1 = B)
  unsigned long switches() const { return _switches; }
  // a, b: the same n instants of each antenna; the combined stream replaces a. State carries across calls:
  // any chunking gives the same output (up to float rounding).
  void process(cf *a, const cf *b, size_t n);
  // Carrier-to-noise of an antenna (0 = A, 1 = B) over the whole sampled band, dB: its mean carrier power over
  // its mean noise power since this antenna was last asked (the status asks once a second; the estimate the
  // weights use looks back 0.1 ms, and a reading of that showed one instant of a fade or missed it).
  float snr_db(int ant);

 private:
  static constexpr int BLOCK = 1024;      // 26 us at 40 MS/s: far inside a fade
  static constexpr float kAlpha = 0.25f;  // smoothing of the block sums
  static constexpr float kSnrCap = 30;    // ~15 dB: above it an antenna is clean, and two clean ones count alike
  // DC: the mean of this many blocks (1.6 ms at 40 MS/s, 26 lines). Over one block a flat picture area whose
  // frequency happens to sit at 0 Hz is itself a mean, and taking that out takes the carrier out.
  static constexpr int kDcBlocks = 64;
  static constexpr float kSwitch = 1.41f;  // select: how many times cleaner the other antenna must be (1.5 dB)
  static constexpr int kStat = BLOCK / 8;  // select: samples per block the sums are over (one run: an eighth of
                                           // the other antenna's memory is read, not all of it)
  void block_done();

  double _fs;
  WeakReading _weak[2];  // combining where neither estimate reads a carrier: each antenna's weak reading ...
  int _alone = 0;        // ... and the antenna used alone (while a carrier is read: the one weighted the more)
  int _skew;
  std::vector<cf> _bw;  // antenna B: _skew samples of history, then the chunk in hand
  const bool _select;
  int _sel = 0;
  unsigned long _switches = 0;
  int _fill = 0;        // samples of the current block done
  bool _first = true, _dc_first = true;
  int _dc_blocks = 0;
  cf _dc[2]{};
  // this block so far: sum |x|^2, sum |x|^4 of each antenna, sum a conj(b); sum x (after DC) over kDcBlocks
  double _s2[2]{}, _s4[2]{}, _sx[2][2]{}, _sc[2]{};
  // smoothed, per sample
  double _m2[2]{}, _m4[2]{};
  std::complex<double> _c{};
  float _snr[2]{};
  double _sum_s[2]{}, _sum_n[2]{};  // carrier and noise power of the blocks since snr_db(ant)
  float _last_db[2]{-30, -30};      // what snr_db(ant) gave last (given again if no block came since)
  // weights at the block's first sample, moving by `step` per sample
  cf _wa{1, 0}, _wa_step{}, _wb{}, _wb_step{};
};

}  // namespace kp
