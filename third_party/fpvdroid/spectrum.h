// fpvDROID: power spectrum and analog-video signal finding (the scanner's DSP half).
#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

#include "vec.h"
#include "video.h"

namespace kp {

// A forward radix-2 FFT of one size (a power of two), its bit-reversed order and its twiddles worked out once: for
// the many FFTs of one size a sweep step takes (Psd's ~940 of 1024 points, StepGrid's 1875 of 256).
class Fft {
public:
  explicit Fft(int n);
  int size() const { return _n; }
  void run(cf *x) const;  // in place
  // out = the FFT of in[i] * win[i] (n of each), the window put on as the samples are put in bit-reversed order
  void run(const cf *in, const float *win, cf *out) const;
  // The same of two signals at once (n: 4 or more), in about a third of the time of the two by turns. A sample is one
  // vector: the first signal's real and imaginary part, then the second's.
  void run(const v4f *in, const float *win, v4f *out) const;

private:
  void butterflies(cf *x) const;
  int _n;
  std::vector<int> _rev;
  std::vector<cf> _tw;  // stage by stage: a stage of span 2h has its h twiddles exp(-2 pi i k / 2h) from _tw[h - 1]
};

// An FFT now and then (the tools' transmitters): Fft(n).run(x), its plan made for the one call.
void fft_inplace(cf *x, int n);

// The Hann window of n points (periodic: 0.5 - 0.5 cos(2 pi i / n)), as every spectrum here takes it.
std::vector<float> hann(int n);

// Averaged power spectrum, fftshifted (bin 0 = -fs/2), in dB. Hann window, 50 % overlap.
class Psd {
public:
  explicit Psd(int n = 1024);
  void reset();
  void add(const cf *x, size_t count);  // any count; leftovers carry to the next call
  int frames() const { return _frames; }
  int size() const { return _n; }
  std::vector<float> db() const;

private:
  int _n;
  Fft _fft;
  std::vector<float> _win;
  std::vector<cf> _buf, _tmp;
  std::vector<double> _acc;
  size_t _fill = 0;
  int _frames = 0;
};

// The chip's DC filter digs a notch this wide either side of a retune's centre: left out of what is measured there.
constexpr double kDcNotchHz = 0.75e6;

// The chip's passband at 40 MS/s (its BW40 filter): an empty band's floor at offset_hz from the hardware centre, dB
// against its level at 3.5-7 MHz. Flat to 7 MHz, -1.2 dB at 10, -2.2 at 14, -3.5 at 16.5 (ScanPlan::kEdge), -5.9 at
// 20. 0 within 3 MHz: the floor rises there towards the DC point (+0.3 dB at 2 MHz, +1 at 1), which is not the
// filter's, and is left in. Measured 2026-12-13 on three empty-band recordings of the Pixel 8 Pro's adapter at 15 dB:
// the mean of both sides (the upper reads up to 0.6 dB under the lower past 7 MHz); the LG G7's at 30-45 dB roll off
// the same to 0.3 dB.
float bw40_passband_db(double offset_hz);

// A spectrum (Psd::db(), bins of bin_hz) median-smoothed over +-0.3 MHz: the DC line and narrow spurs taken out. What
// every measure of a retune's spectrum reads: a sweep step smooths its spectrum once for all of them.
std::vector<float> smooth_db(const std::vector<float> &db, double bin_hz);

// The median of v (the upper one of an even count); 0 for none.
float median_of(std::vector<float> v);

// A hump in the spectrum that looks like an FM video carrier: kHumpMinHz..kHumpMaxHz wide at floor + 6 dB (a VTX
// next to the phone is about 16 MHz wide).
inline constexpr double kHumpMinHz = 3.5e6, kHumpMaxHz = 24e6;
struct Hump {
  double offset_hz;  // centroid, relative to the stream centre
  double width_hz;
  float peak_db, snr_db;
};
// A signal that runs on past one edge of +-edge_hz, so that it is no hump: f0..f1 the part of it inside (relative to
// the centre, at least kHumpMinHz), snr_db that part's median over the floor.
struct CutSignal {
  double f0_hz = 0, f1_hz = 0;
  bool cut_hi = false;  // it goes on past the top edge; else past the bottom one
  float snr_db = 0;
};
// One spectrum's signals over one floor: the humps fully inside +-edge_hz of the centre, and the signals cut by one
// edge. One past both edges is wider than the span, no VTX, and left out. (With edge_hz over 3/8 of fs there is none:
// it would hold over three quarters of the bins, and the floor is their lower quartile.)
struct StepSignals {
  std::vector<Hump> whole;
  std::vector<CutSignal> cut;
};
StepSignals find_step_signals(const std::vector<float> &db, double fs, double edge_hz);
// Its humps alone.
std::vector<Hump> find_humps(const std::vector<float> &db, double fs, double edge_hz);

// The carrier being watched, as one spectrum (Psd::db(), fs wide) shows it, smoothed once (smooth_db) for both
// figures. It is expected carrier_hz from the stream centre (0 unless the hardware centre is put beside it), within
// +-span_hz of there; pass_hz > 0 keeps what is read inside +-pass_hz of the stream centre, the band the RX filter
// passes (an offset carrier's span would reach past it otherwise; 0: all of it).
struct CarrierReading {
  // Live SNR (dB): the strongest point against the noise floor (10th percentile) inside the span, as the smoothed
  // spectrum is. Comparable with Hump::snr_db for a signal that leaves part of the span free; a very wide, close
  // signal reads lower.
  float snr_db = 0;
  // Where the carrier is (Hz from the stream centre), by the middle of its power, so that a watch can say how far off
  // its channel the VTX is. Like Hump::offset_hz a centroid of power over a floor, but not that measure: each bin's
  // power over the floor (the noise's own left out), within +-span_hz of the place as far as the band lets the span
  // reach both ways, with the adapter's DC (kDcNotchHz) drawn across from the bins either side and at 40 MS/s the
  // chip's passband taken out (passband_out). Left as they are, the DC and the passband would move the middle off the
  // carrier, and a span the band cuts on one side would too. The floor is the 10th percentile of the whole usable band,
  // not of the span alone, which a strong carrier fills. The place starts at carrier_hz and moves to that middle, up to
  // kCentreSteps times, so that a VTX off its channel is measured in a span about itself. For an FM carrier the middle
  // of its power is its mean frequency: a VTX's carrier, for video coupled through a capacitor, as every analog VTX's
  // is. nullopt: no bin kCentreDb over the floor in the span (no carrier, or one too weak to place), a place within
  // kMinReachHz of the band's edge, or a middle that ends up further than span_hz from carrier_hz.
  std::optional<double> centre_hz;
};
CarrierReading read_carrier(const std::vector<float> &db, double fs, double carrier_hz, double span_hz,
                            double pass_hz = 0);

// A retune's spectrum (fftshifted, fs wide, centred on the hardware centre) with the chip's passband taken out: at
// 40 MS/s (bw40_passband_db); at another rate, as it is.
std::vector<float> passband_out(std::vector<float> db, double fs);

// A stretch of the band in bins of bin_hz from lo_hz, each with the time it was last written (0: never, or forgotten):
// the grid that the band picture (BandMap) and the Wi-Fi networks' bursts (wifi.cpp) lay their retunes on, and what
// they do with it alike: which bins a span holds, and forgetting the old ones.
class TimedBins {
public:
  TimedBins(double lo_hz, double hi_hz, double bin_hz);
  int size() const { return static_cast<int>(_t.size()); }
  double bin_hz() const { return _bin; }
  double hz(int j) const { return _lo + j * _bin; }  // bin j's centre
  // The bin nearest hz (it may be past either end).
  int nearest(double hz) const { return static_cast<int>(std::lround((hz - _lo) / _bin)); }
  // The bins whose centres lie in lo..hi: first to last, none when last < first.
  void inside(double lo_hz, double hi_hz, int *first, int *last) const;
  int64_t written(int j) const { return _t[j]; }
  void write(int j, int64_t now_ms) { _t[j] = std::max<int64_t>(now_ms, 1); }
  // Bins in lo..hi (and the ones it reaches into) last written before older_than_ms are forgotten.
  void forget(double lo_hz, double hi_hz, int64_t older_than_ms);

private:
  double _lo, _bin;
  std::vector<int64_t> _t;
};

// The bands as one picture, for the spectrum page: the spectrum of every retune (a scan step, a sweep step) laid on
// one grid, each in dB over its own noise floor. Only the floor makes two steps comparable: the chip's AGC picks a
// gain of its own at every retune. Not thread-safe.
class BandMap {
public:
  // What get() gives for a bin nothing has been seen in. (Not NaN: this library is built with -ffast-math, under
  // which a test for NaN may be compiled away.)
  static constexpr float kNone = -1000.f;

  BandMap(double lo_hz, double hi_hz, double bin_hz);
  // One retune's spectrum through smooth_db (Psd::db(): fftshifted, fs wide, centred on the hardware centre
  // centre_hz). Its bins within +-use_hz of the centre go in, all but the DC point's (kDcNotchHz), the chip's passband
  // taken out at 40 MS/s (bw40_passband_db). A bin already seen in the last few seconds is averaged with the new
  // value, so a burst of Wi-Fi does not flicker.
  void add(const std::vector<float> &smoothed, double fs, double centre_hz, double use_hz, int64_t now_ms);
  // Bins in lo..hi last seen before older_than_ms are forgotten.
  void forget(double lo_hz, double hi_hz, int64_t older_than_ms) { _bins.forget(lo_hz, hi_hz, older_than_ms); }
  // lo..hi on the grid (first bin at *first_hz): dB over the floor, kNone where nothing has been seen. A gap of up
  // to 3 MHz between seen bins (the DC points of a scan, which steps 20 MHz) is bridged.
  std::vector<float> get(double lo_hz, double hi_hz, double *first_hz) const;
  double bin_hz() const { return _bins.bin_hz(); }

private:
  TimedBins _bins;
  std::vector<float> _db;  // a bin's level, while it is written
};

// Something on the air in a BandMap picture: a run at least 2 MHz wide standing 6 dB over the floor (dips under
// that of up to 2 MHz inside it do not split it: weak FM video has them).
struct Carrier {
  double mhz;        // power-weighted centre
  double width_mhz;
  float snr_db;      // its peak over the floor
};
std::vector<Carrier> find_carriers(const std::vector<float> &db, double first_hz, double bin_hz);

// Sync check: is there analog video at this offset? Runs a FrontEnd over the samples (half_floats: its
// DecoderOpts::half_floats, which kp_replay --demod-float turns off).
struct VideoCheck {
  bool video = false;
  const char *std_name = "?";
  float lock = 0;  // locked fraction of lines at the end
  float dev_mhz = 0;  // sync tip to white estimate
};
VideoCheck check_video(const cf *x, size_t n, double fs, double offset_hz, bool half_floats = true);

// Standard analog 5.8 GHz FPV channel names.
struct FpvChannel {
  const char *name;
  double mhz;
};
const std::vector<FpvChannel> &fpv_channels();
// Nearest standard channel within max_off_mhz, or nullptr.
const FpvChannel *nearest_channel(double mhz, double max_off_mhz = 6.0);

// HDZero's channels, in frequency order: the two bands its goggles pick between ("HDZero Band"), the Lowband, L1-L8
// (the analog low band's channels, which its VTX sends on once unlocked: hdzero-vtx common.h FREQ_L1..L8), and
// Raceband, which is R1-R8 and the four more its VTX offers (E1, F1, F2, F4); the app's HdzBand has the same. The
// scan tries them for HDZero (hdz_scan.h), and the sweep takes a block on one of them for HDZero (digital.h, judge).
struct HdzChannel {
  const char *name;
  double hz;
};
inline constexpr std::array<HdzChannel, 20> kHdzChannels{{
    {"L1", 5362e6}, {"L2", 5399e6}, {"L3", 5436e6}, {"L4", 5473e6}, {"L5", 5510e6}, {"L6", 5547e6}, {"L7", 5584e6},
    {"L8", 5621e6}, {"R1", 5658e6}, {"R2", 5695e6}, {"E1", 5705e6}, {"R3", 5732e6}, {"F1", 5740e6}, {"F2", 5760e6},
    {"R4", 5769e6}, {"F4", 5800e6}, {"R5", 5806e6}, {"R6", 5843e6}, {"R7", 5880e6}, {"R8", 5917e6},
}};

}  // namespace kp
