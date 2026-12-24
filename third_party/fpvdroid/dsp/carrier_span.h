// fpvDROID front end: where an analog carrier goes, as its spectrum shows it (for the channel filter's width:
// channel_filter.h). A weak signal's levels are pulled towards the middle of the band, and the sync depth they give
// is too shallow by as much; the spectrum shows the sync tip where it is, whatever the noise: the carrier stays at the
// tip for 7 % of every line, a hump of its own over the noise at the low end of where the carrier goes.
//
// Stretches of kN samples (Hann), one every kEvery, kWindows of them summed (at 20 MS/s a tenth of a second: steady
// to a bin from one to the next on the weakest signals measured). Where the carrier goes: from its strongest bin
// outwards, the last bin over kOver times the noise on that side (a low share of its bins, kNoiseShare; each bin a
// median of five, so that a spur one or two bins wide is no carrier) or, on a strong signal, over kRel of the
// strongest bin's (its edges and the window spread it further), across gaps of kGapMhz. (The tip's hump stands 3 to
// 6 dB over the noise on signals 2 to 7 dB over it in 20 MHz; between it and blanking the carrier passes quickly, and
// the adapter's DC lies there too, 2 MHz under the carrier: a gap of a MHz and more.) Then the strongest bin within
// kPeakMhz back in from that last one: the top of the hump, where the carrier rests. (By the last bin alone the tip
// came out further than it is, the more so the stronger the signal: a filter 2 MHz wider than needed on signals 8 dB
// over the noise, 10 % more of it in the picture.) Each side against its own noise where that is higher than the
// whole band's: the adapter's noise is not level across the band (at 40 MS/s it falls by up to 2 dB towards the
// band's edge, which the carrier is 7 MHz from), and by the quiet side's the other side's plain noise stood out as
// carrier all the way to the band's edge. No bin kFound times over the noise of the whole band: no carrier.
//
// Left out: the stream's own 0 Hz (the adapter's DC, kDcNotchHz either side) and the band's outer fifth, of the
// stream as it came and as it is here. So a sync tip in the DC is hidden, and the carrier's span then stops short of
// the DC on that side (dc(): the channel filter judges whether a tip could be there).
//
// Two sides, as the channel filter has: demod()'s looks (look, restart), any thread reads what it last showed (span).
#pragma once
#include <array>
#include <atomic>
#include <complex>
#include <cstdint>
#include <memory>
#include <vector>

namespace kp {

class Fft;

class CarrierSpan {
public:
  // fs: the rate of the stream looked at (after any halfband); fs_in: its rate as it came; shift_hz: how far its own
  // 0 Hz, where the adapter's DC is, lies under the carrier (FrontEnd's shift, fixed for its life)
  CarrierSpan(double fs, double fs_in, double shift_hz);
  ~CarrierSpan();

  // Where the carrier goes, MHz of discriminator output (the stream's frame: an upside-down signal has its sync tip
  // at hi): the lowest and the highest place it rests at (the top of the hump at either end of where its power stands
  // out of the noise), as the last kWindows stretches show it. lo > hi: no carrier stands out.
  struct Span {
    float lo = 1, hi = 0;
    bool found() const { return lo <= hi; }
  };

  // ---- demod()'s side ----
  // A chunk of the mixed samples, n of I at r and of Q at q, the mixer's middle `centre` MHz above the carrier: every
  // kEvery-th stretch of kN of them into the power spectrum, and every kWindows stretches what it shows (span). Cheap:
  // an FFT of 128 points every 8192 samples.
  void look(const float *r, const float *q, int n, float centre);
  // ... the same of 16-bit floats (their bits: half.h; arm64 only)
  void look(const uint16_t *r, const uint16_t *q, int n, float centre);
  // The mixer moved: the spectrum summed so far starts again. (What it showed is in the stream's frame, and stands.)
  void restart();

  // ---- any thread ----
  Span span() const { return _span.load(std::memory_order_relaxed); }
  // Where the adapter's DC is, MHz of discriminator output (the stream's frame).
  float dc() const { return _dc; }

private:
  static constexpr int kN = 128, kEvery = 8192, kWindows = 256;
  static constexpr int kMinBins = 8;  // bins enough to tell the noise by (of the band, or of one side)
  static constexpr double kOver = 0.5, kFound = 1.0, kRel = 0.03, kNoiseShare = 0.2, kGapMhz = 2.0, kPeakMhz = 0.75;

  template <class T, class F> void look_at(const T *r, const T *q, int n, float centre, F value);
  void read(float centre);  // what the spectrum summed so far shows, into _span; then it starts again

  const double _fs, _fs_in, _shift_mhz;
  const float _dc;
  const std::unique_ptr<Fft> _fft;
  const std::vector<float> _win;
  // the spectrum so far (in the mixer's frame: started again when the mixer moves) and of how many stretches, the
  // stretch being filled and how much of it is, samples to the next stretch, and its bins. (The sum first: within
  // reach of arm64's paired loads and stores from the object's start. Behind the stretch's 2 KiB it was summed into
  // a load and a store at a time, five instructions more for every eight bins.)
  std::array<double, kN> _pow{};
  int _windows = 0, _fill = 0, _skip = 0;
  std::array<std::complex<float>, kN> _buf, _bins;
  std::atomic<Span> _span{Span{}};
};

}  // namespace kp
