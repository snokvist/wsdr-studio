// fpvDROID HDZero: the front end's work on the samples themselves: a symbol of them to its carriers (FrontEnd::
// fft_symbol), the band's to the equalizer (FrontEnd::track), and the cyclic prefix's sums (prefix.cpp). It counts in the
// machine's arithmetic (arithmetic.h), and keeps what lies between its steps in that; the samples are 16-bit floats on
// every machine (samples.h).
#pragma once
#include <complex>
#include <cstdint>
#include <memory>
#include <span>

namespace hdz {

class SymbolMath {
 public:
  static std::unique_ptr<SymbolMath> make();
  virtual ~SymbolMath() = default;
  // The rotation the next steps apply: exp(i (a + b i)) for i < n <= 1024.
  virtual void rotation(int n, double a, double b) = 0;
  // Antenna x's 1024 samples, each times its rotation, to their carriers (fft.h), which are kept.
  virtual void carriers(int x, const uint16_t *re, const uint16_t *im) = 0;
  // Some of the carriers kept, by their bins in the FFT's order.
  virtual void bins(int x, std::span<const int> at, std::complex<float> *out) const = 0;
  // The band out of them (tables.h kBand carriers, from the lowest up), each times its rotation.
  virtual void band(int x, std::complex<float> *out) const = 0;
  // `syms` symbol periods of samples in a row, at most kPrefix: each sample times the conjugate of the one N later,
  // added to (fr, fi)[its place in the period]; the sum of their powers.
  virtual float prefix(const uint16_t *re, const uint16_t *im, int syms, float *fr, float *fi) const = 0;
  static constexpr int kPrefix = 4;  // (their sum is a 16-bit float's to hold, for full-scale samples too)
};

}  // namespace hdz
