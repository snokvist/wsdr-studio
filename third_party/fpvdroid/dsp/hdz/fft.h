#pragma once
#include <complex>
#include <cstdint>

namespace hdz {

// 1024-point forward FFT, X[k] = sum x[n] exp(-2 pi i k n / 1024), natural order in and out, on split real /
// imaginary arrays: the result is left in (tr, ti); (re, im) is overwritten.
void fft1024(float *re, float *im, float *tr, float *ti);
// The same in 16-bit floats (their bits): where has_half() (arithmetic.h). Its error is 61 dB under the output at any
// level; |input| up to 32 at its peaks stays in range.
void fft1024(uint16_t *re, uint16_t *im, uint16_t *tr, uint16_t *ti);
// The 32-bit one on one array, in place (the test transmitter, checks).
void fft1024(std::complex<float> *x);

}  // namespace hdz
