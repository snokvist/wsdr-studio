// fpvDROID HDZero: the band's samples as the resampler writes them and the front end keeps them: 16-bit floats (their
// bits: ../half.h) on every machine, real and imaginary parts apart; the ADC's 2048 steps are 16. Half the memory of
// 32-bit ones, for an error 66 dB under the signal.
#pragma once
#include <cstddef>
#include <cstdint>
#include <vector>

namespace hdz {

struct Samples {
  std::vector<uint16_t> re, im;
  explicit Samples(size_t n = 0) : re(n), im(n) {}
  size_t size() const { return re.size(); }
  void resize(size_t n) { re.resize(n), im.resize(n); }
};

}  // namespace hdz
