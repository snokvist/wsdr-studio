// fpvDROID: the look at a block of both antennas' samples that their weights go by (antenna_weights.h): stretches of
// it, spread over the block, as spectra, and over some of the bins how the two paths lie together. All of a block's spectra
// are taken at once, a signal to a lane of the vectors, in 32-bit floats or, from the bank's words, in 16-bit ones (lanes.h).
// MEASURED on an LG G7, a block of 2048 samples: Cortex-A75 1.5 us in 16-bit floats and 1.9 in 32-bit, where one stretch
// at a time took 4.1; Cortex-A55 4.7, 6.5 and 13.
#pragma once
#include <cstddef>
#include <cstdint>
#include <vector>

#include "half.h"
#include "iq_block.h"
#include "vec.h"

namespace kp::antenna_look {

// So many stretches of each path, of so many samples; stretch s of a block of n samples from sample stretch_at(s, n) on.
constexpr size_t kPoints = 64, kStretches = 4;
constexpr size_t stretch_at(size_t s, size_t n) { return (2 * s + 1) * n / (2 * kStretches) - kPoints / 2; }

// Where a spectrum has a bin (-32 to 31; 0 Hz: 0): they lie by their numbers' digits (base 4) read backwards.
constexpr uint8_t place_of(int bin) {
  const int k = bin < 0 ? bin + static_cast<int>(kPoints) : bin;
  return static_cast<uint8_t>(k % 4 * 16 + k / 4 % 4 * 4 + k / 16);
}

// The bins a look is summed up over, by their places: those of a band, and those of groups of a_group each, one after the
// other.
struct Bins {
  std::vector<uint8_t> band, groups;
  size_t a_group = 1;
};

// The look at a block of n samples, path A's at a and path B's at b: into out[0] A's power over the band, B's, and the real
// and the imaginary part of A times the conjugate of B, of all stretches together; the same of each group behind it.
void look(const cf *a, const cf *b, size_t n, const Bins &bins, v4f *out);
#if defined(__aarch64__)
// The same from a bank's words (path A's of those from a on, B's of those from b on: bank_paths.h), in 16-bit floats.
KP_HALF_CODE void look(const uint8_t *a, const uint8_t *b, size_t n, const Bins &bins, v4f *out);
#endif

}  // namespace kp::antenna_look
