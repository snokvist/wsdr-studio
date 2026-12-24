// fpvDROID: the quarters of a bank lost on the way (wsdr::BankMeta::holes), for whoever takes such a bank: where
// they lie in it, and the noise the analog watch puts in them.
#pragma once
#include <cassert>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <iterator>

namespace kp {

// The stream hands on a bank that lost one or two of its four data packets on the way, with zeros in their places
// (wifi-sdr StreamCfg::keep_short; it used to drop the bank). The bank in samples: its first kAt come with the trailer
// (its prefix), then data packet k's kQuarter from kAt + k x kQuarter. (The numbers are spelled out here so that tools
// without the adapter's code can use them; radio.cpp holds them against wifi-sdr's.)
struct BankHoles {
  static constexpr size_t kBank = 8192, kAt = 16, kQuarter = 2044;
  static_assert(kAt + 4 * kQuarter == kBank);
  uint8_t bits = 0;  // bit k: quarter k is a hole

  explicit operator bool() const { return bits != 0; }
  int quarters() const { return __builtin_popcount(bits); }
  // The bank's runs of samples in turn, each one that came or a hole: f(from, to, hole). A bank without holes is one
  // run, all `samples` of it; one with holes has kBank samples.
  template <class F> void runs(size_t samples, F &&f) const {
    if (!bits) return f(size_t{0}, samples, false);
    assert(samples == kBank);
    size_t from = 0;
    bool hole = false;  // (the prefix came)
    for (int k = 0; k < 4; k++) {
      if (static_cast<bool>(bits >> k & 1) == hole) continue;
      const size_t at = kAt + static_cast<size_t>(k) * kQuarter;
      f(from, at, hole);
      from = at, hole = !hole;
    }
    f(from, kBank, hole);
  }

  // For the tests and tools that make such banks: the ten patterns of one and two holes, in turn; and zeros in the
  // holes of a bank's 64-bit words, as the stream hands it on.
  static BankHoles pattern(size_t i) {
    static constexpr uint8_t kPatterns[] = {0x1, 0x2, 0x4, 0x8, 0x3, 0x6, 0xC, 0x5, 0xA, 0x9};
    return {kPatterns[i % std::size(kPatterns)]};
  }
  void zero(uint8_t *words) const {
    runs(kBank, [&](size_t from, size_t to, bool hole) {
      if (hole) std::memset(words + 8 * from, 0, 8 * (to - from));
    });
  }
};

// Noise in the holes of one path of a bank (kBank samples at iq), as strong as the rest of the bank: uniform, at the rms
// of what came. For the analog watch, whose decoder takes what is in them as it comes while it acquires, and zeros
// for a field's end (radio_watch.cpp, Radio::watch_laid_out).
inline void noise_in_holes(std::complex<float> *iq, BankHoles holes, uint32_t &seed) {
  double power = 0;
  size_t n = 0;
  holes.runs(BankHoles::kBank, [&](size_t from, size_t to, bool hole) {
    if (hole) return;
    for (size_t i = from; i < to; i += 4) power += std::norm(iq[i]), n++;  // (every 4th: a level, not a sum to the bit)
  });
  // uniform in +-a has the rms a / sqrt(3): a = sqrt(3) x the rms of each of I and Q
  const float a = static_cast<float>(std::sqrt(1.5 * power / static_cast<double>(n)));
  const auto draw = [&] {
    seed = seed * 1664525u + 1013904223u;
    return (static_cast<float>(seed >> 8) / static_cast<float>(1u << 23) - 1) * a;
  };
  holes.runs(BankHoles::kBank, [&](size_t from, size_t to, bool hole) {
    if (!hole) return;
    for (size_t i = from; i < to; i++) {
      const float re = draw(), im = draw();  // (in this order, whatever the compiler)
      iq[i] = {re, im};
    }
  });
}

}  // namespace kp
