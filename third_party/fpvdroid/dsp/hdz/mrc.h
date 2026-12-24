// Two antennas combined carrier by carrier (FrontEnd::equalize_symbol with two antennas).
//
// Each antenna is equalized by its own channel and the two are added, each with the weight that leaves the least noise in
// the sum: by its signal over its noise (maximal-ratio combining) where the antennas' noise is unrelated. It is not:
// part of what both receive beside the signal is one and the same noise, the adapter's own USB 3 link's mostly, with a
// fixed phase between the two paths, and added as if it were unrelated it adds up like a signal. MEASURED with nothing on
// air (four recordings, two phones): a coherence of 0.14 to 0.73, along the band more or less, and its phase the same all
// along. Told how alike the noise is, the weights set it against itself: h' R^-1 / (h' R^-1 h), h the
// two channels at a carrier and R the two noises' covariance.
//
// The weights are worked out with the channel, once per pilot cycle: a symbol is then two multiplies and a sum per
// carrier.
#pragma once
#include <complex>
#include <cstdint>
#include <span>

#include "channel.h"

namespace hdz {

// How alike the two antennas' noise is: E[a conj(b)] / sqrt(E|a|^2 E|b|^2) at carrier K of the band, a line along it,
// turned by a delay between the paths: (mid + slope K) exp(i turn K). (On the recordings the paths have no delay; a
// board that wifi-sdr measured has one of 146 ns.)
struct SharedNoise {
  std::complex<float> mid{}, slope{};
  float turn = 0;
  uint32_t reading = 0;  // counts them (0: none yet, nothing shared)
  // Where the antennas' signals over their noise add up to this much (25 dB), the empty carriers have the signal's own
  // spill on them more than noise: nothing is read from them, and what is known counts by half (less, the further over).
  static constexpr float kClear = 300;
};

// Reads it from the carriers the VTX leaves empty: the band's centre and either side of it.
class SharedNoiseMeter {
 public:
  // Those carriers of a symbol, as antennas a and b have them (bins(): where the FFT has them, natural order), before the
  // ramps the two have in common; dc: where the adapter's DC is among them (channel.h tells_noise). For one symbol in a
  // few, under kClear (FrontEnd::track).
  static constexpr int kBins = 4 * 22 + 11;
  static std::span<const int> bins();
  void symbol(const std::complex<float> *a, const std::complex<float> *b, float dc);
  const SharedNoise &now() const { return now_; }

 private:
  void read();
  static constexpr int kGroups = 5, kMean = 64, kEvery = 32;  // symbols: averaged over, and from one reading to the next
  struct Sum {
    std::complex<float> ab{};
    float a = 0, b = 0;
  };
  Sum s_[kGroups];
  int n_ = 0;
  SharedNoise now_;
};

class Mrc {
 public:
  // Both antennas' gains, with their weights in them, from their channels, each antenna's noise (its power on the empty
  // carriers, a running mean) and what the two share of it. share: as gains_from has it (channel.h), of the two together
  void weigh(const Channel ch[2], const float noise[2], const SharedNoise &shared, Gains out[2], float share[Channel::N]);

 private:
  float re_[Channel::N] = {}, im_[Channel::N] = {};  // `reading_`'s, at every carrier
  uint32_t reading_ = 0;
};

}  // namespace hdz
