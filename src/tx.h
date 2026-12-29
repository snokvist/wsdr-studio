// SPDX-License-Identifier: GPL-2.0-only
// What the "tx" command sends (Engine::transmit): a test tone, or a SigMF recording from the recordings folder.
#pragma once

#include <cstdint>
#include <fstream>
#include <string>
#include <vector>

namespace wsdr {
struct RxCaps;
}

namespace studio {

constexpr double kTxMinFileRate = 1e6; // (a stop sends what is buffered first: at most 0.3 s at this rate)
constexpr double kTxMaxFileRate = 5.85e6; // (every MT7922 that transmits takes it; more only with its bus overclocked: RxCaps::tx_rate_max)
constexpr int kTxPeak = 8192;          // 1/4 of full scale, up to which the transmit gain was measured

// Where a view may transmit, Hz; empty: this adapter doesn't. The library takes any frequency the card tunes; the studio offers these only.
std::vector<double> tx_frequencies(const wsdr::RxCaps &caps);

struct TxFile {
  std::string name; // without .sigmf-data
  double rate = 0, seconds = 0;
};
// The recordings in dir that the card can send (int16 I,Q at kTxMinFileRate to kTxMaxFileRate), newest name first
std::vector<TxFile> tx_files(const std::string &dir);

class TxSignal {
public:
  // The tone, at 5 MS/s: 0.1 MHz above the centre, where a carrier leak would be. No further off: the card holds each sample
  // until the next, so copies go out around every multiple of the rate (sinc), 34 dB down here but only 12 dB at 1 MHz
  TxSignal();
  // One of tx_files(dir), scaled so that the strongest sample of its first `seconds` is kTxPeak. Throws std::runtime_error.
  TxSignal(const std::string &dir, const std::string &name, double seconds);
  double rate() const { return _rate; }
  bool read(std::vector<int16_t> &iq); // fills it with the next samples (a file starts again at its end); false: unreadable

private:
  double _rate = 5e6, _scale = 1;
  std::vector<int16_t> _tone;
  size_t _pos = 0;
  std::ifstream _file;
};

} // namespace studio
