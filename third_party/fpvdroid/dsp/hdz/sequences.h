// The symbols a VTX sends without picture cells are two, and always the same: every carrier +-1 by a fixed pseudo-random
// sequence. One is the "sync", once a frame, its header's first symbol (the frame's symbol 3, where a 1080p30 VTX's
// header does not come late: mode.h). The other is the "fill": the rest of the header, and wherever in the picture the
// VTX had no cells ready. MEASURED on 14 recordings of two VTXs in five modes and both bands.
//
// So what a symbol is can be told by what was sent, in a fade that leaves nothing else to tell it by: against its
// sequence a symbol's 745 carriers add up as one. A symbol of cells never looks like one (sequence_of).
#pragma once
#include <array>
#include <cstddef>
#include <cstdint>

#include "tables.h"

namespace hdz {

enum class Sequence : uint8_t { None, Fill, Sync };

// A sequence's signs by carrier from -444 on: s[c] = s[c - 4] ^ s[c - 22] (1: negative), from its first 22, bit c of `seed`
constexpr std::array<float, kBand> sequence_signs(uint32_t seed) {
  std::array<bool, kBand> s{};
  std::array<float, kBand> sign{};
  for (size_t c = 0; c < s.size(); c++) {
    s[c] = c < 22 ? seed >> c & 1 : s[c - 4] != s[c - 22];
    sign[c] = s[c] ? -1.0f : 1.0f;
  }
  return sign;
}
inline constexpr std::array<float, kBand> kFill = sequence_signs(0x2f0a15), kSync = sequence_signs(0x102264);

// Which of the two an equalized symbol is: its carriers from -444 on, real and imaginary parts in turn (896 of them: the
// last 7, past the band, are not looked at but read).
// By the share of its power that is the sequence's, added up over 8 parts of the band, so that a channel estimate that a
// fade has turned along the band does not hide it. MEASURED: cells at most 0.041 (400 000 symbols of recordings, also
// with fades and noise added), noise alone 0.039 (400 000), the sequences 0.27 and over at 3 dB more noise than signal.
// (In a flight's deepest fades 2 symbols in 1000 lie between 0.04 and 0.1, too faint to say what they were.)
Sequence sequence_of(const float *z);

}  // namespace hdz
