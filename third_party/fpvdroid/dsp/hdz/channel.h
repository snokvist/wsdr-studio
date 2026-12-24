// The channel of one antenna, from its scattered pilots, and the equalizer's gains (FrontEnd::equalize_symbol).
//
// Every eighth carrier of the band (-444, -436 ... 444: the comb, 112 carriers) carries a scattered pilot in one symbol
// of four. A pilot is the same in every symbol that carries it: +-kPilotSize, by pilot_sign. So the pilots, their signs
// taken off, are the channel itself plus noise, and their mean over the symbols around the one equalized is the
// channel there: its size, its phase and which way up it is. (kepyur's estimate, and this one's until 2026-12-22, took
// the signs for unknown: it averaged the pilots squared and unwrapped the roots along the band. Where the channel had a
// notch, or turned fast, the wrong root turned every carrier from there on by 180 degrees; and a vote of the continual
// pilots had to say for each half of the band which way up it was.)
//
// MEASURED (docs/development.md, HDZero, "The scattered pilots"): the signs and the size are the same on the recordings
// of two VTXs and in 720p60, 1080p30, 540p90, 540p90 crop and the narrow band's 540p60.
#pragma once
#include <array>
#include <cmath>
#include <complex>
#include <span>

#include "tables.h"

namespace hdz {

// The pilots' size against the picture cells' mean (root mean square). (MEASURED: 1.324 to 1.336.)
inline constexpr float kPilotSize = 4.0f / 3;

// Their signs, by carrier from -444 on: the pseudo-random sequence s[c] = s[c - 2] ^ s[c - 11] (1: negative), DVB-T's
// pilots' sequence. The scattered pilots have every eighth of it, the continual ones (tables.h PILOTS) theirs.
inline constexpr std::array<float, kBand> kPilotSign = [] {
  std::array<bool, kBand> s{0, 1, 0, 1, 0, 1, 1, 0, 0, 0, 1};
  for (size_t c = 11; c < s.size(); c++) s[c] = s[c - 2] != s[c - 11];
  std::array<float, kBand> sign{};
  for (size_t c = 0; c < s.size(); c++) sign[c] = s[c] ? -1.0f : 1.0f;
  return sign;
}();

// A symbol whose scattered pilots count: its band, carriers -444 to 444, and the quarter of the comb they are on (comb
// carriers ph, ph + 4 ...).
struct PilotSymbol {
  const std::complex<float> *band;
  int ph;
};

// Of the band's carriers from -444 on (8 per comb gap; the last 7 are past the band):
struct Channel {
  static constexpr int N = 896;
  float re[N], im[N];  // a carrier as it comes for a pilot of size 1
  float power;         // its mean power over the comb carriers; 0: none (channel_from)
};
struct Gains {
  float re[Channel::N], im[Channel::N];  // what a carrier is multiplied by to be the cell sent, the cells' mean power being 1
};

// Whether an empty carrier, k, tells what the noise is on the others: not one within `apart` carriers of the samples' 0 Hz
// (dc, as a carrier). What the adapter adds after its DC filter is made up to 9 times as large there as the filter is
// undone (resample.h): MEASURED on two phones with nothing on air, the DC's carrier has 4 to 18 dB more noise than the
// rest, and the FFT's window has some of it on those beside it. On a channel tuned without a shift (R2 and R7) it is in
// the band's empty centre.
inline constexpr double kNearDc = 3;
inline bool tells_noise(int k, double dc, double apart = kNearDc) { return std::abs(k - dc) >= apart; }

// The channel from the pilots of `symbols`: those received of the symbols around the ones it is for. dc: where the
// samples' 0 Hz, the adapter's DC, is among the carriers (EqIn::dc). When too few were received to have two comb carriers
// next to each other it is 0 everywhere: the symbols it is for are noise.
void channel_from(std::span<const PilotSymbol> symbols, float dc, Channel &out);
// One antenna's gains from its channel (two antennas': mrc.h). noise: its power on the empty carriers; share: how much of
// a symbol's noise each carrier's cells have (1: the mean), by the channel: in a notch the gain raises it.
void gains_from(const Channel &ch, float noise, Gains &out, float share[Channel::N]);
// Each carrier's share of a symbol's noise from what its gain makes of the antennas' (`share`, kPilotSize over the signal's
// power there, times `noise`): with it each has the VTX's and the receiver's own error, kFloor, which no gain raises.
void share_out(float share[Channel::N], float noise);
inline constexpr float kFloor = 0.005f;  // (-23 dB: the constellation error of strong signals, -22 to -25)

}  // namespace hdz
