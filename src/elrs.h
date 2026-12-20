// SPDX-License-Identifier: GPL-2.0-only
// ExpressLRS 2.4 GHz, the LoRa rates: one burst of samples -> symbols -> the 8 packet bytes -> stick values.
// What the bits go through was measured on a link (wifi-sdr FINDINGS "Two adapters at once"); the SX1280's
// "long interleaved 4/8" coding is not in its data sheet:
//   symbol value - 1 (the leading symbols of the SF >= 7 rates carry 2 bits less: value / 4, rounded);
//   Gray (v ^ v >> 1); the bits of all symbols in a row, low bit first: bit b of codeword c is number
//   16 * b + c; a codeword is LoRa's Hamming(8,4), b0 its top bit; two codewords a byte, low half first;
//   LoRa's whitening; then the ExpressLRS packet: type (2 bits) and the CRC's top 6 bits in byte 0, four
//   10-bit sticks in bytes 1..5, the switches in byte 6, the CRC's low byte in byte 7.
// The 14-bit CRC starts from a seed made of the link's binding phrase, so the seed a packet's CRC is right
// with (seed_of) is the same for every packet of one link and tells links apart; seed_matches says whether
// it is a given phrase's.
#pragma once

#include <array>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace studio::elrs {

constexpr double kBw = 812500.0; // every LoRa rate's chirp bandwidth, Hz
constexpr int kBytes = 8;

struct Mode {
  int rate_hz;      // packets a second
  int sf;           // a symbol is 2^sf chips of 1 / kBw
  int preamble;     // up-chirps before the sync word
  int payload_syms; // after the sync word, the 2.25 down-chirps and fine_syms
  int short_syms;   // leading payload symbols that carry sf - 2 bits
  int fine_syms;    // extra up-chirps of value 1 after the down-chirps (SF 5 and 6)
  int hop_every;    // packets on one channel
  double symbol_s() const { return double(1 << sf) / kBw; }
  double burst_s() const { return (preamble + 4.25 + fine_syms + payload_syms) * symbol_s(); }
};
const Mode *mode_for(int rate_hz); // 50 and 250 (measured); nullptr for the others

// The payload's symbol values for 8 bytes, and back. bytes_from_symbols corrects one wrong bit a codeword
// (fixed counts them) and fails on more.
void symbols_from_bytes(const uint8_t bytes[kBytes], const Mode &m, std::vector<int> &syms);
bool bytes_from_symbols(const int *syms, const Mode &m, uint8_t bytes[kBytes], int *fixed = nullptr);

uint16_t crc14(const uint8_t *data, size_t n, uint16_t seed);
uint16_t seed_of(const uint8_t bytes[kBytes]);             // the seed this packet's CRC is right with
void set_crc(uint8_t bytes[kBytes], uint16_t seed);        // (tests, and a transmitter's side)
std::array<uint8_t, 6> uid_of_phrase(const std::string &phrase);
// Is seed the phrase's? The firmware's OTA version (3, 4, ..) is folded into the seed: any of 0..15 counts.
bool seed_matches(uint16_t seed, const std::string &phrase, int *ota_version = nullptr);

enum : int { kSticks = 0, kData = 1, kSync = 2, kTelemetry = 3 }; // byte 0's low 2 bits
inline int packet_type(const uint8_t bytes[kBytes]) { return bytes[0] & 3; }
void sticks_of(const uint8_t bytes[kBytes], int ch[4]); // 0..1023 each; a stick packet's

// One burst's samples to its payload symbols. Not for two threads at once: one Demod each.
class Demod {
public:
  struct Info {
    double first_sample = 0; // where in x the preamble begins
    double cfo_hz = 0;       // the burst's carrier against f_off_hz
    float sharp = 0;         // the weakest payload symbol's peak, as its share of that symbol's spectrum
  };
  Demod(const Mode &m, double fs); // fs: 20, 40 or 80 MS/s (a multiple of 5); throws std::invalid_argument
  ~Demod();
  Demod(const Demod &) = delete;
  Demod &operator=(const Demod &) = delete;
  // x[0..n): one burst, at least 4 preamble chirps and the whole payload inside; f_off_hz: its channel's centre
  // in these samples. False when no preamble and sync word are found on that channel (a burst a channel away
  // is not taken: its carrier offset is out of range). A burst folded in from outside the span sits on a
  // channel like any other: the caller tells those by level.
  bool run(const std::complex<float> *x, size_t n, double f_off_hz, std::vector<int> &syms, Info *info = nullptr);

private:
  struct Impl;
  std::unique_ptr<Impl> _d;
};

// A packet found in a span's samples.
struct Packet {
  double t = 0;      // where its preamble begins (s), on the clock of feed's t_end ...
  double t_utc = 0;  // ... and on that of feed's utc_end
  double mhz = 0;    // its channel (2400.4 + k)
  double dur_us = 0; // the burst, as the detector saw it
  int rate_hz = 0;
  uint16_t seed = 0; // the seed its CRC is right with: its link's
  float db = 0;      // the burst over its channel's noise floor
  uint8_t bytes[kBytes] = {0};
};

// A whole span's samples to the packets of the ExpressLRS links in it. A short-time spectrum gives the power in
// each of the band's channels (2400.4 + k MHz, k = 0..79) every 51.2 us; a narrow burst of a rate's length on one
// channel is demodulated. A seed counts as a link from its third packet (after 7 s without one it starts again):
// before that, and for a burst that does not decode (not on a 2.5 MHz span: most are on no channel of it), missed()
// counts. (ExpressLRS 3 with "hybrid" switches: the seed is one per link. With
// "wide" switches a stick packet's CRC also takes in its place in the hop, 1 to the hop interval, which reads as
// another seed: one link comes out as several, its sticks apart from its telemetry. ExpressLRS 4: not tried.)
class Scanner {
public:
  Scanner();
  ~Scanner();
  Scanner(const Scanner &) = delete;
  Scanner &operator=(const Scanner &) = delete;
  // fs: 2.5, 5, 10, 20, 40 or 80 MS/s (anything else finds nothing); centre_hz: the samples' centre frequency.
  void reset(double fs, double centre_hz);
  // Contiguous samples, in order; t_end, utc_end: the times (s) just after the last one, on two clocks.
  void feed(const std::complex<float> *x, size_t n, double t_end, double utc_end, std::vector<Packet> &out);
  // Samples were lost before the next feed: no burst spans the hole (the channels' floors and the links stay).
  void gap();
  uint64_t missed(int rate_hz) const; // bursts of that rate's length that gave no packet, since the Scanner was made
  int channels() const;               // of the 80, those inside the span (+-0.4 MHz each)

private:
  struct Impl;
  std::unique_ptr<Impl> _d;
};

} // namespace studio::elrs
