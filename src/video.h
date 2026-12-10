// SPDX-License-Identifier: GPL-2.0-only
// The "video" tap (tap.h): analog video, FM composite (an FPV camera's transmitter, a video sender),
// decoded by kepyur's decoder (third_party/kepyur) to pictures, NTSC or PAL, in colour when it can.
// The 8812BU's continuous 20 and 40 MS/s spans only. Params: none.
//
// Binary video frame (little-endian), one field (the decoder line-doubles each field: every other line):
//   off  0 u32 magic 'WSVF' (0x46565357)   4 u16 version (1)   6 u8 slot   7 u8 flags (bit 0: colour,
//   bit 1: PAL)   8 u32 watch (tap.h)   12 u16 width   14 u16 height (this field's lines)   16 f64 t (s,
//   server monotonic)   24 f32 lock (locked fraction of the recent lines)   28 u32 seq
//   off 32 u8 Y[width * height], then U and V, each u8[(width / 2) * (height / 2)] (BT.601, full range,
//   chroma 128 = none)
// Status fields: "state" ("searching" / "locked"), "std" ("NTSC" / "PAL" once locked), "colour", "lock"
// (the fraction of recent lines that found their own sync pulse), "held" (the signal is too weak for that:
// the decoder holds the line grid by the fold of many lines, and "lock" says little), "coasted" (fields begun
// without their vertical sync, since the decoder was made), "fields" (a second).
//
// NTSC goes through a 5 MHz notch on the discriminator output (ntsc_notch). wifi-sdr's experimental FM video
// transmitter (an 8812BU's TX LO leak, tx_research/fmvideo) steps its carrier at 5 MS/s and holds each step,
// so every level carries a 5 MHz ripple of about twice its distance from the carrier. With the sync tip on
// the carrier, as analog goggles want it, white is far from it and the ripple is large: the colour mixer
// turns it into 1.42 MHz, which unsettles the burst and puts a texture on bright parts. A real transmitter has
// nothing there: the notch costs NTSC's colour 0.3 dB at 3.58 MHz and 0.9 dB at 4.2, and the luma is
// low-passed to 3 MHz anyway. Not PAL: its colour, at 4.43 MHz, would lose 1.7 dB.
#pragma once

#include <cstdint>
#include <vector>

#include "tap.h"

namespace kp {
struct Frame;
struct Biquad;
}

namespace studio {

constexpr uint32_t kVideoMagic = 0x46565357u; // "WSVF" little-endian
constexpr size_t kVideoHeader = 32;

TapKind video_tap();

// One field of a decoder's picture (line-doubled, RGBX), as a binary video frame (slot and watch left 0).
std::vector<uint8_t> encode_video(const kp::Frame &f, uint32_t seq, double t, float lock, bool colour);

struct DecodedVideo {
  int slot = 0, width = 0, height = 0;
  bool colour = false, pal = false;
  uint32_t seq = 0, watch = 0;
  double t = 0;
  float lock = 0;
  const uint8_t *y = nullptr, *u = nullptr, *v = nullptr;
};
bool decode_video(const uint8_t *p, size_t n, DecodedVideo &out); // tests

// The notch: one biquad, kNotchHz at Q kNotchQ (-3 dB from 4.6 to 5.4 MHz). b made for the discriminator's
// rate fs (20 MS/s: FrontEnd halves 40); false, b untouched, when the notch would not fit below fs / 2.
constexpr double kNotchHz = 5e6, kNotchQ = 4;
bool ntsc_notch(kp::Biquad &b, double fs);

} // namespace studio
