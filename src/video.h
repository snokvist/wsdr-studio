// SPDX-License-Identifier: GPL-2.0-only
// The "video" tap (tap.h): analog video, FM composite (an FPV camera's transmitter, a video sender),
// decoded by fpvDROID's decoder (third_party/fpvdroid) to pictures, NTSC or PAL, in colour when it can.
// Continuous 20 and 40 MS/s spans only. Both of the adapter's antennas, where the run has them: joined by their
// noise, and how much of it they share, ahead of the decoder (fpvDROID's Combiner).
// Params: "merge" (a string) and "lead" (true / false): the taps with the same "merge" key merge their pictures into
// one, which the "lead" sends (docs/ANALOG-MERGE.md); each status then says "merge": {"share", "of"}.
// "comb" (true / false, on unless false): the decoder's comb filter, less false colour on fine detail for more of its
// noise (docs/FPV.md).
#pragma once

#include <cstdint>
#include <span>
#include <vector>

#include "tap.h"

namespace kp {
struct Frame;
}

namespace studio {

constexpr uint32_t kVideoMagic = 0x46565357u; // "WSVF" little-endian
constexpr size_t kVideoHeader = 32;

TapKind video_tap();

// One field of a decoder's picture (line-doubled, RGBX), as a binary video frame (slot and watch left 0);
// PAL by the frame's height. q: each frame row's noise over carrier (LineQuality::rows), sent a byte a field row:
// its signal over noise in quarter dB, 1 to 255 (0: not known: samples lost, or no q)
std::vector<uint8_t> encode_video(const kp::Frame &f, uint32_t seq, double t, float lock, bool colour,
                                  std::span<const float> q = {});

struct DecodedVideo {
  int slot = 0, width = 0, height = 0;
  bool colour = false, pal = false;
  uint32_t seq = 0, watch = 0;
  double t = 0;
  float lock = 0;
  const uint8_t *y = nullptr, *u = nullptr, *v = nullptr, *q = nullptr; // q: a byte a row (encode_video)
};
bool decode_video(const uint8_t *p, size_t n, DecodedVideo &out); // tests

} // namespace studio
