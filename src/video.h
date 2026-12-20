// SPDX-License-Identifier: GPL-2.0-only
// The "video" tap (tap.h): analog video, FM composite (an FPV camera's transmitter, a video sender),
// decoded by fpvDROID's decoder (third_party/fpvdroid) to pictures, NTSC or PAL, in colour when it can.
// Continuous 20 and 40 MS/s spans only. Both of the adapter's antennas, where the run has them: joined by their
// signal-to-noise ahead of the decoder (fpvDROID's Combiner).
// Params: "merge" (a string) and "lead" (true / false): several adapters on one transmitter as one picture. The taps
// with the same "merge" key give their decoders' fields to one merge (src/kp/field_merge.h: row by row, each row
// the mean of theirs weighted by how clean it came out, by the field's capture time); the one with "lead" sends the
// merged fields (alone, its own), the others send none. Each says its share in its status, "merge": {"share" (of the
// merged rows' weight, 0..1), "of" (how many adapters gave to them)}. Fields are matched by their capture times
// (BankMeta::t_utc), so the adapters' streams must carry them; a decoder still searching gives none but the lead's.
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
// without their vertical sync, since the decoder was made), "fields" (a second), "antennas" (with both: {"a", "b"},
// each one's signal-to-noise over the span in dB, about -99 where it is too weak to read).
#pragma once

#include <cstdint>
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
// PAL by the frame's height.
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

} // namespace studio
