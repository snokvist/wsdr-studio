// SPDX-License-Identifier: GPL-2.0-only
// WebSocket protocol v1 between wsdr-studiod and the web UI.
//
// Text frames are JSON objects with a "type" (server -> client) or a "cmd" plus a numeric "id"
// (client -> server, answered by {"type":"ack","id"} or {"type":"error","id","msg"}).
// Binary frames carry spectrum rows, little-endian (version 2: 64-byte header):
//   off  0 u32 magic 'WSRW' (0x57525357)   4 u16 version (2)   6 u8 flags (bits 0-3: antenna 0 = A, 1 = B;
//   bit 5: step row; bit 6: offset crop; bit 7: gapped)   7 u8 run (low byte of the stream run: a new
//   value = new tuning/gain/rate)
//   off  8 u32 seq    12 u32 bins    16 f64 t (s, server monotonic)    24 f64 f0 (Hz, bin 0)
//   off 32 f64 df (Hz)   40 f32 db_min   44 f32 db_step   48 f64 t_utc (s since the Unix epoch, from the
//   bank's capture time: comparable between hosts; 0 if unknown)   56 u16 stream (which engine / adapter)
//   58 u16 0   60 u32 0   64 u8[bins] avg   64+bins u8[bins] max
// A step row (bit 5) is a sweep step's held row (step_hold.h: mean of averages, max of maxima): seq is
// (pass << 8) | step, t and t_utc the step's first sample. It follows that step's ordinary rows.
// A dB value v is sent as clamp(round((v - db_min) / db_step), 0, 255).
// Other binary frames are the taps' (tap.h: their own magic, the view slot in byte 6; video.h).
#pragma once

#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

#include "dsp.h"

namespace studio {

double now_s(); // the server's monotonic clock (s): the "t" of rows and of taps' frames

// little-endian fields of the binary frames (the hosts this runs on are little-endian)
template <class T> void put_le(std::vector<uint8_t> &b, size_t off, T v) { std::memcpy(b.data() + off, &v, sizeof v); }
template <class T> T get_le(const uint8_t *p, size_t off) {
  T v;
  std::memcpy(&v, p + off, sizeof v);
  return v;
}

constexpr int kProtocolVersion = 2;
constexpr uint32_t kRowMagic = 0x57525357u; // "WSRW" little-endian
constexpr size_t kRowHeader = 64;
constexpr float kDbMin = -150.f, kDbStep = 0.6f; // u8 0..255 covers -150 .. +3 dBFS

// stream: the engine written in the frame (-1: r.slot); t_utc: when the row's samples were captured
std::vector<uint8_t> encode_row(const Row &r, double t, int stream = -1, double t_utc = 0);

struct DecodedRow {
  int path = 0, gen = 0;
  bool gapped = false, offset = false, step_row = false;
  int slot = 0; // stream (engine): today's views A and B are streams 0 and 1
  uint32_t seq = 0, bins = 0;
  double t = 0, t_utc = 0, f0 = 0, df = 0;
  float db_min = 0, db_step = 0;
  std::vector<float> avg, max;
};
bool decode_row(const uint8_t *p, size_t n, DecodedRow &out); // tests

} // namespace studio
