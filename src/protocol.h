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
//   58 u16 sweep step (0xffff: not sweeping)   60 u32 sweep pass   64 u8[bins] avg   64+bins u8[bins] max
// A step row (bit 5) is a sweep step's held row (step_hold.h: mean of averages, max of maxima), its t and
// t_utc the step's first sample. It follows that step's ordinary rows.
// A dB value v is sent as clamp(round((v - db_min) / db_step), 0, 255).
// Other binary frames are the taps' (tap.h: their own magic, the view slot in byte 6; video.h).
#pragma once

#include <cmath>
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "dsp.h"

namespace studio {

double now_s(); // the server's monotonic clock (s): the "t" of rows and of taps' frames
double utc_to_now_s(double t_utc); // a UTC time (wsdr::utc_now()'s clock) on now_s()'s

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

// Streams: 0 .. kMaxStreams - 1 are this process's engines; a hub numbers its nodes' streams from
// kFirstRemoteStream (lan.h).
constexpr int kMaxStreams = 16, kFirstRemoteStream = kMaxStreams, kMaxRemoteStreams = 240;

// A row frame (magic, a whole header, and 2 * bins bytes after it when whole).
inline bool is_row(const uint8_t *p, size_t n) { return n >= kRowHeader && get_le<uint32_t>(p, 0) == kRowMagic; }
inline bool is_whole_row(const uint8_t *p, size_t n) {
  return is_row(p, n) && n == kRowHeader + 2 * static_cast<size_t>(get_le<uint32_t>(p, 12));
}
// How far a node's clock is ahead of this host's, as NTP finds it: from the fastest answer to "what time is it?" (off by half
// its round trip at most). It counts a little less with each later one, and not at all once one contradicts it: clocks
// drift, and NTP steps them.
struct NodeClock {
  double ahead = 0, trip = INFINITY; // s
  void answer(double took, double theirs, double ours) { // ours: this host's UTC when the answer came
    const double a = theirs - (ours - took / 2);
    if (took <= trip || std::abs(a - ahead) > (took + trip) / 2)
      trip = took, ahead = a;
    else
      trip *= 1.2;
  }
};
// A relayed row (lan.cpp): another stream number, and t on this host's clock (from t_utc, when known).
double retag_row(std::vector<uint8_t> &frame, int stream);
// Returns how far the sender's t was ahead of this host's, for a "wifi" event from the same host: its frames and marks
// are stamped on the rows' clock.
void retag_marks(nlohmann::json &wifi, double ahead);
// JSON as text, bad UTF-8 replaced (never thrown on).
std::string dump_safe(const nlohmann::json &j);

// What a row frame carries besides the Row: when, from which stream, which sweep step.
struct RowTags {
  double t = 0;     // now_s()
  double t_utc = 0; // when the row's samples were captured (0: unknown)
  int stream = 0;   // the engine (today's views A and B are streams 0 and 1)
  int step = -1;    // sweep step (-1: not sweeping) and its pass
  uint32_t pass = 0;
  bool step_row = false; // a sweep step's held row (step_hold.h), not one of the stream's
};
std::vector<uint8_t> encode_row(const Row &r, const RowTags &tags);

struct DecodedRow {
  int path = 0, gen = 0;
  bool gapped = false, offset = false, step_row = false;
  int stream = 0, step = -1;
  uint32_t pass = 0;
  uint32_t seq = 0, bins = 0;
  double t = 0, t_utc = 0, f0 = 0, df = 0;
  float db_min = 0, db_step = 0;
  std::vector<float> avg, max;
};
bool decode_row(const uint8_t *p, size_t n, DecodedRow &out); // tests

} // namespace studio
