#include "datalink.h"

#include <algorithm>
#include <cstring>

#include "tables.h"
#include "vec.h"

namespace hdz {
namespace {

// state = the last 6 input bits, newest in bit 0. States i and i + 32 (i < 32) both lead to 2i, with the input 0, and to
// 2i + 1, with 1. eu, ev: the two outputs of the step from i to 2i, as +-1 (u: delays 0, 2, 3, 5, 6; v: delays 0, 1, 2,
// 3, 6). Both codes take the newest input and the oldest, so the step from i + 32 to 2i and that from i to 2i + 1 put out
// the opposite, and that from i + 32 to 2i + 1 the same.
struct Code {
  float eu[32], ev[32];
  uint8_t crc8[256];  // the firmware's crc8tab: polynomial 0xD5
  Code() {
    for (int i = 0; i < 32; i++) {
      const auto tap = [&](int mask) { return __builtin_parity(i << 1 & mask) ? 1.0f : -1.0f; };  // bit k: k cells ago
      eu[i] = tap(0b1101101), ev[i] = tap(0b1001111);
    }
    for (int i = 0; i < 256; i++) {
      int c = i;
      for (int k = 0; k < 8; k++) c = (c & 0x80) ? ((c << 1) ^ 0xD5) & 0xFF : (c << 1) & 0xFF;
      crc8[i] = uint8_t(c);
    }
  }
};
const Code CODE;

// Was state s reached from its upper predecessor? A cell's word for the even states and one for the odd (hist_), as cell()
// leaves them: four states' answers a time, each four a bit under those before.
inline bool upper(const uint32_t (&words)[2], int s) {
  const int i = s >> 1;
  return words[s & 1] >> (8 * (i & 3) + 7 - (i >> 2)) & 1;
}

const uint8_t SYNC[6] = {1, 0, 0, 1, 1, 1};  // bits 2..7 of a block; inverted in place 0 of the 8-block cycle

}  // namespace

DataLink::DataLink() { reset(); }

void DataLink::reset() {
  std::fill(&pm_[0][0], &pm_[0][0] + 128, 0.0f);
  n_ = 0, synced_ = false, nb_ = 0, fill_ = 0, bad_sync_ = 0, nbuf_ = 0;
  osd_.status_repeats = 0;
}

void DataLink::push(const std::complex<float> *c) {
  // the picture's grid has these cells at 45 degrees + a quarter turn each; u and v are the two axes
  for (int i = 0; i < 3; i++) cell(c[i].imag(), c[i].real());
}

void DataLink::cell(float su, float sv) {
  const float *const was = pm_[n_ & 1];
  float *const now = pm_[~n_ & 1];
  i4 even{}, odd{};  // so far: bit 7 - g of each lane is the answer of the g-th four states
  for (int i = 0; i < 32; i += 4) {
    const f4 b = su * load4(CODE.eu + i) + sv * load4(CODE.ev + i), lo = load4(was + i), up = load4(was + 32 + i);
    const f4 e0 = lo + b, e1 = up - b, o0 = lo - b, o1 = up + b;  // to 2i, and to 2i + 1
    const i4 eu = e1 > e0, ou = o1 > o0;                           // (-1: from the upper)
    const f4 e = eu ? e1 : e0, o = ou ? o1 : o0;
    even = even + even - eu, odd = odd + odd - ou;
    store4(now + 2 * i, __builtin_shufflevector(e, o, 0, 4, 1, 5));
    store4(now + 2 * i + 4, __builtin_shufflevector(e, o, 2, 6, 3, 7));
  }
  const auto word = [](i4 v) { return uint32_t(v[0]) | uint32_t(v[1]) << 8 | uint32_t(v[2]) << 16 | uint32_t(v[3]) << 24; };
  hist_[n_ % HIST][0] = word(even), hist_[n_ % HIST][1] = word(odd);
  n_++;
  if (n_ < 128 + LAG || (n_ - LAG) % 128) return;
  // decide the 128 cells that are now LAG back, from the best state
  const int best = int(std::max_element(now, now + 64) - now);
  const float top = now[best];
  for (int i = 0; i < 64; i++) now[i] -= top;  // keep the metrics small
  uint8_t out[128 + LAG];
  int s = best;
  for (int i = 0; i < 128 + LAG; i++) {
    out[128 + LAG - 1 - i] = uint8_t(s & 1);
    s = (s >> 1) | (upper(hist_[(n_ - 1 - i) % HIST], s) ? 32 : 0);
  }
  for (int i = 0; i < 128; i++) bit(out[i]);
}

void DataLink::bit(uint8_t b) {
  if (synced_) {
    blk_[fill_++] = b ^ uint8_t(pol_);
    if (fill_ == 128) block(), fill_ = 0;
    return;
  }
  // 8 blocks back to back whose sync words are all right, one of them (place 0) inverted; the bits may all be
  // inverted too (a codeword's inverse is a codeword): the 7 alike give the polarity
  ring_[nb_++ % 1024] = b;
  if (nb_ < 1024) return;
  int odd = -1, ones = 0;
  for (int j = 0; j < 8; j++) {
    const uint64_t at = nb_ - 1024 + 128 * j + 2;
    const uint8_t x = ring_[at % 1024] ^ SYNC[0];
    for (int i = 1; i < 6; i++)
      if ((ring_[(at + i) % 1024] ^ SYNC[i]) != x) return;
    ones += x;
    if (x) odd = j;
  }
  if (ones != 1 && ones != 7) return;
  pol_ = ones == 7;
  if (pol_)
    for (int j = 0; j < 8; j++)
      if (ring_[(nb_ - 1024 + 128 * j + 2) % 1024] == SYNC[0]) odd = j;  // the one that is not inverted
  synced_ = true, fill_ = 0, bad_sync_ = 0, nb_ = 0;
  place_ = (8 - odd) % 8;  // of the block that starts now
}

void DataLink::block() {
  const int place = place_;
  place_ = (place_ + 1) % 8;
  for (int i = 0; i < 6; i++)
    if (blk_[2 + i] != (SYNC[i] ^ uint8_t(place == 0))) {
      if (++bad_sync_ == 4) synced_ = false;
      return;
    }
  bad_sync_ = 0;
  if (!(blk_[0] && blk_[1])) return;  // idle
  const uint8_t *idle = DL_IDLE[place];
  uint8_t pay[120];
  for (int i = 0; i < 120; i++) pay[i] = blk_[8 + i] ^ ((idle[1 + i / 8] >> (7 - i % 8)) & 1);
  for (int d = 0; d < 15; d++) {
    int v = 0;
    for (int i = 0; i < 8; i++) v = (v << 1) | pay[DL_PERM[8 * d + i]];
    byte(uint8_t(v));
  }
}

void DataLink::byte(uint8_t v) {
  buf_[nbuf_++] = v;
  const auto drop = [&](int k) { nbuf_ -= k, std::memmove(buf_, buf_ + k, size_t(nbuf_)); };
  // 56 80 type len data[len] crc0 crc1; the firmware's longest packet is 74 bytes
  for (;;) {
    if (nbuf_ && buf_[0] != 0x56) { drop(1); continue; }
    if (nbuf_ >= 2 && buf_[1] != 0x80) { drop(1); continue; }
    if (nbuf_ < 4) return;
    const int len = buf_[3], all = len + 6;
    if (all > 74) { osd_.bad++, drop(2); continue; }
    if (nbuf_ < all) return;
    uint8_t c0 = 0, c1 = 0;
    for (int i = 0; i < all - 2; i++) c0 ^= buf_[i], c1 = CODE.crc8[c1 ^ buf_[i]];
    if (c0 != buf_[all - 2] || c1 != buf_[all - 1]) { osd_.bad++, drop(2); continue; }
    osd_.packets++;
    packet(buf_[2], buf_ + 4, len);
    drop(all);
  }
}

void DataLink::packet(uint8_t type, const uint8_t *d, int n) {
  if (type == 0xFF) {
    if (n == 15) {
      osd_.status_repeats = osd_.have_status && osd_.status[0] == d[0] ? std::min(osd_.status_repeats + 1, 1000u) : 1;
      std::memcpy(osd_.status, d, 15), osd_.have_status = true;
    }
    return;
  }
  // an OSD row: a mask of the columns that hold a character, (30 x 16 only: 4 bytes marking where strings start,)
  // the characters, a bit per character for the second font page.
  // The screen is the goggles': 50 x 18 whatever the VTX's grid (hdzero-goggle src/core/msp_displayport.c,
  // parser_osd). Of a 30 x 16 row each string starts at column c * 427 >> 8 (30 -> 50) and runs on from there, blanks
  // included; "HD 30 x 16" sits 10 columns in and a row down. 53 x 20 is the VTX firmware's only: kept as it is.
  const int res = (type >> 5) & 3, row = type & 31;
  const bool hd = res == 1 || res == 3;
  const int in_cols = res == 1 ? 50 : res == 3 ? 53 : 30, in_rows = res == 1 ? 18 : res == 3 ? 20 : 16, text = hd ? 7 : 8;
  const int cols = res == 3 ? 53 : 50, rows = res == 3 ? 20 : 18;
  if (type >> 7 || row >= in_rows || n < text) return;
  int on = 0;
  for (int c = 0; c < in_cols; c++) on += d[c >> 3] >> (c & 7) & 1;
  if (text + on > n) return;
  const uint32_t loc = res == 0 ? uint32_t(d[4]) | uint32_t(d[5]) << 8 | uint32_t(d[6]) << 16 | uint32_t(d[7]) << 24 : 0;
  uint16_t line[Osd::COLS] = {};
  for (int c = 0, k = 0, w = 0; c < in_cols; c++) {
    uint16_t ch = 0;
    if (d[c >> 3] >> (c & 7) & 1) {
      const int at = text + on + (k >> 3);
      ch = uint16_t(d[text + k] + (at < n && (d[at] >> (k & 7) & 1) ? 256 : 0)), k++;
    }
    if (res == 0) {
      if (loc >> c & 1) w = c * 427 >> 8;
      line[w] = ch, w = w + 1 < 50 ? w + 1 : 0;
    } else {
      line[res == 2 ? c + 10 : c] = ch;
    }
  }
  const int to = res == 2 ? row + 1 : row;
  if (osd_.cols != cols || osd_.rows != rows) {
    std::memset(osd_.cell, 0, sizeof osd_.cell);
    osd_.cols = cols, osd_.rows = rows, osd_.serial++;
  }
  if (std::memcmp(osd_.cell[to], line, sizeof line)) std::memcpy(osd_.cell[to], line, sizeof line), osd_.serial++;
}

}  // namespace hdz
