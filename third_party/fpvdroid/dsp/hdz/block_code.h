// HDZero's block format: a block's cells -> its stream bits -> its DCT coefficients. (The block decoder's, blocks.cpp,
// and what repairs a block, block_repair.h.)
#pragma once
#include <cstdint>
#include <cstring>

#include "tables.h"
#include "vec.h"
#if defined(__aarch64__)
#include <arm_neon.h>
#endif

namespace hdz::block {

// A block's stream bits packed into one word, the first bit at the top. Past the block's end every bit reads 0, at any
// position: so the goggles read a block whose fields run past its end (luma, below).
struct Bits {
  unsigned __int128 x;
  // the 64 bits from p, the first at the top
  uint64_t from(int p) const { return p < 128 ? uint64_t((x << p) >> 64) : 0; }
  int at(int i) const { return int(from(i) >> 63); }
  int num(int a, int w) const { return int(from(a) >> 1 >> (63 - w)); }  // w bits from a, first bit most significant
  Bits turned(int i) const { return {x ^ static_cast<unsigned __int128>(1) << (127 - i)}; }  // with bit i the other way
};

// Eight cells, loaded as one word -> their 16 sign bits (per cell I then Q, the first cell at the top) and, 16 bits
// higher, their 16 inner/outer bits the same way: each byte's two bits moved together in three halvings.
inline uint64_t gather8(uint64_t w) {
  w = __builtin_bswap64(w);  // (little-endian) the first cell at the top
  w = (w & 0x0505050505050505u) << 1 | (w >> 1 & 0x0505050505050505u);  // I before Q, inner before outer
  const auto halve = [](uint64_t t) {
    t = (t | t >> 6) & 0x000f000f000f000fu;
    t = (t | t >> 12) & 0x000000ff000000ffu;
    return (t | t >> 24) & 0xffff;
  };
  return halve(w & 0x0303030303030303u) | halve(w >> 2 & 0x0303030303030303u) << 16;
}

// The stream bits of a block of N cells (luma 22, chroma 9; 1080p30: 19 and 8): the sign bits cell by cell, I then Q,
// then the inner/outer bits the same way. Eight cells at a time; the last eight overlap the ones before. up: how far
// above a cell's stream bits those to gather lie (its doubts: doubt.h kDoubtShift).
template <int N>
inline Bits block_bits(const uint8_t *cells, int up = 0) {
  static_assert(N >= 8 && N <= 32, "a block's sign bits fit one word, its bits the 128");
  const auto gather = [&](int c) {  // the eight cells from cell c
    uint64_t w;
    __builtin_memcpy(&w, cells + c, 8);
    return gather8(w >> up);
  };
  uint64_t s = 0, m = 0;
  for (int c = 0; c + 8 <= N; c += 8) {
    const uint64_t g = gather(c);
    s = s << 16 | (g & 0xffff), m = m << 16 | g >> 16;
  }
  if constexpr (N % 8 != 0) {
    constexpr int r = 2 * (N % 8);  // the bits of the cells left
    constexpr uint64_t mask = (uint64_t(1) << r) - 1;
    const uint64_t g = gather(N - 8);
    s = s << r | (g & mask), m = m << r | (g >> 16 & mask);
  }
  return {(static_cast<unsigned __int128>(s) << 2 * N | m) << (128 - 4 * N)};
}

// A value from its sign bit and size: sign x size x step, and for a size of 0 the value `zero` stands for, by its sign
// (luma, below). ZERO_NONE: a 0 is 0.
struct Zero {
  int32_t plus, minus;
};
constexpr Zero ZERO_NONE{0, 0};
inline int32_t value(bool neg, int32_t mag, int32_t step, Zero zero) {
  const int32_t v = mag ? mag * step : neg ? zero.minus : zero.plus;
  return neg ? -v : v;
}

#if defined(__aarch64__)
// arm64, four of a block's fields at once (NEON), from the word g they are cut out of: sizes4's lane k the w[k] bits
// from bit l[k] (l[k] + w[k] <= 64), signs4's all ones where bit sb + k is set (the first at the top; sb + 3 < 32).
// Each size is cut by shifting its lane of g left by l, keeping the top 32 bits and shifting them right by 32 - w (by
// 32, a width of 0, NEON's shift gives 0).
inline int32x4_t sizes4(uint64_t g, i4 l, i4 w) {
  const uint64x2_t gg = vdupq_n_u64(g);
  const int32x4_t ls = (int32x4_t)l;
  const uint64x2_t lo = vshlq_u64(gg, vmovl_s32(vget_low_s32(ls))), hi = vshlq_u64(gg, vmovl_high_s32(ls));
  const uint32x4_t top = vshrn_high_n_u64(vshrn_n_u64(lo, 32), hi, 32);
  return vreinterpretq_s32_u32(vshlq_u32(top, vsubq_s32((int32x4_t)w, vdupq_n_s32(32))));
}
inline int32x4_t signs4(uint64_t g, int sb) {
  const uint32x4_t bit = {1u << 31, 1u << 30, 1u << 29, 1u << 28};
  return vreinterpretq_s32_u32(vtstq_u32(vdupq_n_u32(uint32_t(g >> 32) << sb), bit));
}

// Four values of a block, into out[0..3], each as value() has it: value k's sign is bit sb + k of g, its size the
// w[k] bits from bit l[k] of g (sizes4, signs4), its step step[k], and a size of 0 stands for zp[k] or, with the sign
// set, zm[k]. (Elsewhere head and group take the values one by one: four done lane by lane was slower, by a quarter
// with g++.)
inline void four(uint64_t g, i4 l, i4 w, int sb, i4 step, i4 zp, i4 zm, int32_t *out) {
  const int32x4_t mag = sizes4(g, l, w), neg = signs4(g, sb);
  const int32x4_t z = vbslq_s32(vreinterpretq_u32_s32(neg), (int32x4_t)zm, (int32x4_t)zp);
  const int32x4_t v = vbslq_s32(vceqzq_s32(mag), z, vmulq_s32(mag, (int32x4_t)step));
  vst1q_s32(out, vsubq_s32(veorq_s32(v, neg), neg));  // -v where the sign is set
}
#endif

// What the parse tells its values to (D below: Doubted, block_repair.h, which works out what the block's doubted bits
// would do to it, or NoDoubt, which does nothing and is no code): each value with where its sign bit and its size lie in
// the word head or group cuts from the block (D::word: its doubts, cut from the same bit), and its step. On arm64 four at
// a time (D::four, as four() has them), elsewhere one by one (D::value: the sign's bit sb, the size's w bits from at).

// A block's mean and its three level-1 values, into out[0..3]: their four sign bits from bit s, then their sizes one
// after another, the mean's lw.L bits wide (step mean_step, a 0 is 0) and the others' lw.w (step, zero). Returns the
// bit after them.
template <class D>
inline int head(const Bits &x, int s, Lw lw, int32_t mean_step, int32_t step, Zero zero, int32_t *out, D &dmg) {
#if defined(__aarch64__)
  const i4 at = s + 4 + lw.L * i4{0, 1, 1, 1} + lw.w * i4{0, 0, 1, 2};
  const i4 w = lw.L * i4{1, 0, 0, 0} + lw.w * i4{0, 1, 1, 1};
  const i4 st = i4{mean_step, step, step, step};
  four(x.from(0), at, w, s, st, i4{0, zero.plus, zero.plus, zero.plus}, i4{0, zero.minus, zero.minus, zero.minus}, out);
  dmg.four(dmg.word(0), at, w, s, st, out);
#else
  const uint64_t d = dmg.word(0);
  out[0] = value(x.at(s), x.num(s + 4, lw.L), mean_step, ZERO_NONE);
  dmg.value(d, s, s + 4, lw.L, mean_step, out[0]);
  for (int k = 0; k < 3; k++) {
    const int at = s + 4 + lw.L + k * lw.w;
    out[1 + k] = value(x.at(s + 1 + k), x.num(at, lw.w), step, zero);
    dmg.value(d, s + 1 + k, at, lw.w, step, out[1 + k]);
  }
#endif
  return s + 4 + lw.L + 3 * lw.w;
}

// A group of one block's values, into out[0..cnt - 1] (cnt 4 or 8): cnt sign bits, then cnt sizes one after another,
// those of the first half a bits wide and of the second half b (the luma's 8 to 11 have two widths, every other group
// one: a = b). A group with no width is not sent: it has no bits and its values are 0 (and so what dmg counts of
// them). Returns the next p. A group is at most 64 bits (8 values of 7), cut out of the stream once (zeros past the
// block's end); no branch for its values, because which groups a block has and how wide is as good as random
// (mispredicted branches were a quarter of the block decoder's time). Whether it is sent at all is one: a group not
// sent is not worked out, 2 to 10 % fewer arm64 instructions in the block decoder, at a branch that goes the other way
// than for the block before 25 to 45 % of the time in 720p60 and 1080p30 pictures (less in 540p90's fuller blocks).
template <class D>
inline int group(const Bits &x, int p, int32_t *out, int cnt, int a, int b, int32_t step, Zero zero, D &dmg) {
  if (a + b == 0) {
    std::memset(out, 0, size_t(cnt) * sizeof *out);
    return p;
  }
  const uint64_t g = x.from(p), d = dmg.word(p);
#if defined(__aarch64__)
  const i4 st = i4{} + step, zp = i4{} + zero.plus, zm = i4{} + zero.minus;
  if (cnt == 4) {
    const i4 l = 4 + a * i4{0, 1, 2, 2} + b * i4{0, 0, 0, 1}, w = a * i4{1, 1, 0, 0} + b * i4{0, 0, 1, 1};
    four(g, l, w, 0, st, zp, zm, out);
    dmg.four(d, l, w, 0, st, out);
  } else {
    const i4 l0 = 8 + a * i4{0, 1, 2, 3}, l1 = 8 + 4 * a + b * i4{0, 1, 2, 3}, w0 = i4{} + a, w1 = i4{} + b;
    four(g, l0, w0, 0, st, zp, zm, out);
    four(g, l1, w1, 4, st, zp, zm, out + 4);
    dmg.four(d, l0, w0, 0, st, out);
    dmg.four(d, l1, w1, 4, st, out + 4);
  }
#else
  for (int k = 0, at = cnt; k < cnt; k++) {
    const int w = k < cnt / 2 ? a : b;
    out[k] = value(g >> (63 - k) & 1, int32_t((g << at) >> 1 >> (63 - w)), step, zero);
    dmg.value(d, k, at, w, step, out[k]);
    at += w;
  }
#endif
  return p + cnt + cnt / 2 * (a + b);
}

// The parse of a block for its values alone.
struct NoDoubt {
  uint64_t word(int) const { return 0; }
  void value(uint64_t, int, int, int, int32_t, int32_t) {}
  void four(uint64_t, i4, i4, int, i4, const int32_t *) {}
};

// How a block's values are coded, past what kepyur's notes had (found 2026-12-10 against a goggles' DVR of frames this
// decoder also had off the air: H.264, 540p90 crop, 250 000 blocks; docs/development.md "HDZero block format").
//
// The VTX holds each coefficient as a whole number of low bits (LOW: 256 for the three level-1 values, 512 for 4 to
// 15, 768 for 16 to 31) and sends its sign and its size with some low bits dropped: 2 for 1 to 7, and for the later
// groups by how many of the block's bits are used before the group starts, more dropped in a block that is filling
// up: 8 to 11 and 12 to 15 drop 2, or 3 when more than 64 bits come before; 16 to 23 none, 1 past 48, 2 past 64; 24
// to 31 none. So a group's step is LOW << dropped (step_8, step_16). The switch is sharp in the DVR (the values
// double from one start bit to the next) and the stream shows it by itself: of the sizes of 0, the share with the
// sign bit set is 3 in 7 where 2 bits are dropped, 7 in 15 for 3, 1 in 3 for 1, none for 0 (a 0 counts as positive),
// in 720p60 and 1080p30 as well, at the same bits 48 and 64 (1080p30's blocks are 76 bits).
//
// A size of 0 with low bits dropped is not a 0: the sign says which side. The goggles draw it as the middle of the
// values a size of 0 covers at the group's usual 2 dropped bits, +1.5 and -2 low bits (0 to 3, and -3 to -1), in
// either state of 8 to 15; a size of m >= 1 as m steps. 16 to 31 usually drop none, and there a 0 is a 0 (16 to 23
// too where they drop some).
//
// Bits past the block's end read 0, for a field that is cut and for one that lies wholly past it: a size cut by the
// end counts with what it has (the DVR has 2 and 4 steps there, not 0), and a coefficient of a group with a width
// whose bits are all past the end is a size of 0 with a plus sign (the DVR has about +1 low bit there, and 0 where
// the group's width is 0).
constexpr int32_t LOW_1 = 256, LOW = 512, LOW_HIGH = 768;
constexpr Zero ZERO_1{LOW_1 * 3 / 2, LOW_1 * 2}, ZERO{LOW * 3 / 2, LOW * 2};
inline int32_t step_8(int p) { return p > 64 ? LOW << 3 : LOW << 2; }  // 8 to 11, 12 to 15, starting at bit p
inline int32_t step_16(int p) { return p > 64 ? LOW_HIGH << 2 : p > 48 ? LOW_HIGH << 1 : LOW_HIGH; }  // 16 to 23

// A luma block's 32 coefficients, zigzag order, 0 where not sent. Its first 21 bits are the code of its mean's and
// level-1 values' widths (LUMA_TAB), then the widths of 4 to 7, 8 to 11 (two: CFIELD), 12 to 15, 16 to 23 and 24 to 31.
// dmg: each value is told to it (D above).
template <class D = NoDoubt>
void luma(const Bits &x, int32_t out[32], D &&dmg = {}) {
  const int w4 = x.num(6, 3), w12 = x.num(13, 3), w16 = x.num(16, 3), w24 = x.num(19, 2);
  const Ab w8 = CFIELD[x.num(9, 4)];
  int p = head(x, 21, LUMA_TAB[x.num(0, 6)], DC_STEP * 8, LOW_1 << 2, ZERO_1, out, dmg);
  p = group(x, p, out + 4, 4, w4, w4, LOW << 2, ZERO, dmg);
  p = group(x, p, out + 8, 4, w8.a, w8.b, step_8(p), ZERO, dmg);
  p = group(x, p, out + 12, 4, w12, w12, step_8(p), ZERO, dmg);
  p = group(x, p, out + 16, 8, w16, w16, step_16(p), ZERO_NONE, dmg);
  group(x, p, out + 24, 8, w24, w24, LOW_HIGH, ZERO_NONE, dmg);
}

// A colour block's 16: its mean, the three level-1 values, 4 to 7 and 8 to 15, coded as the luma's with low bits of
// 40 throughout and 2, 1 and 0 of them dropped (steps 160, 80 and 40; the stream's sizes of 0 have the sign bit set
// 0.40, 0.32 and 0.01 of the time). The DVR bears out 1 to 7, with the zeros at the middle of what they cover (+1.5
// and -2 low bits at 2 dropped, +0.5 and -1 at 1). 8 to 15 it cannot show (its colour is at half the lines): their
// step is the format's own logic, borne out by how often they are not 0 (half the time in calm blocks, as the luma's
// 24 to 31 on their low bits).
constexpr int32_t CLOW = 40;
constexpr Zero CZERO_1{CLOW * 3 / 2, CLOW * 2}, CZERO_4{CLOW / 2, CLOW};
template <class D = NoDoubt>
void chroma(const Bits &x, int32_t out[16], D &&dmg = {}) {
  const int code = x.num(0, 5), w4 = x.num(5, 3), w8 = x.num(8, 2);
  const bool colour = code != 0;  // code 0: no mean or level-1 values (all 0), nor sign bits for them
  int p = head(x, 10, colour ? LUMA_TAB[code] : Lw{0, 0}, CDC_STEP * 8, CLOW << 2, colour ? CZERO_1 : ZERO_NONE, out,
               dmg);
  p = group(x, colour ? p : 10, out + 4, 4, w4, w4, CLOW << 1, CZERO_4, dmg);
  group(x, p, out + 8, 8, w8, w8, CLOW, ZERO_NONE, dmg);
}

}  // namespace hdz::block
