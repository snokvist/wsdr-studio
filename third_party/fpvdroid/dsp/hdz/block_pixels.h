// HDZero's picture from its blocks' coefficients (block_code.h): the inverse DCT, a picture row's lines, their colour.
// (The block decoder's, blocks.cpp, and what repairs a block, block_repair.h.)
#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <type_traits>

#include "../lanes.h"
#include "arithmetic.h"
#include "block_code.h"
#include "eight.h"
#include "mode.h"
#include "tables.h"
#include "vec.h"

namespace hdz::block {

// A picture row's lines are kept in 16 bits, a level in 1 / 2^FIX_BITS, whatever the inverse DCT counts in: half the
// store its floats took, and eight pixels to a register on the way to bytes (colour_line). Values past +-2048 levels
// wrap or are cut off there: only a block of bit errors comes to them, and it shows other noise than it would have.
constexpr int FIX_BITS = 4;

// thumb's orthonormal 8-point DCT basis, in E's numbers (eight.h): d[k][n]; d2, the same patterns at the luma's width for
// the colour (its 8 samples a row span 16 pixels): each pixel's value at its place, sample n's centre lying between
// pixels 2n and 2n + 1, so the colour runs smoothly across a unit (kepyur's, and thumb's, had every value twice). How
// the goggles widen the colour their DVR cannot show (its own colour coding wipes out detail that fine), so this is
// the way that looks best; it costs nothing (the same table, other values).
template <class E>
struct Dct {
  typename E::T d[8][8], d2[8][16];
  Dct() {
    const auto basis = [](int k, double n) {  // pattern k at sample place n
      return E::from(std::sqrt(2.0 / 8) * std::cos(M_PI * (n + 0.5) * k / 8) / (k ? 1 : std::sqrt(2.0)));
    };
    for (int k = 0; k < 8; k++) {
      for (int n = 0; n < 8; n++) d[k][n] = basis(k, n);
      for (int m = 0; m < 16; m++) d2[k][m] = basis(k, (m - 0.5) / 2);
    }
  }
};
template <class E> inline const Dct<E> DCT{};

// The zigzag place of vertical frequency v, horizontal u (tables.h ZIGZAG the other way round).
constexpr std::array<std::array<uint8_t, 8>, 8> ZIGZAG_AT = [] {
  std::array<std::array<uint8_t, 8>, 8> at{};
  for (int k = 0; k < 64; k++) at[ZIGZAG[k].v][ZIGZAG[k].u] = uint8_t(k);
  return at;
}();

// Whether a block's first `sent` zigzag coefficients all lie in the corner horizontal + vertical frequency <= diag,
// vertical <= vmax.
constexpr bool in_corner(int sent, int diag, int vmax) {
  for (int k = 0; k < sent; k++)
    if (ZIGZAG[k].v + ZIGZAG[k].u > diag || ZIGZAG[k].v > vmax) return false;
  return true;
}

// Whether those coefficients have the one of horizontal frequency 0 for every vertical frequency up to vmax.
constexpr bool has_each_first(int sent, int vmax) {
  for (int v = 0; v <= vmax; v++)
    if (ZIGZAG_AT[v][0] >= sent) return false;
  return true;
}

// thumb._idct of a block's first SENT zigzag coefficients (all it can carry) x scale, in E's arithmetic, to 8 lines of WD
// values, `stride` apart: WD = 8, or 16 for the colour at the luma's width (Dct d2). The coefficients sit in a corner of
// the block: horizontal + vertical frequency <= DIAG, vertical <= VMAX. Along the lines first (per vertical frequency
// the sum of its coefficients' patterns, WD values), then down: line i and line 7 - i are the even vertical
// frequencies' sum plus and minus the odd ones'. Every coefficient sent is done, zero or not: skipping the zeros costs
// more in mispredicted branches than doing them. Which coefficient goes with which pattern is known when compiled
// (ZIGZAG_AT), so all of it is written out, each product a pattern times one lane of a register of coefficients: with
// the places read from a table filled at start-up the block decoder ran a third more instructions on arm64 (and took a
// sixth longer on an LG G7).
template <class E, int WD, int SENT, int DIAG, int VMAX>
KP_LANE_FN inline void idct(const int32_t *coef, float scale, int16_t *o, ptrdiff_t stride) {
  using V = typename E::V;
  static_assert(in_corner(SENT, DIAG, VMAX), "the sums below reach every coefficient sent");
  static_assert(has_each_first(SENT, VMAX), "each sum's first term, taken unasked, is a coefficient sent");
  static_assert(SENT % 8 == 0, "the coefficients fill whole vectors");
  constexpr int NV = WD / 8;
  const Dct<E> &dct = DCT<E>;
  const auto *const h = WD == 8 ? dct.d[0] : dct.d2[0];
  const auto scaled = [=](int k) KP_LANE_FN {
    i4 q;
    __builtin_memcpy(&q, coef + k, sizeof q);
    return __builtin_convertvector(q, f4) * scale;
  };
  V c[SENT / 8];  // coefficient k x scale: lane k % 8 of c[k / 8]
  for (int k = 0; k < SENT; k += 8) c[k / 8] = E::narrow(scaled(k), scaled(k + 4));
  // the patterns' values on lines 0 to 3 (and those after), read once (a store to o could be one to the table, for all
  // the compiler knows)
  V down[VMAX + 1];
  for (int v = 0; v <= VMAX; v++) down[v] = E::load(dct.d[v]);
  // along the lines: vertical frequency v's sum of its coefficients' patterns, on the 8 columns from 8 n
  const auto along = [&](auto v, int n) KP_LANE_FN {
    const auto term = [&](auto u) KP_LANE_FN {
      constexpr int k = ZIGZAG_AT[v][u];
      return E::load(h + u * WD + 8 * n) * E::template splat<k % 8>(c[k / 8]);
    };
    V sum = term(std::integral_constant<int, 0>());
    kp::each_of<DIAG - v>([&](auto i) KP_LANE_FN {
      if constexpr (ZIGZAG_AT[v][i + 1] < SENT) sum = sum + term(std::integral_constant<int, i + 1>());
    });
    return sum;
  };
  // down: lines i and 7 - i of the 8 columns from 8 n, from their sums
  const auto lines = [&](auto i, int n, const V (&sum)[VMAX + 1]) KP_LANE_FN {
    V even = sum[0] * E::template splat<i>(down[0]), odd = sum[1] * E::template splat<i>(down[1]);
    kp::each_of<VMAX - 1>([&](auto j) KP_LANE_FN {
      constexpr int v = j + 2;
      V &half = v % 2 ? odd : even;
      half = half + sum[v] * E::template splat<i>(down[v]);
    });
    const auto put = [&](int line, V v) KP_LANE_FN {
      const w8 q = E::template fixed<FIX_BITS>(v);
      __builtin_memcpy(o + line * stride + 8 * n, &q, sizeof q);  // (not std::memcpy, as in colour_line)
    };
    put(i, even + odd), put(7 - i, even - odd);  // (d[v][7 - i] = d[v][i], negated for odd v)
  };
  // (both passes for 8 columns before the next 8, so that their sums stay in registers)
  kp::each_of<NV>([&](auto n) KP_LANE_FN {
    V sum[VMAX + 1];
    kp::each_of<VMAX + 1>([&](auto v) KP_LANE_FN { sum[v] = along(v, n); });
    kp::each_of<4>([&](auto i) KP_LANE_FN { lines(i, n, sum); });
  });
}

// One line of a picture row to pixels: w (a multiple of 8) values of brightness - 128 and of the two colour
// differences (FIX_BITS) -> R, G, B, 255 bytes, each level the value clipped to 0..255 and truncated, as thumb has it
// (astype(uint8)). Written out several pixels a pass: the plain loop over pixels the compilers do vectorise, but
// clang for arm64 with the three levels narrowed to bytes and widened again. A function of its own, not inlined:
// inside the rows' clang found no registers free for the constants and made them anew at every pass. The weights:
// R = L + KR Cr, G = L - KGB Cb - KGR Cr, B = L + KB Cb.
constexpr float KR = 1.402f, KGB = 0.344f, KGR = 0.714f, KB = 1.772f;
#if defined(__aarch64__)
// arm64: in fixed point as it comes, eight pixels a pass: the weights' fractions by saturating multiplies (Q15: their
// whole 1s are additions), the clip to 0..255 by the narrowing shift, the store putting each pixel's four bytes
// together; the pointers step, so that no address is worked out in the loop.
constexpr int16_t q15(float x) { return int16_t(x * 32768 + 0.5f); }  // 0 <= x < 1
constexpr int16_t FIX_R = q15(KR - 1), FIX_GB = q15(KGB), FIX_GR = q15(KGR), FIX_B = q15(KB - 1);
[[gnu::noinline]] inline void colour_line(const int16_t *y, const int16_t *cb, const int16_t *cr, uint8_t *out, int w) {
  const int16x8_t mid = vdupq_n_s16(128 << FIX_BITS);
  uint8x8x4_t px;
  px.val[3] = vdup_n_u8(255);
  for (const int16_t *const end = y + w; y != end; y += 8, cb += 8, cr += 8, out += 32) {
    const int16x8_t L = vqaddq_s16(vld1q_s16(y), mid), b = vld1q_s16(cb), r = vld1q_s16(cr);
    px.val[0] = vqshrun_n_s16(vqaddq_s16(vqaddq_s16(L, r), vqdmulhq_n_s16(r, FIX_R)), FIX_BITS);
    const int16x8_t g = vqsubq_s16(vqsubq_s16(L, vqdmulhq_n_s16(b, FIX_GB)), vqdmulhq_n_s16(r, FIX_GR));
    px.val[1] = vqshrun_n_s16(g, FIX_BITS);
    px.val[2] = vqshrun_n_s16(vqaddq_s16(vqaddq_s16(L, b), vqdmulhq_n_s16(b, FIX_B)), FIX_BITS);
    vst4_u8(out, px);  // R, G, B, 255, pixel by pixel
  }
}
#else
// Four of a line's values, in levels; and four values as bytes' levels: clipped, then truncated.
inline f4 values(const int16_t *p) {
  int16_t v __attribute__((vector_size(8)));
  __builtin_memcpy(&v, p, sizeof v);
  return __builtin_convertvector(v, f4) * (1.0f / (1 << FIX_BITS));
}
inline i4 level(f4 v) {
  v = v < 0.0f ? f4{} : v;
  v = v > 255.0f ? f4{255.0f, 255.0f, 255.0f, 255.0f} : v;
  return __builtin_convertvector(v, i4);
}

// Four pixels a pass (x86-64, WebAssembly).
[[gnu::noinline]] inline void colour_line(const int16_t *y, const int16_t *cb, const int16_t *cr, uint8_t *out, int w) {
  for (int x = 0; x < w; x += 4) {
    const f4 L = values(y + x) + 128.0f, b = values(cb + x), r = values(cr + x);
    const i4 px = level(L + KR * r) | level(L - KGB * b - KGR * r) << 8 | level(L + KB * b) << 16 |
                  i4{-0x1000000, -0x1000000, -0x1000000, -0x1000000};
    // (the builtin, not std::memcpy: Android builds define _FORTIFY_SOURCE, whose checked memcpy is a call)
    __builtin_memcpy(out + 4 * x, &px, sizeof px);  // R, G, B, 255 in memory order (little-endian)
  }
}
#endif

// A coefficient -> levels, as the inverse DCT scales it (thumb's). The RMS change of a block's pixels for one unit of
// a coefficient is an eighth of it (the inverse DCT is orthonormal).
constexpr float LUMA_SCALE = 128.0f / 24576, CHROMA_SCALE = 127.0f / 1920;

// f<E>() in the arithmetic that is set (arithmetic.h): a call, built for it.
template <class F>
void in_arithmetic(F f) {
  if (default_arithmetic() == Arithmetic::Half) Eight16::run([=]() KP_LANE_FN { f.template operator()<Eight16>(); });
  else Eight32::run([=]() KP_LANE_FN { f.template operator()<Eight32>(); });
}

// A block's pixels from its stream bits, in E's arithmetic, to 8 lines `stride` apart: a luma block's 8 a line, a
// colour block's 16 (Dct d2).
template <class E, bool COLOUR>
KP_LANE_FN inline void draw(const Bits &x, int16_t *px, ptrdiff_t stride) {
  int32_t coef[COLOUR ? 16 : 32];
  if constexpr (COLOUR) chroma(x, coef);
  else luma(x, coef);
  const auto pixels = [&]() KP_LANE_FN {
    if constexpr (COLOUR) idct<E, 16, 16, 5, 4>(coef, CHROMA_SCALE, px, stride);
    else idct<E, 8, 32, 7, 6>(coef, LUMA_SCALE, px, stride);
  };
  if constexpr (std::is_same_v<E, Fours<true>>) E::run(pixels);  // (16-bit floats imitated: a call, it is long)
  else pixels();
}
// ... as a call, for the few blocks that are drawn again.
template <bool COLOUR>
void draw_one(const Bits &bits, int16_t *px, ptrdiff_t stride) {
  in_arithmetic([=, x = bits]<class E>() KP_LANE_FN { draw<E, COLOUR>(x, px, stride); });
}

// A picture row's lines: the first units x 16 columns of each, the colour at the luma's width. How far apart they are is
// a constant, the widest picture's of the modes with units of kind K: with the lines a mode's width apart, a variable,
// 720p60 took a tenth longer.
template <Unit K>
struct Row {
  static constexpr int W = largest([](const Mode &m) { return m.unit == K ? m.w : 0; });
  int16_t y[8][W], cb[8][W], cr[8][W];
  // block b of unit u (Unit::block), its first line
  int16_t *block(int u, int b) { return b < 2 ? &y[0][16 * u + 8 * b] : b == 2 ? &cb[0][16 * u] : &cr[0][16 * u]; }
  void note(int, const uint8_t *) {}  // a unit and its cells, once they are drawn: nothing here (block_repair.h HideRow)
};

}  // namespace hdz::block
