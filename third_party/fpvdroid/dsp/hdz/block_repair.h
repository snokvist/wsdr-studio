// Repairing HDZero's blocks received badly: what decode_rows (blocks.cpp) does with a Hide (blocks.h).
//
// A wrong bit spoils one block of one frame: it breaks off from the blocks around it. Each block that has doubted bits
// (doubt.h) is judged by itself, in its own plane, by how it joins up with them. How badly a block fits is the product
// over its sides of 1 + its mean step to the pixels next to it over what is usual there: kHideStep levels, and the
// neighbour's own mean step from those pixels to its next ones in. The neighbours are as received, each side counting
// alike: one that is wrong itself speaks against every reading.
//
// A block under kHideFits for each side it has stays as it came whatever its doubts, and one without a doubt whatever
// it looks like. The others change for what joins up better by more than its handicap:
// - the block read again with one of its doubted bits turned, the one that would change it most, at kHideTurned (a
//   doubted bit is wrong once in seven to ten); not where so much is in doubt that one wrong bit is not likely to be all;
// - the block as it was last shown, at most kHideFrames frames in a row, so that no part of the picture stands still
//   for long: its handicap falls with the damage the block's doubted bits are expected to do (Doubted), from
//   kHideBefore with none to 1 at kHideEven levels and under it beyond.
// The block before is shown whatever it looks like in place of a block with every bit in doubt (its cells never came, as
// those past the end of the stream, or came in noise alone), and in a row where more than kHideGarbage of all blocks are
// doubted and do not fit: garbage, whose blocks tell nothing of each other. (That bounds what a bad signal costs, too.)
// Measured on the app's recordings (docs/development.md, HDZero, "Hiding blocks received badly").
#pragma once
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <cstring>

#include "../lanes.h"
#include "block_code.h"
#include "block_pixels.h"
#include "blocks.h"
#include "doubt.h"

namespace hdz::block {

constexpr float kHideStep = 4;                      // levels
constexpr float kHideFits = 3.2f;                   // for each side it has (steps of twice what is usual)
constexpr float kHideTurned = 3.8f, kHideBefore = 14.4f, kHideEven = 64;
constexpr float kHideGarbage = 0.8f;                // of a row's blocks
constexpr float kHideWrong = 0.15f;                 // the chance of being wrong a doubted bit is counted with
constexpr float kHideWorth = 12;                    // levels: a bit that would do less is not turned

// The doubts of a block of N cells, a bit for each of its stream bits and laid out as they are (a cell's doubts are its
// stream bits' places kDoubtShift up).
template <int N>
inline Bits doubted_bits(const uint8_t *cells) {
  return block_bits<N>(cells, kDoubtShift);
}
// Whether any of N cells (N >= 8) has a doubt, and whether all have every doubt (eight a word, the last eight
// overlapping).
struct Doubts {
  bool any, all;
};
template <int N>
inline Doubts doubts_of(const uint8_t *cells) {
  constexpr uint64_t EVERY = kAllDoubts * 0x0101010101010101u;
  uint64_t any = 0, all = EVERY;
  const auto take = [&](int c) {
    uint64_t w;
    __builtin_memcpy(&w, cells + c, 8);
    any |= w, all &= w;
  };
  for (int c = 0; c + 8 <= N; c += 8) take(c);
  if constexpr (N % 8 != 0) take(N - 8);
  return {(any & EVERY) != 0, all == EVERY};
}

// What a wrong bit of a block's header does: RMS levels, measured on rec-134602 (its first 20 frames, every third unit),
// each bit flipped in its blocks in turn.
constexpr float LUMA_HEADER[21] = {70.5f, 61.9f, 53.5f, 42.3f, 43.9f, 34.7f, 94.9f, 41.1f, 25.9f, 20.9f, 14.2f,
                                   16.7f, 15.0f, 67.2f, 13.6f, 9.3f,  15.4f, 3.6f,  2.4f,  0.2f,  0.2f};
constexpr float CHROMA_HEADER[10] = {51.7f, 41.6f, 22.9f, 13.7f, 11.2f, 26.1f, 4.5f, 3.1f, 0.1f, 0.1f};

// What a block's doubted bits would do to it if wrong, as the parse tells it the block's values (block_code.h D): a
// value's sign bit moves it by twice the value (a size of 0 standing for something from one side to the other), a bit of
// its size by its place's worth of steps, a bit the block does not read by nothing, and a bit of the block's header (the
// code and the groups' widths, which move every field after them) by what such a bit does on average.
struct Doubted {
  Bits doubt;    // the block's doubted bits, laid out as its stream bits
  int from = 0;  // where the word that head or group cut last begins
  // Of the values told so far, in the coefficients' units: what all their doubted bits would do; and the one bit that
  // would do most, and what (a lane each for every fourth value; of a size's bits only the first in doubt counts, those
  // after it do half as much or less).
  i4 all{}, most{}, bit{};
  uint64_t word(int p) { return from = p, doubt.from(p); }
  void value(uint64_t d, int sb, int at, int w, int32_t step, int32_t v) {
    const uint64_t m = (d << at) >> 1 >> (63 - w);
    const int32_t sign = int32_t(d >> (63 - sb) & 1) * 2 * std::abs(v);
    all[0] += sign + int32_t(m) * step;
    if (sign > most[0]) most[0] = sign, bit[0] = from + sb;
    if (m == 0) return;
    const int first = 63 - __builtin_clzll(m);
    if (step << first > most[0]) most[0] = step << first, bit[0] = from + at + w - 1 - first;
  }
#if defined(__aarch64__)
  void four(uint64_t d, i4 l, i4 w, int sb, i4 step, const int32_t *v) {
    const int32x4_t m = sizes4(d, l, w), zeros = vclzq_s32(m), st = (int32x4_t)step;
    const i4 sign = (i4)vandq_s32(signs4(d, sb), vshlq_n_s32(vabsq_s32(vld1q_s32(v)), 1));
    // (none in doubt: 32 zeros, a shift by -1, taken away again)
    const int32x4_t some = vreinterpretq_s32_u32(vtstq_s32(m, m));
    const i4 size = (i4)vandq_s32(vshlq_s32(st, vsubq_s32(vdupq_n_s32(31), zeros)), some);
    all += (i4)vmlaq_s32((int32x4_t)sign, m, st);
    const i4 does = sign > size ? sign : size;
    const i4 at = sign > size ? from + sb + i4{0, 1, 2, 3} : from + l + w - 32 + (i4)zeros;
    bit = does > most ? at : bit, most = does > most ? does : most;
  }
#endif
  // Once the block is parsed. As the RMS change of its pixels, in levels: what its doubted bits are expected to do, each
  // wrong with the chance kHideWrong; and the bit that would do most (-1: none would do kHideWorth).
  struct Damage {
    float expected;
    int worst;
  };
  // rms: the change for one unit of a coefficient; header: what each bit of the block's header does
  template <int H>
  Damage damage(float rms, const float (&header)[H]) const {
    float sum = 0, worst = kHideWorth;
    int turn = -1;
    const auto count = [&](float levels, int b) {
      if (levels > worst) worst = levels, turn = b;
    };
    for (int k = 0; k < 4; k++) sum += float(all[k]) * rms, count(float(most[k]) * rms, bit[k]);
    for (uint32_t b = uint32_t(doubt.x >> (128 - H)); b;) {
      const int i = __builtin_clz(b) - (32 - H);  // the header's bit i
      sum += header[i], count(header[i], i);
      b ^= 1u << (H - 1 - i);
    }
    return {kHideWrong * sum, turn};
  }
};

// The steps between the four pixels either side of an upright edge between blocks (p: the first pixel right of it, on the
// first of its 8 lines), added up over the lines: lane 0 from the second left of it to the first, 1 across it, 2 on.
inline i4 upright_steps(const int16_t *p, ptrdiff_t stride) {
  typedef int16_t s4 __attribute__((vector_size(8)));
  i4 sum{};
  for (int i = 0; i < 8; i++) {
    s4 v;
    __builtin_memcpy(&v, p + i * stride - 2, sizeof v);
#if defined(__aarch64__)
    sum = (i4)vabal_s16((int32x4_t)sum, (int16x4_t)v, vext_s16((int16x4_t)v, (int16x4_t)v, 1));
#else
    const i4 d = __builtin_convertvector(v, i4) - __builtin_convertvector(__builtin_shufflevector(v, v, 1, 2, 3, 3), i4);
    sum += d < 0 ? -d : d;
#endif
  }
  return sum;
}
// The steps from the N pixels at a[k] to those at b[k], added up: lane k.
template <int N>
inline i4 level_steps(const int16_t *const (&a)[4], const int16_t *const (&b)[4]) {
#if defined(__aarch64__)
  int32x4_t s[4];
  for (int k = 0; k < 4; k++) {
    uint32x4_t t = vpaddlq_u16(vreinterpretq_u16_s16(vabdq_s16(vld1q_s16(a[k]), vld1q_s16(b[k]))));
    if constexpr (N == 16) t = vpadalq_u16(t, vreinterpretq_u16_s16(vabdq_s16(vld1q_s16(a[k] + 8), vld1q_s16(b[k] + 8))));
    s[k] = vreinterpretq_s32_u32(t);
  }
  return (i4)vpaddq_s32(vpaddq_s32(s[0], s[1]), vpaddq_s32(s[2], s[3]));
#else
  i4 s{};
  for (int k = 0; k < 4; k++)
    for (int i = 0; i < N; i++) s[k] += std::abs(a[k][i] - b[k][i]);
  return s;
#endif
}

// What is around a block of WD pixels a line, and how badly a block fits in between: the one that is there, or another in
// its place.
template <int WD>
class Around {
 public:
  // px: the block's first pixel, its lines and its neighbours' `stride` apart. left, right: whether it has a neighbour
  // there, and then l, r the upright steps at that edge; above, below: the pixels next to it there, or null. (No
  // neighbour: the picture, or the rows judged together, end there. The block is held against itself, no step.)
  Around(const int16_t *px, ptrdiff_t stride, bool left, i4 l, bool right, i4 r, const int16_t *above,
         const int16_t *below)
      : left_(px - left), right_(px + WD - 1 + right), above_(above ? above : px),
        below_(below ? below : px + 7 * stride), stride_(stride),
        there_{float(left), float(right), float(above != nullptr), float(below != nullptr)} {
    const i4 v = level_steps<WD>({above_, px, below_, px + 7 * stride},
                                 {above_ - (above ? stride : 0), above_, below_ + (below ? stride : 0), below_});
    constexpr float A = kHideStep * (1 << FIX_BITS) * 8, B = kHideStep * (1 << FIX_BITS) * WD;  // (8 lines, WD columns)
    usual_ = f4{A, A, B, B} + __builtin_convertvector(i4{l[0], r[2], v[0], v[2]}, f4);
    steps_ = i4{l[1], r[1], v[1], v[3]};
  }
  bool fits() const { return misfit() <= all(1.0f + there_ * (kHideFits - 1)); }
  float misfit() const { return misfit(steps_); }
  // `as`: 8 lines of WD pixels
  float misfit(const int16_t *as) const {
    int32_t l = 0, r = 0;
    for (int i = 0; i < 8; i++)
      l += std::abs(as[i * WD] - left_[i * stride_]), r += std::abs(as[i * WD + WD - 1] - right_[i * stride_]);
    const i4 v = level_steps<WD>({as, as + 7 * WD, as, as}, {above_, below_, as, as});
    return misfit(i4{l, r, v[0], v[1]});
  }

 private:
  static float all(f4 f) { return f[0] * f[1] * (f[2] * f[3]); }
  float misfit(i4 steps) const { return all(1.0f + __builtin_convertvector(steps, f4) * (there_ / usual_)); }
  const int16_t *left_, *right_, *above_, *below_;  // the pixels next to the block
  ptrdiff_t stride_;
  f4 there_, usual_;  // left, right, above, below: 1 where it has a neighbour; the steps that are usual
  i4 steps_;          // ... and those of the block that is there
};

// What fits better than a block as it came, if anything: the block before; and, for when that may not be shown any
// more, the block read again with its stream bit `turn` turned (-1: that does not).
struct Better {
  bool before = false;
  int turn = -1;
  bool any() const { return before || turn >= 0; }
};

// What the Hide remembers of a block of N cells.
template <int N>
struct Kept {
  uint8_t *cells, &age;  // (Hide::shown, Hide::age)
  void shown(const uint8_t *came) const { age = 0, std::memcpy(cells, came, N); }
  // The block's cells came: it is shown as they are, or as `better` has it. Returns whether otherwise: then it is to be
  // drawn from `cells`.
  bool show(const uint8_t *came, Better better) const {
    if (better.before && age < kHideFrames) return age++, true;
    shown(came);
    if (better.turn < 0) return false;
    // (its stream bits are the cells' sign bits, two a cell, then their level bits)
    const int level = better.turn >= 2 * N, i = better.turn - level * 2 * N;
    cells[i / 2] ^= uint8_t(1 << (2 * level + i % 2));
    return true;
  }
};

// A doubted block that does not fit as it came: what fits better. a: what is around it; came: its N cells.
template <bool COLOUR, int N>
Better look_closer(const Around<COLOUR ? 16 : 8> &a, const uint8_t *came, const Kept<N> &kept) {
  constexpr int WD = COLOUR ? 16 : 8;
  const Bits x = block_bits<N>(came);
  Doubted doubted{doubted_bits<N>(came)};
  int32_t coef[32];
  if constexpr (COLOUR) chroma(x, coef, doubted);
  else luma(x, coef, doubted);
  const auto [damage, worst] = COLOUR ? doubted.damage(CHROMA_SCALE / 8, CHROMA_HEADER)
                                      : doubted.damage(LUMA_SCALE / 8, LUMA_HEADER);
  Better better;
  float least = a.misfit();
  int16_t as[8 * WD];
  if (worst >= 0 && damage <= 2 * kHideEven) {  // (more in doubt: one wrong bit is not likely to be all)
    draw_one<COLOUR>(x.turned(worst), as, WD);
    if (const float f = kHideTurned * a.misfit(as); f < least) least = f, better.turn = worst;
  }
  if (damage > 0 && kept.age != kHideNothing) {  // (0: its doubts are on bits it does not read)
    draw_one<COLOUR>(block_bits<N>(kept.cells), as, WD);
    better.before = std::pow(kHideBefore, 1 - std::min(damage / kHideEven, 2.0f)) * a.misfit(as) < least;
  }
  return better;
}

// A picture row as received, and what a Hide has to do with its blocks.
template <Unit K>
struct HideRow : Row<K> {
  using Row<K>::W;
  uint8_t *age, *shown;  // what the Hide remembers of its units
  // Of each unit, bit b: its block b is doubted, and still to be judged; and is shown otherwise than it came.
  uint8_t look[W / 16], other[W / 16];
  uint8_t cells[W / 16][K.cells()];  // of the units that have a doubt

  // the row begins: unit n of the Hide's is its first
  void begin(const Hide &hide, size_t n) { age = hide.age + 4 * n, shown = hide.shown + K.cells() * n; }
  template <int N>
  Kept<N> kept(int u, int b) const { return {shown + K.cells() * u + K.block_at(b), age[4 * u + b]}; }

  // Unit u came. Its blocks with no doubt are shown so; those with one wait for their neighbours.
  void note(int u, const uint8_t *unit) {
    constexpr int U = K.cells();
    look[u] = other[u] = 0;
    if (!doubts_of<U>(unit).any) {
      std::memset(age + 4 * u, 0, 4), std::memcpy(shown + U * u, unit, U);
      return;
    }
    std::memcpy(cells[u], unit, U);
    kp::each_of<4>([&](auto b) {
      const uint8_t *const block = unit + K.block_at(b);
      if (doubts_of<K.block(b)>(block).any) look[u] |= uint8_t(1 << b);
      else kept<K.block(b)>(u, b).shown(block);
    });
  }
  // The blocks shown otherwise than they came drawn so (once the row below has been judged by this one as received).
  void redraw(int units) {
    for (int u = 0; u < units; u++) {
      if (!other[u]) continue;
      kp::each_of<4>([&](auto b) {
        constexpr int N = K.block(b);
        if (other[u] >> b & 1) draw_one<(b >= 2)>(block_bits<N>(kept<N>(u, b).cells), this->block(u, b), W);
      });
    }
  }
};

// One plane's blocks of a row, side by side: B 0: the luma's, two a unit; 2: Cb; 3: Cr. above, below: the rows there, as
// received still (null: none).
template <Unit K, int B>
struct Plane {
  static constexpr bool COLOUR = B >= 2;
  static constexpr int W = Row<K>::W, WD = COLOUR ? 16 : 8, N = K.block(B), EACH = COLOUR ? 1 : 2;  // EACH: a unit
  HideRow<K> &row, *above, *below;
  int blocks;
  i4 steps{};  // the upright steps at the edge left of block `at`: the last edge asked for
  int at = 0;

  static int16_t *pixels(HideRow<K> &r, int x) { return r.block(x / EACH, B + x % EACH); }  // of block x
  i4 edge(int x) {
    if (x != at) steps = upright_steps(pixels(row, x), W), at = x;
    return steps;
  }
  Around<WD> around(int x) {
    const bool left = x > 0, right = x + 1 < blocks;
    const i4 l = left ? edge(x) : i4{}, r = right ? edge(x + 1) : i4{};
    const int16_t *const over = above ? pixels(*above, x) + 7 * W : nullptr;
    return {pixels(row, x), W, left, l, right, r, over, below ? pixels(*below, x) : nullptr};
  }
  // f(x, came, kept, bit) for each block x still to be judged: its cells as they came, what the Hide keeps of it, and its
  // bit in its unit's row.look and row.other.
  template <class F>
  void each(F f) {
    for (int x = 0; x < blocks; x++) {
      const int u = x / EACH, b = B + x % EACH;
      if (row.look[u] >> b & 1) f(x, &row.cells[u][K.block_at(b)], row.template kept<N>(u, b), uint8_t(1 << b));
    }
  }
  // Those that fit as they came are shown so, and judged. Returns how many are left.
  int misfits() {
    int n = 0;
    each([&](int x, const uint8_t *came, Kept<N> kept, uint8_t bit) {
      if (doubts_of<N>(came).all || !around(x).fits()) n++;
      else row.look[x / EACH] ^= bit, kept.shown(came);
    });
    return n;
  }
  // Judges those; garbage: they tell nothing of each other. Returns how many were received badly (HideCount).
  int judge(bool garbage) {
    int bad = 0;
    each([&](int x, const uint8_t *came, Kept<N> kept, uint8_t bit) {
      Better better{.before = true};  // (where nothing can be told of the block)
      if (!garbage && !doubts_of<N>(came).all) better = look_closer<COLOUR>(around(x), came, kept);
      bad += better.any();
      if (kept.show(came, better)) row.other[x / EACH] |= bit;
    });
    return bad;
  }
};

// Judges a row's doubted blocks. Returns how many were received badly (HideCount).
template <Unit K>
int judge(HideRow<K> &row, HideRow<K> *above, HideRow<K> *below, int units) {
  Plane<K, 0> y{row, above, below, 2 * units};
  Plane<K, 2> cb{row, above, below, units};
  Plane<K, 3> cr{row, above, below, units};
  const int misfits = y.misfits() + cb.misfits() + cr.misfits();
  if (misfits == 0) return 0;
  const bool garbage = float(misfits) > kHideGarbage * float(4 * units);
  return y.judge(garbage) + cb.judge(garbage) + cr.judge(garbage);
}

// Picture rows row0 <= r < row1 with a Hide. read(row, r) draws row r as it came, a note taken of each unit; paint(row, r)
// puts it on the picture. A row's blocks are judged once the row below it is in, and it is changed and painted once that
// one's have been, which go by this row as it came: three rows at a time.
template <Unit K, class Read, class Paint>
KP_LANE_FN inline void rows_repaired(int row0, int row1, int units, const Hide &hide, const Read &read,
                                     const Paint &paint) {
  HideRow<K> held[3];
  int bad = 0;
  for (int from = row0; from < row1; from += kHideRows) {
    const int to = std::min(from + kHideRows, row1);
    const auto row = [&](int r) { return r >= from && r < to ? &held[r % 3] : nullptr; };
    for (int r = from; r < to + 2; r++) {
      if (HideRow<K> *const now = row(r)) now->begin(hide, size_t(r) * units), read(*now, r);
      if (HideRow<K> *const now = row(r - 1)) bad += judge<K>(*now, row(r - 2), row(r), units);
      if (HideRow<K> *const now = row(r - 2)) now->redraw(units), paint(*now, r - 2);
    }
  }
  if (!hide.count) return;
  hide.count->blocks.fetch_add(uint64_t(row1 - row0) * units * 4, std::memory_order_relaxed);
  hide.count->bad.fetch_add(uint64_t(bad), std::memory_order_relaxed);
}

}  // namespace hdz::block
