// fpvDROID decoder: the arithmetic a pass over a line is done in, so that the pass is written once for both: four
// 32-bit floats to a vector (Lanes32: any machine, vec.h), or eight 16-bit ones (Lanes16: an arm64 core that has
// ARMv8.2's FP16, half.h). A pass takes one of the two as its template argument N and goes N::kN entries at a time, in
// N::V vectors with the plain operators, which the compiler makes FP16 instructions of in the functions built for them.
//
// Those functions are Lanes16's run() and each() (KP_HALF_CODE). They take the pass as a lambda, which is not itself
// compiled for FP16 and has to become part of them: hence KP_LANE_FN on it, and on all it calls. It captures by value
// ([=]), and what it needs of an object are locals: run() and each() stay calls of their own in Lanes16, and through a
// reference every pointer and constant would be loaded again after every store.
#pragma once

#include <array>
#include <cstdint>
#include <cstring>
#include <utility>

#include "half.h"
#include "pixels.h"
#include "vec.h"

#define KP_LANE_FN __attribute__((always_inline))

namespace kp {

template <typename V> KP_LANE_FN inline V vmin(V a, V b) { return a < b ? a : b; }
template <typename V> KP_LANE_FN inline V vmax(V a, V b) { return a > b ? a : b; }
template <typename V> KP_LANE_FN inline V vabs(V a) { return vmax(a, -a); }
// Is any of a's lanes over b's?
template <typename V> KP_LANE_FN inline bool any_over(V a, V b) {
  typedef int64_t Halves __attribute__((vector_size(16)));
  const Halves h = reinterpret_cast<Halves>(a > b);
  return (h[0] | h[1]) != 0;
}

// f(0), f(1) ... f(n - 1), each number a constant of its own type: for loops whose steps want it at compile time
template <int n, typename F> KP_LANE_FN inline void each_of(F f) {
  [&]<int... I>(std::integer_sequence<int, I...>) KP_LANE_FN {
    (f(std::integral_constant<int, I>()), ...);
  }(std::make_integer_sequence<int, n>());
}

// p[0 .. n) with its ends held for k entries either side: p has that much room before and after it
template <typename T> inline void hold_ends(T *p, int n, int k) {
  const T first = p[0], last = p[n - 1];
  for (int i = 0; i < k; i++) p[-1 - i] = first, p[n + i] = last;
}

struct Lanes32 {
  using T = float;  // a value as an array keeps it
  using Whole = uint32_t;  // a whole number as large
  using V = v4f;
  using Px = v4u;
  static constexpr int kN = 4;
  static constexpr bool kHalf = false;
  static constexpr int kFirVectors = 2;     // vectors of outputs a filter's pass makes side by side
  static constexpr float kTiny = 1e-12f;    // the least a sum of weights is divided by
  static constexpr float kMost = 1e30f;     // the largest a colour is multiplied by
  static constexpr float kFull = 1;         // what rgb() and grey() take for a full byte
  static T from(double v) { return static_cast<float>(v); }
  static float value(T v) { return v; }
  KP_LANE_FN static V load(const T *p) { return load4(p); }
  KP_LANE_FN static void store(T *p, V v) { store4(p, v); }
  // four entries, as 32-bit floats whatever the arithmetic
  KP_LANE_FN static v4f load_wide(const T *p) { return load4(p); }
  KP_LANE_FN static void store_wide(T *p, v4f v) { store4(p, v); }
  KP_LANE_FN static V all(float x) { return all4(x); }
  KP_LANE_FN static V over(V v) { return all4(1.f) / v; }
  // 3 kN 32-bit floats from p on: every third from the first on, from the second, from the third
  KP_LANE_FN static std::array<V, 3> thirds(const float *p) {
#if defined(__aarch64__)
    const float32x4x3_t t = vld3q_f32(p);
    return {t.val[0], t.val[1], t.val[2]};
#else
    const V a = load4(p), b = load4(p + 4), c = load4(p + 8);
    const V ab = __builtin_shufflevector(a, b, 1, 2, 4, 5), bc = __builtin_shufflevector(b, c, 2, 3, 5, 6);
    return {__builtin_shufflevector(a, bc, 0, 3, 4, 6), __builtin_shufflevector(ab, bc, 0, 2, 5, 7),
            __builtin_shufflevector(ab, c, 1, 3, 4, 7)};
#endif
  }
  // of 4 vectors, each four entries added up, one four after the other
  KP_LANE_FN static V fours(const V *a) { return pairs(pairs(a[0], a[1]), pairs(a[2], a[3])); }
  // every second entry of a and then of b, from the first or the second on; the same from p on
  KP_LANE_FN static V evens(V a, V b) { return __builtin_shufflevector(a, b, 0, 2, 4, 6); }
  KP_LANE_FN static V odds(V a, V b) { return __builtin_shufflevector(a, b, 1, 3, 5, 7); }
  KP_LANE_FN static V every_second(const T *p) { return evens(load(p), load(p + kN)); }
  // a's and b's entries by turns, the first kN of them and the rest
  KP_LANE_FN static V turns(V a, V b) { return __builtin_shufflevector(a, b, 0, 4, 1, 5); }
  KP_LANE_FN static V turns_on(V a, V b) { return __builtin_shufflevector(a, b, 2, 6, 3, 7); }
  // the entries one before now's, prev being the kN before those; and entry I of v, kN times
  KP_LANE_FN static V before(V prev, V now) { return __builtin_shufflevector(prev, now, 3, 4, 5, 6); }
  template <int I> KP_LANE_FN static V splat(V v) { return __builtin_shufflevector(v, v, I, I, I, I); }
  // kN 32-bit floats at p; and v's entries as such, four at a time: f(where in v they are, the four)
  KP_LANE_FN static V from_floats(const float *p) { return load4(p); }
  template <typename F> KP_LANE_FN static void wide(V v, F f) { f(0, v); }
  // A row's entries from p on, K vectors of them, for a filter's windows: from<At>(v) is the kN from entry At + kN v on
  template <int K> struct Windows {
    const T *p;
    KP_LANE_FN explicit Windows(const T *at) : p(at) {}
    template <int At> KP_LANE_FN V from(int v) const { return load(p + At + kN * v); }
  };
  // kN pixels, 0 to kFull
  KP_LANE_FN static Px rgb(V r, V g, V b) { return rgb_px(r, g, b); }
  KP_LANE_FN static Px grey(V y) { return grey_px(y); }
  KP_LANE_FN static void store_px(uint32_t *row, const Px &p) { std::memcpy(row, &p, sizeof p); }

  // f(): the loops of a pass
  template <typename F> static void run(F f) { f(); }
  // A pass over n entries of some rows (a multiple of kN): get(x) works out what belongs at x .. x + kN - 1 and
  // put(x, .) stores it. Two vectors a pass, both worked out before either is stored, so that the compiler takes them
  // side by side (each step for the one and then for the other, their loads and stores in pairs). A vector's steps hang
  // on one another from its loads to its stores, and a phone's core gets through two such chains side by side sooner
  // than through one and then the other: the comb's pass is 173 instructions for 8 pixels on arm64 so, where one
  // vector a pass is 80, and with the other passes written so the decoder takes 2 % less time on an LG G7.
  template <typename G, typename P> static void each(int n, G get, P put) {
    int x = 0;
    for (; x + 8 <= n; x += 8) {
      const auto a = get(x), b = get(x + 4);
      put(x, a);
      put(x + 4, b);
    }
    for (; x < n; x += 4) put(x, get(x));
  }

  // a's neighbours added, then b's (arm64 has an instruction for it, which clang does not make of the shuffles)
  KP_LANE_FN static V pairs(V a, V b) {
#if defined(__aarch64__)
    return vpaddq_f32(a, b);
#else
    return __builtin_shufflevector(a, b, 0, 2, 4, 6) + __builtin_shufflevector(a, b, 1, 3, 5, 7);
#endif
  }
};

#if defined(__aarch64__)
struct Lanes16 {
  using T = uint16_t;  // (its bits: half.h)
  using Whole = uint16_t;
  typedef _Float16 V __attribute__((vector_size(16)));
  using Px = uint8x8x4_t;
  static constexpr int kN = 8;
  static constexpr bool kHalf = true;
  static constexpr int kFirVectors = 3;
  static constexpr float kTiny = 1.f / 32768;  // (its reciprocal is a 16-bit float still)
  static constexpr float kMost = 100;          // (times kFull and a colour's share of a pixel it still is one)
  static constexpr float kFull = 255;
  static T from(double v) { return half::to16(v); }
  static float value(T v) { return half::to32(v); }
  KP_LANE_FN static V load(const T *p) {
    V v;
    std::memcpy(&v, p, sizeof v);
    return v;
  }
  KP_LANE_FN static void store(T *p, V v) { std::memcpy(p, &v, sizeof v); }
  KP_LANE_FN static v4f load_wide(const T *p) {
    V4 h;
    std::memcpy(&h, p, sizeof h);
    return __builtin_convertvector(h, v4f);
  }
  KP_LANE_FN static void store_wide(T *p, v4f v) {
    const V4 h = __builtin_convertvector(v, V4);
    std::memcpy(p, &h, sizeof h);
  }
  KP_LANE_FN static V all(float x) {
    const _Float16 h = static_cast<_Float16>(x);
    return V{h, h, h, h, h, h, h, h};
  }
  // By the reciprocal's estimate and one step, all of a 16-bit float's precision. (NEON's own FP16 functions want a
  // function built for FP16 round them, not one that becomes part of it. So those that use them are, over(), pairs()
  // and bytes(), and are inlined there as any other.)
  KP_HALF_CODE static inline V over(V v) {
    const float16x8_t x = reinterpret_cast<float16x8_t>(v), e = vrecpeq_f16(x);
    return reinterpret_cast<V>(vmulq_f16(e, vrecpsq_f16(x, e)));
  }
  KP_LANE_FN static std::array<V, 3> thirds(const float *p) {
    const float32x4x3_t a = vld3q_f32(p), b = vld3q_f32(p + 12);
    const auto half = [=](int i) KP_LANE_FN {
      return reinterpret_cast<V>(vcvt_high_f16_f32(vcvt_f16_f32(a.val[i]), b.val[i]));
    };
    return {half(0), half(1), half(2)};
  }
  KP_LANE_FN static V fours(const V *a) { return pairs(pairs(a[0], a[1]), pairs(a[2], a[3])); }
  KP_LANE_FN static V evens(V a, V b) { return __builtin_shufflevector(a, b, 0, 2, 4, 6, 8, 10, 12, 14); }
  KP_LANE_FN static V odds(V a, V b) { return __builtin_shufflevector(a, b, 1, 3, 5, 7, 9, 11, 13, 15); }
  KP_LANE_FN static V every_second(const T *p) { return evens(load(p), load(p + kN)); }
  KP_LANE_FN static V turns(V a, V b) { return __builtin_shufflevector(a, b, 0, 8, 1, 9, 2, 10, 3, 11); }
  KP_LANE_FN static V turns_on(V a, V b) { return __builtin_shufflevector(a, b, 4, 12, 5, 13, 6, 14, 7, 15); }
  KP_LANE_FN static V before(V prev, V now) {
    return __builtin_shufflevector(prev, now, 7, 8, 9, 10, 11, 12, 13, 14);
  }
  template <int I> KP_LANE_FN static V splat(V v) { return __builtin_shufflevector(v, v, I, I, I, I, I, I, I, I); }
  KP_HALF_CODE static inline V from_floats(const float *p) { return reinterpret_cast<V>(half::load8f(p)); }
  template <typename F> KP_LANE_FN static void wide(V v, F f) {
    f(0, __builtin_convertvector(__builtin_shufflevector(v, v, 0, 1, 2, 3), v4f));
    f(4, __builtin_convertvector(__builtin_shufflevector(v, v, 4, 5, 6, 7), v4f));
  }
  // (Read as whole vectors, and a window put together from two of those: from memory three windows in four would cross
  // an 8-byte boundary. MEASURED (LG G7, the front end's filters): a Cortex-A55 takes 1.9 times as long over them read
  // so, an A75 as long to a third longer. Where p itself is on a 16-byte boundary, that is.)
  template <int K> struct Windows {
    V w[K];
    KP_LANE_FN explicit Windows(const T *p) {
      for (int i = 0; i < K; i++) w[i] = load(p + kN * i);
    }
    template <int At> KP_LANE_FN V from(int v) const {
      constexpr int I = At % kN;
      const V a = w[v + At / kN];
      if constexpr (I == 0) return a;
      else return __builtin_shufflevector(a, w[v + At / kN + 1], I, I + 1, I + 2, I + 3, I + 4, I + 5, I + 6, I + 7);
    }
  };
  KP_LANE_FN static Px rgb(V r, V g, V b) { return {{bytes(r), bytes(g), bytes(b), vdup_n_u8(255)}}; }
  KP_LANE_FN static Px grey(V y) {
    const uint8x8_t q = bytes(y);
    return {{q, q, q, vdup_n_u8(255)}};
  }
  KP_LANE_FN static void store_px(uint32_t *row, const Px &p) { vst4_u8(reinterpret_cast<uint8_t *>(row), p); }

  // (the lambda copied: the call's own, which nothing that is stored can reach)
  template <typename F> KP_HALF_CODE static void run(F f_) {
    const F f = f_;
    f();
  }
  template <typename G, typename P> KP_HALF_CODE static void each(int n, G get_, P put_) {
    const G get = get_;
    const P put = put_;
    for (int x = 0; x < n; x += kN) put(x, get(x));
  }

  KP_HALF_CODE static inline V pairs(V a, V b) {
    return reinterpret_cast<V>(vpaddq_f16(reinterpret_cast<float16x8_t>(a), reinterpret_cast<float16x8_t>(b)));
  }

private:
  typedef _Float16 V4 __attribute__((vector_size(8)));
  // as bytes, truncated and clamped, as byte_of() (the conversion clamps)
  KP_HALF_CODE static inline uint8x8_t bytes(V v) {
    return vqmovn_u16(vcvtq_u16_f16(reinterpret_cast<float16x8_t>(v)));
  }
};
#endif

}  // namespace kp
