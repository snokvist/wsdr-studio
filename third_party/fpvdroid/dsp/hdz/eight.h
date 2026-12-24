// fpvDROID HDZero: eight streams side by side, one number of each to a vector, in the arithmetic the machine has. The
// resampler (resample.cpp), the FFT (fft.cpp), the front end's work on a symbol (symbol.cpp) and the picture's inverse
// DCT (block_pixels.h) are written once over either:
//   Eight16  16-bit floats (IEEE half precision: 11 bits and an exponent), the eight in one NEON register, on an arm64
//            core that has the arithmetic: the decoder's Lanes16 (../lanes.h) and what the samples need beside it.
//            Elsewhere, for the tests, 32-bit floats rounded to 16 bits after every step.
//   Eight32  32-bit floats, four to a register: every other machine.
// With a stream to a lane nothing is ever added up or shuffled across a vector within the arithmetic, which is what
// costs a phone's cores most (docs/development.md, HDZero, "The resampler, eight groups side by side").
//
// What is written over them goes through N::run(), a lambda that is all KP_LANE_FN (../lanes.h says why).
#pragma once
#include <cstdint>
#include <cstring>
#include <type_traits>
#include <utility>

#include "../lanes.h"
#include "vec.h"

namespace hdz {

// Eight 16-bit words: whole numbers, or 16-bit floats' bits.
typedef int16_t w8 __attribute__((vector_size(16)));
KP_LANE_FN inline w8 load8w(const void *p) {
  w8 v;
  std::memcpy(&v, p, sizeof v);
  return v;
}
KP_LANE_FN inline void store8w(void *p, w8 v) { std::memcpy(p, &v, sizeof v); }

// Eight rows of eight turned into their columns.
KP_LANE_FN inline void turn8(w8 v[8]) {
  typedef int64_t d2 __attribute__((vector_size(16)));
  w8 a[8], b[8];
  for (int k = 0; k < 8; k += 2) {
    a[k] = __builtin_shufflevector(v[k], v[k + 1], 0, 8, 1, 9, 2, 10, 3, 11);
    a[k + 1] = __builtin_shufflevector(v[k], v[k + 1], 4, 12, 5, 13, 6, 14, 7, 15);
  }
  for (int k = 0; k < 8; k += 4)
    for (int m = 0; m < 2; m++) {
      const i4 x = reinterpret_cast<i4>(a[k + m]), y = reinterpret_cast<i4>(a[k + m + 2]);
      b[k + 2 * m] = reinterpret_cast<w8>(__builtin_shufflevector(x, y, 0, 4, 1, 5));
      b[k + 2 * m + 1] = reinterpret_cast<w8>(__builtin_shufflevector(x, y, 2, 6, 3, 7));
    }
  for (int k = 0; k < 4; k++) {
    const d2 x = reinterpret_cast<d2>(b[k]), y = reinterpret_cast<d2>(b[k + 4]);
    v[2 * k] = reinterpret_cast<w8>(__builtin_shufflevector(x, y, 0, 2));
    v[2 * k + 1] = reinterpret_cast<w8>(__builtin_shufflevector(x, y, 1, 3));
  }
}

// Eight 32-bit floats as 16-bit ones (their bits), to the nearest, what is over a 16-bit float's 65504 as infinity; and
// back, where off arm64 an infinity comes as 65536 (Fours has it right where the difference can come up).
KP_LANE_FN inline w8 to_halves(f4 a, f4 b) {
#if defined(__aarch64__)  // (every arm64 core has the conversion)
  return reinterpret_cast<w8>(vcvt_high_f16_f32(vcvt_f16_f32(a), b));
#else
  const auto bits = [](f4 v) {
    const i4 u = reinterpret_cast<i4>(v), size = u & 0x7fffffff, most = i4{} + 0x0f800000;
    // (times 2^-112 the exponent is a 16-bit float's, and what is under its range loses bits as there)
    const i4 x = reinterpret_cast<i4>(reinterpret_cast<f4>(size) * 0x1p-112f), e = x > most ? most : x;
    return ((u >> 16) & 0x8000) | ((e + 0x0fff + ((e >> 13) & 1)) >> 13);  // a tie: to the even one
  };
  const w8 x = reinterpret_cast<w8>(bits(a)), y = reinterpret_cast<w8>(bits(b));
  return __builtin_shufflevector(x, y, 0, 2, 4, 6, 8, 10, 12, 14);
#endif
}
KP_LANE_FN inline std::pair<f4, f4> from_halves(w8 v) {
#if defined(__aarch64__)
  const float16x8_t h = reinterpret_cast<float16x8_t>(v);
  return {vcvt_f32_f16(vget_low_f16(h)), vcvt_high_f32_f16(h)};
#else
  const auto value = [](w8 x) {
    const i4 h = reinterpret_cast<i4>(x);
    const f4 size = reinterpret_cast<f4>((h & 0x7fff) << 13) * 0x1p112f;
    return reinterpret_cast<f4>(reinterpret_cast<i4>(size) | (h & 0x8000) << 16);
  };
  return {value(__builtin_shufflevector(v, w8{}, 0, 8, 1, 9, 2, 10, 3, 11)),
          value(__builtin_shufflevector(v, w8{}, 4, 12, 5, 13, 6, 14, 7, 15))};
#endif
}

// In fours: 32-bit floats, two registers of them to a vector, with Lanes16's names. ROUNDED: each result to a 16-bit
// float's precision and range, and kept as one in arrays.
template <bool ROUNDED> struct Fours {
  using L4 = kp::Lanes32;
  using T = std::conditional_t<ROUNDED, uint16_t, float>;  // a number as an array keeps it (a 16-bit float: its bits)
  struct V {
    f4 a, b;
    KP_LANE_FN friend V operator+(V x, V y) { return kept({x.a + y.a, x.b + y.b}); }
    KP_LANE_FN friend V operator-(V x, V y) { return kept({x.a - y.a, x.b - y.b}); }
    KP_LANE_FN friend V operator*(V x, V y) { return kept({x.a * y.a, x.b * y.b}); }
  };
  static constexpr int kSide = 2;  // outputs of a filter worked out side by side: as many as the registers take
  static T from(double v) {
    const float x = static_cast<float>(v);
    if constexpr (ROUNDED) return static_cast<uint16_t>(to_halves(f4{x}, f4{})[0]);
    else return x;
  }
  static float value(T x) {
    if constexpr (ROUNDED) return of_bits(w8{static_cast<int16_t>(x)}).a[0];
    else return x;
  }
  KP_LANE_FN static V load(const T *p) {
    if constexpr (ROUNDED) return of_bits(load8w(p));
    else return {load4(p), load4(p + 4)};
  }
  KP_LANE_FN static void store(T *p, V v) {
    if constexpr (ROUNDED) store8w(p, bits(v));
    else store4(p, v.a), store4(p + 4, v.b);
  }
  KP_LANE_FN static V all(float x) { return kept({L4::all(x), L4::all(x)}); }
  KP_LANE_FN static V all_of(const T *p) {
    if constexpr (ROUNDED) return of_bits(w8{} + static_cast<int16_t>(*p));
    else return all(*p);
  }
  KP_LANE_FN static V from_floats(const float *p) { return kept({load4(p), load4(p + 4)}); }
  template <typename F> KP_LANE_FN static void wide(V v, F f) { f(0, v.a), f(4, v.b); }
  // v / 2048: the ADC's 2048 steps, as int16 I and Q have them, are 16
  KP_LANE_FN static V ints(w8 v) {
    const w8 s = v >> 15;  // the signs, above
    const f4 x = __builtin_convertvector(reinterpret_cast<i4>(__builtin_shufflevector(v, s, 0, 8, 1, 9, 2, 10, 3, 11)), f4);
    const f4 y = __builtin_convertvector(reinterpret_cast<i4>(__builtin_shufflevector(v, s, 4, 12, 5, 13, 6, 14, 7, 15)), f4);
    return kept({x * (1.0f / 2048), y * (1.0f / 2048)});
  }
  // as 16-bit floats' bits, and from them
  KP_LANE_FN static w8 bits(V v) { return to_halves(v.a, v.b); }
  KP_LANE_FN static V of_bits(w8 v) {
    const auto [a, b] = from_halves(v);
    if constexpr (ROUNDED) return {no_number(a), no_number(b)};
    else return {a, b};
  }
  KP_LANE_FN static V narrow(f4 a, f4 b) { return kept({a, b}); }  // (from 32-bit floats)
  // as 16-bit whole numbers of 1 / 2^BITS: the nearest, wrapped past 16 bits (a float `over` over x holds it in such
  // steps, so the sum's low 16 bits are the number wanted: no conversion); ROUNDED: as Eight16 has them
  template <int BITS> KP_LANE_FN static w8 fixed(V v) {
    const auto one = [](f4 x) KP_LANE_FN {
      if constexpr (ROUNDED) {
        const f4 q = x * float(1 << BITS), least = f4{} - 32768.0f, most = f4{} + 32767.0f;
        return reinterpret_cast<w8>(__builtin_convertvector(q < least ? least : q > most ? most : q, i4));
      } else {
        constexpr float over = 1.5f * float(1 << (23 - BITS));
        return reinterpret_cast<w8>(x + over);
      }
    };
    return __builtin_shufflevector(one(v.a), one(v.b), 0, 2, 4, 6, 8, 10, 12, 14);
  }
  // each lane held to +-most
  KP_LANE_FN static V held(V v, float most) {
    const f4 hi = L4::all(most);
    return {kp::vmin(kp::vmax(v.a, -hi), hi), kp::vmin(kp::vmax(v.b, -hi), hi)};
  }
  // each lane from the one before it, the first from prev's last
  KP_LANE_FN static V before(V prev, V now) { return {L4::before(prev.b, now.a), L4::before(now.a, now.b)}; }
  template <int I> KP_LANE_FN static V splat(V v) {
    const f4 x = L4::template splat<I % 4>(I < 4 ? v.a : v.b);
    return {x, x};
  }
  // x's and y's numbers by turns, the first four of each and the last four
  KP_LANE_FN static V turns(V x, V y) { return {L4::turns(x.a, y.a), L4::turns_on(x.a, y.a)}; }
  KP_LANE_FN static V turns_on(V x, V y) { return {L4::turns(x.b, y.b), L4::turns_on(x.b, y.b)}; }
  // the first four of x, then of y; and the last four
  KP_LANE_FN static V firsts(V x, V y) { return {x.a, y.a}; }
  KP_LANE_FN static V lasts(V x, V y) { return {x.b, y.b}; }
  // four vectors' numbers by turns: v[0]'s first, v[1]'s first ...
  KP_LANE_FN static void store_by_turns(T *p, const V v[4]) {
    const V a = turns(v[0], v[2]), b = turns(v[1], v[3]), c = turns_on(v[0], v[2]), d = turns_on(v[1], v[3]);
    store(p, turns(a, b)), store(p + 8, turns_on(a, b)), store(p + 16, turns(c, d)), store(p + 24, turns_on(c, d));
  }
  template <typename F> [[gnu::noinline]] static void run(F f) { f(); }

 private:
  // from_halves' 65536: an infinity, as it is in 16 bits
  KP_LANE_FN static f4 no_number(f4 x) {
    const f4 most = L4::all(65504);
    return reinterpret_cast<f4>(reinterpret_cast<i4>(x) | (((x > most) | (x < -most)) & 0x7f800000));
  }
  [[gnu::noinline]] static V rounded(V v) { return of_bits(bits(v)); }
  KP_LANE_FN static V kept(V v) {
    if constexpr (ROUNDED) return rounded(v);
    else return v;
  }
};
using Eight32 = Fours<false>;

#if defined(__aarch64__)
struct Eight16 : kp::Lanes16 {
  static constexpr int kSide = 4;
  KP_LANE_FN static V all_of(const T *p) {
    _Float16 h;
    std::memcpy(&h, p, sizeof h);
    return V{h, h, h, h, h, h, h, h};
  }
  KP_HALF_CODE static inline V ints(w8 v) {  // (one of NEON's FP16 functions: ../lanes.h over())
    return reinterpret_cast<V>(vcvtq_n_f16_s16(reinterpret_cast<int16x8_t>(v), 11));
  }
  KP_LANE_FN static w8 bits(V v) { return reinterpret_cast<w8>(v); }
  KP_LANE_FN static V of_bits(w8 v) { return reinterpret_cast<V>(v); }
  KP_LANE_FN static V narrow(f4 a, f4 b) { return of_bits(to_halves(a, b)); }
  template <int BITS> KP_LANE_FN static w8 fixed(V v) {  // (one instruction: towards 0, held to 16 bits)
    return __builtin_convertvector(v * _Float16(1 << BITS), w8);
  }
  KP_LANE_FN static V held(V v, float most) { return kp::vmin(kp::vmax(v, all(-most)), all(most)); }
  KP_LANE_FN static V firsts(V x, V y) { return __builtin_shufflevector(x, y, 0, 1, 2, 3, 8, 9, 10, 11); }
  KP_LANE_FN static V lasts(V x, V y) { return __builtin_shufflevector(x, y, 4, 5, 6, 7, 12, 13, 14, 15); }
  KP_LANE_FN static void store_by_turns(T *p, const V v[4]) {
    const auto u = [](V x) KP_LANE_FN { return reinterpret_cast<uint16x8_t>(x); };
    const uint16x8x4_t x = {{u(v[0]), u(v[1]), u(v[2]), u(v[3])}};
    vst4q_u16(p, x);
  }
};
#else
using Eight16 = Fours<true>;
#endif

// A 16-bit float by its bits.
inline float half_value(uint16_t bits) { return Eight16::value(bits); }

}  // namespace hdz
