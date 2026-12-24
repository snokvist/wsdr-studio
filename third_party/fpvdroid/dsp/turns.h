// fpvDROID front end: angles as whole numbers, a turn being all there is of them (signed: half a turn either way), so
// that they add up without a wrap to look for: what a weak signal is turned back by (carrier_lines.cpp says how far a
// sample, carrier_track.cpp does it). N::kN of them to a vector, in either arithmetic (lanes.h).
#pragma once
#include <cstdint>

#include "lanes.h"

namespace kp {

template <class N> struct Turns;

template <> struct Turns<Lanes32> {
  typedef uint32_t W __attribute__((vector_size(16)));
  typedef int32_t S __attribute__((vector_size(16)));  // the same with their sign
  static constexpr float kTurn = 4294967296.f;
  // each entry of a and all those before it, and at; and the last entry, kN times
  KP_LANE_FN static W running(W a, W at) {
    const W b = a + __builtin_shufflevector(W{}, a, 0, 4, 5, 6);
    return b + __builtin_shufflevector(W{}, b, 0, 1, 4, 5) + at;
  }
  KP_LANE_FN static W last(W v) { return __builtin_shufflevector(v, v, 3, 3, 3, 3); }
  // of v's entries each four times over, the I-th vector
  template <int I> KP_LANE_FN static W each_four_times(W v) { return __builtin_shufflevector(v, v, I, I, I, I); }
  static constexpr W kOdd = {1, 3, 5, 7};
  // up to a quarter of a turn, as 0 to 1
  KP_LANE_FN static v4f quarters(W v) { return __builtin_convertvector(reinterpret_cast<S>(v), v4f) * all4(0x1p-30f); }
};

#if defined(__aarch64__)
template <> struct Turns<Lanes16> {
  typedef uint16_t W __attribute__((vector_size(16)));
  typedef int16_t S __attribute__((vector_size(16)));
  static constexpr float kTurn = 65536;
  KP_LANE_FN static W running(W a, W at) {
    const W b = a + __builtin_shufflevector(W{}, a, 0, 8, 9, 10, 11, 12, 13, 14);
    const W c = b + __builtin_shufflevector(W{}, b, 0, 1, 8, 9, 10, 11, 12, 13);
    return c + __builtin_shufflevector(W{}, c, 0, 1, 2, 3, 8, 9, 10, 11) + at;
  }
  KP_LANE_FN static W last(W v) { return __builtin_shufflevector(v, v, 7, 7, 7, 7, 7, 7, 7, 7); }
  template <int I> KP_LANE_FN static W each_four_times(W v) {
    constexpr int A = 2 * I, B = A + 1;
    return __builtin_shufflevector(v, v, A, A, A, A, B, B, B, B);
  }
  static constexpr W kOdd = {1, 3, 5, 7, 1, 3, 5, 7};
  KP_HALF_CODE static inline Lanes16::V quarters(W v) {
    return reinterpret_cast<Lanes16::V>(vcvtq_n_f16_u16(reinterpret_cast<uint16x8_t>(v), 14));
  }
};
#endif

}  // namespace kp
