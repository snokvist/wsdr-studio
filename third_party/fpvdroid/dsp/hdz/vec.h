// Four floats (or 32-bit whole numbers) at a time, by the compilers' own vector type (GCC and Clang, SSE2 and NEON
// alike; no intrinsics).
// eight.h builds its 32-bit lanes on them; beside that they are for short loops of fixed length that the compilers do not
// vectorise reliably (Clang unrolls a loop of 32 first and then leaves it scalar).
#pragma once
#include <cstdint>

namespace hdz {

typedef float f4 __attribute__((vector_size(16)));
typedef int32_t i4 __attribute__((vector_size(16)));

inline f4 load4(const float *p) {
  f4 v;
  __builtin_memcpy(&v, p, sizeof v);
  return v;
}
inline float sum4(f4 v) { return (v[0] + v[1]) + (v[2] + v[3]); }
inline void store4(float *p, f4 v) { __builtin_memcpy(p, &v, sizeof v); }

}  // namespace hdz
