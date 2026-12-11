// Four floats at a time, by the compilers' own vector type (GCC and Clang: SSE2, NEON and wasm SIMD alike; no
// intrinsics). kepyur-hd's dsp/vec.h, the same names: for the loops the compilers do not vectorise themselves
// (filters that feed back, short loops of fixed length); everything else in dsp/ is plain loops over straight
// arrays.
#pragma once

namespace kp {

typedef float f4 __attribute__((vector_size(16)));

inline f4 load4(const float *p) {
  f4 v;
  __builtin_memcpy(&v, p, sizeof v);
  return v;
}
inline float sum4(f4 v) { return (v[0] + v[1]) + (v[2] + v[3]); }
inline void store4(float *p, f4 v) { __builtin_memcpy(p, &v, sizeof v); }
// fpvDROID's names, for its code taken as it is (dc_restore.cpp)
typedef f4 v4f;
inline f4 all4(float x) { return f4{x, x, x, x}; }

}  // namespace kp
