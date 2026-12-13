// fpvDROID decoder: four floats at a time (or two), by the compilers' own vector type (GCC and Clang: SSE on a PC,
// NEON on a phone, wasm SIMD on the web alike; no intrinsics). For the loops the compilers do not make vectors of
// themselves: filters that feed back (biquad.h), filters whose taps they would not run across outputs (demod.cpp),
// and passes over a line or a block (line_separator.cpp, line_draw.cpp, dc_restore.cpp, radio/combine.cpp).
#pragma once

namespace kp {

typedef float v4f __attribute__((vector_size(16)));
typedef float v2f __attribute__((vector_size(8)));

// Four floats at p as a vector, and back (anywhere: p need not be aligned).
inline v4f load4(const float *p) {
  v4f v;
  __builtin_memcpy(&v, p, sizeof v);
  return v;
}
inline void store4(float *p, v4f v) { __builtin_memcpy(p, &v, sizeof v); }
// A vector of one value.
inline v4f all4(float x) { return v4f{x, x, x, x}; }

}  // namespace kp
