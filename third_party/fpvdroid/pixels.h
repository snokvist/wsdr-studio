// fpvDROID decoder: pixels four at a time, as RGBX words (bytes R, G, B, X): the conversion at the end of the loops
// that draw a line (line_draw.cpp, line_separator.cpp).
#pragma once
#include <cstdint>
#include <cstring>

#include "vec.h"

namespace kp {

typedef uint32_t v4u __attribute__((vector_size(16)));

// Each of four values (0..1) to clamp(z * 255, 0, 255) truncated to a byte.
inline v4u byte_of(v4f z) {
  const v4f lo = {0.f, 0.f, 0.f, 0.f}, hi = {255.f, 255.f, 255.f, 255.f};
  z = z * 255.f;
  z = z < lo ? lo : z;
  z = hi < z ? hi : z;
  return __builtin_convertvector(z, v4u);
}
inline v4u rgb_px(v4f r, v4f g, v4f b) { return 0xff000000u | byte_of(b) << 16 | byte_of(g) << 8 | byte_of(r); }
inline v4u grey_px(v4f y) {
  const v4u q = byte_of(y);
  return 0xff000000u | q << 16 | q << 8 | q;
}
// ... from brightness and colour: Y, U and V in black-to-white units.
// (V's share of red, U's and V's of green, U's of blue)
inline constexpr float kRv = 1.140f, kGu = 0.395f, kGv = 0.581f, kBu = 2.032f;
inline v4u yuv_px(v4f y, v4f u, v4f v) { return rgb_px(y + kRv * v, y - kGu * u - kGv * v, y + kBu * u); }

// The first cnt of a vector's four lanes to dst.
template <typename V, typename T> inline void store_lanes(T *dst, const V &v, int cnt) {
  if (cnt == 4) std::memcpy(dst, &v, sizeof v);
  else std::memcpy(dst, &v, cnt * sizeof(T));
}

}  // namespace kp
