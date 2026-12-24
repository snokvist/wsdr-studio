// fpvDROID front end: the FM discriminator, and the angle of a product of two samples it is made of, which also says
// where a weak signal's carrier is (carrier_lines.cpp). Written once, for either arithmetic (lanes.h).
#pragma once
#include <cstdint>
#include <cstring>

#include "lanes.h"

namespace kp {

// The angle of (x, y), rad, without a branch (a polynomial, off by 1e-4 rad at the most), in two steps: the smaller of
// |x| and |y| over the larger, and from that the angle, put where (x, y) is.
template <class N> struct Angle {
  using V = typename N::V;
  // (what the larger is taken to be at the least: in 16-bit floats the smallest that has all its bits)
  V p3 = N::all(-0.0464964749f), p2 = N::all(0.15931422f), p1 = N::all(-0.327622764f), half_pi = N::all(1.57079637f),
    pi = N::all(3.14159274f), least = N::all(N::kHalf ? 1.f / 16384 : 1e-20f);

  KP_LANE_FN V ratio(V y, V x) const {
    const V ax = size(x), ay = size(y);
    return vmin(ax, ay) * N::over(vmax(vmax(ax, ay), least));
  }
  KP_LANE_FN V angle(V ratio, V y, V x) const {
    const V s = ratio * ratio;
    V a = ratio + ratio * (((p3 * s + p2) * s + p1) * s);
    a = size(y) > size(x) ? half_pi - a : a;
    a = x < 0 ? pi - a : a;
    return signed_as(a, y);
  }

  // |v|, and v (0 or more) with the sign of `of`: by their sign bits
  typedef typename N::Whole W __attribute__((vector_size(16)));
  static constexpr typename N::Whole kSign = static_cast<typename N::Whole>(typename N::Whole{1} << (8 * sizeof(typename N::Whole) - 1));
  KP_LANE_FN static V size(V v) { return reinterpret_cast<V>(reinterpret_cast<W>(v) & ~(W{} + kSign)); }
  KP_LANE_FN static V signed_as(V v, V of) {
    return reinterpret_cast<V>(reinterpret_cast<W>(v) | (reinterpret_cast<W>(of) & (W{} + kSign)));
  }
};

// The discriminator: out[i] = the angle from sample i - 1 to sample i of (r, q), times k, and onto(i) (for i to i + 3,
// four floats), for i < n. r and q are read from N::kN entries before the first on, and up to kDiscriminatorOver past n.
// Four vectors of outputs side by side: an output's steps hang on one another in a row some 60 cycles long on a phone's
// core, and it looks no more than a hundred or so instructions ahead for others to do meanwhile. MEASURED (LG G7,
// 16-bit floats, eight outputs): 92 cycles with one, 61 with two, 40 with four, on a Cortex-A75; 92, 58 and 48 on an A55.
constexpr int kDiscriminatorOver = 32;
template <class N, class Onto>
void discriminate(const typename N::T *r, const typename N::T *q, int n, float k, Onto onto, float *out) {
  using V = typename N::V;
  constexpr int kN = N::kN, kSide = 4, kPass = kSide * kN;
  static_assert(kPass <= kDiscriminatorOver);
  N::run([=]() KP_LANE_FN {
    const Angle<N> of;
    const auto pass = [=](int i, float *to) KP_LANE_FN {
      V re[kSide], im[kSide], a[kSide], r0 = N::load(r + i - kN), q0 = N::load(q + i - kN);
      for (int v = 0; v < kSide; v++) {
        const V r1 = N::load(r + i + kN * v), q1 = N::load(q + i + kN * v);
        const V rb = N::before(r0, r1), qb = N::before(q0, q1);
        re[v] = r1 * rb + q1 * qb, im[v] = q1 * rb - r1 * qb;
        r0 = r1, q0 = q1;
      }
      for (int v = 0; v < kSide; v++) a[v] = of.ratio(im[v], re[v]);
      for (int v = 0; v < kSide; v++) a[v] = of.angle(a[v], im[v], re[v]);
      for (int v = 0; v < kSide; v++)
        N::wide(a[v], [&](int at, v4f four) KP_LANE_FN {
          store4(to + kN * v + at, four * all4(k) + onto(i + kN * v + at));
        });
    };
    int i = 0;
    for (; i + kPass <= n; i += kPass) pass(i, out + i);
    if (i == n) return;
    float last[kPass];
    pass(i, last);
    std::memcpy(out + i, last, static_cast<size_t>(n - i) * sizeof(float));
  });
}

}  // namespace kp
