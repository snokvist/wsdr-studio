// fpvDROID decoder: a signal's noise out of the level parts of the picture. See noise_filter.h.
#include "noise_filter.h"

#include <algorithm>
#include <cstring>

#include "lanes.h"

namespace kp {

namespace {

constexpr int kCell = 4;  // a cell's pixels (Lanes32::fours, drawn_out)

// What is squared here, differences of black to white, is made so many times as large first, and the noise's power by
// the square of that: in 16-bit floats a clean signal's noise then still has all its digits, and black against white
// (12 of their squares: 12288) is well inside the range.
constexpr float kUp = 32;

// Each cell's sum times k, d(x) being a vector of pixels from x on: 4 vectors a pass, the last pass of a row of n
// pixels as far back as it has to be. (Whole vectors shuffled, not numbers taken out one by one: that is what a phone's
// core is slow at.)
template <typename N, typename D> void cell_sums(int n, typename N::T *out, float k, D d) {
  constexpr int kN = N::kN, kPass = 4 * kN;
  const typename N::V by = N::all(k);
  N::run([=]() KP_LANE_FN {
    for (int at = 0; at < n; at += kPass) {
      const int x = std::min(at, n - kPass);
      const typename N::V a[4] = {d(x), d(x + kN), d(x + 2 * kN), d(x + 3 * kN)};
      N::store(out + x / kCell, N::fours(a) * by);
    }
  });
}

// ... and each cell's mean, in having an entry for every second pixel: two to a cell.
template <typename N> void cell_means(int m, const typename N::T *in, typename N::T *out) {
  constexpr int kN = N::kN;
  const typename N::V half = N::all(0.5f);
  N::run([=]() KP_LANE_FN {
    for (int at = 0; at < m; at += kN) {
      const int c = std::min(at, m - kN);
      N::store(out + c, N::pairs(N::load(in + 2 * c), N::load(in + 2 * c + kN)) * half);
    }
  });
}

// A number a cell (in: one before the first and one after the last too) drawn out over the vector of pixels from x on:
// a cell's lie 1.5 and 0.5 pixels either side of its middle, so between it and the cell on that side.
template <typename N> KP_LANE_FN inline typename N::V drawn_out(const typename N::T *in, int x) {
  using V = typename N::V;
  const V v = N::load(in + x / kCell - 1);
  if constexpr (N::kN == 4) {
    const V own = {0.625f, 0.875f, 0.875f, 0.625f}, beside = {0.375f, 0.125f, 0.125f, 0.375f};
    return own * __builtin_shufflevector(v, v, 1, 1, 1, 1) + beside * __builtin_shufflevector(v, v, 0, 0, 2, 2);
  } else {
    // (in eighths: GCC warns of a 32-bit float made a 16-bit one)
    const V own = V{5, 7, 7, 5, 5, 7, 7, 5} * N::all(0.125f), beside = V{3, 1, 1, 3, 3, 1, 1, 3} * N::all(0.125f);
    return own * __builtin_shufflevector(v, v, 1, 1, 1, 1, 2, 2, 2, 2) +
           beside * __builtin_shufflevector(v, v, 0, 0, 2, 2, 1, 1, 3, 3);
  }
}

// ... over the vector of entries from x on, one for every second pixel: a cell's two lie a pixel either side of what they
// are the mean of.
template <typename N> KP_LANE_FN inline typename N::V drawn_out_halved(const typename N::T *in, int x) {
  using V = typename N::V;
  const V v = N::load(in + x / 2 - 1);
  if constexpr (N::kN == 4)
    return 0.75f * __builtin_shufflevector(v, v, 1, 1, 2, 2) + 0.25f * __builtin_shufflevector(v, v, 0, 2, 1, 3);
  else
    return N::all(0.75f) * __builtin_shufflevector(v, v, 1, 1, 2, 2, 3, 3, 4, 4) +
           N::all(0.25f) * __builtin_shufflevector(v, v, 0, 2, 1, 3, 2, 4, 3, 5);
}

}  // namespace

template <typename N> void NoiseFilter<N>::set_std(int n, float fsc) {
  _n = n;
  _m = n / kCell;
  _fsc = fsc;
  const size_t cells = static_cast<size_t>(_m + 2 * kPad);
  for (Cells *c : {&_own, &_above, &_change})
    for (auto *a : {&c->u, &c->v, &c->y}) a->assign(cells, 0);
  for (auto &a : _alike) a.assign(cells, 0);
  for (auto *a : {&_apart, &_share}) a->assign(cells, 0);
  for (auto *a : {&_row, &_out}) a->assign(static_cast<size_t>(n), 0);
}

// Each cell's colour becomes the mean of its level neighbours' and its own, and of that kAboveColour is the row above's
// where that row was as bright there and of that colour. What this changes of a cell, drawn out between the cells'
// middles, is added to the pixels: where nothing was alike they are as they were, so a colour that ends at an edge ends
// as sharply as it did, and the colour's fine detail stays.
template <typename N> void NoiseFilter<N>::colour(T *u, T *v, const T *yl, LineNoise noise, bool runs_on) {
  using V = typename N::V;
  constexpr int kN = N::kN;
  static_assert(kReach + kN <= kPad);  // (the last vector's neighbours, and the first's)
  const int m = _m;
  T *cu = _own.u.data() + kPad, *cv = _own.v.data() + kPad, *cy = _own.y.data() + kPad;
  cell_means<N>(m, u, cu);
  cell_means<N>(m, v, cv);
  cell_means<N>(m, yl, cy);
  for (T *a : {cu, cv, cy}) hold_ends(a, m, kPad);
  // (a colour is alike by (kOther * the noise's power - the difference's) / that, from 0 to 1)
  const float other = kOther * noise.power * kUp * kUp;
  const V one = N::all(1.f), zero = N::all(0.f), up = N::all(kUp);
  const V level = N::all(1.f / kLevel), most = N::all(other), per = N::all(1.f / other);
  const auto alike = [=](V y0, V u0, V v0, V y1, V u1, V v1) KP_LANE_FN {
    const V a = (u1 - u0) * up, b = (v1 - v0) * up;
    return vmax(one - vabs(y1 - y0) * level, zero) * (vmax(most - (a * a + b * b), zero) * per);
  };
  std::array<T *, kReach> w;  // how alike each cell and the one 1, 2 .. after it are
  for (size_t d = 0; d < w.size(); d++) w[d] = _alike[d].data() + kPad;
  T *au = _above.u.data() + kPad, *av = _above.v.data() + kPad, *ay = _above.y.data() + kPad;
  T *du = _change.u.data() + kPad, *dv = _change.v.data() + kPad;
  const V along = N::all(noise.filter), above = N::all(runs_on ? noise.filter * kAboveColour : 0.f);
  N::run([=]() KP_LANE_FN {
    // (once for the two of them, from the last vector before the first cell on)
    for (int d = 1; d <= kReach; d++)
      for (int c = -kN; c < m; c += kN)
        N::store(w[d - 1] + c, alike(N::load(cy + c), N::load(cu + c), N::load(cv + c),  //
                                     N::load(cy + c + d), N::load(cu + c + d), N::load(cv + c + d)));
    for (int c = 0; c < m; c += kN) {
      const V y0 = N::load(cy + c), u0 = N::load(cu + c), v0 = N::load(cv + c);
      V sw = one, su = u0, sv = v0;
      for (int d = 1; d <= kReach; d++) {
        const V before = N::load(w[d - 1] + c - d), after = N::load(w[d - 1] + c);
        sw += before + after;
        su += before * N::load(cu + c - d) + after * N::load(cu + c + d);
        sv += before * N::load(cv + c - d) + after * N::load(cv + c + d);
      }
      const V inv = N::over(sw);
      const V hu = u0 + along * (su * inv - u0), hv = v0 + along * (sv * inv - v0);
      const V ou = N::load(au + c), ov = N::load(av + c);
      const V k = above * alike(y0, hu, hv, N::load(ay + c), ou, ov);
      const V nu = hu + k * (ou - hu), nv = hv + k * (ov - hv);
      N::store(au + c, nu);
      N::store(av + c, nv);
      N::store(ay + c, y0);
      N::store(du + c, nu - u0);
      N::store(dv + c, nv - v0);
    }
  });
  for (T *a : {du, dv}) hold_ends(a, m, 1);
  N::each(
      _n / 2,
      [=](int x) KP_LANE_FN {
        return std::array<V, 2>{N::load(u + x) + drawn_out_halved<N>(du, x), N::load(v + x) + drawn_out_halved<N>(dv, x)};
      },
      [=](int x, const std::array<V, 2> &q) KP_LANE_FN {
        N::store(u + x, q[0]);
        N::store(v + x, q[1]);
      });
}

// The row a, each stretch of it moved towards b by share(d), d being the mean square of what is between them over three
// cells, times kUp squared; the shares are drawn out between the cells' middles. (out may be b.)
template <typename N>
template <typename S>
void NoiseFilter<N>::towards(const T *a, const T *b, T *out, S share) {
  using V = typename N::V;
  T *p = _apart.data() + kPad, *k = _share.data() + kPad;
  const V up = N::all(kUp);
  cell_sums<N>(_n, p, 1.f / (3 * kCell), [=](int x) KP_LANE_FN {
    const V d = (N::load(a + x) - N::load(b + x)) * up;
    return d * d;
  });
  hold_ends(p, _m, 1);
  N::each(
      _m, [=](int c) KP_LANE_FN { return share(N::load(p + c - 1) + N::load(p + c) + N::load(p + c + 1)); },
      [=](int c, V s) KP_LANE_FN { N::store(k + c, s); });
  hold_ends(k, _m, 1);
  N::each(
      _n,
      [=](int x) KP_LANE_FN {
        const V own = N::load(a + x);
        return own + drawn_out<N>(k, x) * (N::load(b + x) - own);
      },
      [=](int x, V v) KP_LANE_FN { N::store(out + x, v); });
}

// First down the field: the row towards the one above (as that one came out of this) where the two differ by no more
// than noise. Then what is left towards its own brightness below the colour band, by as much of what it has over that
// as is noise, to kDetailLeast at most.
template <typename N>
const typename N::T *NoiseFilter<N>::brightness(const T *y, const T *yl, LineNoise noise, float edge, bool runs_on) {
  using V = typename N::V;
  const float up = edge / _fsc * kUp, power = kDetailNoise * up * up * noise.power;  // (as towards() has them)
  T *row = _row.data();
  if (runs_on) {
    const float whole = kAboveNoise * power;
    const V zero = N::all(0.f), one = N::all(1.f);
    const V none = N::all(2 * whole), per = N::all(1.f / whole), most = N::all(noise.filter * kAboveShare);
    towards(y, row, row, [=](V d) KP_LANE_FN { return most * vmin(vmax(none - d, zero) * per, one); });
  } else {
    std::memcpy(row, y, _row.size() * sizeof(T));
  }
  // (the noise's share of the detail, power / d, and 1 - kDetailLeast from where the detail is no more than `least`)
  const V least = N::all(power / (1.f - kDetailLeast)), noisy = N::all(noise.filter * power);
  towards(row, yl, _out.data(), [=](V d) KP_LANE_FN { return noisy * N::over(vmax(d, least)); });
  return _out.data();
}

template class NoiseFilter<Lanes32>;
#if defined(__aarch64__)
template class NoiseFilter<Lanes16>;
#endif

}  // namespace kp
