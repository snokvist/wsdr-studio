// fpvDROID decoder: a noisy signal's colour, in cells of the picture. See colour_cells.h.
#include "colour_cells.h"

#include <algorithm>
#include <cmath>

namespace kp {

template <typename N> void ColourCells<N>::set_width(int width) {
  _cells = (width + kCell - 1) / kCell + 1;
  _m = static_cast<size_t>(_cells + 3) / 4 * 4;
  _rows.clear();
  _at.assign(kRows, 0);
  // (room for the vector and the neighbours past the last cell)
  for (auto *a : {&_mu, &_mv, &_noise, &_detail, &_du, &_dv, &_doubt}) a->assign(_m + kChangedCells, 0.f);
  _sum.assign(3 * (_m + 8), 0.f);
}

// Each cell's mean, U and V in the row's own units; the noise in that, and the share of the pixels' spread that is the
// colour's own detail (both by their spread in U and V's units).
template <typename N> void ColourCells<N>::measure(const T *u, const T *v, float scale, float noise) {
  // sums of kCell pixels, each of which kWindow / kCell cells have in theirs
  static_assert(kCell == 8 && kWindow == 3 * kCell);
  const size_t m = _m, span = m + 8;
  float *su = _sum.data(), *sv = su + span, *sq = sv + span;
  for (int c = 0; c < _cells + 2; c++) {
    const T *x = u + c * kCell - kWindow / 2, *y = v + c * kCell - kWindow / 2;
    const v4f a0 = N::load_wide(x), a1 = N::load_wide(x + 4), b0 = N::load_wide(y), b1 = N::load_wide(y + 4);
    const v4f a = a0 + a1, b = b0 + b1, q = a0 * a0 + a1 * a1 + b0 * b0 + b1 * b1;
    su[c] = (a[0] + a[1]) + (a[2] + a[3]);
    sv[c] = (b[0] + b[1]) + (b[2] + b[3]);
    sq[c] = (q[0] + q[1]) + (q[2] + q[3]);
  }
  constexpr float kOne = 1.f / kWindow;
  const float scale2 = scale * scale, less = 1 + kDetailLess * noise;
  float *mu = _mu.data(), *mv = _mv.data(), *n = _noise.data(), *det = _detail.data();
  const auto three = [](const float *s) { return (load4(s) + load4(s + 1) + load4(s + 2)) * kOne; };
  for (size_t c = 0; c < m; c += 4) {
    const v4f a = three(su + c), b = three(sv + c);
    const v4f spread = scale2 * vmax(all4(0.f), three(sq + c) - a * a - b * b);
    const v4f d = vmax(all4(0.f), spread - noise) / ((spread + 1e-9f) * less);
    store4(mu + c, a);
    store4(mv + c, b);
    store4(det + c, d);
    store4(n + c, kUsualNoise * noise + kOwnNoise * spread * (1.f - d) + 1e-7f);
  }
}

// Is the colour another than the last field's? (_doubt)
template <typename N> void ColourCells<N>::compare(const Row &last, bool known, float walk) {
  const size_t m = _m;
  const size_t span = m + 8;
  float *su = _sum.data(), *sv = su + span, *sw = sv + span, *doubt = _doubt.data();
  const float *mu = _du.data(), *mv = _dv.data(), *n = _noise.data();  // (the row's means, in U and V's units)
  const float there = known ? 1.f : 0.f;
  for (size_t c = 0; c < m; c += 4) {
    const v4f w = there / (load4(last.p + c) + walk + load4(n + c));
    store4(su + 2 + c, w * (load4(mu + c) - load4(last.u + c)));
    store4(sv + 2 + c, w * (load4(mv + c) - load4(last.v + c)));
    store4(sw + 2 + c, w);
  }
  // (over the cells about each; fewer at the row's ends. What lies past the last cell is no cell's, and measure() has
  // it in its sums there)
  static_assert(kChangedCells == 5);
  for (float *s : {su, sv, sw}) std::fill_n(s, 2, 0.f), std::fill(s + 2 + _cells, s + span, 0.f);
  const auto five = [](const float *s) { return load4(s) + load4(s + 1) + load4(s + 2) + load4(s + 3) + load4(s + 4); };
  for (size_t c = 0; c < m; c += 4) {
    const v4f a = five(su + c), b = five(sv + c), i = 1.f / (five(sw + c) + 1e-9f);
    store4(doubt + c, kDoubt * i * vmax(all4(0.f), (a * a + b * b) * i - kChanged));
  }
}

template <typename N>
void ColourCells<N>::smooth(T *u, T *v, float scale, float noise, uint64_t field, int64_t k, bool runs_on) {
  if (_rows.empty()) _rows.assign(3 * (kRows + 1) * _m, 0.f);
  const size_t m = _m, r = static_cast<size_t>(std::clamp<int64_t>(k, 0, kRows - 1));
  const Row last = row(r), above = row(kRows);
  const uint64_t ago = field - _at[r];
  const bool known = _at[r] != 0 && ago < kStale;
  const float walk = kFieldWalk * static_cast<float>(ago);
  _at[r] = field;
  measure(u, v, scale, noise * scale * scale);
  float *du = _du.data(), *dv = _dv.data();
  const float *mu = _mu.data(), *mv = _mv.data(), *n = _noise.data(), *doubt = _doubt.data(), *det = _detail.data();
  for (size_t c = 0; c < m; c += 4) store4(du + c, scale * load4(mu + c)), store4(dv + c, scale * load4(mv + c));
  compare(last, known, walk);
  // The filter: what the row above and the last field say, by how sure either still is, and then the row's own word.
  // (With neither: any colour, about grey.)
  const float by_above = runs_on ? 1.f : 0.f, by_last = known ? 1.f : 0.f,
              by_none = runs_on || known ? 0.f : 1 / kAnyColour;
  const float both = runs_on && known ? kNotTwo : 1.f, back = 1 / scale;
  for (size_t c = 0; c < m; c += 4) {
    const v4f wa = by_above / (load4(above.p + c) + kRowWalk);
    const v4f wl = by_last / (load4(last.p + c) + walk + load4(doubt + c));
    const v4f i = 1.f / (wa + wl + by_none), own = load4(n + c);
    const v4f u0 = (wa * load4(above.u + c) + wl * load4(last.u + c)) * i;
    const v4f v0 = (wa * load4(above.v + c) + wl * load4(last.v + c)) * i;
    const v4f eu = load4(du + c) - u0, ev = load4(dv + c) - v0;
    v4f p = vmin(both * i, all4(kAnyColour));
    const v4f g = p / (p + own), u1 = u0 + g * eu, v1 = v0 + g * ev;
    p *= 1.f - g;
    store4(last.u + c, u1), store4(last.v + c, v1), store4(last.p + c, p);
    store4(above.u + c, u1), store4(above.v + c, v1), store4(above.p + c, p);
    const v4f sure = kPaler / (kPaler + p) * vmax(all4(0.f), 1.f - p * (1 / kAnyColour)) * back;
    store4(du + c, u1 * sure), store4(dv + c, v1 * sure);
  }
  // Drawn: from each cell to the next, with the row's own detail (its colour less its cells' means) on top
  const v4f along[2] = {{0, 1.f / kCell, 2.f / kCell, 3.f / kCell},
                        {4.f / kCell, 5.f / kCell, 6.f / kCell, 7.f / kCell}};
  const auto between = [&](const float *a, int c, v4f t) { return a[c] + (a[c + 1] - a[c]) * t; };
  for (int c = 0; c + 1 < _cells; c++) {
    for (int j = 0; j < 2; j++) {
      T *x = u + c * kCell + 4 * j, *y = v + c * kCell + 4 * j;
      const v4f t = along[j], own = between(det, c, t);
      N::store_wide(x, between(du, c, t) + own * (N::load_wide(x) - between(mu, c, t)));
      N::store_wide(y, between(dv, c, t) + own * (N::load_wide(y) - between(mv, c, t)));
    }
  }
}

template class ColourCells<Lanes32>;
#if defined(__aarch64__)
template class ColourCells<Lanes16>;
#endif

}  // namespace kp
