#include "fft.h"

#include <cmath>

#include "eight.h"

namespace hdz {

namespace {

constexpr int POINTS = 1024;

// Twiddles of the radix-4 passes of length n = 1024, 256, 64, 16 (the last, n = 4, has none), w^p, w^2p, w^3p for
// p < n / 4, w = exp(-2 pi i / n): real and imaginary parts by turns, laid out as each pass takes them (the second,
// four to each p).
template <class N> struct Twiddles {
  using T = typename N::T;
  alignas(16) T first[6][256], second[6][256], third[6][16], fourth[6][4];
  Twiddles() {
    const auto set = [](auto &w, int n, int each) {
      for (int k = 0; k < 6; k++)
        for (int i = 0; i < n / 4 * each; i++) {
          const double a = -2 * M_PI * (k / 2 + 1) * (i / each) / n;
          w[k][i] = N::from(k % 2 ? std::sin(a) : std::cos(a));
        }
    };
    set(first, 1024, 1), set(second, 256, 4), set(third, 64, 1), set(fourth, 16, 1);
  }
};

// The transform's five radix-4 Stockham passes (decimation in frequency, self-sorting), eight numbers at a time
// (eight.h): 1024 = 4^5.
template <class N> struct Fft {
  using T = typename N::T;
  using V = typename N::V;
  static inline const Twiddles<N> TW;

  // Four points m apart, x[at], x[at + m] ..., to a + b + c + d, a - i b - c + i d, a - b + c - d, a + i b - c - i d;
  // the last three times their twiddles (tw(0) to tw(5): w's real part, imaginary part, w^2's ...).
  struct Four {
    V r[4], i[4];
  };
  template <class Tw> KP_LANE_FN static Four four(const T *xr, const T *xi, int m, Tw tw) {
    const V ar = N::load(xr), ai = N::load(xi), br = N::load(xr + m), bi = N::load(xi + m);
    const V cr = N::load(xr + 2 * m), ci = N::load(xi + 2 * m), dr = N::load(xr + 3 * m), di = N::load(xi + 3 * m);
    const V pr = ar + cr, pi = ai + ci, mr = ar - cr, mi = ai - ci, qr = br + dr, qi = bi + di, nr = br - dr, ni = bi - di;
    Four y{{pr + qr, mr + ni, pr - qr, mr - ni}, {pi + qi, mi - nr, pi - qi, mi + nr}};
    if constexpr (!std::is_null_pointer_v<Tw>)
      for (int k = 1; k < 4; k++) {
        const V wr = tw(2 * k - 2), wi = tw(2 * k - 1), r = y.r[k], i = y.i[k];
        y.r[k] = wr * r - wi * i, y.i[k] = wr * i + wi * r;
      }
    return y;
  }

  // n = 1024 at stride 1: the four outputs of each of eight p's, by turns
  static void first(const T *xr, const T *xi, T *yr, T *yi) {
    const auto *const w = TW.first;
    N::run([=]() KP_LANE_FN {
      for (int p = 0; p < 256; p += 8) {
        const Four y = four(xr + p, xi + p, 256, [&](int k) KP_LANE_FN { return N::load(w[k] + p); });
        N::store_by_turns(yr + 4 * p, y.r), N::store_by_turns(yi + 4 * p, y.i);
      }
    });
  }
  // n = 256 at stride 4: two p's to a vector
  static void second(const T *xr, const T *xi, T *yr, T *yi) {
    const auto *const w = TW.second;
    N::run([=]() KP_LANE_FN {
      for (int at = 0; at < 256; at += 8) {
        const Four y = four(xr + at, xi + at, 256, [&](int k) KP_LANE_FN { return N::load(w[k] + at); });
        const auto put = [](T *to, const V *v) KP_LANE_FN {
          N::store(to, N::firsts(v[0], v[1])), N::store(to + 8, N::firsts(v[2], v[3]));
          N::store(to + 16, N::lasts(v[0], v[1])), N::store(to + 24, N::lasts(v[2], v[3]));
        };
        put(yr + 4 * at, y.r), put(yi + 4 * at, y.i);
      }
    });
  }
  // n = 64, 16 and 4 at stride s = 16, 64 and 256: whole vectors of each p; w: its twiddles, n / 4 of each (null: all 1)
  template <int n, class W> static void pass(const T *xr, const T *xi, T *yr, T *yi, W w) {
    constexpr int s = POINTS / n;
    N::run([=]() KP_LANE_FN {
      for (int p = 0; p < n / 4; p++) {
        V tw[6];
        if constexpr (n > 4)
          for (int k = 0; k < 6; k++) tw[k] = N::all_of(w[k] + p);
        for (int q = 0; q < s; q += 8) {
          const int from = q + s * p, to = q + 4 * s * p;
          const auto put = [&](const Four &y) KP_LANE_FN {
            for (int k = 0; k < 4; k++) N::store(yr + to + k * s, y.r[k]), N::store(yi + to + k * s, y.i[k]);
          };
          if constexpr (n > 4) put(four(xr + from, xi + from, POINTS / 4, [&](int k) KP_LANE_FN { return tw[k]; }));
          else put(four(xr + from, xi + from, POINTS / 4, nullptr));
        }
      }
    });
  }

  // alternating between the two pairs of arrays; the fifth pass lands in (tr, ti)
  static void run(T *re, T *im, T *tr, T *ti) {
    first(re, im, tr, ti);
    second(tr, ti, re, im);
    pass<64>(re, im, tr, ti, TW.third);
    pass<16>(tr, ti, re, im, TW.fourth);
    pass<4>(re, im, tr, ti, nullptr);
  }
};

}  // namespace

void fft1024(float *re, float *im, float *tr, float *ti) { Fft<Eight32>::run(re, im, tr, ti); }
void fft1024(uint16_t *re, uint16_t *im, uint16_t *tr, uint16_t *ti) { Fft<Eight16>::run(re, im, tr, ti); }

void fft1024(std::complex<float> *x) {
  float re[POINTS], im[POINTS], tr[POINTS], ti[POINTS];
  for (int i = 0; i < POINTS; i++) re[i] = x[i].real(), im[i] = x[i].imag();
  fft1024(re, im, tr, ti);
  for (int i = 0; i < POINTS; i++) x[i] = {tr[i], ti[i]};
}

}  // namespace hdz
