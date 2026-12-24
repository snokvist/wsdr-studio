#include "symbol.h"

#include <algorithm>

#include "arithmetic.h"
#include "eight.h"
#include "fft.h"
#include "resample.h"
#include "tables.h"

namespace hdz {

namespace {

constexpr int FIRST = fft_bin(-kEdge);  // the band's first carrier: from there to the FFT's end, and on from its start
static_assert(T % 8 == 0 && N % 8 == 0);

template <class E> class Math final : public SymbolMath {
  using V = typename E::V;
  using S = typename E::T;
  alignas(64) S cr_[N], ci_[N];        // the rotation
  alignas(64) S re_[2][N], im_[2][N];  // each antenna's carriers

 public:
  void rotation(int n, double a, double b) override {
    // 64 steps from 0, times where every 64 begin: two short tables
    float table[4][64];
    ramp(table[0], table[1], 64, 0, b), ramp(table[2], table[3], 32, a, 64 * b);
    const float *const step_r = table[0], *const step_i = table[1], *const at_r = table[2], *const at_i = table[3];
    S *const cr = cr_, *const ci = ci_;
    E::run([=]() KP_LANE_FN {
      V c[8], s[8];
      for (int k = 0; k < 8; k++) c[k] = E::from_floats(step_r + 8 * k), s[k] = E::from_floats(step_i + 8 * k);
      for (int i = 0; i < n; i += 64) {
        const V r = E::all(at_r[i / 64]), q = E::all(at_i[i / 64]);
        for (int k = 0; k < 8; k++)
          E::store(cr + i + 8 * k, c[k] * r - s[k] * q), E::store(ci + i + 8 * k, c[k] * q + s[k] * r);
      }
    });
  }

  void carriers(int x, const uint16_t *re, const uint16_t *im) override {
    alignas(64) S turned[2][N];
    S *const yr = turned[0], *const yi = turned[1];
    const S *const cr = cr_, *const ci = ci_;
    E::run([=]() KP_LANE_FN {
      for (int i = 0; i < N; i += 8) {
        const V r = E::of_bits(load8w(re + i)), q = E::of_bits(load8w(im + i)), c = E::load(cr + i), s = E::load(ci + i);
        E::store(yr + i, r * c - q * s), E::store(yi + i, r * s + q * c);
      }
    });
    fft1024(yr, yi, re_[x], im_[x]);
  }

  void bins(int x, std::span<const int> at, std::complex<float> *out) const override {
    for (const int f : at) *out++ = {E::value(re_[x][f]), E::value(im_[x][f])};
  }

  void band(int x, std::complex<float> *out) const override {
    const S *const xr = re_[x], *const xi = im_[x], *const cr = cr_, *const ci = ci_;
    float *const o = reinterpret_cast<float *>(out);
    E::run([=]() KP_LANE_FN {
      // n carriers in a row, the band's from `to` on, eight at a time, the last eight from n - 8 on
      const auto some = [&](int from, int to, int n) KP_LANE_FN {
        for (int k = 0; k < n; k += 8) {
          const int at = std::min(k, n - 8);
          const V r = E::load(xr + from + at), q = E::load(xi + from + at), c = E::load(cr + to + at), s = E::load(ci + to + at);
          const V re = r * c - q * s, im = r * s + q * c;
          float *const pairs = o + 2 * (to + at);
          E::wide(E::turns(re, im), [=](int i, f4 x) KP_LANE_FN { store4(pairs + i, x); });
          E::wide(E::turns_on(re, im), [=](int i, f4 x) KP_LANE_FN { store4(pairs + 8 + i, x); });
        }
      };
      some(FIRST, 0, N - FIRST), some(0, N - FIRST, kBand - (N - FIRST));
    });
  }

  float prefix(const uint16_t *re, const uint16_t *im, int syms, float *fr, float *fi) const override {
    f4 power = {};
    f4 *const sum = &power;
    E::run([=]() KP_LANE_FN {
      f4 p = {};
      for (int i = 0; i < T; i += 8) {
        V r = E::all(0), q = r, pw = r;
        for (int k = 0; k < syms; k++) {
          const uint16_t *const a = re + k * T + i, *const b = im + k * T + i;
          const V xr = E::of_bits(load8w(a)), xi = E::of_bits(load8w(b)), yr = E::of_bits(load8w(a + N)), yi = E::of_bits(load8w(b + N));
          r = r + xr * yr + xi * yi, q = q + xi * yr - xr * yi, pw = pw + xr * xr + xi * xi;
        }
        const auto add = [](float *to, V v) KP_LANE_FN {
          E::wide(v, [=](int at, f4 x) KP_LANE_FN { store4(to + at, load4(to + at) + x); });
        };
        add(fr + i, r), add(fi + i, q);
        E::wide(pw, [&](int, f4 x) KP_LANE_FN { p += x; });
      }
      *sum = p;
    });
    return sum4(power);
  }
};

}  // namespace

std::unique_ptr<SymbolMath> SymbolMath::make() {
  if (default_arithmetic() == Arithmetic::Half) return std::make_unique<Math<Eight16>>();
  return std::make_unique<Math<Eight32>>();
}

}  // namespace hdz
