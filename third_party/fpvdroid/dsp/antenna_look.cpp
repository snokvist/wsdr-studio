// The look at a block of both antennas' samples: see antenna_look.h.
#include "antenna_look.h"

#include <cmath>
#include <cstring>

#include "bank_paths.h"
#include "lanes.h"

namespace kp::antenna_look {

namespace {
// Side by side: path A's stretches in the first four columns, path B's in the last.
constexpr size_t kSignals = 2 * kStretches;
template <class T>
struct alignas(16) Signals {
  T re[kPoints][kSignals], im[kPoints][kSignals];
};

template <class N>
struct Tables {
  typename N::T window[kPoints];                         // Hann
  typename N::V re[3][kPoints / 4], im[3][kPoints / 4];  // exp(-2 pi i q k / 64), q = 1 .. 3
  Tables() {
    const auto turn = [](size_t k) { return 2 * M_PI * static_cast<double>(k) / kPoints; };
    for (size_t k = 0; k < kPoints; k++) window[k] = N::from(0.5 - 0.5 * std::cos(turn(k)));
    for (size_t q = 1; q < 4; q++)
      for (size_t k = 0; k < kPoints / 4; k++) {
        re[q - 1][k] = N::all(static_cast<float>(std::cos(turn(q * k))));
        im[q - 1][k] = N::all(static_cast<float>(-std::sin(turn(q * k))));
      }
  }
};
template <class N>
const Tables<N> &tables() {
  static const Tables<N> t;
  return t;
}

// N::kN of the signals from column `from` on, each its spectrum in place of its points. Radix 4, from the whole down
// (place_of: where the bins are then).
template <class N>
KP_LANE_FN inline void transform(Signals<typename N::T> &x, size_t from, const Tables<N> &t) {
  using V = typename N::V;
  const auto quarter = [&](size_t at, size_t h, auto put) KP_LANE_FN {
    const auto re = [&](size_t q) KP_LANE_FN { return N::load(&x.re[at + q * h][from]); };
    const auto im = [&](size_t q) KP_LANE_FN { return N::load(&x.im[at + q * h][from]); };
    const V r0 = re(0), r1 = re(1), r2 = re(2), r3 = re(3), i0 = im(0), i1 = im(1), i2 = im(2), i3 = im(3);
    const V sr = r0 + r2, si = i0 + i2, dr = r0 - r2, di = i0 - i2, tr = r1 + r3, ti = i1 + i3, ur = r1 - r3, ui = i1 - i3;
    N::store(&x.re[at][from], sr + tr), N::store(&x.im[at][from], si + ti);
    put(at + h, 0, dr + ui, di - ur), put(at + 2 * h, 1, sr - tr, si - ti), put(at + 3 * h, 2, dr - ui, di + ur);
  };
  for (size_t h = kPoints / 4; h > 1; h /= 4)
    for (size_t at = 0; at < kPoints; at += 4 * h)
      for (size_t k = 0; k < h; k++) {
        const size_t turn = k * (kPoints / 4 / h);
        quarter(at + k, h, [&](size_t to, size_t q, V r, V i) KP_LANE_FN {
          const V c = t.re[q][turn], s = t.im[q][turn];
          N::store(&x.re[to][from], r * c - i * s), N::store(&x.im[to][from], r * s + i * c);
        });
      }
  for (size_t at = 0; at < kPoints; at += 4)
    quarter(at, 1, [&](size_t to, size_t, V r, V i) KP_LANE_FN { N::store(&x.re[to][from], r), N::store(&x.im[to][from], i); });
}

// Over n of the bins, A's power, B's, and the real and the imaginary part of A times the conjugate of B, of all stretches
// together. H: four T side by side.
template <class H, class T>
KP_LANE_FN inline v4f sum_over(const Signals<T> &x, const uint8_t *bins, size_t n) {
  H aa{}, bb{}, re{}, im{};
  for (size_t k = 0; k < n; k++) {
    H ar, ai, br, bi;
    std::memcpy(&ar, x.re[bins[k]], sizeof ar), std::memcpy(&br, x.re[bins[k]] + kStretches, sizeof br);
    std::memcpy(&ai, x.im[bins[k]], sizeof ai), std::memcpy(&bi, x.im[bins[k]] + kStretches, sizeof bi);
    aa = aa + ar * ar + ai * ai, bb = bb + br * br + bi * bi;
    re = re + ar * br + ai * bi, im = im + ai * br - ar * bi;
  }
  const v4f all[] = {__builtin_convertvector(aa, v4f), __builtin_convertvector(bb, v4f), __builtin_convertvector(re, v4f),
                     __builtin_convertvector(im, v4f)};
  return Lanes32::fours(all);
}
template <class H, class T>
KP_LANE_FN inline void sums(const Signals<T> &x, const Bins &bins, float scale, v4f *out) {
  *out++ = scale * sum_over<H>(x, bins.band.data(), bins.band.size());
  for (size_t g = 0; g < bins.groups.size(); g += bins.a_group) *out++ = scale * sum_over<H>(x, &bins.groups[g], bins.a_group);
}

}  // namespace

void look(const cf *a, const cf *b, size_t n, const Bins &bins, v4f *out) {
  const Tables<Lanes32> &t = tables<Lanes32>();
  Signals<float> x;
  for (size_t s = 0; s < kStretches; s++) {
    const cf *const pa = a + stretch_at(s, n), *const pb = b + stretch_at(s, n);
    for (size_t k = 0; k < kPoints; k++) {
      const float w = t.window[k];
      x.re[k][s] = w * pa[k].real(), x.im[k][s] = w * pa[k].imag();
      x.re[k][s + kStretches] = w * pb[k].real(), x.im[k][s + kStretches] = w * pb[k].imag();
    }
  }
  transform<Lanes32>(x, 0, t), transform<Lanes32>(x, kStretches, t);
  sums<v4f>(x, bins, 1, out);
}

#if defined(__aarch64__)
// Eight samples (rows) of eight signals (columns), from eight rows of a signal's samples.
KP_HALF_INLINE static void columns(const int16x8_t (&x)[kSignals], int16x8_t (&y)[8]) {
  int16x8_t a[8], b[8];
  for (int k = 0; k < 4; k++) a[2 * k] = vzip1q_s16(x[k], x[k + 4]), a[2 * k + 1] = vzip2q_s16(x[k], x[k + 4]);
  for (int k = 0; k < 4; k++) b[2 * k] = vzip1q_s16(a[k], a[k + 4]), b[2 * k + 1] = vzip2q_s16(a[k], a[k + 4]);
  for (int k = 0; k < 4; k++) y[2 * k] = vzip1q_s16(b[k], b[k + 4]), y[2 * k + 1] = vzip2q_s16(b[k], b[k + 4]);
}

// A sample goes in as 1/512 of its count: what a carrier at the ADC's full scale adds up to over a band is then still within
// a 16-bit float, and the ADC's own steps are hundreds of its smallest ones.
KP_HALF_CODE void look(const uint8_t *a, const uint8_t *b, size_t n, const Bins &bins, v4f *out) {
  constexpr int kDown = 13;  // (1/512 of a count that is in the top 12 bits of 16)
  constexpr float kUp = 512.f * 512;
  const Tables<Lanes16> &t = tables<Lanes16>();
  Signals<uint16_t> x;
  for (size_t k = 0; k < kPoints; k += 8) {
    int16x8_t re[kSignals], im[kSignals], r[8], i[8];
    for (size_t s = 0; s < kStretches; s++) {
      const size_t at = 8 * (stretch_at(s, n) + k);
      const int16x8x4_t v = a == b ? eight_words<false>(a + at, b + at) : eight_words<true>(a + at, b + at);
      re[s] = v.val[0], im[s] = v.val[1], re[s + kStretches] = v.val[2], im[s + kStretches] = v.val[3];
    }
    columns(re, r), columns(im, i);
    for (size_t j = 0; j < 8; j++) {
      const float16x8_t w = vreinterpretq_f16_u16(vdupq_n_u16(t.window[k + j]));
      half::store8h(x.re[k + j], vmulq_f16(vcvtq_n_f16_s16(r[j], kDown), w));
      half::store8h(x.im[k + j], vmulq_f16(vcvtq_n_f16_s16(i[j], kDown), w));
    }
  }
  transform<Lanes16>(x, 0, t);
  typedef _Float16 H __attribute__((vector_size(8)));
  sums<H>(x, bins, kUp, out);
}
#endif

}  // namespace kp::antenna_look
