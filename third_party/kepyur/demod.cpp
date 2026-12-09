// kepyur front end, demod()'s half: IQ at the stream's rate in, discriminator output (MHz) out. See video.h.
// Block-wise and branch-free so the compiler vectorises it (the spike's per-sample loop used a whole
// phone core at 40 MS/s). Per chunk of <= kTab samples: DC removal (block mean, smoothed), mix by a
// precomputed rotation table, halfband /2 over a work array with 22 samples of history, the channel filter while
// the sync is noisy (channel_filter.h, fpvDROID's), discriminator.
#include <algorithm>
#include <cmath>
#include <cstring>

#include "channel_filter.h"
#include "vec.h"
#include "video.h"

namespace kp {

void FrontEnd::set_shift(double s) {
  _shift = s;
  tune(_shift + (_chan ? _chan->centre() : 0.f) * 1e6);
}

// The mixer brings hz to 0.
void FrontEnd::tune(double hz) {
  _tr.resize(kTab);
  _ti.resize(kTab);
  for (int i = 0; i < kTab; i++) {
    const double a = -2 * M_PI * hz / _fs_in * i;
    _tr[i] = static_cast<float>(std::cos(a));
    _ti[i] = static_cast<float>(std::sin(a));
  }
  const double a = -2 * M_PI * hz / _fs_in * kTab;
  _stepN = cf(static_cast<float>(std::cos(a)), static_cast<float>(std::sin(a)));
  _rot = cf(1, 0);
}

namespace {
// branch-free atan2 (a polynomial, max error ~1e-4 rad) so the discriminator loop vectorises
inline float atan2_bf(float y, float x) {
  const float ax = std::fabs(x), ay = std::fabs(y);
  const float mx = ax > ay ? ax : ay, mn = ax > ay ? ay : ax;
  const float a = mn / (mx + 1e-20f);
  const float s = a * a;
  float r = ((-0.0464964749f * s + 0.15931422f) * s - 0.327622764f) * s * a + a;
  r = ay > ax ? 1.57079637f - r : r;
  r = x < 0 ? 3.14159274f - r : r;
  return y < 0 ? -r : r;
}
}  // namespace

void FrontEnd::demod(const cf *xs, size_t n, std::vector<float> &out) {
  out.clear();
  // the channel filter as decode() last wanted it: its middle goes to 0 (the mixer), and comes back onto the
  // discriminator's output below
  if (_chan && _chan->retune()) tune(_shift + _chan->centre() * 1e6);
  const float centre = _chan ? _chan->centre() : 0.f;
  const float k = static_cast<float>(_fs_out / (2 * M_PI) / 1e6);  // rad/sample -> MHz
  constexpr int H = kHb - 1;
  // The channel filter wants room for its history in front of each chunk it is given: the halfband's own in front of
  // the mixed samples (not used at 20 MS/s), or as much in front of the decimated ones.
  constexpr int P = ChannelFilter::kHistory;
  static_assert(P == H);
  while (n > 0) {
    const int m = static_cast<int>(std::min<size_t>(n, kTab));
    // DC: block mean, smoothed across blocks (the adapter's DC line)
    // (four sums side by side: one alone waits for its own last add, 1.5 cycles a sample)
    const float *xf = reinterpret_cast<const float *>(xs);  // re, im, re, im ...
    f4 s0{}, s1{}, s2{}, s3{};
    int i4 = 0;
    for (; i4 + 8 <= m; i4 += 8) {
      s0 += load4(xf + 2 * i4), s1 += load4(xf + 2 * i4 + 4);
      s2 += load4(xf + 2 * i4 + 8), s3 += load4(xf + 2 * i4 + 12);
    }
    const f4 s = (s0 + s1) + (s2 + s3);
    float sr = s[0] + s[2], si = s[1] + s[3];
    for (int i = i4; i < m; i++) {
      sr += xs[i].real();
      si += xs[i].imag();
    }
    _dc += (cf(sr / m, si / m) - _dc) * 0.3f;
    const float dr = _dc.real(), di = _dc.imag();
    const float pr = _rot.real(), pi = _rot.imag();
    float *wr = _wr.data() + H, *wi = _wi.data() + H;
    const float *tr = _tr.data(), *ti = _ti.data();
    for (int i = 0; i < m; i++) {
      const float xr = xs[i].real() - dr, xi = xs[i].imag() - di;
      const float cr = pr * tr[i] - pi * ti[i], ci = pr * ti[i] + pi * tr[i];  // rot * step^i
      wr[i] = xr * cr - xi * ci;
      wi[i] = xr * ci + xi * cr;
    }
    _rot *= _stepN;
    if (m < kTab) {  // a short chunk: the next one starts at step^m, not step^kTab
      _rot = cf(pr, pi) * cf(tr[m], ti[m]);
    }
    _rot /= std::abs(_rot);
    // halfband /2 (or pass through), then the discriminator
    const size_t o0 = out.size();
    const float *yr = wr, *yi = wi;  // what the discriminator reads: the mixed samples, or every other one filtered
    float *fr = _wr.data(), *fq = _wi.data();  // ... with the channel filter's room in front
    int ny = m;
    if (_decimate) {
      const float *r = _wr.data(), *q = _wi.data();
      const int j0 = _phase;
      ny = m - 1 - j0 >= 0 ? (m - 1 - j0) / 2 + 1 : 0;  // windows that end inside this chunk
      fr = _yr.data(), fq = _yi.data();
      // Output j's window starts at j0 + 2 j. The filter is zero at its odd places but the centre (0.5) and the
      // same from both ends: even and odd places as straight arrays, six products over the even for each output, four
      // outputs at a time (vec.h; past ny the last group works on what the arrays held, and is not used).
      if (ny > 0) {
        float *er = _er.data(), *ei = _ei.data(), *cr = _cr.data(), *ci = _ci.data();
        for (int e = 0; e < ny + kHb / 2; e++) {  // (the odd places: the centres from kHb / 4 on, one past the windows at the end)
          er[e] = r[j0 + 2 * e];
          cr[e] = r[j0 + 2 * e + 1];
          ei[e] = q[j0 + 2 * e];
          ci[e] = q[j0 + 2 * e + 1];
        }
        for (int j = 0; j < ny; j += 4) {
          f4 a = 0.5f * load4(cr + j + kHb / 4), b = 0.5f * load4(ci + j + kHb / 4);
          for (int t = 0; t < kHb / 4 + 1; t++) {
            a += _h[2 * t] * (load4(er + j + t) + load4(er + j + kHb / 2 - t));
            b += _h[2 * t] * (load4(ei + j + t) + load4(ei + j + kHb / 2 - t));
          }
          store4(fr + P + j, a);
          store4(fq + P + j, b);
        }
      }
      yr = fr + P, yi = fq + P;
      _phase = j0 + 2 * ny - m;  // where the next window starts, relative to the next chunk
      std::memmove(_wr.data(), _wr.data() + m, H * sizeof(float));
      std::memmove(_wi.data(), _wi.data() + m, H * sizeof(float));
    }
    // ... or with the channel filter what that makes of them
    if (_chan && ny > 0) {
      const ChannelFilter::Stream f = _chan->run(fr, fq, ny);
      yr = f.r;
      yi = f.q;
    }
    out.resize(o0 + ny);
    float *d = out.data() + o0;
    float lr = _prev.real(), li = _prev.imag();
    if (ny > 0) {
      d[0] = atan2_bf(yi[0] * lr - yr[0] * li, yr[0] * lr + yi[0] * li) * k;
      for (int j = 1; j < ny; j++) {
        const float re = yr[j] * yr[j - 1] + yi[j] * yi[j - 1];
        const float im = yi[j] * yr[j - 1] - yr[j] * yi[j - 1];
        d[j] = atan2_bf(im, re) * k;
      }
      _prev = cf(yr[ny - 1], yi[ny - 1]);
      if (centre != 0)
        for (int j = 0; j < ny; j++) d[j] += centre;
    }
    xs += m;
    n -= m;
  }
}

}  // namespace kp
