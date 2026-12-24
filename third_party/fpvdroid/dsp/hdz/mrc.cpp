#include "mrc.h"

#include <algorithm>
#include <array>
#include <cmath>

#include "resample.h"
#include "tables.h"

namespace hdz {

namespace {

using cf = std::complex<float>;

// The groups of empty carriers: either side of the band in two halves, and its centre (without carrier 0). (Halves,
// since the delay is told from how the noise turns along the groups, and from the band's one side to the other it may
// have gone round.)
struct Group {
  int from, to;
  float at;    // their mean carrier
  float left;  // what the resampler leaves of white noise there (0.27 to 0.29 and 0.49 to 0.52 in the wide band, 0.32
               // and 0.42 to 0.43 in the narrow)
  int size() const { return to - from + 1 - (from < 0 && to > 0); }
};
constexpr Group kGroup[] = {{-499, -478, -488.5f, 0.30f}, {-477, -456, -466.5f, 0.46f}, {-8, 3, -30 / 11.0f, 1},
                            {456, 477, 466.5f, 0.46f},   {478, 499, 488.5f, 0.30f}};
// A group with so many times the quietest's power on either antenna has another transmitter in it: the others go for it.
constexpr float kStandsOut = 3;
// The coherence the weights go by at most: read a little high they would cancel the signal with the noise.
constexpr float kMost = 0.95f;

}  // namespace

std::span<const int> SharedNoiseMeter::bins() {
  static const std::array<int, kBins> at = [] {
    std::array<int, kBins> at;
    int n = 0;
    for (const Group &g : kGroup)
      for (int k = g.from; k <= g.to; k++)
        if (k) at[size_t(n++)] = fft_bin(k);
    return at;
  }();
  return at;
}

void SharedNoiseMeter::symbol(const cf *a, const cf *b, float dc) {
  Sum x[kGroups];
  float all = 1e-30f;
  for (int g = 0; g < kGroups; g++) {
    int n = 0;
    for (int k = kGroup[g].from; k <= kGroup[g].to; k++) {
      if (k == 0) continue;
      if (tells_noise(k, dc)) x[g].ab += *a * std::conj(*b), x[g].a += std::norm(*a), x[g].b += std::norm(*b), n++;
      a++, b++;
    }
    const float full = float(kGroup[g].size()) / float(n);  // (as of all its carriers)
    x[g].ab *= full, x[g].a *= full, x[g].b *= full;
    all += x[g].a + x[g].b;
  }
  // (a symbol counts by its shape, not its size: what is louder than the noise for a symbol or two is something else)
  n_++;
  const float f = 1.0f / float(std::min(n_, kMean));
  for (int g = 0; g < kGroups; g++)
    s_[g].ab += (x[g].ab / all - s_[g].ab) * f, s_[g].a += (x[g].a / all - s_[g].a) * f, s_[g].b += (x[g].b / all - s_[g].b) * f;
  if (n_ % kEvery == 0) read();
}

void SharedNoiseMeter::read() {
  cf v[kGroups];
  float a[kGroups], b[kGroups];
  for (int g = 0; g < kGroups; g++) {
    v[g] = s_[g].ab / std::sqrt(s_[g].a * s_[g].b + 1e-30f);
    const float scale = 1 / (float(kGroup[g].size()) * kGroup[g].left);
    a[g] = s_[g].a * scale, b[g] = s_[g].b * scale;
  }
  const float quiet_a = *std::min_element(a, a + kGroups), quiet_b = *std::min_element(b, b + kGroups);
  const auto counts = [&](int g) { return a[g] <= kStandsOut * quiet_a && b[g] <= kStandsOut * quiet_b; };
  // the delay at which the groups agree best, to 8 samples either way
  constexpr float STEP = float(2 * M_PI / N) / 2;  // half a sample
  float best = -1, turn = 0;
  for (int d = -16; d <= 16; d++) {
    cf sum{};
    for (int g = 0; g < kGroups; g++)
      if (counts(g)) sum += v[g] * std::polar(1.0f, -float(d) * STEP * kGroup[g].at);
    if (std::norm(sum) > best) best = std::norm(sum), turn = float(d) * STEP;
  }
  // and the line through them (held level where they are all on one side)
  float n = 0, k = 0, kk = 478.0f * 478;
  cf sum{}, along{};
  for (int g = 0; g < kGroups; g++) {
    if (!counts(g)) continue;
    const cf u = v[g] * std::polar(1.0f, -turn * kGroup[g].at);
    n++, k += kGroup[g].at, kk += kGroup[g].at * kGroup[g].at, sum += u, along += u * kGroup[g].at;
  }
  now_ = {.reading = now_.reading + 1};
  if (n == 0) return;  // (another transmitter in every group on one antenna or the other: nothing known of the noise)
  const cf slope = (n * along - k * sum) / (n * kk - k * k), mid = (sum - slope * k) / n;
  const float high = std::max(std::abs(mid + float(kEdge) * slope), std::abs(mid - float(kEdge) * slope));
  const float held = std::min(1.0f, kMost / (high + 1e-30f));
  now_.mid = mid * held, now_.slope = slope * held, now_.turn = turn;
}

void Mrc::weigh(const Channel ch[2], const float noise[2], const SharedNoise &shared, Gains out[2], float share[Channel::N]) {
  if (shared.reading != reading_) {
    reading_ = shared.reading;
    float tr[Channel::N], ti[Channel::N];
    ramp(tr, ti, Channel::N, -kEdge * shared.turn, shared.turn);
    for (int j = 0; j < Channel::N; j++) {
      const float k = float(j - kEdge), r = shared.mid.real() + shared.slope.real() * k, i = shared.mid.imag() + shared.slope.imag() * k;
      re_[j] = r * tr[j] - i * ti[j], im_[j] = r * ti[j] + i * tr[j];
    }
  }
  // R over what the noises share: [n0, c; conj(c), n1], c the coherence as read. An antenna with next to no noise (a dead
  // input: all zeros) has no signal either, and shares nothing.
  const float most = std::max(noise[0], noise[1]), least = 1e-9f * most + 1e-30f, p0 = std::max(noise[0], least), p1 = std::max(noise[1], least);
  const float over = std::min(p0, p1) < 1e-3f * most ? 1e6f : (ch[0].power / p0 + ch[1].power / p1) / (SharedNoise::kClear * kPilotSize * kPilotSize);
  const float f = 1 + over * over, n0 = f * std::sqrt(p0 / p1), n1 = f * std::sqrt(p1 / p0);
  const float *const ar = ch[0].re, *const ai = ch[0].im, *const br = ch[1].re, *const bi = ch[1].im;
  for (int j = 0; j < Channel::N; j++) {
    const float cr = re_[j], ci = im_[j];
    // conj(h0) n1 - conj(h1 c), conj(h1) n0 - conj(h0) c
    const float xr = ar[j] * n1 - (br[j] * cr - bi[j] * ci), xi = -ai[j] * n1 + (br[j] * ci + bi[j] * cr);
    const float yr = br[j] * n0 - (ar[j] * cr + ai[j] * ci), yi = -bi[j] * n0 - (ar[j] * ci - ai[j] * cr);
    // (times h it is real, and what the signal comes to)
    const float k = kPilotSize / (xr * ar[j] - xi * ai[j] + yr * br[j] - yi * bi[j] + 1e-30f);
    out[0].re[j] = xr * k, out[0].im[j] = xi * k, out[1].re[j] = yr * k, out[1].im[j] = yi * k;
    share[j] = k;
  }
  // (R's determinant: of what the two share in the middle of the band)
  share_out(share, std::sqrt(p0 * p1) * (f * f - std::norm(shared.mid)) / f);
}

}  // namespace hdz
