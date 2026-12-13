// fpvDROID front end: the channel filter. See channel_filter.h.
#include "channel_filter.h"

#include <algorithm>
#include <cmath>
#include <cstring>

#include "sums.h"
#include "vec.h"

namespace kp {

ChannelFilter::ChannelFilter(double fs, bool always_in)
    : _fs(fs), _always_in(always_in), _hist_r(kHistory, 0.f), _hist_q(kHistory, 0.f) {}

void ChannelFilter::steer(const Sync &s, double seconds) {
  Shape want = _want.load(std::memory_order_relaxed);
  const float width = want.width;
  if (s.snr <= 0) {
    // No lock, or no levels yet. The filter stays as it is, which a weak signal needs to be found again; but not
    // for long, in case it is the filter that is in the way.
    if (s.acquiring && width > 0 && (_lost += seconds) > kLostS) {
      want.width = 0;
      _want.store(want, std::memory_order_relaxed);
      _at_n = 0;
      _noise.reset();
    }
    return;
  }
  _lost = 0;
  // Where the middle of the signal's swing is: 1.75 sync depths above the tip, with the tip and the depth as the
  // decoder has them now. A weak signal's levels are not the transmitter's: they are pulled towards the middle of
  // whatever band reaches the discriminator, which is the filter's own middle once it is in, and the depth
  // shrinks by as much. Tip and depth as they are measured still lead there: each time the filter is put where
  // they say, it is that much nearer (by the part of the swing that is left), and it never runs past. (With a
  // depth from elsewhere under a shrunk tip it runs away: every step pulls the tip further.) Smoothed over
  // kSmoothS, so that levels that jump with the picture do not have the filter chasing them. (The levels are the
  // signal's the right way up; the filter sits in the stream, where an upside-down signal's middle is at minus
  // that. Put without the polarity it was on the wrong side of the carrier, by twice the middle's distance.)
  const float depth = s.blank - s.tip, at = s.sign * (s.tip + 1.75f * depth);
  const float sm = _at_n++ == 0 ? 1.f : static_cast<float>(std::min(1.0, seconds / kSmoothS));
  _at += sm * (at - _at);
  _now += sm * (depth - _now);
  // How wide: by the transmitter's sync depth, which is the deepest seen (a weak signal's only ever shrinks; the
  // smoothed one, or the noise in a weak signal's levels would make it deeper and deeper)
  _depth = std::max({_depth * static_cast<float>(1 - seconds / 60), _now, s.depth_ref});
  // In: by how much of the last tenth of a second or so the sync was noisy; out: by how much of the last second it
  // was clean (NoisyLatch; noisy: the filter is in).
  const bool noisy = _noise.update(s.snr, static_cast<float>(std::min(1.0, seconds / kJudgeS)),
                                   static_cast<float>(std::min(1.0, seconds / kLeaveS)));
  if (!noisy && !_always_in) {
    if (width > 0) {
      want.width = 0;
      _want.store(want, std::memory_order_relaxed);
    }
    return;
  }
  // (no depth worth the name seen yet: as wide as for the transmitter that swings widest, which costs the others
  // some of the gain and breaks no picture)
  const float w = _depth >= kMinDepth ? std::clamp(std::round(kDepths * _depth), kMinMhz, kMaxMhz) : kMaxMhz;
  if (width <= 0 || std::fabs(w - width) >= 2) want.width = w;
  if (width <= 0 || std::fabs(_at - want.centre) > 0.5f) want.centre = std::round(_at * 4) / 4;
  _want.store(want, std::memory_order_relaxed);
}

void ChannelFilter::taps(float width, double fs, float h[kTaps]) {
  const double fc = 0.5e6 * width / fs;  // its edge, of the sample rate
  double sum = 0;
  for (int i = 0; i < kTaps; i++) {
    const double k = i - (kTaps - 1) / 2.0;
    const double win = 0.42 - 0.5 * std::cos(2 * M_PI * i / (kTaps - 1)) + 0.08 * std::cos(4 * M_PI * i / (kTaps - 1));
    h[i] = static_cast<float>((k == 0 ? 2 * fc : std::sin(2 * M_PI * fc * k) / (M_PI * k)) * win);
    sum += h[i];
  }
  for (int i = 0; i < kTaps; i++) h[i] = static_cast<float>(h[i] / sum);
}

bool ChannelFilter::retune() {
  const Shape want = _want.load(std::memory_order_relaxed);
  const float w = want.width, c = w > 0 ? want.centre : 0;
  if (w == _width && c == _centre) return false;
  _width = w;
  _centre = c;
  _changes.fetch_add(1, std::memory_order_relaxed);
  if (w > 0) taps(w, _fs, _h);
  _used.store({w, c}, std::memory_order_relaxed);
  return true;
}

ChannelFilter::Stream ChannelFilter::run(float *r, float *q, int n) {
  std::memcpy(r, _hist_r.data(), kHistory * sizeof(float));
  std::memcpy(q, _hist_q.data(), kHistory * sizeof(float));
  std::memcpy(_hist_r.data(), r + n, kHistory * sizeof(float));
  std::memcpy(_hist_q.data(), q + n, kHistory * sizeof(float));
  if (_width <= 0) return {r + kHistory / 2, q + kHistory / 2};
  fir(r, n, _fr);
  fir(q, n, _fq);
  return {_fr.data(), _fq.data()};
}

// One half of the stream (I or Q) through the filter: n samples out of the n + kHistory at s.
void ChannelFilter::fir(const float *s_in, int n, std::vector<float> &out_v) const {
  constexpr int Hc = kHistory, D = Hc / 2;
  out_v.resize(static_cast<size_t>(n));
  const float *__restrict s = s_in;
  float *__restrict out = out_v.data();
  // (the taps as locals: read from _h in the loop they are loaded again after every store to out, which for all
  // the compiler knows may have changed them: twelve loads more for every four outputs on arm64)
  float h[D + 1];
  for (int t = 0; t <= D; t++) h[t] = _h[t];
  // kGroups groups of four outputs a pass (vec.h), each output through the same arithmetic as one alone. A group's
  // windows are those of the group before it four places on, so most of what it reads another group of the pass
  // reads too and is loaded once: 31 loads for 12 outputs where group by group it is 69. A phone's core does
  // about one 128-bit load or operation a cycle (LG G7), so group by group half of this loop is loads: 36 cycles
  // for four outputs, 29 this way. (With four groups the compiler runs out of registers, and it is no faster.)
  // The middle tap's products come first, in a pass of their own, and the groups start from them as stored. A sum
  // that starts with two products leaves the compiler to pick which of them goes into the add whole (a fused
  // multiply-add on arm64), and with the middle tap's product made in the groups' loop it picked the other one
  // than it does for one output alone: other last bits, once in a few million samples.
  constexpr int kGroups = 3;
  const int whole = n - n % (4 * kGroups);  // what the groups take
  for (int i = 0; i < whole; i++) out[i] = h[D] * s[i + D];
  int j = 0;
  for (; j < whole; j += 4 * kGroups) {
    KP_SUMS_AS_WRITTEN
    v4f a[kGroups];
    for (int g = 0; g < kGroups; g++) a[g] = load4(out + j + 4 * g);
    for (int t = 0; t < D; t++)
      for (int g = 0; g < kGroups; g++)
        a[g] += h[t] * (load4(s + j + 4 * g + t) + load4(s + j + 4 * g + Hc - t));
    for (int g = 0; g < kGroups; g++) store4(out + j + 4 * g, a[g]);
  }
  for (; j < n; j++) {  // (what is left; the taps are the same from either end)
    float acc = h[D] * s[j + D];
    for (int t = 0; t < D; t++) acc += h[t] * (s[j + t] + s[j + Hc - t]);
    out[j] = acc;
  }
}

}  // namespace kp
