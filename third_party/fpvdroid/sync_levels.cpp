// fpvDROID decoder: the sync levels. See sync_levels.h.
#include "sync_levels.h"

#include <algorithm>
#include <cmath>

namespace kp {

SyncLevels::SyncLevels(double fs, bool follow) : _fs(fs), _follow(follow), _hist(kBins, 0) {}

bool SyncLevels::mean(const SampleRings &R, double from, double to, float &out) const {
  const int64_t i0 = static_cast<int64_t>(from), i1 = static_cast<int64_t>(to);
  if (!R.has(i0, i1)) return false;
  float s = 0;
  for (int64_t i = i0; i < i1; i++) s += R.luma[i & R.mask];
  out = sign * s / static_cast<float>(i1 - i0);
  return true;
}

std::optional<LevelPair> SyncLevels::survey(const std::vector<float> &buf, size_t cnt, float sgn) {
  // (a bin more than the histogram has: a sample outside it is counted there, so that none takes a branch)
  std::vector<uint32_t> hist(kBins + 1, 0);
  // Every fourth sample, kRun of them at a time: the bin of each first, then the counts, eight at a time with
  // their bins read before the first of them is counted. (Bin and count in one loop, a sample at a time, cost 27
  // cycles a sample on an LG G7's big core for 14 instructions, with the buffer in its cache or not: it did not
  // read the next sample before it knew where the count went, the bin. This way it is 9.)
  constexpr size_t kRun = 64;
  uint32_t bins[kRun];
  const float *x = buf.data();
  uint32_t *h = hist.data();
  for (size_t i = 0; i < cnt; i += 4 * kRun) {
    const size_t run = std::min(kRun, (cnt - i + 3) / 4);
    for (size_t q = 0; q < run; q++) {
      const float v = sgn * x[i + 4 * q];
      const int b = static_cast<int>((v - kLo) / (kHi - kLo) * kBins);
      bins[q] = std::min(static_cast<uint32_t>(b), static_cast<uint32_t>(kBins));  // (under 0: far over, as unsigned)
    }
    size_t q = 0;
    for (; q + 8 <= run; q += 8) {
      const uint32_t b0 = bins[q], b1 = bins[q + 1], b2 = bins[q + 2], b3 = bins[q + 3];
      const uint32_t b4 = bins[q + 4], b5 = bins[q + 5], b6 = bins[q + 6], b7 = bins[q + 7];
      h[b0]++, h[b1]++, h[b2]++, h[b3]++;
      h[b4]++, h[b5]++, h[b6]++, h[b7]++;
    }
    for (; q < run; q++) h[bins[q]]++;
  }
  uint32_t total = 0;  // samples inside the histogram
  for (int k = 0; k < kBins; k++) total += h[k];
  return from_hist(hist, total);
}

void SyncLevels::acquired(float sgn, float tip_a, float blank_a) {
  sign = sgn;
  tip = tip_a;
  blank = blank_a;
  thr = 0.5f * (tip + blank);
}

void SyncLevels::set(float tip_m, float blank_m) {
  tip = tip_m;
  blank = blank_m;
  thr = 0.5f * (tip + blank);
  _gated = std::max(_gated, kSettle);
}

void SyncLevels::restart() {
  _gated = 0;
  _run = _gap = _fast = 0;
  _drift = _scatter = 0;
  std::fill(_hist.begin(), _hist.end(), 0);  // (track's histogram starts empty after the next acquisition)
}

void SyncLevels::track(float m) {
  // level tracking histogram (every 8th sample), refreshed every ~40 ms
  if ((++_hdec & 7) != 0) return;
  const float v = sign * m;
  const int b = static_cast<int>((v - kLo) / (kHi - kLo) * kBins);
  if (b >= 0 && b < kBins) {
    _hist[b]++;
    _hist_count++;
  }
  if (_hist_count >= static_cast<uint64_t>(_fs * 0.04 / 8)) {
    if (const std::optional<LevelPair> lv = from_hist(_hist, static_cast<uint32_t>(_hist_count))) {
      tip = 0.8f * tip + 0.2f * lv->tip;
      blank = 0.8f * blank + 0.2f * lv->blank;
      thr = 0.5f * (tip + blank);
    }
    std::fill(_hist.begin(), _hist.end(), 0);
    _hist_count = 0;
  }
}

// The two levels in the histogram: its lowest peak, and the next one far enough above it.
std::optional<LevelPair> SyncLevels::from_hist(const std::vector<uint32_t> &hist, uint32_t total) {
  const int nb = kBins;
  if (total < 1000) return std::nullopt;
  uint32_t c = 0;
  int p0 = 0, p1 = nb - 1;
  for (int i = 0; i < nb; i++) {
    c += hist[i];
    if (c >= total * 0.005) { p0 = i; break; }
  }
  c = 0;
  for (int i = nb - 1; i >= 0; i--) {
    c += hist[i];
    if (c >= total * 0.005) { p1 = i; break; }
  }
  if (p1 - p0 < 20) return std::nullopt;
  std::vector<float> sm(nb, 0);
  for (int i = 0; i < nb; i++) {
    float s = 0;
    for (int k = -4; k <= 4; k++) {
      const int j = i + k;
      if (j >= 0 && j < nb) s += hist[j];
    }
    sm[i] = s / 9;
  }
  float mx = 0;
  for (int i = p0; i <= p1; i++) mx = std::max(mx, sm[i]);
  std::vector<int> peaks;
  const int dist = std::max(3, (p1 - p0) / 40);
  for (int i = p0; i <= p1; i++) {
    if (sm[i] < mx * 0.02) continue;
    bool ok = true;
    for (int k = -dist; k <= dist && ok; k++) {
      const int j = i + k;
      if (k != 0 && j >= 0 && j < nb && sm[j] > sm[i]) ok = false;
    }
    if (ok && (peaks.empty() || i - peaks.back() > dist)) peaks.push_back(i);
  }
  if (peaks.size() < 2) return std::nullopt;
  const float bw = static_cast<float>((kHi - kLo) / nb);
  const float tipv = static_cast<float>(kLo) + (peaks[0] + 0.5f) * bw;
  const float span = (p1 - p0) * bw;
  for (size_t k = 1; k < peaks.size(); k++) {
    const float v = static_cast<float>(kLo) + (peaks[k] + 0.5f) * bw;
    if (v - tipv > 0.12f * span) return LevelPair{tipv, v};
  }
  return std::nullopt;
}

// The lines lately were off the kept levels one way: by more than kSlideSigmas times what their scatter makes of
// their average (a leaky one over kDriftLines lines: its variance is theirs over 2 kDriftLines - 1), and by more
// than a hundredth of the sync depth. And they agree with each other to a tenth of the depth: in heavy noise, with
// clicks in the sync, two lines off the same way are not a slide, and levels that followed them a quarter of the
// way would wander.
bool SyncLevels::sliding() const {
  const float d = std::fabs(_drift), depth = blank - tip;
  return d > 0.01f * depth && d * d > kSlideSigmas * kSlideSigmas / (2 * kDriftLines - 1) * _scatter &&
         _scatter < 0.01f * depth * depth;
}

void SyncLevels::measure(const SampleRings &R, double ls) {
  const double us = 1e-6 * _fs;
  float t, b;
  if (!mean(R, ls + kTipUs[0] * us, ls + kTipUs[2] * us, t)) return;
  if (!mean(R, ls + kPorchUs[0] * us, ls + kPorchUs[2] * us, b)) return;
  if (b - t < 0.05f) return;
  const float et = t - tip, eb = b - blank, e = 0.5f * (et + eb);
  const float a = !settled() ? 0.1f : _fast > 0 || (_follow && sliding()) ? 0.25f : 1.f / 64;
  if (_fast > 0) _fast--;
  tip += a * et;
  blank += a * eb;
  thr = 0.5f * (tip + blank);
  _gated++;
  // this line into what the next ones go by
  _scatter += ((e - _drift) * (e - _drift) - _scatter) / kScatterLines;
  _drift += (e - _drift) / kDriftLines;
}

LineLevels SyncLevels::look(const SampleRings &R, double ls) {
  if (!_follow) return {};
  const double us = 1e-6 * _fs;
  const float depth = blank - tip;
  float t0, t1, b0, b1, front;
  if (depth < 0.2f || !mean(R, ls - kFrontUs[0] * us, ls - kFrontUs[1] * us, front) ||
      !mean(R, ls + kTipUs[0] * us, ls + kTipUs[1] * us, t0) || !mean(R, ls + kTipUs[1] * us, ls + kTipUs[2] * us, t1) ||
      !mean(R, ls + kPorchUs[0] * us, ls + kPorchUs[1] * us, b0) ||
      !mean(R, ls + kPorchUs[1] * us, ls + kPorchUs[2] * us, b1)) {
    _run = 0;
    return {};
  }
  const float t = 0.5f * (t0 + t1), b = 0.5f * (b0 + b1);
  const bool pulse = std::fabs(t1 - t0) < 0.2f * depth && std::fabs(b1 - b0) < 0.2f * depth &&
                     std::fabs(front - b) < 0.3f * depth && std::fabs(b - t - depth) < 0.3f * depth;
  if (!pulse || std::fabs(t - tip) <= 0.25f * depth || std::fabs(b - blank) <= 0.25f * depth) {
    if (pulse || ++_gap > 4) _run = 0;
    return {};
  }
  _gap = 0;
  if (_run > 0 && std::fabs(t - _run_tip) < 0.25f * depth && std::fabs(b - _run_blank) < 0.25f * depth) {
    _run++;
    _run_tip += (t - _run_tip) / static_cast<float>(_run);
    _run_blank += (b - _run_blank) / static_cast<float>(_run);
  } else {
    _run = 1;
    _run_tip = t;
    _run_blank = b;
  }
  LineLevels line{LevelPair{t, b}, false};
  if (_run >= kJumpLines) {
    tip = _run_tip;
    blank = _run_blank;
    thr = 0.5f * (tip + blank);
    _run = 0;
    _fast = kFastLines;
    _drift = 0;
    jumps++;
    line.jumped = true;
  }
  return line;
}

}  // namespace kp
