// fpvDROID decoder: acquisition. See acquire.h.
#include "acquire.h"

#include <algorithm>
#include <bit>
#include <cmath>

#include "fold.h"
#include "log.h"

namespace kp {

namespace {

// Which of 64 samples are under a threshold, read with the polarity sgn: bit q is x[q]'s.
inline uint64_t under64(const float *x, float sgn, float thr) {
  uint64_t m = 0;
  for (int q = 0; q < 64; q++) m |= static_cast<uint64_t>(sgn * x[q] < thr) << q;
  return m;
}

// Every step-th sample of buf[from, to) into a fold of K bins (v: each bin's sum, n: of how many): a sample's place
// in the line, ph, goes up by step from one to the next and back by the line period T0 once it has reached it, and
// the sample goes into bin ph / step (the last bin takes what a period that is not a whole number of bins leaves
// over).
void fold_part(float *v, int *n, int K, const float *buf, size_t from, size_t to, int step, float sign, double T0) {
  double ph = std::fmod(static_cast<double>(from), T0);
  // From one wrap of ph to the next the bins go up by one a sample, so the samples go in runs: a run's first bin
  // and its length worked out once, and then nothing in its loop but the sums. That holds when ph's arithmetic is
  // exact: a step that is a power of two, and a T0 that step does not take past the next power of two, so that every
  // value ph takes is a whole number of T0's last place and is there to the last bit, as are ph / step and what is
  // left to T0. (Always, at the decoder's 20 MS/s: steps of 4 and periods of 1271 to 1280 samples.) Otherwise each
  // sample's bin is worked out from ph as it comes.
  // (That, for every sample, cost 15 cycles a sample on an LG G7's big core: it did not read the next sample before
  // it knew where this one's sum went, the bin, which waited for ph. In runs it is 4, most of it the buffer coming
  // out of memory.)
  int e;
  std::frexp(T0, &e);
  if ((step & (step - 1)) != 0 || !(T0 + step <= std::ldexp(1.0, e))) {
    for (size_t i = from; i < to; i += static_cast<size_t>(step)) {
      const int k = std::min(K - 1, static_cast<int>(ph / step));
      v[k] += sign * buf[i];
      n[k]++;
      ph += step;
      if (ph >= T0) ph -= T0;
    }
    return;
  }
  const size_t st = static_cast<size_t>(step), bins = static_cast<size_t>(K);
  for (size_t i = from; i < to;) {
    const size_t k0 = static_cast<size_t>(ph / step);
    const size_t run = std::min((to - i + st - 1) / st, static_cast<size_t>(std::ceil((T0 - ph) / step)));
    const size_t own = k0 < bins ? std::min(run, bins - k0) : 0;  // (the rest: into the last bin)
    const float *x = buf + i;
    float *vk = v + k0;
    int *nk = n + k0;
    for (size_t j = 0; j < own; j++) {
      vk[j] += sign * x[j * st];
      nk[j]++;
    }
    for (size_t j = own; j < run; j++) {
      v[bins - 1] += sign * x[j * st];
      n[bins - 1]++;
    }
    i += run * st;
    ph += static_cast<double>(run * st);
    ph -= T0;
  }
}

// The line period by pulses some 32 lines apart, where it is about T: the middle one of those distances, each over
// the lines it is long. (From one pulse to the next it comes in whole samples, 0.05 us, and in noise the middle one was
// often the next sample's: half a microsecond off after ten lines.) Only of those that say T to kNear samples, as far
// off as whole samples have it at the most: the others are of a pulse that is no hsync, or have a hole between them, for
// what was lost is joined over here (Decoder::lost). With a bank in ten lost most of them had, and PAL was taken for NTSC.
double period_far_apart(const std::vector<double> &pulses, double T) {
  constexpr double kNear = 2.5;
  std::vector<double> by;
  size_t b = 0;
  for (const double from : pulses) {
    while (b < pulses.size() && pulses[b] - from < 31.5 * T) b++;
    if (b == pulses.size()) break;
    const double one = (pulses[b] - from) / std::round((pulses[b] - from) / T);
    if (std::fabs(one - T) < kNear) by.push_back(one);
  }
  if (by.empty()) return T;
  std::nth_element(by.begin(), by.begin() + static_cast<std::ptrdiff_t>(by.size() / 2), by.end());
  return by[by.size() / 2];
}

}  // namespace

std::optional<PulseScore> score_pulses(const std::vector<float> &buf, size_t cnt, double fs, float sgn) {
  const std::optional<LevelPair> lv = SyncLevels::survey(buf, cnt, sgn);
  if (!lv) return std::nullopt;
  const float thr = 0.5f * (lv->tip + lv->blank);
  // The pulses: each run of samples under the threshold that is as long as an hsync, by its first sample. Which
  // samples are under is worked out for 64 of them at a time, and then only the places are gone through where a
  // sample is on the other side of the threshold from the one before it: there a pulse begins, or ends. (A sample
  // at a time, the noise decides a branch at every one of them.)
  std::vector<double> edges;
  size_t ls = 0;
  uint64_t before = 0;  // the sample before: 1 when it was under (none is, before the first)
  const float *x = buf.data();
  for (size_t i = 0; i < cnt; i += 64) {
    uint64_t under;
    if (cnt - i >= 64) {
      under = under64(x + i, sgn, thr);
    } else {  // (the last ones: those past the end count as on the last one's side)
      float rest[64];
      std::copy(x + i, x + cnt, rest);
      std::fill(rest + (cnt - i), rest + 64, x[cnt - 1]);
      under = under64(rest, sgn, thr);
    }
    uint64_t turns = under ^ (under << 1 | before);
    before = under >> 63;
    for (; turns; turns &= turns - 1) {
      const int q = std::countr_zero(turns);
      if (under >> q & 1) {
        ls = i + q;
      } else {
        const double w = (i + q - ls) / fs * 1e6;
        if (w > 3.0 && w < 6.5) edges.push_back(static_cast<double>(ls));
      }
    }
  }
  if (edges.size() < 30) return std::nullopt;
  std::vector<double> good;
  for (size_t k = 1; k < edges.size(); k++) {
    const double iv = (edges[k] - edges[k - 1]) / fs * 1e6;
    if (iv > 62.5 && iv < 65.0) good.push_back(iv);
  }
  PulseScore s{*lv, edges.size(), static_cast<float>(good.size()) / (edges.size() - 1), 0};
  if (!good.empty()) {
    std::sort(good.begin(), good.end());
    const double us = 1e-6 * fs;
    s.T_us = period_far_apart(edges, good[good.size() / 2] * us) / us;
  }
  return s;
}

std::optional<PulseLock> acquire_by_pulses(const std::vector<float> &buf, size_t cnt, double fs, bool force_invert,
                                           int std_force, const VideoStd *std_now) {
  std::optional<PulseLock> best;
  for (const float sign : {+1.f, -1.f}) {
    if (force_invert && sign > 0) continue;
    const std::optional<PulseScore> s = score_pulses(buf, cnt, fs, sign);
    if (!s) continue;
    KP_LOGD("video acq: sign %+.0f tip %.2f blank %.2f, %zu pulses, score %.2f", sign, s->levels.tip, s->levels.blank,
            s->pulses, s->score);
    if (!(s->score > (best ? best->by.score : 0))) continue;  // (over 0: some came a line apart, so there is a T_us)
    const bool ntsc = std::fabs(s->T_us - kNtsc.T_us) < std::fabs(s->T_us - kPal.T_us);
    best = PulseLock{sign, *s, std_force ? std_now : ntsc ? &kNtsc : &kPal, s->T_us * 1e-6 * fs};
  }
  return best;
}

std::optional<FoldLock> acquire_by_fold(const std::vector<float> &buf, size_t cnt, double fs, float sign, int std_force,
                                        const VideoStd *std_now, std::optional<double> T_known) {
  constexpr int kParts = kAcqParts, kNeed = 5;
  const double us = 1e-6 * fs;
  const int step = std::max(1, static_cast<int>(std::lround(0.2 * us)));  // every 0.2 us will do: 1 MHz of signal
  const size_t part = cnt / kParts;
  std::optional<FoldLock> got;
  Fold fold;
  for (const VideoStd *cand : {&kNtsc, &kPal}) {
    if ((std_force == 1 && cand != &kNtsc) || (std_force == 2 && cand != &kPal)) continue;
    const double T0 = T_known && cand == std_now ? *T_known : cand->T_us * us;
    const int K = static_cast<int>(T0 / step);
    fold.shape(static_cast<size_t>(std::max(K, 0)), fs, step, true);
    if (K < fold.bins(40.0) || part < static_cast<size_t>(32 * T0)) continue;
    double pos[kParts];
    float tips[kParts], blanks[kParts];
    bool ok[kParts];
    for (int p = 0; p < kParts; p++) {
      fold.v.assign(static_cast<size_t>(K), 0.f);
      fold.n.assign(static_cast<size_t>(K), 0);
      fold_part(fold.v.data(), fold.n.data(), K, buf.data(), p * part, (p + 1) * part, step, sign, T0);
      const std::optional<FoldPulse> hs = fold.pulse(0, K - 1);
      ok[p] = hs && hs->lowest_there();
      if (!ok[p]) continue;
      pos[p] = hs->edge * step;
      tips[p] = hs->tip;
      blanks[p] = hs->blank;
    }
    // the pulse's place from part to part, unwrapped, and the straight line through it
    double u[kParts] = {}, last = 0, sx = 0, sy = 0, sxx = 0, sxy = 0;
    int n_ok = 0, prev = -1;
    for (int p = 0; p < kParts; p++) {
      if (!ok[p]) continue;
      last = prev < 0 ? pos[p] : last + std::remainder(pos[p] - pos[prev], T0);
      u[p] = last;
      prev = p;
      n_ok++;
      sx += p, sy += last, sxx += static_cast<double>(p) * p, sxy += p * last;
    }
    KP_LOGD("video acq by fold: %s: %d of %d parts show a pulse", cand->name, n_ok, kParts);
    if (n_ok < kNeed) continue;
    const double den = n_ok * sxx - sx * sx;
    const double slope = den > 0 ? (n_ok * sxy - sx * sy) / den : 0, at0 = (sy - slope * sx) / n_ok;
    int in = 0;
    float tip_m = 0, blank_m = 0;
    for (int p = 0; p < kParts; p++) {
      if (!ok[p] || std::fabs(u[p] - (at0 + slope * p)) > 0.5 * us) continue;
      in++;
      tip_m += tips[p];
      blank_m += blanks[p];
    }
    if (in < kNeed || in <= (got ? got->parts : 0) || std::fabs(slope) > 1.5 * us) continue;
    // each part's place is its middle's: the line through them, on to the buffer's end
    const double at_end = at0 + slope * (kParts - 0.5);
    got = FoldLock{cand, in, T0 + slope * T0 / static_cast<double>(part),
                   at_end + T0 * std::floor((static_cast<double>(cnt) - at_end) / T0),  // the last hsync in the buffer
                   tip_m / static_cast<float>(in), blank_m / static_cast<float>(in)};
  }
  return got;
}

float stretch_mean(const std::vector<float> &buf, size_t cnt) {
  double sum = 0;
  size_t k = 0;
  for (size_t i = 0; i < cnt; i += 4, k++) sum += buf[i];
  return k ? static_cast<float>(sum / static_cast<double>(k)) : 0.f;
}

UpsideDown::UpsideDown(double fs) : _fs(fs / kStep), _buf(static_cast<size_t>(kAcqS * fs / kStep), 0.f) {}

std::optional<UpsideDown::Scores> UpsideDown::feed(const float *m, size_t cnt, bool poor, float sign) {
  const size_t waited = static_cast<size_t>(std::min<uint64_t>(_wait, cnt));
  _wait -= waited;
  if (!poor) {
    _n = 0;
    return std::nullopt;
  }
  size_t i = waited + (_n > 0 ? _skip : 0);  // (a stretch begun goes on a kStep from its last sample)
  for (; i < cnt && _n < _buf.size(); i += kStep) _buf[_n++] = m[i];
  _skip = i - std::min(i, cnt);
  if (_n < _buf.size()) return std::nullopt;
  _n = 0;
  _wait = static_cast<uint64_t>(kEveryS * _fs * kStep);
  // as acquisition scores it (video.cpp: acquire)
  auto score = [&](float sgn) {
    const std::optional<PulseScore> ps = score_pulses(_buf, _buf.size(), _fs, sgn);
    return ps ? ps->score : 0.f;
  };
  const Scores s{score(sign), score(-sign)};
  KP_LOGD("video: the lock is poor: it scores %.2f the way up it was acquired, %.2f the other", s.own, s.other);
  if (s.other >= kPlain && s.other > s.own) return s;
  return std::nullopt;
}

}  // namespace kp
