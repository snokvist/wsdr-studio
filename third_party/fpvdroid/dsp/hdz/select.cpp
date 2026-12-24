#include "select.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

#include "../fourier.h"

namespace hdz {

namespace {

// Every floor's FFT and window, made once
struct FloorSpectrum {
  static constexpr int kFrames = QuietFloor::kSpec / QuietFloor::kFft;
  static_assert(QuietFloor::kSpec % QuietFloor::kFft == 0);
  kp::Fft fft{QuietFloor::kFft};
  std::vector<float> win = kp::hann(QuietFloor::kFft);
  float scale;  // a bin of white noise: the power of a pair, as AntennaSelect's power counts it
  FloorSpectrum() {
    float w2 = 0;
    for (float w : win) w2 += w * w;
    scale = 1.f / (w2 * kFrames);
  }
};
const FloorSpectrum kFloorSpectrum;

}  // namespace

void QuietFloor::take(const int16_t *x, int at, int n) {
  for (int i = 0, m = std::clamp(kSpec - at, 0, n); i < m; i++) in_[at + i] = std::complex<float>(x[2 * i], x[2 * i + 1]);
}

void QuietFloor::read() {
  const FloorSpectrum &s = kFloorSpectrum;
  float blk[kFft] = {};
  for (int f = 0; f < FloorSpectrum::kFrames; f++) {
    std::complex<float> x[kFft];
    s.fft.run(in_ + f * kFft, s.win.data(), x);
    for (int k = 0; k < kFft; k++) blk[k] += std::norm(x[k]) * s.scale;
  }
  for (int k = 0; k < kFft; k++) bins_[k] = read_ ? bins_[k] + kSmooth * (blk[k] - bins_[k]) : blk[k];
  read_ = true;
  // the quietest of the bins lo..hi either side of 0 Hz
  constexpr int lo = kDcBins + 1, hi = kFft / 2 - kEdgeBins - 1, n = hi - lo + 1;
  std::array<float, 2 * n> cand;
  std::copy(bins_ + lo, bins_ + hi + 1, cand.begin());
  std::copy(bins_ + kFft - hi, bins_ + kFft - lo + 1, cand.begin() + n);
  std::nth_element(cand.begin(), cand.begin() + kQuiet, cand.end());
  double sum = 0;
  for (int j = 0; j < kQuiet; j++) sum += cand[j];
  floor_ = sum / kQuiet;
}

void AntennaSelect::process(int16_t *a, const int16_t *b, size_t pairs, bool locked, float reading_db) {
  while (pairs) {
    const int m = int(std::min<size_t>(pairs, size_t(BLOCK - fill_)));
    const int16_t *in[2] = {a, b};
    for (int t = 0; t < 2; t++) {
      const int16_t *x = in[t];
      int32_t si = 0, sq = 0;
      int64_t sp = 0;
      for (int i = 0, ms = std::clamp(STAT - fill_, 0, m); i < ms; i++) {
        si += x[2 * i], sq += x[2 * i + 1];
        sp += int64_t(x[2 * i]) * x[2 * i] + int64_t(x[2 * i + 1]) * x[2 * i + 1];  // (two full-scale squares overflow 32 bits)
      }
      si_[t] += si, sq_[t] += sq, sp_[t] += sp;
      if (reading_floors()) floor_[t].take(x, fill_, m);
    }
    const int16_t *x = in[sel_];
    const int di = di_[sel_], dq = dq_[sel_];
    for (int i = 0; i < m; i++) {
      a[2 * i] = int16_t(std::clamp(x[2 * i] - di, -32768, 32767));
      a[2 * i + 1] = int16_t(std::clamp(x[2 * i + 1] - dq, -32768, 32767));
    }
    fill_ += m;
    if (fill_ == BLOCK) block_done(locked, reading_db);
    a += 2 * m, b += 2 * m, pairs -= size_t(m);
  }
}

double AntennaSelect::over_floor_db(int t) const {
  const double o = over(t);
  return o > 0 ? 10 * std::log10(o) : 0;
}

void AntennaSelect::block_done(bool locked, float reading_db) {
  const bool first = blocks_ == 0;
  const int k = blocks_ = std::min(blocks_ + 1, 64);
  for (int t = 0; t < 2; t++) {
    const double mean_i = double(si_[t]) / STAT, mean_q = double(sq_[t]) / STAT;
    const double p = double(sp_[t]) / STAT - mean_i * mean_i - mean_q * mean_q;
    mi_[t] += (mean_i - mi_[t]) / k, mq_[t] += (mean_q - mq_[t]) / k;
    di_[t] = int(std::lround(mi_[t])), dq_[t] = int(std::lround(mq_[t]));
    pw_[t] = first ? p : pw_[t] + kSmooth * (p - pw_[t]);
    si_[t] = sq_[t] = sp_[t] = 0;
    if (reading_floors()) floor_[t].read();
  }
  block_n_++;
  static const double step = std::pow(10.0, kStepDb / 10.0);
  if ((!locked || reading_db < kWeakDb) && over(!sel_) > step * over(sel_)) sel_ = !sel_, switches_++;
  fill_ = 0;
}

}  // namespace hdz
