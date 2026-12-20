// fpvDROID decoder: Hold torn lines. See torn_lines.h.
#include "torn_lines.h"

#include <algorithm>
#include <cmath>

#include "sync_noise.h"

namespace kp {

TornLines::TornLines(double fs)
    : _fs(fs), _block(std::max(16, static_cast<int>(std::lround(kBlockUs * 1e-6 * fs)))),
      _need(std::max(3, (3 * _block + 32) / 64)), _raw(kMask + 1, 0.f) {}

void TornLines::set_std(const VideoStd &s) {
  _noise.resize(static_cast<size_t>(s.window.lines));
  for (std::vector<Row> &rows : _rows) rows.resize(_noise.size());
  forget();
}

void TornLines::forget() {
  std::fill(_noise.begin(), _noise.end(), LineNoise{});
  for (std::vector<Row> &rows : _rows) std::fill(rows.begin(), rows.end(), Row{});
  _torn_before = false;
  _leak = 0;
  _keeping = false;
}

void TornLines::begin_field() { std::fill(_noise.begin(), _noise.end(), LineNoise{}); }

void TornLines::line(int64_t k, double ls, double T, float sign, LevelPair lv) {
  LineNoise &n = _noise[static_cast<size_t>(k)];
  n.run = run_of(ls, T, sign, lv);
  n.whole = n.run >= static_cast<int>(T) / _block - 1;  // (every block of the line but one, at most)
}

// Samples [i0, i1) of the discriminator's output in one piece: as they lie in the ring, or a copy of them where
// they run over its end.
const float *TornLines::stretch(int64_t i0, int64_t i1) {
  const size_t cnt = static_cast<size_t>(i1 - i0), at = static_cast<size_t>(i0) & kMask;
  if (at + cnt <= kMask + 1) return _raw.data() + at;
  if (_wrap.size() < cnt) _wrap.resize(cnt);
  ring_get(_raw.data(), kMask, static_cast<uint64_t>(i0), _wrap.data(), cnt);
  return _wrap.data();
}

// The noise of the line that began at ls: its longest run of noisy blocks (0: the line is not in the ring, or
// there are no levels to measure it against).
uint8_t TornLines::run_of(double ls, double T, float sign, LevelPair lv) {
  const int64_t i0 = static_cast<int64_t>(std::ceil(ls)), i1 = static_cast<int64_t>(ls + T);
  if (!_keeping || i0 < static_cast<int64_t>(_from) || i1 > static_cast<int64_t>(_w) ||
      static_cast<int64_t>(_w) - i0 > static_cast<int64_t>(kMask))
    return 0;
  const float span = lv.blank - lv.tip;
  if (span < 0.2f) return 0;
  const float *x = stretch(i0, i1);  // x[i]: sample i0 + i
  const float inv = 1.f / span;
  int run = 0, longest = 0;
  for (int64_t b = 0; b + _block <= i1 - i0; b += _block) {
    int out = 0;
    for (int i = 0; i < _block; i++) {
      const float u = (sign * x[b + i] - lv.tip) * inv;  // 0 at the tip, 1 at blanking, ~3.5 at white
      out += u < -1.f || u > 4.5f;
    }
    run = out >= _need ? run + 1 : 0;
    longest = std::max(longest, run);
  }
  if (longest <= kCleanMost) return static_cast<uint8_t>(longest);
  // Is the line's sync clean where it is flat (the windows the sync's noise is read in, sync_noise.h): every
  // sample within a sync depth of the window's mean?
  const double us = 1e-6 * _fs;
  const auto clean = [&](const double window[2]) {
    const int64_t j0 = static_cast<int64_t>(ls + window[0] * us) - i0;
    const int64_t j1 = static_cast<int64_t>(ls + window[1] * us) - i0;
    float sum = 0;
    for (int64_t j = j0; j < j1; j++) sum += x[j];
    const float mean = sum / static_cast<float>(std::max<int64_t>(1, j1 - j0));
    for (int64_t j = j0; j < j1; j++)
      if (std::fabs(x[j] - mean) > span) return false;
    return true;
  };
  if (clean(SyncNoise::kTipUs) && clean(SyncNoise::kPorchUs)) return kCleanMost;
  return static_cast<uint8_t>(std::min(longest, 255));
}

bool TornLines::hold_row(int field, int64_t k, int lag) {
  const size_t r = static_cast<size_t>(k), apart = static_cast<size_t>(lag);
  const LineNoise noise = _noise[r];
  // (with the comb filter a row is combed with the lines lag above and below it: torn, they tear it too)
  uint8_t beside = 0;
  if (lag && r >= apart) beside = std::max(beside, _noise[r - apart].run);
  if (lag && r + apart < _noise.size()) beside = std::max(beside, _noise[r + apart].run);
  const bool torn = noise.run >= (_torn_before ? kBurstGoesOn : kBurstBegin);
  const bool after = _torn_before;  // the row after a torn one has some of it still
  _torn_before = torn;
  _leak += (torn ? 256 : 0) - (_leak >> 8);
  _torn += torn;
  Row &row = _rows[field][r];
  if ((torn || after || beside >= kBurstBegin) && row.shown && row.held < kHoldMax &&
      (_leak < kBurstLines * 256 || noise.whole)) {
    row.held++;
    _held++;
    return true;
  }
  if (!torn) row.held = 0;
  row.shown = true;
  return false;
}

}  // namespace kp
