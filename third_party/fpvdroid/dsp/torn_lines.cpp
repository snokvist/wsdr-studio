// fpvDROID decoder: Hold torn lines. See torn_lines.h.
#include "torn_lines.h"

#include <algorithm>
#include <cmath>

#include "sync_noise.h"

namespace kp {

TornLines::TornLines(double fs)
    : _fs(fs), _block(std::max(16, static_cast<int>(std::lround(kBlockUs * 1e-6 * fs)))),
      _need(std::max(3, (3 * _block + 32) / 64)), _raw(kMask + 1, 0.f), _noisy(kMask + 1, 0) {}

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

void TornLines::line(int64_t k, const SampleRings &R, double ls, double T, float sign, LevelPair lv) {
  LineNoise &n = _noise[static_cast<size_t>(k)];
  n.run = run_of(R, ls, T, sign, lv);
  n.whole = n.run >= static_cast<int>(T) / _block - 1;  // (every block of the line but one, at most)
}

void TornLines::keep(uint64_t at, const Demodulated &b, size_t from, size_t cnt, bool in_rings) {
  if (!_keeping || in_rings != _in_rings) _from = at;
  _keeping = true;
  _in_rings = in_rings;
  if (!in_rings) ring_put(_raw.data(), kMask, at, b.d.data() + from, cnt);
  _w = at + cnt;
  // Which of them are known to be noise: as a rule none, on a weak signal too, and then there is nothing to do once the
  // ring has none either.
  constexpr size_t kMark = Demodulated::kMark;
  const uint8_t *marks = b.noisy.empty() ? nullptr : b.noisy.data();
  if (marks && !std::count(marks + from / kMark, marks + (from + cnt - 1) / kMark + 1, uint8_t{1})) marks = nullptr;
  if (marks) _noisy_to = _w;
  if (at > _noisy_to + kMask) return;
  for (size_t k = 0; k < cnt;) {  // (a mark's samples at a time, and no further than the ring's end)
    const size_t to = static_cast<size_t>(at + k) & kMask, left = std::min(cnt - k, kMask + 1 - to);
    const size_t n = marks ? std::min(left, kMark - (from + k) % kMark) : left;
    std::fill_n(&_noisy[to], n, marks ? marks[(from + k) / kMark] : uint8_t{0});
    k += n;
  }
}

namespace {
// Samples [i0, i1) of a ring in one piece: as they lie in it, or a copy of them where they run over its end.
template <class T>
const T *stretch(const std::vector<T> &ring, std::vector<T> &wrap, int64_t i0, int64_t i1) {
  const size_t cnt = static_cast<size_t>(i1 - i0), mask = ring.size() - 1, at = static_cast<size_t>(i0) & mask;
  if (at + cnt <= ring.size()) return ring.data() + at;
  if (wrap.size() < cnt) wrap.resize(cnt);
  ring_get(ring.data(), mask, static_cast<uint64_t>(i0), wrap.data(), cnt);
  return wrap.data();
}
}  // namespace

// The noise of the line that began at ls: its longest run of noisy blocks (0: the line is not in the ring, or
// there are no levels to measure it against).
uint8_t TornLines::run_of(const SampleRings &R, double ls, double T, float sign, LevelPair lv) {
  const int64_t i0 = static_cast<int64_t>(std::ceil(ls)), i1 = static_cast<int64_t>(ls + T);
  if (!_keeping || i0 < static_cast<int64_t>(_from) || i1 > static_cast<int64_t>(_w) ||
      static_cast<int64_t>(_w) - i0 > static_cast<int64_t>(kMask))
    return 0;
  const float span = lv.blank - lv.tip;
  if (span < 0.2f) return 0;
  const float *x = stretch(_in_rings ? R.luma : _raw, _wrap, i0, i1);  // x[i]: sample i0 + i
  // (null: none of the line is known to be noise, as of any signal but a weak one)
  const uint8_t *noisy = static_cast<uint64_t>(i0) < _noisy_to ? stretch(_noisy, _noisy_wrap, i0, i1) : nullptr;
  // (out of range: over a sync depth under the tip, or 3.5 over blanking, where white is ~2.5 over it)
  const float middle = sign * (lv.tip + 1.75f * span), reach = 2.75f * span;
  int run = 0, longest = 0;
  for (int64_t b = 0; b + _block <= i1 - i0; b += _block) {
    int out = 0;
    for (int i = 0; i < _block; i++) out += std::fabs(x[b + i] - middle) > reach;
    if (noisy) out = std::max(out, static_cast<int>(std::count(noisy + b, noisy + b + _block, uint8_t{1})));
    run = out >= _need ? run + 1 : 0;
    longest = std::max(longest, run);
  }
  if (longest <= kCleanMost) return static_cast<uint8_t>(longest);
  // Is the line's sync clean where it is flat (the windows the sync's noise is read in, sync_noise.h): every
  // sample within a sync depth of the window's mean? (By the output alone: in a stretch known to be noise the lines
  // before may have made it as clean as any, carrier_track.h, and such a line is worth its place in the picture.
  // MEASURED: with a mark in it taken for a torn sync, five recordings made noisy came out up to 8 % further from
  // their clean pictures.)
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
