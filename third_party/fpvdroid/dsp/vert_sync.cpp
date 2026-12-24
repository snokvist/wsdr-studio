// fpvDROID decoder: the vertical sync of a weak signal. See vert_sync.h.
#include "vert_sync.h"

#include <algorithm>
#include <cmath>

namespace kp {

namespace {

// Which half line a field's first broad pulse is, counted as the lines are.
int64_t half_line(FieldStart f) { return 2 * f.line + (f.kind == 1 ? 1 : 0); }

}  // namespace

void VertSync::set_std(const VideoStd &s) {
  _per_field = 2 * s.field_lines + 1;
  _pulses = &s == &kPal ? 5 : 6;
  reset();
}

void VertSync::reset() {
  _n = 0;
  _fold.fill(1);
  _lines = 0;
}

std::optional<FieldStart> VertSync::line(const SyncSamples &s, double ls, double T, double fs, float sign,
                                         LevelPair levels, int64_t line) {
  const double us = 1e-6 * fs;
  const float depth = levels.blank - levels.tip;
  const float share = 1.f / static_cast<float>(std::min(fields() + 1, kFields));
  for (int half = 0; half < 2; half++) {
    const double h0 = ls + half * 0.5 * T;
    const int64_t i0 = static_cast<int64_t>(std::llround(h0 + 5.5 * us)), i1 = static_cast<int64_t>(std::llround(h0 + 26.0 * us));
    float q = 1;
    if (s.has(i0, i1) && depth > 0.02f) {
      float sum = 0;
      int c = 0;
      for (int64_t i = i0; i < i1; i += 4, c++) sum += s[i];
      q = (sign * sum / static_cast<float>(c) - levels.tip) / depth;
    }
    _q[_n++ & 15] = q;
    // (how bright a picture is says nothing of where the vertical sync is, nor does noise past the tip)
    float &f = _fold[static_cast<size_t>((2 * line + half) % _per_field)];
    f += share * (std::clamp(q, 0.f, 1.f) - f);
  }
  _lines = std::min(_lines + 1, 1 << 20);
  if (_n < 12) return std::nullopt;
  // the half lines so far end with this line's second; a vertical sync that began with the line three back
  // (odd) or in its middle (even) has all of its broad pulses, and the half line after them, in by now
  const auto broad = [&](uint64_t back) { return _q[(_n - 1 - back) & 15] < 0.5f; };
  for (int even = 0; even < 2; even++) {
    const uint64_t first = static_cast<uint64_t>(7 - even);  // half lines back from the newest
    bool ok = !broad(first + 1) && !broad(first - static_cast<uint64_t>(_pulses));
    for (int k = 0; k < _pulses && ok; k++) ok = broad(first - static_cast<uint64_t>(k));
    if (ok) return FieldStart{even, line - 3};
  }
  return std::nullopt;
}

std::optional<FieldStart> VertSync::best(std::optional<FieldStart> in_hand, int64_t line) const {
  const int N = _per_field, nb = _pulses;
  if (fields() < 1) return std::nullopt;
  // How much a vertical sync that began at each place would look like one: the mean of the three half lines either side
  // of its broad pulses less that of the pulses, the first ones counted for less. (Some transmitters slide down into
  // them from blanking, over the first two or three: a weak signal's six were 1.0 0.7 0.4 0.3 0.2 0.1. The end of the
  // last one is sharp in every recording.)
  constexpr int kSide = 3;
  constexpr float kBroad[6] = {0.25f, 0.5f, 0.75f, 1, 1, 1};
  float weight[kSide + 6 + kSide], sum = 0;
  for (int k = 0; k < nb; k++) sum += kBroad[6 - nb + k];
  for (int k = 0; k < nb + 2 * kSide; k++)
    weight[k] = k < kSide || k >= kSide + nb ? 0.5f / kSide : -kBroad[6 - nb + k - kSide] / sum;
  std::array<float, kMost + 6 + 2 * kSide> f;  // (the fold, on from its end with its beginning)
  std::copy_n(_fold.begin(), N, f.begin());
  std::copy_n(_fold.begin(), nb + 2 * kSide, f.begin() + N);
  std::array<float, kMost> like{};  // by the place of the first of those half lines, kSide ahead of the first pulse
  for (int k = 0; k < nb + 2 * kSide; k++)
    for (int i = 0; i < N; i++) like[static_cast<size_t>(i)] += weight[k] * f[static_cast<size_t>(i + k)];

  const int at = static_cast<int>(std::max_element(like.begin(), like.begin() + N) - like.begin());
  const float top = like[static_cast<size_t>(at)];
  float rival = 0;
  if (in_hand) {
    rival = like[static_cast<size_t>((half_line(*in_hand) + N - kSide) % N)];
  } else {
    for (int i = kSide + 1; i < N - kSide; i++) rival = std::max(rival, like[static_cast<size_t>((at + i) % N)]);
  }
  if (top < kLeast || top - rival < kOver / static_cast<float>(fields())) return std::nullopt;
  // that place's last half line so far
  const int64_t now = 2 * line + 1, h = now - ((now - at - kSide) % N + N) % N;
  return FieldStart{static_cast<int>(h % 2), h / 2};
}

}  // namespace kp
