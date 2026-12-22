// fpvDROID decoder: how noisy the sync is. The sync path's samples about their own mean where a line is flat, mean
// square: on the sync tip and on the back porch, the smaller of the two, and of the last kLines lines' (a field,
// about) the one in the middle. Noise is on both and on every line; what is not noise is on one of them or on some
// lines:
//  - the burst gets through the sync path's low-pass a little (a 13th of it at 20 MS/s): on a clean signal the
//    porch alone never read more than 36 depths of sync to one of noise, however clean. So the porch is read as
//    the means of samples half a subcarrier cycle apart, which have next to none of it.
//  - one camera's picture begins 8.7 us after the sync's edge, not the standard's 9.4, and its bright left edge
//    counted as noise: the porch is read as far as 8.0 us.
//  - one transmitter's sync tip is not flat for a third of the time (the one whose levels jump with a flashing
//    light), another's sits on the adapter's DC line for a quarter of every field, where the chip takes the
//    carrier half away and what follows the tip rings (its levels slide with the picture down the field, and the
//    DC line is 2 MHz under the carrier at 20 MS/s): hence the smaller of the two, and a field's lines.
//  - a jump of the levels inside a few lines' porches is not noise either: one transmitter jumps 14 times a second
//    with a light flashing in the picture.
// Read on the porch alone, over 32 lines, a strong signal from that camera passed for a noisy one half of the time,
// and the front end's channel filter came in and stayed: coloured specks all over a clean picture.
// Against the sync depth that is the sync's snr, which two things go by: the colour (burst_lock.h: a burst as noisy
// as that is not one to follow line by line) and the front end's channel filter (channel_filter.h). Each by a
// NoisyLatch of its own.
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <optional>

#include "rings.h"

namespace kp {

// What a line's sync shows where it is flat: the mean, and the noise about it (mean square), of its tip and of its
// back porch (there of samples half a subcarrier's cycle apart, two and two: above). One reading a line, for the
// noise (SyncNoise) and for the levels a noisy signal is drawn against (drawn_levels.h).
struct SyncReading {
  struct Flat {
    float mean, var;
  };
  Flat tip, porch;
  // ... of the line that began at ls (fsc: the colour subcarrier, Hz). Nothing: it is not in the ring.
  static std::optional<SyncReading> of(const SyncSamples &s, double ls, double fs, double fsc);
};

class SyncNoise {
public:
  // Of the last kLines lines' readings, the middle one; judged on every kEvery lines (and known once that many are
  // in, as before the window was a field long: waiting for a whole field put 50 ms on the picture's return after
  // the signal had been gone).
  static constexpr int kLines = 256, kEvery = 32;
  // The smaller of two readings is the smaller of the two, and the porch's pairs lose some of the noise with the
  // burst: on plain noise the sync read 1.25 times as clean as on the porch alone (clean recordings with noise
  // added, NTSC and PAL, 20 and 40 MS/s: 1.22 to 1.27). Put back, so that what goes by it (the channel filter, the
  // colour) sees the same noise as the same number as before.
  static constexpr float kScale = 1.25f * 1.25f;
  // Where a line's sync is flat, in us after its hsync's edge: on the tip, and on the back porch (as far as 8.0:
  // above).
  static constexpr double kTipUs[2] = {1.5, 4.2}, kPorchUs[2] = {5.6, 8.0};
  // The lock is lost: the measure starts over.
  void restart() { _n = 0; }
  // A line has ended: what its sync showed.
  void line(const SyncReading &r) {
    const float v = kScale * std::min(r.tip.var, r.porch.var);
    // In order as well (the readings since restart(), as many as the ring holds), so that the middle one of them
    // all, asked for every block of samples, is a read: the median taken afresh with nth_element was 2 % of the
    // decode thread's cycles on the LG G7 at 40 MS/s. Two moves of at most 1 KiB a line instead.
    int n = _n;
    if (n == kLines) {  // the ring is full: the reading this one replaces leaves the order
      // (a reading not found, which only a NaN could be, takes the last one out instead: no move past the end)
      const int i = std::min(static_cast<int>(std::lower_bound(_sorted, _sorted + n, _var[_at]) - _sorted), n - 1);
      std::memmove(_sorted + i, _sorted + i + 1, static_cast<size_t>(n - 1 - i) * sizeof(float));
      n--;
    }
    const int j = static_cast<int>(std::upper_bound(_sorted, _sorted + n, v) - _sorted);
    std::memmove(_sorted + j + 1, _sorted + j, static_cast<size_t>(n - j) * sizeof(float));
    _sorted[j] = v;
    _var[_at] = v;
    _at = (_at + 1) % kLines;
    _n = std::min(_n + 1, kLines);
  }
  // Another kEvery lines are in since this was last true: time to judge by snr().
  bool round() const { return _at % kEvery == 0; }
  // The sync depth over the noise; 0: not known (fewer than kEvery lines measured, or no depth worth the name).
  // window: of how many of the last lines (at most kLines). The whole field's steadies the channel filter and the
  // colour; a check that must see the noise rise within a few lines takes kEvery, and is the more easily fooled.
  float snr(float depth, int window = kLines) const {
    if (_n < kEvery || !(depth > 0.05f)) return 0;
    const int m = std::min({_n, window, kLines});
    return depth / std::sqrt(std::max(m == _n ? _sorted[m / 2] : median_of_last(m), 1e-6f));
  }

private:
  // The middle one of the last m readings, fewer than all of them (the short window): taken afresh.
  float median_of_last(int m) const {
    float v[kLines];
    for (int k = 0; k < m; k++) v[k] = _var[(_at + kLines - 1 - k) % kLines];
    std::nth_element(v, v + m / 2, v + m);
    return v[m / 2];
  }
  float _var[kLines] = {};
  float _sorted[kLines] = {};  // _var's last _n readings, in order
  int _n = 0, _at = 0;
};

inline std::optional<SyncReading> SyncReading::of(const SyncSamples &s, double ls, double fs, double fsc) {
  const double us = 1e-6 * fs;
  // The samples [from, to) (us after ls); gap > 0: the means of two samples that far apart.
  const auto flat = [&](const double (&at)[2], int gap, Flat &f) {
    const int64_t i0 = std::llround(ls + at[0] * us), i1 = std::llround(ls + at[1] * us) - gap;
    if (i1 <= i0 || !s.has(i0, i1 + gap)) return false;
    float sum = 0, sq = 0;
    for (int64_t i = i0; i < i1; i++) {
      const float x = gap > 0 ? 0.5f * (s[i] + s[i + gap]) : s[i];
      sum += x;
      sq += x * x;
    }
    const float cnt = static_cast<float>(i1 - i0), mean = sum / cnt;
    f = {mean, std::max(0.f, sq / cnt - mean * mean)};
    return true;
  };
  const int half = static_cast<int>(std::lround(fs / (2 * fsc)));
  SyncReading r;
  if (!flat(SyncNoise::kTipUs, 0, r.tip) || !flat(SyncNoise::kPorchUs, half, r.porch)) return std::nullopt;
  return r;
}

// Is the sync noisy? Not by the moment (the transmitter whose levels jump with a flashing light has its sync
// noisy for a millisecond at every jump): by how much of the time lately. Noisy, once the snr has been under `on`
// for more than half of it; clean again, once it has been over `off` for four fifths.
struct NoisyLatch {
  float on, off;
  bool noisy = false;
  float under_on = 0, under_off = 0;  // how much of the time lately the snr was under each
  // a: the share of "lately" that this measurement stands for
  bool update(float snr, float a) { return update(snr, a, a); }
  // ... and with a "lately" of its own for being clean again (a_clean: this measurement's share of that one), where
  // that is to take longer than being found noisy. What is found noisy starts its way back from there.
  bool update(float snr, float a, float a_clean) {
    under_on += a * ((snr < on ? 1.f : 0.f) - under_on);
    under_off += a_clean * ((snr < off ? 1.f : 0.f) - under_off);
    const bool was = noisy;
    noisy = noisy ? !(under_off < 0.2f) : under_on > 0.5f;
    if (noisy && !was) under_off = std::max(under_off, under_on);
    return noisy;
  }
  void reset() {
    noisy = false;
    under_on = under_off = 0;
  }
  // Noisy, as if it had been all along (and clean again only once it has been over `off` for long enough).
  void set_noisy() {
    noisy = true;
    under_on = under_off = 1;
  }
};

}  // namespace kp
