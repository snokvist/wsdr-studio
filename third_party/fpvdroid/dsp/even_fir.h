// fpvDROID front end: a filter of 23 taps that are the same from either end, over the stream's I or its Q: the channel
// filter's (channel_filter.h), and the narrower one a weak signal gets with its carrier followed (carrier_track.h).
// Written once, for either arithmetic (lanes.h).
#pragma once
#include "lanes.h"

namespace kp {

constexpr int kFirTaps = 23, kFirHistory = kFirTaps - 1;  // (kFirHistory: the samples it reads before an output's own)

template <class N> class EvenFir {
public:
  using T = typename N::T;
  static constexpr int kVectors = 3;                // of outputs, side by side in a pass
  static constexpr int kOver = kVectors * N::kN;    // so far past a chunk it writes, and reads
  static constexpr int kFront = 24;                 // samples in front of a chunk it reads: the history, in whole vectors
  static_assert(kFront >= kFirHistory && kFront % N::kN == 0);

  void set(const float taps[kFirTaps]) {
    for (int t = 0; t <= kFirHistory / 2; t++) _h[t] = N::from(taps[t]);
  }
  // out[i], for i < n, is the sum of the taps times s[i - kFirHistory] to s[i]. (On 16-byte boundaries, s and out, it
  // goes fastest.)
  void run(const T *s, int n, T *out) const;

private:
  T _h[16] = {};  // from the end to the middle
};

extern template class EvenFir<Lanes32>;
#if defined(__aarch64__)
extern template class EvenFir<Lanes16>;
#endif

}  // namespace kp
