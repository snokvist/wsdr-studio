// fpvDROID front end: a filter of 23 taps that are the same from either end, over the stream's I or its Q: the channel
// filter's (channel_filter.h), and the narrower one a weak signal gets with its carrier followed (carrier_track.h).
#pragma once
#include <cstdint>
#include <vector>

namespace kp {

class EvenFir {
public:
  static constexpr int kTaps = 23;
  static constexpr int kHistory = kTaps - 1;  // samples it reads ahead of a chunk's
  static constexpr int kGroups16 = 3;         // in 16-bit floats: outputs a pass, in eights
  static constexpr int kOver = 8 * kGroups16;  // ... and so how far past a chunk it writes, and run16() reads

  // half: run() counts in 16-bit floats (half.h; only on a core that has them)
  explicit EvenFir(bool half = false) : _half(half) {}
  void set(const float taps[kTaps]);
  const float *taps() const { return _h; }
  // out[i], for i < n, is the sum of the taps times s[i] to s[i + kHistory]. out has room for kOver more.
  void run(const float *s, int n, float *out);
  // The same of 16-bit floats, in and out (arm64 only). s has kOver more after its n + kHistory, too; what comes of
  // those lies past the n outputs.
  void run16(const uint16_t *s, int n, uint16_t *out) const;

private:
  [[maybe_unused]] bool _half;
  float _h[kTaps] = {};
  // 16-bit floats: the taps from the end to the middle (_h[0 .. kHistory / 2]) as their bits, and a chunk of samples
  uint16_t _h16[kTaps / 2 + 1] = {};
  std::vector<uint16_t> _s16;
};

}  // namespace kp
