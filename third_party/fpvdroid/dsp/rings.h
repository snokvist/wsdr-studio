// fpvDROID decoder: the discriminator's output, kept for the last kLook + 1 samples: what the notch chain made of it
// (picture_filters.h), or with the comb filter the output as it is (line_separator.h). The decoder draws each line
// a line or so after it arrives, so everything that reads a line reads it from here, by absolute sample index:
// ring[i & mask].
#pragma once
#include <complex>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <vector>

namespace kp {

// cnt values (no more than the ring holds) into a ring of mask + 1, the first of them at index `at`: one stretch,
// or two where it wraps ...
template <class T>
void ring_put(T *ring, size_t mask, uint64_t at, const T *src, size_t cnt) {
  const size_t i = static_cast<size_t>(at) & mask, first = cnt < mask + 1 - i ? cnt : mask + 1 - i;
  std::memcpy(ring + i, src, first * sizeof(T));
  std::memcpy(ring, src + first, (cnt - first) * sizeof(T));
}
// ... and as many out of it again, in one piece.
template <class T>
void ring_get(const T *ring, size_t mask, uint64_t at, T *dst, size_t cnt) {
  const size_t i = static_cast<size_t>(at) & mask, first = cnt < mask + 1 - i ? cnt : mask + 1 - i;
  std::memcpy(dst, ring + i, first * sizeof(T));
  std::memcpy(dst + first, ring, (cnt - first) * sizeof(T));
}

struct SampleRings {
  // The filters fill the rings a piece of samples ahead of the pulse tracking (w), and the decoder reads them only
  // as far as the tracking has got (n: Decoder::track). So the rings are twice what is read back: nothing written
  // ahead lands on a sample still to be read. (From kepyur, gilankpam/kepyur 3c9f51d.)
  static constexpr size_t kLook = 8191;  // how far back of n is read at most: 6.4 lines at 20 MS/s
  static constexpr size_t kSize = 2 * (kLook + 1);
  static constexpr size_t mask = kSize - 1;
  uint64_t n = 0;  // samples the decoder has: [n - kLook - 1, n) are there to read
  uint64_t w = 0;  // samples written so far (n <= w <= n + a piece)
  // The notch chain's (PictureFilters::run): brightness, MHz of discriminator output, and colour at baseband (U/V
  // before the burst rotation). With the comb filter (put_raw): the discriminator's output as it is in `luma`,
  // brightness and colour still together, and nothing in `chroma`.
  std::vector<float> luma;
  std::vector<std::complex<float>> chroma;

  SampleRings() : luma(kSize, 0), chroma(kSize) {}

  // The next cnt samples as they are; w moves on by cnt.
  void put_raw(const float *d, size_t cnt) {
    ring_put(luma.data(), mask, w, d, cnt);
    w += cnt;
  }
  // cnt samples of `luma` from sample `from` on, in one piece.
  void read(int64_t from, float *dst, size_t cnt) const {
    ring_get(luma.data(), mask, static_cast<uint64_t>(from), dst, cnt);
  }

  // Sample i has been written.
  bool written(int64_t i) const { return i < static_cast<int64_t>(n); }
  // Sample i has not been written over, nor will it be within the next `slack` samples.
  bool kept(int64_t i, int64_t slack = 0) const {
    return static_cast<int64_t>(n) - i <= static_cast<int64_t>(kLook) - slack;
  }
  // Samples from..to are all there to read.
  bool has(int64_t from, int64_t to, int64_t slack = 0) const { return written(to) && kept(from, slack); }
};

// The sync path's samples (the decoder's 1 MHz low-pass and 3-point median), the last kMask + 1 of them by
// absolute index: for what looks at a line's sync once the line has ended (the fold of the lines: line_hold.h; the
// vertical sync by its half lines: vert_sync.h; the noise on the sync tip and the back porch: sync_noise.h).
// They are written where they are kept, a piece of them in one stretch: behind the ring there is room for a piece that
// runs over its end.
struct SyncRing {
  static constexpr size_t kMask = 8191, kPiece = 1024;  // (kPiece: the most values at a time)
  std::vector<float> v;
  SyncRing() : v(kMask + 1 + kPiece, 0.f) {}
  // Where the next piece goes, its first being sample `at` ...
  float *piece(uint64_t at) { return v.data() + (static_cast<size_t>(at) & kMask); }
  // ... and it is there, cnt long: what ran over the end goes to the beginning.
  void written(uint64_t at, size_t cnt) {
    const size_t end = (static_cast<size_t>(at) & kMask) + cnt;
    if (end > kMask + 1) std::memcpy(v.data(), v.data() + kMask + 1, (end - kMask - 1) * sizeof(float));
  }
};

// ... as the pulse tracking has them: it is behind what has been put (a piece of samples goes into the ring at
// once), and has taken n. What it has not had yet is not to be read.
struct SyncSamples {
  const SyncRing &ring;
  uint64_t n;
  float operator[](int64_t i) const { return ring.v[static_cast<size_t>(i) & SyncRing::kMask]; }
  // Sample i0 has not been written over.
  bool kept(int64_t i0) const { return i0 >= 0 && static_cast<int64_t>(n) - i0 <= static_cast<int64_t>(SyncRing::kMask); }
  // Samples [i0, i1) are all there to read.
  bool has(int64_t i0, int64_t i1) const { return kept(i0) && i1 <= static_cast<int64_t>(n); }
};

}  // namespace kp
