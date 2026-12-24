// What is shown over a picture without being in it: HDZero's OSD (hdz/osd_draw.h). RGBA pixels, each clear (0) or
// opaque, of a size of its own: whoever draws pictures on a GPU (the screen, the DVR) stretches the layer over the whole
// picture. The decode thread draws it again where it changes; they keep a texture of it each and take only the lines that
// changed (render/layer_texture.h).
// The decode thread never waits for those: it draws only when none of them is taking lines (draw() says), and they
// take theirs side by side.
#pragma once
#include <algorithm>
#include <cstdint>
#include <cstring>
#include <mutex>
#include <shared_mutex>
#include <vector>

namespace kp {

class PictureLayer {
public:
  static constexpr int kBand = 8;  // changes are counted by bands of this many lines

  PictureLayer(int w, int h)
      : width(w), height(h), _px(size_t(w) * h * 4), _changed((h + kBand - 1) / kBand, 1) {}
  const int width, height;

  // Lines [lo, hi) made anew: cleared, then whatever paint(pixels, lo, hi) draws (pixels: the layer's line 0).
  // False: someone is taking lines just now, and nothing was drawn (the caller draws them at its next turn).
  template <class Paint>
  bool draw(int lo, int hi, Paint &&paint) {
    lo = std::clamp(lo, 0, height), hi = std::clamp(hi, lo, height);
    if (lo == hi) return true;
    std::unique_lock l(_m, std::try_to_lock);
    if (!l.owns_lock()) return false;
    const size_t line = size_t(width) * 4;
    std::memset(_px.data() + lo * line, 0, (hi - lo) * line);
    paint(_px.data(), lo, hi);
    _version++;
    for (int b = lo / kBand; b <= (hi - 1) / kBand; b++) _changed[b] = _version;
    return true;
  }

  // take(lo, hi, line lo's pixels) for each run of lines changed since `seen` (0: all of them), which is brought up
  // to now. It may take as long as a GPU needs: only a draw() is held up, and that goes without.
  template <class Take>
  void changes(uint64_t &seen, Take &&take) const {
    std::shared_lock l(_m);
    const int bands = static_cast<int>(_changed.size());
    for (int b = 0; b < bands; b++) {
      if (_changed[b] <= seen) continue;
      const int from = b;
      while (b + 1 < bands && _changed[b + 1] > seen) b++;
      const int lo = from * kBand, hi = std::min((b + 1) * kBand, height);
      take(lo, hi, _px.data() + size_t(lo) * width * 4);
    }
    seen = _version;
  }

private:
  mutable std::shared_mutex _m;
  std::vector<uint8_t> _px;
  uint64_t _version = 1;
  std::vector<uint64_t> _changed;  // each band's last change (_version then)
};

}  // namespace kp
