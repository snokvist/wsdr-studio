// fpvDROID decoder: the picture's black and white points. See picture_levels.h.
#include "picture_levels.h"

#include <algorithm>
#include <cmath>

namespace kp {

PictureLevels::PictureLevels(double fs) : _fs(fs), _hist(kBins, 0) {}

void PictureLevels::set_on(bool on) {
  if (on == _on) return;
  _on = on;
  _use = 0;
  restart_count();
}

void PictureLevels::set_std(const VideoStd &s) {
  const double period = _fs / s.fsc;  // samples
  _box = std::max(1, static_cast<int>(period));
  _part = static_cast<float>(period - _box);
  const double a0 = s.window.start_us * 1e-6 * _fs, aw = s.window.width_us * 1e-6 * _fs;
  _from = a0 + aw * kFrom - period / 2;
  _step = aw * (kTo - kFrom) / (kPoints - 1);
  const double lines_s = 1e6 / s.T_us;
  _in = static_cast<float>(1 / (kInS * lines_s));
  restart_count();
}

void PictureLevels::restart_count() {
  std::fill(_hist.begin(), _hist.end(), 0u);
  _lines = 0;
  _last.reset();
}

void PictureLevels::line(const SampleRings &R, double ls, float sign, const LevelPair &lv, bool locked, bool clean) {
  if (!_on) return;
  if (_learned) _use = std::min(1.f, _use + _in);  // (eased in once, as the range is first learned)
  if (!clean) {
    // what was counted so far is let go (an update, and two in a row, are of a clean signal only)
    if (_lines || _last) restart_count();
    return;
  }
  if (!locked) return;
  _odd = !_odd;
  if (_odd) return;
  const float depth = lv.blank - lv.tip;
  if (!(depth > 0)) return;
  const int64_t first = static_cast<int64_t>(ls + _from);
  const int64_t last = static_cast<int64_t>(ls + _from + _step * (kPoints - 1)) + _box + 1;
  if (!R.has(first, last)) return;
  // a point's mean to black-to-white units: (sign * sum / period - blank) / (2.5 depth)
  const float per = 1.f / (_box + _part), k = sign * per / (2.5f * depth), off = lv.blank / (2.5f * depth);
  const float bins_per = kBins / (kHistHi - kHistLo);
  const float *lr = R.luma.data();
  for (int q = 0; q < kPoints; q++) {
    const int64_t i = static_cast<int64_t>(ls + _from + _step * q);
    float sum = 0;
    for (int j = 0; j < _box; j++) sum += lr[(i + j) & R.mask];
    sum += _part * lr[(i + _box) & R.mask];
    const float y = sum * k - off;
    const int b = static_cast<int>((y - kHistLo) * bins_per);
    _hist[std::clamp(b, 0, kBins - 1)]++;
  }
  if (++_lines >= kUpdateLines) update();
}

void PictureLevels::update() {
  // the percentiles of the kUpdateLines * kPoints points, each at the middle of its bin
  const float width = (kHistHi - kHistLo) / kBins;
  const auto at = [&](float share) {
    const uint32_t want = static_cast<uint32_t>(share * (kUpdateLines * kPoints));
    uint32_t seen = 0;
    for (int b = 0; b < kBins; b++) {
      seen += _hist[b];
      if (seen > want) return kHistLo + (b + 0.5f) * width;
    }
    return kHistHi;
  };
  const BlackWhite now{std::clamp(at(kDarkest), kBlackLo, kBlackHi), std::clamp(at(kBrightest), kWhiteLo, kWhiteHi)};
  const std::optional<BlackWhite> last = _last;
  restart_count();
  _last = now;
  if (!last) return;
  // as far as both updates go
  const float black = std::max(now.black, last->black), white = std::min(now.white, last->white);
  if (!_learned) {
    _camera = {black, std::max(white, black + kMinSpan)};
    _learned = true;
    return;
  }
  if (black < _camera.black) _camera.black += kWiden * (black - _camera.black);
  if (white > _camera.white) _camera.white += kWiden * (white - _camera.white);
}

}  // namespace kp
