// fpvDROID decoder: the colour through the channel filter, evened out. See filter_colour.h.
#include "filter_colour.h"

#include <algorithm>

namespace kp {

FilterColour::FilterColour(double fs) : _fs(fs) { std::fill(std::begin(_gain), std::end(_gain), 1.f); }

void FilterColour::set_std(const VideoStd &s) {
  if (s.fsc == _fsc) return;
  _fsc = s.fsc;
  make();
}

void FilterColour::set_filter(ChannelFilter::Shape filter) {
  const bool reshaped = filter.width != _filter.width;  // (where it sits only moves the table along)
  _filter = filter;
  if (reshaped) make();
}

void FilterColour::make() {
  if (_filter.width <= 0) return;
  float h[ChannelFilter::kTaps];
  ChannelFilter::taps(_filter.width, _fs, h);
  // the taps' response to a carrier `mhz` from the filter's middle (the filter's own delay left out)
  const auto H = [&](double mhz) {
    constexpr int D = ChannelFilter::kHistory / 2;
    const double w = 2 * M_PI * mhz * 1e6 / _fs;
    double acc = h[D];
    for (int t = 0; t < D; t++) acc += 2 * h[t] * std::cos(w * (D - t));
    return acc;
  };
  const double sc = _fsc * 1e-6;
  float gain = 1;
  for (int i = 0; i < kN; i++) {
    const double f = (i + 0.5) / kPerMhz, carrier = H(f);
    if (carrier >= kLeastCarrier) {
      const double g = (H(f + sc) + H(f - sc)) / (2 * carrier);
      gain = static_cast<float>(1 / std::clamp(g, 1 / kMost, kMost));
    }
    _gain[i] = gain;
  }
}

}  // namespace kp
