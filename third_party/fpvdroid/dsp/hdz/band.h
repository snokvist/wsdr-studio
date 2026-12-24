// Which of HDZero's two bands a signal is in, before a front end can lock to it: the wide band, symbols at 27 MS/s
// (27 MHz, every mode but one), or the narrow, at 17 (540p60: the VTX's "narrow" setting). A front end locks only to
// its own band's symbols, so the band is told first, from the samples as they come (40 MS/s IQ): each symbol's
// cyclic prefix is a copy of its end, N samples of the band later. kepyur's (bd401c4, fumimatsu's: band.h is its
// detect.h's band part, the thresholds its, measured on a Nano 90).
#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

#include "tables.h"

namespace hdz {

enum class Band { Wide, Narrow };
constexpr int msps(Band b) { return b == Band::Narrow ? 17 : 27; }  // its OFDM's sample rate, MS/s
constexpr const char *band_name(Band b) { return b == Band::Narrow ? "narrow" : "wide"; }
constexpr Band other(Band b) { return b == Band::Narrow ? Band::Wide : Band::Narrow; }

// The cyclic prefix's correlation at a band's symbols, over `pairs` samples of 40 MS/s (at(i): sample i as a
// std::complex<float>, every third taken): the correlation of each sample with the one N samples of the band later,
// folded at the band's symbol period into 64 phases, normalized by their power. The prefix's phase stands out; a
// tone or a DC offset correlates at every phase, so the median comes off. About 0 where the band's symbols are not.
template <class At>
double prefix_score(size_t pairs, Band band, At at) {
  constexpr int kBins = 64;
  std::array<double, kBins> re{}, im{}, power{}, score{};
  const int rate = msps(band), delay = (N * 40 + rate / 2) / rate;
  const double step = 3.0 * kBins * rate / (T * 40.0);
  double phase = 0;
  for (size_t i = 0; i + size_t(delay) < pairs; i += 3) {
    const int b = int(phase);
    const std::complex<float> x = at(i), u = at(i + size_t(delay));
    re[b] += double(x.real()) * u.real() + double(x.imag()) * u.imag();
    im[b] += double(x.real()) * u.imag() - double(x.imag()) * u.real();
    power[b] += double(std::norm(x)) + double(std::norm(u));
    phase += step;
    if (phase >= kBins) phase -= kBins;
  }
  for (int b = 0; b < kBins; b++)
    if (power[b] > 0) score[b] = 2 * std::hypot(re[b], im[b]) / power[b];
  std::sort(score.begin(), score.end());
  return score.back() - score[kBins / 2];
}

// The band two scores show, or none when they show neither clearly: the better band's score at least 0.24 and 0.14
// over the other's (kepyur's thresholds). 16 x 8192 pairs (3.3 ms) of samples are enough.
inline std::optional<Band> band_of(double wide, double narrow) {
  if (std::max(wide, narrow) < 0.24 || std::abs(wide - narrow) < 0.14) return std::nullopt;
  return narrow > wide ? Band::Narrow : Band::Wide;
}
template <class At>
std::optional<Band> band_shown(size_t pairs, At at) {
  return band_of(prefix_score(pairs, Band::Wide, at), prefix_score(pairs, Band::Narrow, at));
}

// A watch's check, while its front end has no lock: a stretch of kPairs of its samples every quarter of a second, and
// the other band once two stretches in a row have shown it clearly (a fade alone must not move the watch to the other
// band).
class BandProbe {
 public:
  static constexpr size_t kPairs = 16 * 8192;
  static constexpr size_t kEvery = 10'000'000;  // pairs let by after a stretch: a quarter of a second at 40 MS/s
  // The watch's next `pairs` of each antenna's int16 I, Q (b: the second's, or null), while its front end has no lock;
  // `watched`: the band watched. The band to watch from now on.
  Band push(Band watched, const int16_t *a, const int16_t *b, size_t pairs) {
    if (wait_ > 0) {
      wait_ -= std::min(wait_, pairs);
      return watched;
    }
    const size_t n = std::min(kPairs - a_.size() / 2, pairs);
    a_.insert(a_.end(), a, a + 2 * n);
    if (b) b_.insert(b_.end(), b, b + 2 * n);
    if (a_.size() / 2 < kPairs) return watched;
    const Band next = check(watched, a_.data(), b ? b_.data() : nullptr);
    a_.clear(), b_.clear();
    wait_ = kEvery;
    return next;
  }
  // The front end has a lock: the next stretch begins with the next samples after it is lost.
  void locked() { a_.clear(), b_.clear(), wait_ = 0; }
  // One stretch of kPairs (b: the second antenna's, or null): `watched`, or the other band when this stretch and the
  // one before both show it.
  Band check(Band watched, const int16_t *a, const int16_t *b = nullptr) {
    const auto of = [](const int16_t *x) { return [x](size_t i) { return std::complex<float>(x[2 * i], x[2 * i + 1]); }; };
    double wide = prefix_score(kPairs, Band::Wide, of(a)), narrow = prefix_score(kPairs, Band::Narrow, of(a));
    if (b) {
      wide = std::max(wide, prefix_score(kPairs, Band::Wide, of(b)));
      narrow = std::max(narrow, prefix_score(kPairs, Band::Narrow, of(b)));
    }
    const std::optional<Band> shown = band_of(wide, narrow);
    const bool moved = shown && *shown != watched;
    if (moved && previous_) {
      previous_ = false;
      return *shown;
    }
    previous_ = moved;
    return watched;
  }

 private:
  std::vector<int16_t> a_, b_;  // the stretch so far, each antenna
  size_t wait_ = 0;             // pairs still to let by before the next stretch
  bool previous_ = false;       // the stretch before showed the other band
};

}  // namespace hdz
