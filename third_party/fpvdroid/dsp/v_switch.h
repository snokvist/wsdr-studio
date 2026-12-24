// fpvDROID decoder: which of a PAL signal's lines have their V switched (colour_reference.h).
//
// The camera turns V over from one line to the next, and the burst with it: 45 degrees to one side of the subcarrier on
// one line, to the other side on the next. So a line's burst is a quarter of a turn on from that of the line before, or
// a quarter back, by which of the two is the switched one, wherever the subcarrier is. And the lines take turns without
// end, across the fields too (a frame has 625 of them). So every two lines running say the same thing, whether it is
// the odd ones or the even ones, and where noise leaves little of one burst, many lines together still say it.
#pragma once
#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdint>

namespace kp {

class VSwitch {
public:
  // The burst of line `line`. size2, noise: how large the bursts are lately (squared), and how much noise is in one
  // (each way, mean square). True if it is the other lines now that seem to be the switched ones.
  bool take(std::complex<float> burst, int64_t line, float size2, float noise) {
    const std::complex<float> on = burst * std::conj(_before);
    const bool pair = line - _last == 1, were_odd = _odd > 0;
    _before = burst;
    _last = line;
    if (!pair) return false;
    // (how much likelier two such bursts are with the odd lines switched than with the even)
    const float says = on.imag() * size2 / (noise * (size2 + noise));
    _odd = std::clamp(_odd + std::clamp(line % 2 ? says : -says, -kTwoLines, kTwoLines), -kMost, kMost);
    return (_odd > 0) != were_odd;
  }
  bool switched(int64_t line) const { return (line % 2 != 0) == (_odd > 0); }
  // How far that is to be believed: what is left of a V drawn that way on average (0: it may as well be the others).
  float sure() const { return std::tanh(std::fabs(_odd) / 2); }
  // The signal has jumped: it may be the others now.
  void moved() { _odd = 0, _last = kNone; }

private:
  // How much likelier it is that the odd lines are the switched ones than the even (a logarithm): so much by two lines
  // at the most, so that a few bad bursts turn nothing and a clean signal whose lines are the others from here on is
  // followed within eight of them; and so much in all, so that noise does not turn it either. (MEASURED on ten
  // recordings and with noise added to them: right all through with the bursts a fourteenth of the noise in them. With
  // half as much in all, wrong for a hundredth of the lines there; with twice as much by two lines, turned over for a
  // line or two seven times in one fair recording.)
  static constexpr float kTwoLines = 3, kMost = 24;
  static constexpr int64_t kNone = -9;
  float _odd = 0;
  int64_t _last = kNone;
  std::complex<float> _before{};  // the last line's burst
};

}  // namespace kp
