// fpvDROID front end on a USB 2 link: the discriminator for a stream of 5 MS/s that is folded.
//
// USB 2 carries 5 MS/s of the adapter's samples, and an analog signal swings over 7 to 8 MHz. Taken through the chip's
// 20 MHz filter (wifi-sdr RxSettings::narrow off) all of the swing is in the samples, which are too few to tell one
// frequency from another 5 MHz from it: every sample's frequency comes out as itself less some multiple of 5 MHz. Which
// one is mostly plain once the lines are found:
//  - The sync tip, the porches and the time they come at show in the folded stream itself: averaged as angles over
//    some lines, a period apart, the sync is a stretch of one angle and the porches either side of it another, some
//    2.2 MHz on (survey). No multiple needs to be known for that.
//  - In the sync and on the porches the signal lies between the tip and a little over blank: one multiple fits.
//  - In the picture it lies between black and white, the camera's some 4 to 5.2 MHz up (100 IRE to the sync's 40) and an
//    OSD's 4 to 5.5: one multiple fits but for the darkest and the brightest tenth of it, which look alike. Those two
//    are told apart by how the signal gets there and away again, and by the line before (settle).
//  - The field sync's lines, whose broad pulses are at the tip where a line has its picture, are known by the back porch
//    they do not have.
// What comes out is the discriminator's output as the decoder wants it, MHz from the stream's centre, at four times
// the rate, kDelay samples of the stream late. It has no colour: the subcarrier is past half the rate, and lies folded
// in the brightness as a faint pattern.
#pragma once
#include <complex>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "demodulated.h"
#include "iq_block.h"

namespace kp {

class Unfolder {
public:
  static constexpr int kUp = 4;            // samples out for each of the stream's
  static constexpr double kFs = 5e6;       // the stream's rate
  static constexpr size_t kDelay = 2600;   // how much later a sample comes out, samples of the stream (0.52 ms)
  static constexpr double kLateS = static_cast<double>(kDelay) / kFs;
  struct Status {
    bool locked = false;       // the lines are found
    float tip = 0, blank = 0;  // the levels, MHz from the stream's centre
    double period = 0;         // samples of the stream a line
    uint64_t surveys = 0, found = 0;
  };

  // carrier: where the watched channel lies in the stream, MHz from its centre. The sync tip is some 3.2 MHz under it,
  // which says which multiple of 5 MHz the whole signal is at.
  explicit Unfolder(double carrier = 0);
  // The next n samples of the stream, after `lost` that are missing: kUp * (lost + n) samples of discriminator output
  // are put at the end of out, the lost ones' among them (holes: where, in out, for the decoder to run on over).
  void push(const cf *x, size_t n, size_t lost, std::vector<float> &out, std::vector<Demodulated::Stretch> &holes);
  // Where in the output the stream's samples [from, to) come out: that much late, and as far on as the interpolator
  // reaches.
  static Demodulated::Stretch reached(size_t from, size_t to) {
    return {(from + kDelay) * kUp, (to + kDelay + kTaps / 2 + 1) * kUp};
  }
  // The stream was started again: nothing before the next sample is of any use.
  void restart();
  const Status &status() const { return _st; }

private:
  static constexpr int kSync = 24;   // the sync, samples (4.7 us)
  static constexpr int kFront = 3;   // a line is taken from so many samples before its sync
  static constexpr int kAhead = 4;   // lines read before one is unfolded: the field sync is seen coming
  static constexpr int kTaps = 17;   // the interpolator's, for each of a sample's kUp outputs, from kTaps / 2 before it
  struct Found {
    double at = 0;          // the sync's first sample
    float tip = 0, up = 0;  // the tip's place in the fold, and blank over it, MHz
    float sure = 0;         // 0..1
  };
  Found survey(size_t from, double period, int lines, double around, int reach) const;
  bool acquire();
  void track();
  bool broad(double at) const;
  void line();
  void settle(size_t from, size_t to, size_t length);
  void raw(size_t to);
  void emit(size_t to, std::vector<float> &out);
  void trim();

  // the stream from its sample _base on: its folded frequency (MHz, -2.5..2.5) and the same as a unit vector
  std::vector<float> _d, _zr, _zi;
  std::vector<float> _v;  // ... unfolded, as far as _done
  size_t _base = 0, _done = 0, _sent = 0;
  cf _prev{1, 0};
  std::vector<Demodulated::Stretch> _holes;  // samples of the stream that are missing, by their place in it

  double _at = 0;          // the next line's sync
  double _period = 0;
  const float _lowest;     // the lowest the tip may be
  float _tip = 0, _up = 2.2f;
  float _noise = 0.1f;     // of the sync tip, MHz
  int _since = 0;          // lines since track()
  int _poor = 0;           // track()s in a row that found nothing plain
  size_t _tried = 0;       // acquire() has looked as far as here
  uint32_t _broad = 0;     // broad() of the lines up to kAhead after the next one, the last of them lowest
  float _fir[kUp][kTaps];
  std::vector<float> _in;            // what it reads, in a row
  std::vector<uint8_t> _back;        // settle()'s: the way each choice was come to
  Status _st;
};

}  // namespace kp
