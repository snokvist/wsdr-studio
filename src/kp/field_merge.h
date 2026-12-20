// fpvDROID-style decoder module (wsdr-studio's, written to go upstream: README.md): one picture from several adapters on the same channel, each with its own decoder, merged
// after decoding, row by row.
//
// Several adapters tuned to one transmitter each make a picture of the same field. Their noise is their own, and
// so are their fades and the sparkles of a weak signal, so averaging their rows, each weighted by how clean it
// came out (LineQuality, line_quality.h), adds their signal-to-noise ratios where choosing the cleaner row only
// keeps the better of them: with two adapters of the same strength +2.7 dB of PSNR in steady noise against none,
// and about +1 dB more than choosing in fading (a real recording, fading and noise added).
//
// Combining before demodulation is not done: the adapters' crystals differ (12 ppm apart, 70 kHz at 5.8 GHz) and
// their streams cannot be held in step. After the decoder, the pictures agree to a fraction of a pixel and the
// same line (measured on two RTL8812BUs and an MT7921 on one transmitter): each decoder places a line by its own
// sync pulse, and the fields go by their capture time, which the adapters' streams carry on one clock.
//
// The decoders' fields come in, each with its LineTimes and its rows' noise over carrier, in any order between
// the adapters. A field is merged with the other adapters' fields of the same moment (capture times within
// kMatch): once each adapter that is giving fields has given its own, or once a later field has come from any of
// them (one that fell behind or lost the signal is not waited for). An adapter whose decoder gives a picture of
// another size (another standard, or not locked yet) is left out of that field.
//
// Whole fields only: low latency strips (PictureOpts::strips) are not merged.
#pragma once
#include <cstdint>
#include <span>
#include <vector>

#include "../../third_party/fpvdroid/video.h"  // (in fpvDROID: "video.h")

namespace kp {

class FieldMerge {
public:
  enum class Mode : uint8_t {
    select,  // each row from the adapter whose row was cleanest
    mean,    // each row the mean of the adapters', weighted by 1 / (N / S)^2
  };
  // Fields within this of each other (s) are of the same moment: well under a field apart (NTSC 16.7 ms).
  static constexpr double kMatch = 4e-3;
  // A row's noise over carrier is taken as no less than this for its weight, so one near-perfect row does not take
  // all of it: 1 / 0.01^2 against a row of 1 (a carrier at the noise's level) is 10000:1.
  static constexpr float kFloor = 0.01f;

  FieldMerge(int sources, FrameSink sink, Mode mode = Mode::mean);
  void set_mode(Mode m) { _mode = m; }
  // A finished field of adapter `source`, with its rows' noise over carrier (LineQuality::rows), q[0, f.height).
  // The merged picture goes to the sink, on this thread.
  void field(int source, const Frame &f, std::span<const float> q);
  // How much of the last merged picture each adapter gave: its share of the weight over all rows, [0, 1].
  std::span<const float> shares() const { return _shares; }

private:
  struct Part {
    bool have = false;
    std::vector<uint8_t> px;  // RGBX
    std::vector<float> q;
  };
  struct Pending {
    double t = 0, t_last = 0;  // the capture times of the first adapter's field
    int width = 0, height = 0;
    std::vector<Part> parts;   // one per adapter
  };
  void emit(Pending &p);
  bool waiting_for(const Pending &p) const;

  Mode _mode;
  FrameSink _sink;
  int _n;
  std::vector<Pending> _pending;  // oldest first, at most a few
  std::vector<Pending> _spare;    // merged ones, their storage to use again
  std::vector<double> _last;      // the capture time of each adapter's last field (0: none yet)
  std::vector<uint8_t> _out;
  std::vector<float> _shares, _w;
  std::vector<uint16_t> _wq, _acc;
};

}  // namespace kp
