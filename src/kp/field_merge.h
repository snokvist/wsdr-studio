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
// the adapters and as late as their threads are. A field is merged with the other adapters' fields of the same
// moment (capture times within kMatch), and the merged fields go out in time order, each once every adapter that is
// giving fields has given its own of that moment or one after it (one that stopped giving fields, kAlive, is not
// waited for). A field that comes after its moment went out is left out. An adapter whose decoder gives a picture of
// another size (another standard) is left out of that field.
//
// Low latency (strip()): the decoders' strips (PictureOpts::strips) are merged as they come, and the merged picture
// goes out in strips too, each as soon as every adapter that is keeping up has given those rows of its moment: the
// top of the picture reaches the screen a field earlier, as with one adapter. An adapter whose newest strip was
// captured more than kStripLag before another adapter's is not waited for; its rows of a moment that has gone out
// are left out, and it is waited for again once it has caught up. A FieldMerge takes whole fields or strips, not
// both.
#pragma once
#include <cstdint>
#include <span>
#include <vector>

#include "../../third_party/fpvdroid/video.h"  // (in fpvDROID: "video.h")

namespace kp {

class FieldMerge {
public:
  // Fields within this of each other (s) are of the same moment: a third of a field (NTSC 16.7 ms). Two RTL8812BUs'
  // fields of the same moment were 11 us apart on average, 24 at most.
  static constexpr double kMatch = 6e-3;
  // A row's noise over carrier is taken as no less than this for its weight, so one near-perfect row does not take
  // all of it: 1 / 0.01^2 against a row of 1 (a carrier at the noise's level) is 10000:1.
  static constexpr float kFloor = 0.01f;
  // Low latency: an adapter whose newest strip was captured this much (s) before another's is not waited for: three
  // strips (kStripRows field lines, ~2 ms each). Two decoders that are on time are up to a strip apart (each cuts its
  // strips at its own lines), and a strip and the blanking between fields (1.6 ms PAL) as a field begins.
  static constexpr double kStripLag = 6e-3;

  FieldMerge(int sources, FrameSink sink);
  // A finished field of adapter `source`, with its rows' noise over carrier (LineQuality::rows), q[0, f.height).
  // Merged pictures go to the sink, on this thread: each row the mean of the adapters' rows, weighted by
  // 1 / (N / S)^2.
  // weight: its rows' weights are taken times this (Studio gives a decoder that lost the colour while another has it
  // a hundredth: its grey rows would pale the colour); its q stays as measured, for rows().
  void field(int source, const Frame &f, std::span<const float> q, float weight = 1);
  // Low latency: a strip of adapter `source`'s field (a decoder's frame with PictureOpts::strips, its lines [y0, y1)
  // new, in order down the picture from line 0), with those rows' noise over carrier, q[y0, y1) of q[0, f.height).
  // Merged strips go to the sink, on this thread, as frames whose lines [y0, y1) are new (the lines below them are
  // the merged picture before's), each row merged as field() merges it.
  void strip(int source, const Frame &f, std::span<const float> q, float weight = 1);
  // Adapter `source` has no field of the moment t (its decoder lost the signal): not waited for.
  void none(int source, double t);
  // Adapter `source` gives no more fields (its decoder is gone): not waited for from now on.
  void leave(int source);
  // How much of the last merged picture each adapter gave: its share of the weight over all rows, [0, 1].
  std::span<const float> shares() const { return _shares; }
  // The last merged picture's rows' noise over carrier, as for one adapter's (LineQuality::rows): of the weighted
  // mean, the sum of each adapter's by the square of its weight (their noise taken as their own), q[0, height);
  // LineQuality::kNone where no adapter's is known.
  std::span<const float> rows() const { return _rowq; }

private:
  struct Part {
    std::vector<uint8_t> px;  // RGBX
    std::vector<float> q;
    float weight = 1;
    int rows = 0;               // its rows [0, rows) given (0: none, a whole field: all)
    double t0 = 0, t1 = 0;      // the capture times of its first and its newest row
  };
  struct Pending {
    double t = 0, t_last = 0;  // the capture times of the first adapter's field
    int width = 0, height = 0;
    std::vector<Part> parts;   // one per adapter
    int out = 0;               // its rows [0, out) gone out
  };
  Pending *find(double t);
  Pending &moment(double t, double t_last, int width, int height);
  double row_time(const Pending &p, int r) const;
  void emit(Pending &p, int lo, int hi);
  bool ready(const Pending &p) const;
  void flush();
  void flush_strips();
  void done();

  FrameSink _sink;
  int _n;
  std::vector<Pending> _pending;  // oldest first
  std::vector<Pending> _spare;    // merged ones, their storage to use again
  std::vector<double> _last;      // the capture time of each adapter's last field, strips: newest row (0: none yet)
  std::vector<double> _began;     // strips: of the first line of the field it is giving (0: none in hand)
  bool _strips = false;           // strip() is used (none() and leave() send strips out)
  double _sent = 0;               // ... and of the last moment that went out
  std::vector<uint8_t> _out;
  std::vector<float> _shares, _w, _rowq, _taken;  // (_taken: each adapter's share so far of the moment going out)
  std::vector<uint16_t> _wq, _acc;
};

}  // namespace kp
