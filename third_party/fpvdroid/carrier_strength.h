// fpvDROID front end: how strong a weak signal's carrier is over the noise, for what follows it (carrier_track.h). Read
// off the stream: what the channel filter took off it is noise, and white noise has as much of it a MHz inside the
// filter as outside. Said for a chunk, for the last few ms (is there a carrier at all?), and for every kBlock samples,
// which is how a dropout or a burst of interference is known (noisy()): the discriminator's output, tame with the
// carrier followed, no longer shows it (torn_lines.h).
#pragma once
#include <cstdint>

#include "even_fir.h"
#include "history.h"

namespace kp {

class CarrierStrength {
public:
  static constexpr int kMost = 4096;  // a chunk, at most

  // fs: the stream's sample rate; late: so many samples after the stream measured the marks are wanted (noisy()), no
  // more than kKept
  CarrierStrength(double fs, int late) : _fs(fs), _late(late), _marks(kMost) {}
  void begin();  // nothing is known of what came before
  // A chunk of n samples as the channel filter left it (yr, yq) and as it was before it (xr, xq; as late as y). taps:
  // that filter's.
  void measure(const float *yr, const float *yq, const float *xr, const float *xq, int n,
               const float taps[EvenFir::kTaps]);

  // Of the last chunk: the carrier over the noise in 10 MHz, dB; its power; and the noise's part of a sample times the
  // conjugate of the one two before it (the channel filter makes neighbours alike).
  float db() const { return _db; }
  double carrier() const { return _carrier; }
  double noise_beside() const { return _beside; }
  // There is no carrier to follow, or none yet.
  bool none() const { return _none; }
  // Of each of the last chunk's samples, `late` later: is it noise more than signal (1) or not (0)?
  const uint8_t *noisy() const { return _marked - _late; }

private:
  static constexpr int kBlock = 64;  // how strong the signal is is said for so many samples at a time
  static constexpr int kKept = 64;
  // A block is noise more than signal where the signal is under this much of the noise in 10 MHz (2 dB).
  static constexpr float kNoisy = 1.585f;
  // Without a carrier the sums over the lines make a picture of the noise, with pulses at any place, and the
  // decoder's grid and levels follow those. So under kNoneDb, as it was over the last few ms (kNoneS, a carrier
  // counted as no more than its noise, so that it is soon seen to be gone), the stream goes on as it came; and so it
  // does at first, until a carrier is seen. MEASURED: judged over 10 ms from any strength, 26 of 480 signals that
  // were gone for 8 to 50 ms were drawn wrong for up to a second after, and 33 of 180 gone for 0.1 to 0.6 s; so, 1
  // and 1.
  static constexpr double kNoneDb = -4, kNoneS = 0.004;

  double _fs;
  int _late;
  float _db = 0;
  double _carrier = 0, _beside = 0;
  double _lately = 0;  // the carrier's power over the noise's in 10 MHz (1 at most), over kNoneS
  bool _none = false;
  float _in = 0, _out = 0;  // the last block's power through the channel filter, and what that took
  WithHistory<uint8_t, kKept> _marks;
  const uint8_t *_marked = _marks.anew();  // the last chunk's
};

}  // namespace kp
