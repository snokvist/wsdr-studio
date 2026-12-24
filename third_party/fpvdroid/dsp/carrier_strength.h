// fpvDROID front end: how strong a weak signal's carrier is over the noise, for what follows it (carrier_track.h). Read
// off the stream: what the channel filter took off it is noise, and white noise has as much of it a MHz inside the
// filter as outside. Said for a chunk, for the last few ms (is there a carrier at all?), and for every kBlock samples,
// which is how a dropout or a burst of interference is known (noisy()): the discriminator's output, tame with the
// carrier followed, no longer shows it (torn_lines.h).
//
// Beside a strong transmitter most of what the filter took off is that one's. The envelope behind the filter knows
// nothing of it: an FM carrier's is level, and noise is what moves it (Power::uneven). So the noise is what the
// envelope says, where that is less. (Not by itself: an echo and the filter's edges move it too, as much as noise 3 dB
// stronger does on the recordings there are.)
// MEASURED: another transmitter 25 dB over ours and 14 MHz under it, ours 12 dB over its noise: read as -2 dB, half of
// the blocks taken for noise, and the picture washed out by the narrowest filter (the OSD's letters had 34 of 100 of
// their contrast); now as 12.6, one block in 14, and 83. With ours at 4 dB they have 37 for 20, and the picture is
// grainier for it (likeness to the scene, SSIM x 100: 56 for 57).
#pragma once
#include <algorithm>
#include <cstdint>

#include "even_fir.h"
#include "history.h"
#include "iq_block.h"

namespace kp {

class CarrierStrength {
public:
  static constexpr int kMost = 4096;  // a chunk, at most
  static constexpr int kBlock = 64;   // how strong the signal is is said for so many samples at a time

  // fs: the stream's sample rate; late: so many samples after the stream measured the marks are wanted (noisy()), no
  // more than kKept
  CarrierStrength(double fs, int late) : _fs(fs), _late(late), _marks(kMost) {}
  void begin();  // nothing is known of what came before
  // A chunk of n samples in N's arithmetic (lanes.h), as the channel filter left it (y) and as it was before it (x; as
  // late as y). taps: that filter's.
  template <class N>
  void measure(IqAt<typename N::T> y, IqAt<typename N::T> x, int n, const float taps[kFirTaps]);

  // Of the last chunk: the carrier over the noise in 10 MHz, dB; its power; and the noise's part of a sample times the
  // conjugate of the one two before it (the channel filter makes neighbours alike).
  float db() const { return _db; }
  double carrier() const { return _carrier; }
  double noise_beside() const { return _beside; }
  // There is no carrier to follow, or none yet.
  bool none() const { return _none; }
  // Of each of the last chunk's samples, `late` later: is it noise more than signal (1) or not (0)?
  const uint8_t *noisy() const { return _marked - _late; }
  // And the noise's power there, ahead of the channel filter, a figure for every kBlock of those samples and one for
  // the few after them: the chunk's or, in a burst of interference, which that leaves out, the burst's.
  const float *noise() const { return _noise; }

private:
  static constexpr int kKept = 64;
  // A block is noise more than signal where the signal is under this much of the noise in 10 MHz (2 dB). Over it an
  // envelope counts, in a chunk of so many samples and more: noise by itself never read as more than 0.7 dB there (of
  // 40 000 chunks through each of three widths of the filter).
  static constexpr double kNoisy = 1.585;
  static constexpr int kEnough = 1024;
  // A block with over so many times the carrier's power is a burst, unless its envelope is a carrier's: an echo lifts a
  // signal to that much, and so does a step of the adapter's gain.
  static constexpr double kBurst = 2;
  // Without a carrier the sums over the lines make a picture of the noise, with pulses at any place, and the
  // decoder's grid and levels follow those. So under kNoneDb, as it was over the last few ms (kNoneS, a carrier
  // counted as no more than its noise, so that it is soon seen to be gone), the stream goes on as it came; and so it
  // does at first, until a carrier is seen. MEASURED: judged over 10 ms from any strength, 26 of 480 signals that
  // were gone for 8 to 50 ms were drawn wrong for up to a second after, and 33 of 180 gone for 0.1 to 0.6 s; so, 1
  // and 1.
  static constexpr double kNoneDb = -4, kNoneS = 0.004;

  // Of n samples, added up: their power as the channel filter left them, that of what it took off them, and the squares
  // of the first.
  struct Power {
    float n = 0, in = 0, out = 0, squares = 0;
    // How uneven their envelope is: 1 is a carrier's, level, and 2 noise's.
    double uneven() const { return n * squares / std::max(static_cast<double>(in) * in, 1e-30); }
  };
  template <class N> static Power power(IqAt<typename N::T> y, IqAt<typename N::T> x, int n);

  double _fs;
  int _late;
  float _db = 0;
  double _carrier = 0, _beside = 0;
  double _lately = 0;  // the carrier's power over the noise's in 10 MHz (1 at most), over kNoneS
  bool _none = false;
  Power _last;  // the last block's
  float _noise[kMost / kBlock + 1] = {};
  WithHistory<uint8_t, kKept> _marks;
  const uint8_t *_marked = _marks.anew();  // the last chunk's
};

}  // namespace kp
