// fpvDROID front end: the channel filter (DecoderOpts::channel_filter). The stream has no filter of its own
// narrower than its sample rate: at 20 MS/s close to 20 MHz of noise reach the discriminator, and an FM picture
// needs about 10 dB of carrier over that noise before it is free of sparkles (below that it loses contrast as
// well). The signal itself is narrower. So while the decoder finds the sync noisy (its depth less than kOn times
// its noise; until it is more than kOff times with the filter in: sync_noise.h), the stream goes
// through a low-pass kDepths sync depths wide around the middle of the signal's swing, sync tip to white, as the
// decoder has them from better times. In within a tenth of a second, out only when the sync has been clean for
// about a second: a signal at the edge, its sync now noisy and now clean, would have the filter in and out as
// often, and each change shows in the picture. That width is what recordings of three transmitters with noise added came
// out best with, each against its own pictures without the noise: +0.3 to +1.3 dB of picture with the carrier
// 12 dB over the noise, +2 to +4.5 dB at 3 to 6 dB, and four lines in five finding their hsync where half did.
// Narrower than the swing and the picture breaks up; on a clean signal the filter costs fine detail, so it is out
// then. Out, the stream is only delayed by as much as the filter delays it, so that the picture does not step
// sideways when it comes in. (What it does to the colour is undone in the picture: filter_colour.h.)
//
// How wide goes by the transmitter's sync depth, and a signal that is weak from the start never shows it: its levels
// are pulled towards the middle of the band, and the depth they give is too shallow by as much. Through a filter
// sized by that, the sync tip lies on the filter's far slope (a transmitter whose tip was 4.3 MHz under the carrier,
// its depth read as 1.0 to 1.4 MHz: 7 to 8 MHz wide, the tip 10 dB down), the noise takes it over, and it reads as
// grey; the back porch behind it is then the lowest 4.7 us of the line, and the line grid went there: every line
// drawn 4.7 us late, the picture 63 pixels to the left. The spectrum shows the tip where it is, whatever the noise
// (carrier_span.h), and the filter is made at least wide enough to reach that (steer).
//
// The filter goes in while there is no lock too, around a weak signal well off the middle of the stream. Under its
// threshold an FM discriminator's output is pulled towards the middle of the band of noise it is given, the harder
// the further the signal is from it. A VTX whose carrier sits 2 to 3 MHz under the frequency the stream is tuned to (a
// channel picked without a scan, or a VTX that drifted) has its sync tip 6 to 8 MHz under the middle, where the
// pull is strongest: the sync's depth folds from 1.3 MHz to 0.6 at 2 MHz off and to nothing at 3 (a G7 recording,
// 2026-12-13, at 30 dB), and no acquisition ever finds it, though the same samples tuned to the carrier decode.
// The noise there is as flat as anywhere in the band: nothing cuts the tip, the discriminator's noise pulls it.
// The output's mean over a stretch is pulled likewise, but it shows which way the signal lies: so after each
// acquisition that found nothing, a mean kAcqOff MHz or more off the middle puts the filter there, kMaxMhz wide,
// and with the noise now around that the next mean is nearer the signal's own middle, and so on: in 0.2 to 0.3 s
// it sits on the signal, and the sync is 1.5 MHz deep again (the same recording: 112 frames in 2 s, where tuned
// to its carrier it has 116). Where the noise is all there is, the mean is the middle of its power, and the filter
// climbs whatever slope the noise has: none at 20 MS/s, where the stream is tuned to the chip's middle, but at 40
// MS/s the stream is tuned 7 MHz off it and the adapter's noise falls 5 dB towards the band's edges, so the mean
// is 0.5 to 0.8 MHz towards the chip's middle, and the filter would walk there. So it goes no further than
// kAcqReach, and with no lock after kAcqGiveUpS it is given up, and not put in again for kAcqRestS: on a channel with
// nothing on it, the filter is in for at most half of the time. A signal on its tuning, acquired at the first
// stretch, as clean ones are, is decoded as it was to the bit.
//
// Two sides, as the front end has two (FrontEnd::demod, decode), each on its own thread: decode()'s says what is
// wanted (steer), demod()'s does it (retune, run) and looks at the spectrum (look). What is wanted, and what the
// spectrum shows, cross from the one to the other whole.
#pragma once
#include <atomic>
#include <cstdint>
#include <vector>

#include "carrier_span.h"
#include "even_fir.h"
#include "sync_noise.h"

namespace kp {

class ChannelFilter {
public:
  static constexpr int kTaps = EvenFir::kTaps;
  static constexpr int kHistory =
      EvenFir::kHistory;  // samples of the stream that run() wants room for ahead of a chunk

  // fs: the stream's sample rate where the filter sits (just ahead of the discriminator); fs_in: the stream's rate as
  // it came (before any halfband); shift_hz: how far the stream's own 0 Hz, where the adapter's DC is, lies under the
  // carrier (FrontEnd's shift). always_in: in whatever the sync's noise, as soon as there are levels to put it by
  // (DecoderOpts::channel_filter_in: for the bench)
  // half: run() filters in 16-bit floats (half.h; only on a core that has them, DecoderOpts::half_floats)
  ChannelFilter(double fs, double fs_in, double shift_hz, bool always_in = false, bool half = false);

  // A filter: how wide (MHz; 0: out), and its middle, MHz above the carrier.
  struct Shape {
    float width = 0, centre = 0;
  };
  // The taps of one `width` MHz wide at the sample rate fs: a windowed-sinc low-pass, the same from either end.
  static void taps(float width, double fs, float h[kTaps]);

  // ---- decode()'s side ----
  // The sync as the decoder has it.
  struct Sync {
    bool acquiring;    // there is no lock
    float snr;         // the sync depth over its noise (sync_noise.h; 0: not known)
    float tip, blank;  // the levels, MHz of discriminator output, the signal the right way up (sync_levels.h)
    float depth_ref;   // the sync depth of better times (MHz; 0: none yet)
    float sign = 1;    // the polarity: -1 for a signal that is upside down in the stream (sync at the high end)
    uint64_t missed = 0;  // acquisitions that found nothing, so far
    float missed_mean = 0;  // the mean of the last one's stretch of the sync path, MHz of the stream
  };
  // After every block (`seconds` of signal): in or out, by how noisy the decoder finds the sync, and how wide and
  // where, by the levels it has. In whole MHz and quarters of one, so that it is not retuned for nothing.
  void steer(const Sync &s, double seconds);

  // ---- demod()'s side ----
  // The filter as steer() last wanted it. True: it has changed (the caller tunes its mixer again: centre()).
  bool retune();
  // The filter's middle, MHz above the carrier (0 with the filter out). The mixer brings it to 0, a low-pass does
  // the rest, and the discriminator's output gets it added back, so that the decoder's levels are where they were.
  float centre() const { return _centre; }
  // It is in; and its kTaps taps then.
  bool in() const { return _width > 0; }
  const float *taps() const { return _fir.taps(); }
  struct Stream {
    const float *r, *q;
  };
  // A chunk of the stream, n samples of I at r[kHistory] on and of Q at q[kHistory] on (the kHistory entries in
  // front are this one's to fill: the stream's last samples before the chunk). What the discriminator reads, n
  // samples each: the chunk through the filter, or with the filter out half its length early: delayed by as much
  // as the filter delays, without a sample being moved.
  Stream run(float *r, float *q, int n);
  // ... the same of 16-bit floats (half.h; arm64 only), in and out: the room in front is the stream's last kHistory
  // samples. What comes out has a place in front that may be written (the discriminator's sample before). r and q
  // have room for kRun16Over more values after the chunk's, which it reads (its outputs past n come of them and are
  // not used).
  struct Stream16 {
    uint16_t *r, *q;
  };
  Stream16 run16(uint16_t *r, uint16_t *q, int n);
  static constexpr int kRun16Over = EvenFir::kOver;
  // A chunk of the mixed samples as run() is about to get them (n of I at r, of Q at q, after the room in front), for
  // the spectrum (CarrierSpan::look).
  void look(const float *r, const float *q, int n) { _carrier.look(r, q, n, _centre); }
  void look16(const uint16_t *r, const uint16_t *q, int n) { _carrier.look16(r, q, n, _centre); }

  // ---- any thread ----
  // Where the carrier goes, as the spectrum of the last tenth of a second or so shows it (CarrierSpan::span).
  CarrierSpan::Span span() const { return _carrier.span(); }
  float width() const { return _want.load(std::memory_order_relaxed).width; }  // as wanted, MHz (0: out)
  // The filter retune() last took: what the samples that demod()'s side is giving out now went through. (A reader
  // on another thread may still have samples from before it in hand: as many as wait between the two.)
  Shape in_use() const { return _used.load(std::memory_order_relaxed); }
  uint64_t changes() const { return _changes.load(std::memory_order_relaxed); }  // times it came in, went out or was retuned

private:
  static constexpr float kOn = 24, kOff = 36, kDepths = 6, kMinMhz = 7, kMaxMhz = 13;
  static constexpr float kMinDepth = 1.0f;  // MHz: a sync depth below any transmitter's (they are 1.3 to 2.0)
  // While acquiring (see above): a mean this far off the middle (MHz) puts the filter there, and none further than
  // kAcqReach; the filter is given up after kAcqGiveUpS without a lock, and not put in again for kAcqRestS. (Not
  // acquire.h's kAcqS: that is how long a stretch is.)
  static constexpr float kAcqOff = 0.5f, kAcqReach = 5.f;
  static constexpr double kAcqGiveUpS = 1.0, kAcqRestS = 1.0;
  static constexpr double kJudgeS = 0.1;    // in is judged over about this long,
  static constexpr double kLeaveS = 1.0;    // out again over about this long;
  static constexpr double kLostS = 1.0;     // out when the lock has been gone for this long;
  static constexpr double kSmoothS = 0.3;   // and the filter's middle follows the levels over this long
  static constexpr float kTipRoomMhz = 1.25f;  // the filter's edge so far beyond the tip as the spectrum has it
  // the filter's middle to the tip, in sync depths (as the levels place it), and the deepest sync a transmitter has
  // (the deepest measured: 2.3 MHz)
  static constexpr float kTipDepths = 1.75f, kDeepestMhz = 2.6f;

  bool steer_acquiring(const Sync &s, double seconds, Shape &want);  // steer() while acquiring
  void out(Shape &want);                                              // steer(): the filter out
  float tip_reach(float sign) const;  // steer(): from the filter's middle out to the tip where the spectrum has it

  double _fs;
  bool _always_in;
  // What steer() wants and retune() takes, and what retune() took: each one value, stored and read whole.
  std::atomic<Shape> _want{}, _used{};
  std::atomic<uint64_t> _changes{0};
  // steer(): is the sync noisy (noisy: the filter is in); how long the lock has been gone; where the levels put
  // the filter's middle and the sync depth, both smoothed (_at_n: times measured); and the deepest sync depth seen
  NoisyLatch _noise{kOn, kOff};
  double _lost = 0;
  // steer_acquiring(): Sync::missed as last seen; whether acquisition has the filter, and for how long; and how long
  // until it may have it again (at 0 and under)
  struct Acquiring {
    uint64_t missed = 0;
    bool on = false;
    double on_for = 0, rest = 0;
  } _acq;
  float _at = 0, _now = 0, _depth = 0, _tip_reach = 0;  // (_tip_reach: the farthest tip_reach() lately)
  int _at_n = 0;
  // retune(), run(): the filter in use, the stream's last kHistory samples (I and Q), and a chunk through the filter
  float _width = 0, _centre = 0;
  EvenFir _fir;
  std::vector<float> _hist_r, _hist_q;
  std::vector<float> _fr, _fq;
  // ... and run16()'s
  std::vector<uint16_t> _fr16, _fq16;
  std::vector<uint16_t> _hist_r16 = std::vector<uint16_t>(kHistory), _hist_q16 = std::vector<uint16_t>(kHistory);
  // look(): where the carrier goes, by the spectrum of the stream as the filter's mixer has it
  CarrierSpan _carrier;
};

}  // namespace kp
