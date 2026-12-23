// fpvDROID front end: a weak signal's carrier followed ahead of the discriminator (PictureOpts::follow_carrier, the
// app's "Weak signal recovery"; behind the channel filter, while that is in: FrontEnd::demod).
//
// An FM discriminator works while the carrier is some 10 dB over the noise in the band it is given. Under that the
// noise turns the carrier's phase right round now and then (a click: a black or white speck), and its output is
// pulled towards the middle of the band. The channel filter (channel_filter.h) has to let the signal's whole swing
// through, sync tip to white, and the colour either side: 10 MHz. But at any one moment the signal needs far less
// than that, and a line of video is much like the lines before it. So:
//  - Where the carrier is, by the line in hand and the lines before it, which has no such threshold: carrier_lines.h.
//  - The signal is turned back by that frequency (turn_back). What is left is what the line has and the lines before
//    had not, and the colour, whose phase turns round from line to line. It goes through a filter that can now be
//    narrower, and is the narrower the weaker the signal (_bank): under 8 dB or so the detail between 1.2 and 2.8 MHz
//    goes, which is mostly noise by then, and under 5 the colour goes down.
//  - The discriminator takes that, and the frequency is added back onto its output.
//
// MEASURED on ten clips of known scenes behind recorded weak links, on top of the combining and the line hold as they
// are (likeness to the scene: SSIM x 100): 67.2 -> 72.8 and 59.0 -> 65.4; lines that find their hsync 81 -> 95 in a
// hundred. Under 6 dB carrier over noise it brings detail back (what the picture tells of the scene between 0.1 and
// 4.2 MHz goes to two to six times as much under 2 dB). From there to 8 or 9 dB it takes speckle out and some real
// detail with it: letters of the OSD keep 67 of 100 of their contrast at a steady 8 dB, 88 without. (With the filter
// open to 11 dB sooner they keep 84, and the picture is grainier for it all the way: tried, and not liked.)
//
// What is left of the noise is alike over the length of a burst: in a burst's mean it is 0.23 of the colour path's at
// 12 dB and 0.36 at 5 and under, for the 0.2 of a stream nobody follows, which is what the colour's reference counts
// with (ntsc_reference.h: kNoise). It trusts a burst that much too much then; no harm of it was found.
//
// How strong the carrier is over the noise is read off the stream as well (carrier_strength.h). Without one the stream
// goes on as it came, only as late.
#pragma once
#include <cstdint>
#include <vector>

#include "carrier_lines.h"
#include "carrier_strength.h"
#include "even_fir.h"
#include "history.h"

namespace kp {

class CarrierTrack {
public:
  static constexpr int kTaps = EvenFir::kTaps;                       // the narrower filter's
  static constexpr int kDelay = CarrierLines::kAhead + kTaps / 2;    // so many samples late is what comes out
  static constexpr int kReach = 2 * CarrierLines::kAhead + kTaps - 1;  // a sample tells on so many after it (and,
                                                                       // less, the lines after)
  static constexpr int kMost = CarrierStrength::kMost;  // a chunk, at most
  static constexpr int kKept = 64;                      // samples there are to be in front of a chunk
  static_assert(kKept >= CarrierLines::kBefore && kKept >= kDelay + 1 && kKept >= kTaps + CarrierLines::kAhead);

  // fs: the stream's sample rate where it sits, ahead of the discriminator. half: its filter counts in 16-bit floats
  // (half.h; only on a core that has them, DecoderOpts::half_floats)
  explicit CarrierTrack(double fs, bool half = false);

  // A chunk of the stream through the discriminator with its carrier followed, n samples as the channel filter left
  // them (yr, yq), with the kKept before them in front, and as they were before it (xr, xq; as late as y). period: the
  // decoder's line period, samples. taps: the channel filter's. out[i], for i < n: the discriminator's output at sample
  // i - kDelay, MHz, and `centre`. (Whoever does not want it followed gives the discriminator the stream as late
  // itself, so that the picture does not step sideways when it comes in.)
  void demod(const float *yr, const float *yq, const float *xr, const float *xq, int n, double period,
             const float taps[EvenFir::kTaps], float centre, float *out);
  // A chunk was not followed: the next to be starts anew.
  void stop() { _following = false; }
  // n samples were lost on the way just before the chunk that comes next (CarrierLines::lost).
  void lost(uint64_t n, double period) {
    if (_following) _lines.lost(n, period);
  }
  // Of each of the last chunk's outputs: is it noise more than signal (1) or not (0)?
  const uint8_t *noisy() const { return _strength.noisy(); }

private:
  // The narrower filter, one for each dB from kFromDb on: a low-pass of 0.7 MHz at 0 dB and 1.2 at 6; open to
  // 2.8 MHz from kOpenDb to kOpenAllDb; and the colour (4.5 to 7 MHz) down to kLeastColour of its size, from
  // kColourDb[1] to [0].
  static constexpr int kFromDb = -6, kFilters = 24;
  static constexpr float kOpenDb = 8, kOpenAllDb = 14, kLeastColour = 0.2f, kColourDb[2] = {1, 5};

  void begin(const float *yr, const float *yq);
  void turn_back(const float *yr, const float *yq, int n, const float *freq, float *zr, float *zq);

  double _fs;
  bool _following = false;
  CarrierStrength _strength;
  CarrierLines _lines;
  uint32_t _phase = 0;                 // what the last sample was turned back by (2^32 a turn)
  WithHistory<float, kKept> _zr, _zq;  // the stream turned back
  WithHistory<float, kKept> _freq;     // ... and the frequency each sample was turned back by, turns a sample
  std::vector<std::vector<float>> _bank;  // the narrower filters, and the one in use
  EvenFir _narrow;
  std::vector<float> _fr, _fq;  // what goes to the discriminator, the sample before it in front
};

}  // namespace kp
