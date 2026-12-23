// fpvDROID decoder: what the bursts say of a line's colour: whether there is any to decode, the phase of the
// transmitter's subcarrier it is drawn against (measured, as the bursts are, against a free-running oscillator: Burst),
// and how noisy it is, by which it is drawn calm and its noise filtered (Calm, LineNoise).
//
// The first two are the standard's own reference's: NTSC's takes each burst for what its noise leaves it worth, whatever
// the signal's strength (ntsc_reference.h); PAL's follows the bursts line by line, and has no colour for a signal whose
// sync is noisy (pal_reference.h).
#pragma once
#include <algorithm>
#include <complex>
#include <cstdint>

#include "line_colour.h"
#include "ntsc_reference.h"
#include "pal_reference.h"
#include "sync_noise.h"

namespace kp {

class BurstLock {
public:
  // A new standard: all of it starts over (no colour until its bursts say so, no reference yet, nor its drift:
  // another subcarrier), but for how noisy the sync is, which is the signal's whatever its standard.
  void set_std(bool pal) {
    const NoisyLatch noise = _noise;
    *this = BurstLock();
    _noise = noise;
    _pal = pal;
  }
  // How noisy the sync is now (SyncNoise::snr, as often as it has a new one). A signal whose sync is noisier than
  // kSnrOff has no colour in PAL (its bursts' phase is mostly the noise's), and in NTSC its colour is a noisy one's
  // (calm). Judged over a tenth of a second or so, as the front end's channel filter is.
  void sync_snr(float snr) {
    _noise.update(snr, 0.02f);
    _snr = _snr > 0 ? _snr + 0.1f * (snr - _snr) : snr;
  }
  // The signal has jumped, or has been acquired again: its subcarrier may be anywhere now. (PAL's is found within ten
  // lines as it is.)
  void moved() { _ntsc_ref.moved(); }
  // A line whose hsync was not found has colour too, if the decoder has its start.
  bool every_line() const { return !_pal; }
  // The burst of line `line`: the reference follows it. depth: the sync depth, which a burst's size is judged by. The
  // colour the line is drawn in.
  LineColour line(const Burst &b, int64_t line, float depth);

  bool on() const { return _on; }  // colour is being decoded
  float err() const { return _pal ? _pal_ref.err() : _ntsc_ref.err(); }  // the bursts' mean |phase| against it (rad)
  Calm calm() const;                                                     // how calm a line's colour is drawn now ...
  LineNoise noise() const;                                               // ... and how noisy it is

private:
  static constexpr float kSnrOff = 12, kSnrOn = 16;
  static constexpr int kLines = 128, kMin = 32;
  // The sync is not the colour. Behind the front end's channel filter the sync's snr rises (by a third to a half on the
  // G7's recordings) and the colour path's noise much less: a signal 8 dB over the noise had a sync snr of 16 with its
  // bursts no stronger than the noise over them. So the colour is a noisy signal's as well with the bursts' power under
  // kBurstOff times the colour path's noise, over the last kLines lines, and until it is kBurstOn times that again. (A
  // fair signal at a sync snr of 30 has 11; clean ones 40 to 180. The snowy ones, 0.7 to 1.5.)
  static constexpr float kBurstOn = 3, kBurstOff = 2;
  // The bursts' power and the colour path's noise over them, each the mean of the last kLines lines (of `lines` so
  // far), and whether that is clean (see above).
  struct BurstsOverNoise {
    float power = 0, noise = 0;
    int lines = 0;
    bool clean = true;
    void add(const Burst &b) {
      lines = std::min(lines + 1, kLines);
      const float a = 1.f / static_cast<float>(lines);
      power += a * (std::norm(b.mean) - power);
      noise += a * (b.noise - noise);
      if (lines >= kMin) clean = power >= (clean ? kBurstOff : kBurstOn) * noise;
    }
  };
  static constexpr Calm kNoisyCalm{0.1f, 3};  // a noisy signal's colour is drawn this calm
  // A moderately noisy signal's is drawn calm too, the more the noisier the sync: not at all at a sync snr of kEachHi
  // and over, at the most (kEachCalm) at kEachLo and under. Measured on a still scene against the mean of 200 of its
  // pictures (its true colours): one recording at sync snr 27 had its colour error go from 13.1 to 5.2 at that
  // strength (stronger smoothing gained little more and blurred more), a clean one with noise added from 13.7 to 5.3
  // at snr 29 and from 8.2 to 3.8 at 44, while the blur at colour edges doubles (2.9 to 5.7) at any snr. A clean
  // signal (snr 57 there) keeps its sharp colour.
  static constexpr Calm kEachCalm{0.3f, 2};
  static constexpr float kEachHi = 50, kEachLo = 30;
  // The noise filter goes by the colour's own noise, which the sync does not show: an FM signal's noise grows with the
  // frequency, and the colour sits at the top of the band. A signal whose sync reads 110 to 140 (the quad 90 m off on
  // 10 mW; kEachHi is 50) has a sky mottled purple and green by it, 2.5 to 4 levels of 255 from picture to picture,
  // where the same sky has 1 with the quad close by. Not at all with the noise under kNoiseLo of the bursts' size (the
  // close signal reads 0.053, 0.047 to 0.067 as it goes), whole from kNoiseHi (0.075 at a sync snr of 140).
  static constexpr float kNoiseLo = 0.055f, kNoiseHi = 0.067f;

  bool _pal = false;
  NtscReference _ntsc_ref;
  PalReference _pal_ref;
  bool _on = false;
  NoisyLatch _noise{kSnrOff, kSnrOn};  // the sync is too noisy for a line's burst
  float _snr = 0;                      // the sync's snr lately (0: not known)
  BurstsOverNoise _bursts;
};

}  // namespace kp
