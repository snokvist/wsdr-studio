// fpvDROID decoder: the notch chain, the luma and colour paths behind the pulse tracking for a line that is not
// combed (the comb filter off; with it on the whole-line separator makes each line's brightness and colour itself:
// line_separator.h). Every sample of discriminator output (MHz) goes through it into the sample
// rings: brightness through a 3 MHz low-pass (two sections) and a notch at the subcarrier (rings ~4 px after every
// edge); colour mixed down by a free-running oscillator at the nominal subcarrier, whose phase belongs to the
// absolute sample index (burst and picture share it), then a 4th-order Butterworth low-pass at 1.2 MHz (U/V
// bandwidth) for each of U and V.
#pragma once
#include <complex>
#include <cstddef>
#include <cstdint>
#include <optional>

#include "biquad.h"
#include "burst_lock.h"
#include "rings.h"
#include "video.h"

namespace kp {

class PictureFilters {
public:
  PictureFilters(double fs, bool colour);
  void set_std(const VideoStd &s);
  // The next cnt samples into the rings (R.w moves on by cnt), and the sync path's low-pass of each (1 MHz, ahead
  // of its 3-point median) into sync[0..cnt). raw: for the whole-line separator, the samples as they are into the
  // rings.
  // kepyur: the sync path's filter rides in the picture filters' spare lane. A filter that feeds back takes as long
  // a sample as its feedback does, however little else is done: on its own it cost as much as the other six
  // together.
  void run(SampleRings &R, const float *d, size_t cnt, float *sync, bool raw);
  // The burst of the line that began at ls, out of the colour ring: chroma over the burst window (NTSC 5.3-7.8 us,
  // PAL 5.6-7.85 us after the hsync edge; the chroma filter delays it ~0.35 us). Nothing when it is not in the
  // rings.
  std::optional<Burst> burst(const SampleRings &R, double ls) const;
  // The chroma filter delay minus the luma filter delay, samples (aligned by hand: 0.21 us).
  double cdel() const { return 0.21e-6 * _fs; }

private:
  double _fs;
  bool _colour;  // DecoderOpts::colour
  Biquad _lp_sync;                          // the sync path: 1 MHz
  Biquad _lp_luma, _lp_luma2, _luma_notch;  // brightness
  Biquad _cl_r1, _cl_r2, _cl_i1, _cl_i2;    // colour
  std::complex<float> _lo{1, 0}, _lo_step{1, 0};
};

}  // namespace kp
