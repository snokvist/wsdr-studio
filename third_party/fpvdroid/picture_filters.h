// fpvDROID decoder: the notch chain, the luma and colour paths a piece ahead of the pulse tracking for a line that is
// not combed (the comb filter off; with it on the whole-line separator makes each line's brightness and colour
// itself: line_separator.h), and the sync path's low-pass. Every sample of discriminator output (MHz) goes through
// it into the sample rings: brightness through a 3 MHz low-pass (two sections) and a notch at the subcarrier (rings
// ~4 px after every edge); colour mixed down by a free-running oscillator at the nominal subcarrier, whose phase
// belongs to the absolute sample index (burst and picture share it), then a 4th-order Butterworth low-pass at 1.2 MHz
// (U/V bandwidth) for each of U and V.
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
  static constexpr size_t kPiece = 512;  // the most samples run() takes at a time (the decoder's pieces)
  PictureFilters(double fs, bool colour);
  void set_std(const VideoStd &s);
  // The next cnt (<= kPiece) samples into the rings (R.w moves on by cnt): through the notch chain, or with raw (the
  // comb filter, for the whole-line separator) as they are. And the sync path's value of each into sync[0..cnt): a
  // 1 MHz low-pass, then the middle one of the last three.
  // Without rings: for samples that no line will read out of the rings (the decoder's while it acquires:
  // Decoder::push_block). With raw they are not put there; R.w moves on by cnt all the same.
  // A filter that feeds back takes as long a sample as its feedback does, however little else is done: in a loop of
  // its own the sync path's low-pass cost as much as the notch chain's six sections together. So it rides in the
  // notch chain's spare lane (kepyur's, gilankpam/kepyur 3c9f51d).
  void run(SampleRings &R, const float *d, size_t cnt, float *sync, bool raw, bool rings);
  // The sync path: its low-pass, and the last two samples it gave (a: the later), for the median.
  struct SyncPath {
    Biquad lp;
    float a = 0, b = 0;
  };
  // ... as it stands, to be put back after samples have gone through again for the rings alone
  // (Decoder::filters_change).
  SyncPath sync_path() const { return _sync; }
  void set_sync_path(const SyncPath &p) { _sync = p; }
  // The burst of the line that began at ls, out of the colour ring: chroma over the burst window (NTSC 5.3-7.8 us,
  // PAL 5.6-7.85 us after the hsync edge; the chroma filter delays it ~0.35 us). Nothing when it is not in the
  // rings.
  std::optional<Burst> burst(const SampleRings &R, double ls) const;
  // The chroma filter delay minus the luma filter delay, samples (aligned by hand: 0.21 us).
  double cdel() const { return 0.21e-6 * _fs; }

private:
  // cnt samples through the notch chain into the rings, and the sync path's low-pass of each into lp (its spare lane)
  void notch(SampleRings &R, const float *d, size_t cnt, float *lp);

  double _fs;
  bool _colour;  // DecoderOpts::colour
  SyncPath _sync;
  Biquad _lp_luma, _lp_luma2, _luma_notch;  // brightness
  Biquad _cl_r1, _cl_r2, _cl_i1, _cl_i2;    // colour
  std::complex<float> _lo{1, 0}, _lo_step{1, 0};
};

}  // namespace kp
