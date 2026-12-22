// fpvDROID decoder: a colour separator that works on whole lines: how a line becomes a row of pixels with the comb
// filter on (PictureOpts::comb). (With it off: the notch chain of picture_filters.h, a sample at a time, and
// LineDrawer.)
//
// Each picture line is taken off the discriminator's output onto the pixel grid (the picture's `width` pixels and
// a margin either side that holds the burst), at its own start, so that a pixel of neighbouring lines is the same
// place in the picture. Then, in passes over the whole line with filters that have no feedback (so each pass goes
// several samples to an instruction):
//  - the line against the subcarrier and low-passed: colour at baseband, with whatever brightness detail lies in
//    the colour band. Turned onto the burst's reference (burst_lock.h), neighbouring lines' colour agrees, and that
//    brightness detail has opposite signs on them (NTSC: the subcarrier makes 227.5 cycles a line);
//  - NTSC: that against the same line a frame ago (frame_comb.h), for the detail that neighbouring lines have the same
//    way round, as a colour is: an OSD's leaning edges;
//  - a 3-line comb there: the line with the line above, the line below or both, each as far as its brightness below
//    the colour band matches this line's, and of the two more of the one whose colour band is this line's (the same
//    way round or the other) than of one whose is neither. Where neither matches, the colour drawn is faded (what
//    is in the band is as likely an edge of the brightness: OSD text, a horizon);
//  - brightness = the line less that colour put back on the subcarrier: where the comb holds the whole band is
//    kept, where it does not it comes down to a notch as wide as the colour filter;
//  - to RGB. A noisy signal's colour (BurstLock::calm) is first followed in cells of the picture, down the field and
//    from field to field (colour_cells.h). And behind the front end's channel filter the colour is sized for the
//    brightness it lies on (filter_colour.h). With the noise filter on, a line's noise is first taken out of its
//    level parts, by how noisy its colour path is (noise_filter.h).
// PAL's subcarrier makes 283.75 cycles a line and its V is switched on every second line, so there the brightness
// detail in the colour band has opposite signs two lines apart, not one. The comb is the same one with the lines two
// above and two below (lag). A line whose V is switched has its colour band mirrored back first, so that every line's
// colour agrees; and the colour drawn is the mean of the line's and the line above's, as the notch chain draws it (an
// error of hue turns the two opposite ways). One comb for brightness and colour. It keeps the lines it works with: a
// line is drawn once the line it is combed with below it is in, one line late (NTSC) or two (PAL). The passes are
// written once, for either arithmetic (lanes.h): in 32-bit floats, or in 16-bit ones on a core that has them, but for
// the places on the grid and a noisy signal's colour cells, which are wider in both. Which it is, is settled when the
// separator is made.
#pragma once
#include <cstdint>
#include <memory>
#include <optional>

#include "line_colour.h"
#include "filter_colour.h"
#include "rings.h"
#include "sync_levels.h"
#include "video.h"
#include "video_std.h"

namespace kp {

class LineSeparator {
public:
  // Where a line is: which of the two kinds of field it is in, its row in the field's picture, which stretch of
  // unbroken stream it is in, and the how-manyth field of all that is (one to the next, drawn or not). Two lines are
  // combed with each other when they are lag() rows apart in one field, with no jump of the stream between them.
  struct Place {
    int field = -1;
    int64_t k = -1;
    uint64_t epoch = 0;
    uint64_t nth = 0;
  };

  // filter: what the front end's channel filter took of the colour at each brightness while it is in
  // (filter_colour.h), which is given back
  // half: in 16-bit floats (DecoderOpts::half_floats, on a core that has them)
  static std::unique_ptr<LineSeparator> make(double fs, int width, const FilterColour &filter, bool half);
  virtual ~LineSeparator() = default;
  virtual void set_std(const VideoStd &s) = 0;
  // How clean the sync reads now (SyncNoise::snr): the noisier, the less of the brightness's fine detail is kept
  // (roll_off).
  virtual void sync_snr(float snr) = 0;
  // The lines kept are forgotten: none of them is drawn, or combed with.
  virtual void forget() = 0;
  // How many lines apart the lines combed with each other are, and so how many lines late a line is drawn: 1 (NTSC),
  // 2 (PAL).
  virtual int lag() const = 0;

  // A line has ended, every one in its turn. One of the picture's: the line that starts at ls, off the ring of the
  // discriminator's output (SampleRings::put_raw) onto the pixel grid, against these levels (sign: the polarity).
  // Its burst comes back; nothing when the line is not in the ring.
  virtual std::optional<Burst> take(const SampleRings &R, double ls, Place at, float sign, LevelPair lv) = 0;
  // ... what the burst lock made of that burst: whether the line is in colour, and the reference its colour is
  // drawn against.
  virtual void refer(const LineColour &c) = 0;
  // ... or a line that is not picture: nothing of it is kept but its place.
  virtual void pass(Place at) = 0;
  // The line lag() lines before the one that ended last, into a row of `width` RGBX pixels: combed with the line
  // that far before it and with the one that ended last, each if it is in colour as that line is and that many rows
  // from it (Place). False, and nothing drawn: it is not lag() rows above the one that ended last. The brightness
  // between the picture's black and white points bw (picture_levels.h); the colour as it is.
  virtual bool draw(uint32_t *row, BlackWhite bw) = 0;
  // Row k of the field is not drawn: its line was lost on the way (Decoder::lost). A calm colour runs on over it from
  // the row above, as LineDrawer::lost_row says, and so does the noise filter. Not in PAL, whose mean wants the line
  // right above: there the noise filter starts over (and the colour is never drawn calm).
  virtual void lost_row(int field, int64_t k) = 0;

  // From where the brightness is rolled off (MHz; 0: not at all) for a signal whose sync reads this clean. An FM
  // signal's noise is mostly in the fine detail, so the noisier the signal the less of that is kept: as much as did
  // best against a test card with noise added, by what the sync read there. 3 MHz at 15 and under (7 dB CNR and
  // less; weak recordings read 5 to 12), up to 5 MHz at 70 (20 dB), on to the resampler's own edge at 130 (25 dB),
  // and not at all from there. (A clean real signal reads 50 to 60: about 4.5 MHz, past the luma comb's low-pass
  // still. Kept whole there, the picture was 0.2 dB further from the card and half a dB noisier from one picture to
  // the next than the luma comb's. The luma comb: the comb filter before this one.)
  static float roll_off(float snr) {
    if (snr <= 0 || snr >= 130) return 0;
    if (snr >= 70) return 5 + (kEdgeMhz - 5) * (snr - 70) / 60;
    return snr >= 15 ? 3 + 2 * (snr - 15) / 55 : 3;
  }

protected:
  static constexpr float kEdgeMhz = 5.8f;  // the resampler's edge (-6 dB): the grid's Nyquist is 6.8 MHz
};

}  // namespace kp
