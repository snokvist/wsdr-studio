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
//  - a 3-line comb there: the line with the line above, the line below or both, each as far as its brightness below
//    the colour band matches this line's, and of the two more of the one whose colour band is this line's (the same
//    way round or the other) than of one whose is neither. Where neither matches, the colour drawn is faded (what
//    is in the band is as likely an edge of the brightness: OSD text, a horizon);
//  - brightness = the line less that colour put back on the subcarrier: where the comb holds the whole band is
//    kept, where it does not it comes down to a notch as wide as the colour filter;
//  - to RGB. A noisy signal's colour is calmed first (BurstLock::calm). Its coloured snow is as fine as the colour
//    filter lets it be, a megahertz and more across, and another on every line, while the picture's colours change
//    slowly both ways: so U and V are the mean over some pixels either side, and of that only a share is this
//    line's, the rest what the lines above it in the field had there. And behind the front end's channel filter
//    the colour is sized for the brightness it lies on (filter_colour.h).
// PAL's subcarrier makes 283.75 cycles a line and its V is switched on every second line, so there the brightness
// detail in the colour band has opposite signs two lines apart, not one. The comb is the same one with the lines two
// above and two below (lag). A line whose V is switched has its colour band mirrored back first, so that every
// line's colour agrees; and the colour drawn is the mean of the line's and the line above's, as the notch chain
// draws it (an error of hue turns the two opposite ways).
// One comb for brightness and colour. It keeps the lines it works with: a line is drawn once the line it is combed
// with below it is in, one line late (NTSC) or two (PAL).
#pragma once
#include <array>
#include <cstdint>
#include <optional>
#include <vector>

#include "burst_lock.h"
#include "filter_colour.h"
#include "rings.h"
#include "sync_levels.h"
#include "video_std.h"

namespace kp {

class LineSeparator {
public:
  // Where a line is: its field, its row in the field's picture, and which stretch of unbroken stream it is in.
  // Two lines are combed with each other when they are lag() rows apart in one field, with no jump of the stream
  // between them.
  struct Place {
    int field = -1;
    int64_t k = -1;
    uint64_t epoch = 0;
  };

  // filter: what the front end's channel filter took of the colour at each brightness while it is in
  // (filter_colour.h), which is given back
  LineSeparator(double fs, int width, const FilterColour &filter);
  void set_std(const VideoStd &s);
  // How clean the sync reads now (SyncNoise::snr): the noisier, the less of the brightness's fine detail is kept
  // (roll_off).
  void sync_snr(float snr) { set_luma_mhz(roll_off(snr)); }
  // The lines kept are forgotten: none of them is drawn, or combed with.
  void forget();
  // How many lines apart the lines combed with each other are, and so how many lines late a line is drawn: 1 (NTSC),
  // 2 (PAL).
  int lag() const { return _lag; }

  // A line has ended, every one in its turn. One of the picture's: the line that starts at ls, off the ring of the
  // discriminator's output (SampleRings::put_raw) onto the pixel grid, against these levels (sign: the polarity).
  // Its burst comes back; nothing when the line is not in the ring.
  std::optional<Burst> take(const SampleRings &R, double ls, Place at, float sign, LevelPair lv);
  // ... what the burst lock made of that burst: whether the line is in colour, and the reference its colour is
  // drawn against.
  void refer(const LineColour &c);
  // ... or a line that is not picture: nothing of it is kept but its place.
  void pass(Place at);
  // The line lag() lines before the one that ended last, into a row of `width` RGBX pixels: combed with the line
  // that far before it and with the one that ended last, each if it is in colour as that line is and that many rows
  // from it (Place). False, and nothing drawn: it is not lag() rows above the one that ended last.
  bool draw(uint32_t *row);
  // Row k of the field is not drawn: its line was lost on the way (Decoder::lost). A calm colour runs on over it from
  // the row above, as LineDrawer::lost_row says. Not PAL's mean, which wants the line right above (and PAL's colour
  // is never drawn calm).
  void lost_row(int field, int64_t k) {
    if (!_pal && field == _drawn.field && k == _drawn.k + 1) _drawn.k = k;
  }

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

private:
  // A line on the pixel grid, as take() and refer() leave it.
  struct Line {
    Place at;
    std::vector<float> s;       // the line: 0 blanking, 1 white (from s[kPad] on, its ends held either side)
    std::vector<float> qr, qi;  // its colour band at baseband: against the oscillator (take), on the burst's
                                // reference (refer)
    std::vector<float> yl;      // its brightness below the colour band
                                // (a line that is not in colour: no yl, and of qr, qi the burst alone)
    double ph0 = 0;             // the oscillator's phase at the line's first sample, rad
    float depth = 0;            // the sync depth it was taken against, MHz ...
    float sign = 1, blank = 0;  // ... the polarity, and blanking where the stream has it (sign * the level)
    // The turn from the oscillator onto the reference: (r, i) there is (r rr - i ri, r vr + i vi) here. (vr, vi) is
    // (ri, rr), and the other way round on a PAL line whose V is switched: its colour band is mirrored back with
    // the turn, so that every line's colour is kept the same way round.
    float rr = 1, ri = 0, vr = 0, vi = 1;
    float k_uv = 0;             // colour to U/V in black-to-white units
    Calm calm;                  // how calm its colour is drawn (share 0: as it comes)
    bool col = false;           // in colour
    bool have = false;          // its samples were in the ring
  };

  // The picture window (video_std.h) was set on pictures the notch chain drew, whose brightness comes out of its
  // filters this much after the signal (two sections of low-pass and the notch): a picture said to begin 8.85 us
  // after the hsync begins this much sooner in the samples. The separator's filters have no delay, so it takes
  // its lines that much sooner, and the picture lies in the window where it did (measured on the test card: 2.25
  // pixels).
  static constexpr double kLateUs = 0.17;
  static constexpr float kEdgeMhz = 5.8f;         // the resampler's edge (-6 dB): the grid's Nyquist is 6.8 MHz
  static constexpr int kPre = 72, kPost = 24;     // margin pixels either side of the picture
  static constexpr int kTaps = 16, kPhases = 64;  // the resampler: taps a point, and points between two samples
  static constexpr int kCT = 25, kYT = 17, kLT = 15;  // taps: colour low-pass, brightness below the band, roll-off
  static constexpr int kPad = 16;  // room either side of a line for the widest of those, and of the calm mean
  static constexpr float kFull = 0.10f, kNone = 0.30f;  // brightness mismatch (of black to white): comb whole, none
  static constexpr float kNear = 0.03f;  // colour bands this near (at baseband, of black to white) are alike
  static constexpr int kCalmCell = 4;  // a cell of the calm drawing, pixels (Calm::cells counts those)
  static_assert(FilterColour::kStretch <= kPost);  // (size_by_brightness: the last stretch reaches into the margin)
  // lines kept: the one that ended last, the one draw() draws lag() lines before it, the one that far before that
  static constexpr int kKept = 5;

  void set_luma_mhz(float mhz);
  Line &next(Place at);
  // The line that ended so many lines before the last one.
  const Line &back(int lines) const { return _line[(_last + kKept - lines) % kKept]; }
  // take()'s passes
  void onto_grid(Line &l, const float *in, double base, int64_t first);
  void mix(const Line &l, int x0, int x1);
  void bands(Line &l);
  Burst burst_of(const Line &l) const;
  // draw()'s passes
  void grey(uint32_t *row, const Line &l);
  void separate(const Line *up, const Line &mid, const Line *dn);
  void mean_with_above(bool there);
  void calm_colour(const Line &l, bool runs_on);
  void size_by_brightness(const Line &l);
  const float *rolled_off();
  void paint(uint32_t *row, const float *y, float k_uv);

  double _fs;
  int _w, _n;  // the picture's pixels, and a line's with its margins (a multiple of 4)
  const FilterColour &_filter;
  bool _pal = false;
  int _lag = 1;  // rows between a line and each of the two it is combed with
  double _a0 = 0, _step = 1, _wsc = 0;  // picture start after the line's (samples; less kLateUs), samples a pixel,
                                        // rad a sample
  int _b0 = 0, _b1 = 0;                 // the burst, pixels [_b0, _b1) of a line
  float _kept = 1;                      // how much of the subcarrier the resampler keeps (burst_of, refer)
  std::vector<std::array<float, kTaps>> _h;  // the resampler's taps for each of kPhases + 1 points
  std::vector<float> _ec, _es;          // the subcarrier along a line: cos, sin of _wsc * _step * x
  float _hc[kCT] = {}, _hy[kYT] = {}, _hl[kLT] = {}, _h3[kLT] = {};
  bool _roll = false;    // the brightness is rolled off ...
  float _roll_mhz = 0;   // ... from here
  Line _line[kKept];     // the lines kept ...
  int _last = 0;         // ... the one that ended last, and the others before it in turn (back)
  // A line's colour band and low brightness are made whole only if it is in colour (take, bands). Whether the line
  // refer() had last was: take() takes the next to be so too, and refer() makes them whole after all where it was
  // not and the line is.
  bool _was_col = false;
  std::vector<float> _in, _mr, _mi;                      // take(): the ring's stretch where it wraps, the mix
  std::vector<float> _y, _u, _v, _su, _sv, _cu, _cv;     // draw(): the row; sums; the rows above (calm)
  std::vector<float> _yr;                                // ... its brightness rolled off (rolled_off)
  std::vector<float> _pu, _pv;                           // ... PAL: the row above's colour (mean_with_above)
  // The row drawn last, for what runs on from it into the row below: where it is, whether it was in colour (PAL's
  // mean) and whether that colour was drawn calm.
  struct Drawn {
    int field = -1;
    int64_t k = -1;
    bool col = false, calm = false;
  };
  Drawn _drawn;
};

}  // namespace kp
