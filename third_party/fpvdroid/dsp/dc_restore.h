// fpvDROID front end: the adapter's DC filter undone, on the stream as it comes from the chip, ahead of the
// demodulator: each antenna path's own, or the two combined (radio/blind_spot_repair.h). Only for a stream that
// went through the chip: a test signal that never did has nothing to put back, and would get stripes from this.
//
// The RTL8812BU takes a running mean off its samples ahead of its converter, to keep its mixer's DC offset out:
// one pole, 5 to 6 us long (a high-pass at about 29 kHz). An FM video carrier that comes near the stream's centre
// loses to it. The mean follows the carrier as long as it stays (a sync tip 0.2 MHz from the DC point is a quarter
// gone by its end), and when the carrier moves off, what the mean gathered is still being taken off the samples
// and decays over the next microseconds. To the discriminator that is a second carrier fixed at the DC point, and
// the picture gets stripes at the carrier's distance from it: bands fading in from the left edge after every sync,
// and short trails after every sharp step (OSD letters). Where the DC point is inside the video's swing, that is,
// which it is at 20 MS/s (2.5 MHz from the carrier at most) and at 40 MS/s without off-centre tuning.
//
// The chip's mean is rebuilt here and put back. What the chip took off is what it then did not let through:
// mean' = (x - mean) / tau = y / tau, where x is the carrier ahead of the filter and y the sample as received (less
// the stream's own offset, that is: the constant the chip adds after its filter, which is no part of the carrier and
// is left in the stream as it was). So the mean is the received samples' running sum over tau, and it is put back
// sample by sample: the part of it that turns with the carrier goes back in step with the carrier. A sum without
// end would wander, though (noise, a cut sample, a time constant a little off). An FM carrier has one size all the
// way round: where the carrier with the mean put back is short of that size or over it, the difference, in the
// carrier's own direction, goes into the mean as well (the size is kept from the samples near the diagonals, see
// below). That is mean' = (x - mean) / tau with only x's direction taken from the samples: an error of the mean
// dies out by itself within two time constants.
//
// What the chip does besides, and what is done about it:
//  - A signal too strong for it (a transmitter a metre away) is clipped at its converter, after the filter: I and Q
//    each cut off at a limit, the carrier a square with its corners left. A cut component is too short, which turns
//    the sample; with the mean put back the cut is lopsided and the turning comes at the carrier's distance from
//    the DC point: stripes again. So while the stream is clipped, a component at the chip's limit, in a sample
//    shorter than the carrier, is made up to the carrier's size from the other one, which is whole. The samples
//    within 8 degrees of a diagonal are never cut (up to a carrier 1.25 times the limit) and give the carrier's
//    size. Whether the stream is clipped: a clipped carrier reads under 3/4 in sum(I^4 + Q^4) / sum((I^2 + Q^2)^2),
//    where a carrier of one size reads 3/4 over its phases and so does noise. The limits are the largest I and Q
//    seen (they move with the chip's gain and are not the same for I and Q).
//  - Its own gain control (never on in the app since the gain is the app's pick, gain_control.h; KP_APP_GAIN=0 has
//    it back) steps its gain 10 dB and more for some microseconds, thousands of times a second on some signals.
//    FM does not mind, but that gain is ahead of the filter, and so is the mixer's own
//    offset, which steps with it: the filter takes each such step out again over its time constant, and a stream
//    with the filter undone has it back for as long as the gain stays where it went. On a strong signal that is a
//    hundredth of the carrier; on a middling one it is larger than the carrier, and the picture reads the DC point
//    for those microseconds (the sync's level, here: false vertical syncs). So a step of the gain is taken as
//    saying that the stream is not one this can undo the filter of: nothing is put back from that step on, until
//    the gain has kept still for 20 ms. With a gain that does not step, nothing of this comes up. (A step of the
//    gain is not just the stream's size stepping: the filter itself makes the size sag wherever the carrier comes
//    near the DC point, and lets it back. See find_steps().)
//
// Only on a strong signal, where the stripes show: by how even the carrier's size is near the diagonals (noise makes
// it uneven). On a weak one the samples go through as they came, and next to nothing is spent on them. In between
// the mean is eased in and out over half a second, so that a signal at the edge of strong does not have the
// picture's brightness moving with it (the sync tip, where the filter takes most, reads a little differently with
// the mean put back: over 50 ms that was a level from one picture to the next on a phone's recording).
//
// The time constant is the chip's, an analogue part's: it may differ from one adapter to the next, and with its
// temperature; and it is not the same at every gain (one adapter on a phone: 4.5 us at 15 dB, 7 to 7.7 us at 0 dB).
// So it is measured: now and then a stretch of a strong, unclipped stream is put back three times over, with the
// time constant as it is taken to be and 8 % either side of it, and the one that leaves the carrier's size most
// even is the nearest. Over many such stretches the time constant goes where the three say the most even one is.
// A signal that never comes near the DC point says nothing (all three leave it as even), and the time constant
// stays. A step of the gain starts the measurement over, and what was measured at each gain is kept for it
// (at_gain(): the radio changes the gain while the stream runs, and the measurement takes a second or two).
#pragma once

#include <complex>
#include <cstddef>
#include <cstdint>

namespace kp {

// What a DcRestore keeps of its stream, part by part (dc_restore.cpp has what is done with each).
namespace dc {

struct Seen;    // what a block's samples say as they came
struct Circle;  // the circle the carrier runs on: its size, about the stream's own offset

// The chip's mean, rebuilt.
struct Mean {
  float r = 0, i = 0;    // as of the last step's end
  float dr = 0, di = 0;  // what that step's samples were short of the carrier's size or over it: into the mean
                         // with the next step
};

// The stream's own offset (its DC line): the samples' slow mean.
struct Own {
  float r = 0, i = 0;
  int n = 0;  // blocks it is the mean of so far (up to where it counts as known)
  void follow(const Seen &s);
  bool known() const;
};

// The carrier's size, from the samples near the diagonals, and by how even it is there whether the signal is strong.
struct Size {
  float a = 0;
  int n = 0;         // blocks it is the mean of so far (up to where it counts as known)
  float spread = 0;  // how uneven it is (sd / size)
  bool strong = false;
  void follow(const Seen &s);
  bool known() const;
};

// Whether the stream is clipped, and where: a reading of the measure every so many samples.
struct Clipping {
  double s4 = 0, p2 = 0;       // the reading under way: the measure's two sums,
  float tr = 0, ti = 0;        // the largest I^2 and Q^2,
  int n = 0;                   // and how many samples it is of
  float shape = 0;             // the measure less 3/4, smoothed over the readings
  bool on = false;             // the stream is clipped
  float lim_r = 0, lim_i = 0;  // the chip's limits for I and Q
  void add(const Seen &s, int m);
  void restart();  // the reading under way starts over
};

// One of the three the time constant is measured with.
struct Probe {
  float g = 0;                   // a sample's share of its time constant: 1 / (tau fs)
  Mean mean;                     // its mean, as the mean itself is kept
  double s1 = 0, s2 = 0, n = 0;  // this stretch: the samples' power with its mean put back, over the carrier's,
                                 // less 1: its sum, its squares' sum, and how many samples
  double uneven = 0;             // over the stretches since the last look: that power's variance
};

// The time constant's measurement: a stretch of the stream now and then, put back three times over.
struct Measurement {
  static constexpr int kProbes = 3;
  Probe probe[kProbes];
  int blocks = 0;       // blocks since the last stretch began
  bool usable = false;  // the stretch under way is one to go by
  int stretches = 0;    // usable ones since the last look
  void restart();       // what was gathered since the last look is dropped, and the stretch under way with it
};

}  // namespace dc

class DcRestore {
public:
  static constexpr double kTauS = 5.6e-6;  // the chip's filter, until measured (one adapter at 20 MS/s: 4.6 to 6.0 us)
  static constexpr double kTauLoS = 2.5e-6, kTauHiS = 12.0e-6;  // what a measurement may come to
  // Worth doing where the chip's DC point is this near the carrier (Hz): the stripes are at the carrier's distance
  // from the DC point, and from here on that is above what the picture shows. Without off-centre tuning the DC
  // point is 2.5 MHz from the carrier at most; with it, 6.
  static constexpr double kNearHz = 5e6;
  static constexpr double kEaseS = 0.5;  // the mean is eased in, and out, over this long

  // fs: the stream's rate.
  explicit DcRestore(double fs = 20e6) { reset(fs); }
  // A stream at fs begins: everything about the last one is forgotten. What is the adapter's stays (the time
  // constant, at each gain), and what the stage was told about measuring and easing.
  void reset(double fs);
  // n samples as the chip gave them -> as they were ahead of its DC filter, in place.
  void run(std::complex<float> *x, size_t n);

  struct Stats {
    double tau_us = 0;        // the time constant in use
    uint32_t measured = 0;    // how many times a measurement moved it
    uint64_t seen = 0;        // samples since reset()
    uint64_t put_back = 0;    // ... that had the mean put back
    uint64_t clipped = 0;     // ... and were clipped then
    uint64_t gain_steps = 0;  // steps of the chip's gain seen (while they go on, in one block in eight)
    bool stepping = false;    // ... one in the last 20 ms: nothing is put back
  };
  Stats stats() const;
  // The time constant: as measured, or to start a measurement from (s).
  double tau() const { return _tau; }
  void set_tau(double s);
  // The chip's gain is db (dB, as the receiver is given it; < 0: not known). At a change, the time constant in use
  // is kept for the gain before, and the one kept for db, if there is one, is taken up; the measurement starts
  // over. Like the time constant itself, kept through reset().
  void at_gain(double db);
  // Whether it is measured (it is, unless told otherwise: for a test that wants it as set).
  void measure(bool on) { _measure = on; }
  // Whether the samples of a clipped stream are made up (they are, unless told otherwise: for the sum of two antennas'
  // streams, which is not cut off where they are, and which may pass for a clipped one).
  void mend(bool on) { _mend = on; }
  // How long the mean is eased in and out over (kEaseS, unless told otherwise: for a test with a short signal).
  void ease_over(double s);

private:
  static constexpr int kGains = 64;  // gains kept a time constant for: 0 to 63 dB, by the whole dB

  void block(float *f, int m);
  bool find_steps(const float *f, int m, const dc::Circle &cir, const dc::Seen &s);
  void probe(const float *f, int m, const dc::Circle &cir, bool usable);
  void judge();

  // the adapter's, and what the stage was told: kept through reset()
  double _tau = kTauS;
  double _gain_db = -1;         // at_gain(): the gain the time constant in use is of (< 0: not known)
  double _tau_at[kGains] = {};  // ... and the one last in use at each other gain (0: none yet)
  bool _measure = true, _mend = true;
  uint32_t _measured = 0;
  double _ease_s = kEaseS;
  // the stream's
  double _fs = 0;
  int _sub = 0;    // samples to a step
  float _g = 0;    // a sample's share of the time constant: 1 / (tau fs)
  dc::Mean _mean;
  dc::Own _own;
  dc::Size _size;
  dc::Clipping _clip;
  dc::Measurement _measurement;
  float _w = 0;     // how much of the mean is put back, 0..1
  float _ease = 0;  // ... and how much more, or less, a block
  int _idle = 0;    // on a weak signal: blocks since the last one looked at
  // steps of the chip's gain
  float _away2 = 0;    // a carrier away from the DC point turns this much a sample at the least (sine, squared)
  int _quiet = 0;      // blocks to go before anything is put back again
  int _quiet_for = 0;  // ... as many as 20 ms of them, after a step
  uint64_t _seen = 0, _put = 0, _cut = 0, _steps = 0;
};

}  // namespace kp
