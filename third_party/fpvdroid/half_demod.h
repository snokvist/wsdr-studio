// fpvDROID front end: demod() at 40 MS/s in 16-bit floats (half.h), for a core that has the arithmetic
// (DecoderOpts::half_floats): a chunk's samples through the mixer, the halfband, the channel filter and the
// discriminator, eight to a NEON register where 32-bit floats are four. The steps are demod()'s 32-bit ones
// (demod.cpp): the same layout of the even and the odd places, the same _phase. The samples come in as 32-bit floats
// (the radio's, in ADC steps: 2048 at full scale) or as 16-bit ones already (the combiner's, in the same steps), which
// keep each to 1 part in 2048, about what the ADC itself resolves; the output, in MHz, is 32-bit.
// Built on arm64 only: elsewhere a FrontEnd never makes one.
#pragma once

#include <cstdint>
#include <vector>

#include "carrier_track.h"
#include "channel_filter.h"
#include "video.h"

namespace kp {

// A chunk's samples: I, Q, I, Q, ... in 32-bit floats; or every I and every Q, in 16-bit ones (their bits).
struct FloatSamples {
  const cf *x;
};
struct HalfSamples {
  const uint16_t *r, *q;
};

class FrontEnd::HalfDemod {
public:
  // h: the halfband's kHb taps; chan: the channel filter, and track: what follows the carrier behind it (null: neither)
  HalfDemod(const float *h, ChannelFilter *chan, CarrierTrack *track);
  // The mixer's table for bringing hz to 0 (FrontEnd::tune's step^i, i < kTab), split into its even and odd places as
  // 16-bit floats, each rounded once from the double (not from FrontEnd's 32-bit table, which would round it twice).
  void tune(double hz, double fs_in);
  // One chunk of m samples (m <= kTab), less dc and turned by rot step^i, from `phase` (FrontEnd::_phase, moved on
  // for the next chunk), into out: rad a sample times k, and centre. tr, ti: the 32-bit table, for the samples the
  // vectors leave over. follow: the line period by which the carrier is to be followed (0: it is not). Returns how
  // many outputs. In: FloatSamples or HalfSamples.
  template <class In>
  int run(In in, int m, int &phase, cf dc, cf rot, const float *tr, const float *ti, float k, float centre,
          float follow, float *out);
  // The mean of a chunk of m samples.
  static cf mean(HalfSamples in, int m);

private:
  static constexpr int kEven = kHb / 2 + 1;  // the halfband's taps at its even places
  static constexpr int kRoom = ChannelFilter::kHistory;
  // The mixer makes the samples this much smaller, so that the discriminator's products of two of them are 16-bit
  // floats: of a carrier at the ADC's full scale (2048 on I and on Q) 8192, and of one a quarter of an ADC step
  // large still 2^-14, the smallest a 16-bit float holds with all its bits. (A power of two: no bit of a sample
  // changes.)
  static constexpr float kScale = 1.f / 32;

  // The mixer and the halfband: into _yr and _yi, after the room in front. Returns how many outputs.
  template <class In>
  int halve(In in, int m, int &phase, cf dc, cf rot, const float *tr, const float *ti);

  ChannelFilter *_chan;
  CarrierTrack *_track;
  uint16_t _h[kEven];
  // The mixed samples at the even and the odd places (the odd ones halved), each with kHb / 2 of history in front
  std::vector<uint16_t> _er, _ei, _cr, _ci;
  // The table's even and odd places (its entries 2 p and 2 p + 1)
  std::vector<uint16_t> _te_r, _te_i, _to_r, _to_i;
  // The halfband's output: kRoom places in front (for ChannelFilter::run16), the chunk's outputs, and room after them
  // for what run16 reads past the chunk
  std::vector<uint16_t> _yr, _yi;
  uint16_t _prev_r = 0, _prev_i = 0;  // the discriminator's sample before the chunk
  // With _chan: its output, with what _track wants in front of a chunk; and a chunk in 32-bit floats for that, as the
  // filter left it, with as much in front, and as it was before
  static constexpr int kPast = CarrierTrack::kKept;
  WithHistory<uint16_t, kPast> _past_r, _past_q;
  std::vector<float> _wide[4];
};

}  // namespace kp
