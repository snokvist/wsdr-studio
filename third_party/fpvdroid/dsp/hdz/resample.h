// Mixer and resampler: 40 MS/s int16 I, Q -> the band's 27 (or 17) MS/s complex with the HDZero carrier at 0 Hz.
#pragma once
#include <cstddef>
#include <cstdint>
#include <memory>

#include "arithmetic.h"
#include "band.h"
#include "lost_runs.h"
#include "samples.h"

namespace hdz {

// cr[i] + i ci[i] = exp(i (a + b i)) for i < n (n >= 32): two sin / cos, the rest by multiplying, each value from
// the one 32 before it (8 chains of 4 side by side: plain loops that vectorise). Re-seed within a few thousand
// values: float rounding grows by 6e-8 a step.
void ramp(float *cr, float *ci, int n, double a, double b);

// The corner of the adapter's DC filter (the 8812BU's DC canceller, a high pass of one pole at the samples' 0 Hz), which a
// Resampler undoes: 28 kHz, MEASURED at 0 dB of gain with an RF probe (2026-12-18 and 19: an HDZero VTX on R5
// beside the adapter, tuned 5805 MHz against 5800, the PSD's window in the one-pole fit): 27 to 30 kHz on both paths,
// the same on the raw ADC samples as after the receive chain and at every RF width (the filter is in the analog chain).
constexpr double kDcCornerHz = 28e3;

class Resampler {
 public:
  // offset_hz: where the carrier sits in the input; the output has it at 0 Hz, at the band's rate (msps(band)).
  // dc_corner_hz: the corner of the DC filter the input came through, which is undone (the adapter's: kDcCornerHz); 0:
  // none to undo (samples that never went through the adapter).
  explicit Resampler(double offset_hz, Band band = Band::Wide, double dc_corner_hz = 0,
                     Arithmetic arithmetic = default_arithmetic());
  Arithmetic arithmetic() const { return arithmetic_; }

  // The input is taken a BLOCK at a time: LANES groups of DOWN inputs, each group's outputs worked out beside the others'
  // in a lane of its own (resample.cpp). What is short of a BLOCK waits for the next call's.
  static constexpr int DOWN = 40, TAPS = 24;  // the input's rate, MS/s; taps per output
  static constexpr int LANES = 8, BLOCK = LANES * DOWN;
  // Take the input's own offset out, shift by -offset_hz, resample: `out` is made as long as what comes of `pairs` more
  // inputs. State carries across calls: any chunking gives the same output.
  // The offset is the adapter's (its LO leak: about 10 LSB on path A and 6 on path B in the phone's recordings), at
  // the samples' centre: on the signal's data carriers on six of the eight R channels, in its empty centre, where the
  // front end reads the noise, on the other two (fpvDROID's: docs/development.md, HDZero, "The adapter's offset").
  // What comes off a BLOCK is the mean of those before it, a running mean over 6.6 ms of them.
  // lost: these inputs are placeholders for lost ones (frontend.h). Returns where they come out, for the front end: from
  // which of `out` on, and how many, those still to come among them. None of inputs that are not lost.
  LostSpan process(const int16_t *iq, size_t pairs, Samples &out, bool lost = false);

 private:
  size_t waiting() const { return (held_n_ * up_ + DOWN - 1) / DOWN; }  // outputs still to come of the inputs held
  struct Work {  // one arithmetic's and one band's (resample.cpp Lanes)
    virtual ~Work() = default;
    // the next BLOCK of inputs -> LANES x up_ outputs
    // (lost: placeholders among them)
    virtual void block(const int16_t *iq, bool lost, uint16_t *re, uint16_t *im) = 0;
  };
  template <class N, int UP> struct Lanes;

  const size_t up_;                  // the output's rate, MS/s
  const Arithmetic arithmetic_;
  const std::unique_ptr<Work> work_;
  alignas(16) int16_t held_[2 * BLOCK];  // the inputs of the BLOCK under way
  size_t held_n_ = 0;
  bool held_lost_ = false;  // placeholders among them
};

}  // namespace hdz
