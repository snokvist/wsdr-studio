// A symbol's common phase and timing from its 24 continual pilots (tables.h PILOTS), against their running reference
// (FrontEnd::track).
//
// Each pilot over its reference turns by phase + slope x its carrier: what is left of the VTX's carrier, and of the
// window's place. How well a pilot says so goes by its strength: a pilot in a notch of the channel is mostly noise. So
// each has the weight it was received with (docs/development.md, HDZero, "The continual pilots").
#pragma once

namespace hdz {

struct PilotFit {
  float phase, slope;  // radians; radians a carrier
  float coherence;     // how far the pilots agree on it: 1 all, noise 0.2, under 0.5 in 99 symbols of 100
};

// (re, im): each pilot times its reference's conjugate (two antennas: the two added), overwritten. ramp: the turn a carrier
// that the window's place is known to make, which turns pilot K by ramp (K + 1): it comes on top of them. expected: the
// slope the symbols before give reason to expect, which the pilots' own is drawn to.
PilotFit fit_pilots(float re[24], float im[24], float ramp, float expected);

}  // namespace hdz
