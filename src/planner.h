// SPDX-License-Identifier: GPL-2.0-only
// The multi-station planner (docs/MULTISTATION.md step 5): which adapter sweeps which part of a range.
// Pure: adapters and a range in, one assignment per adapter out; the hub applies it (main.cpp, "plan").
//
// The range is a list of stretches (channel groups that touch merged, as the web UI's sweepPlan). Each
// adapter that can tune them gets one contiguous share, sized by its step (0.875 of its continuous span,
// on a 5 MHz grid), so all of them finish a pass in about the same number of steps: the band's revisit
// time is about that number times the period. Within its share an adapter steps as sweepPlan does: the
// outer centres a MHz inside the share's ends, the others spread evenly, on the 5 MHz grid, within what
// the radio tunes at 5 GHz; a share no wider than its span gets one centre (it stares).
#pragma once

#include <string>
#include <utility>
#include <vector>

namespace studio {

struct PlanAdapter {
  int stream = 0;
  double fs = 0;          // its widest continuous span (Hz), at most 40 MHz
  bool has24 = true, has5 = true; // what its front end receives
};

struct Assignment {
  int stream = 0;
  int rate_sel = 1;            // 80 MHz / 2^rate_sel = fs
  double fs = 0;
  double lo = 0, hi = 0;       // its share of the range (Hz)
  std::vector<double> centres; // its steps, in order
};

// stretches: [lo, hi] in whole Hz, ascending, not overlapping, all in one band (2.4 or 5 GHz). Adapters that cannot tune that
// band get nothing. Empty when no adapter can.
std::vector<Assignment> plan(const std::vector<std::pair<double, double>> &stretches, const std::vector<PlanAdapter> &adapters);

// The steps of one adapter (span fs) over one stretch [lo, hi]: the web UI's sweepPlan for one stretch.
std::vector<double> centres_for(double lo, double hi, double fs);

} // namespace studio
