// SPDX-License-Identifier: GPL-2.0-only
// The multi-station planner (docs/MULTISTATION.md step 5): which adapter sweeps which part of a range.
// Pure: adapters and a range in, one assignment per adapter out; the hub applies it (main.cpp, "plan").
//
// The range is a list of stretches (channel groups that touch merged, as the web UI's sweepPlan). All
// adapters step at the same period, so the band's revisit time is the most steps any of them takes times
// the period. The planner finds the fewest steps per adapter that cover the range, then gives each
// adapter in turn (widest span first) one contiguous share: as much as it covers in that many steps, its
// ends on whole MHz. An adapter that is not needed gets nothing. Within its share an adapter steps as
// sweepPlan does: the outer centres a MHz inside the share's ends, the others spread evenly, on the 5 MHz
// grid, within what the radio tunes at 5 GHz; a share no wider than its span's flat part gets one centre
// (it stares) if a grid centre's flat part holds it all, else two (an adapter's own channels stare as soon
// as they fit its span: own_share). Shares are heard whole when any
// adapter can do it: a 40 MHz span cannot centre below 5090 or above 6155 MHz, so near those ends a
// narrower adapter takes the part it cannot hear.
#pragma once

#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace studio {

struct PlanAdapter {
  int stream = 0;
  double fs = 0;          // the span it takes part on (Hz, see adapter_span); under 5 MHz it is not planned
  bool has24 = true, has5 = true; // what its front end receives
  bool gapped = false;    // fs is a gapped span (it samples part of each step: a slow link)
  bool has6 = false;      // the MT7922: 6 GHz too
  bool mt = false;        // a MediaTek card (MT7922, MT7921): other tuning limits (tunable, planner.cpp)
};

// A plan's range lies in one band (by its low end). 5 GHz and 6 GHz meet at 5925 MHz.
enum class Band { g24, g5, g6 };
inline Band band_of(double lo) { return lo < 3.7e9 ? Band::g24 : lo < 5.925e9 ? Band::g5 : Band::g6; }

// The span an adapter takes part on, from its widest continuous and gapped spans (caps): the continuous
// one if it is a step (5 MHz) at least, else the gapped one (it samples part of each step: a link that
// carries less, the Cardputer Zero's USB 2 hub); at most 40 MHz. Sets fs and gapped.
void adapter_span(PlanAdapter &a, double cont, double gapped);

struct Assignment {
  int stream = 0;
  int rate_sel = 1;            // 80 MHz / 2^rate_sel = fs
  double fs = 0;
  double lo = 0, hi = 0;       // its share of the range, as far as it hears it (Hz)
  std::vector<double> centres; // its steps, in order
  bool gapped = false;         // its span is gapped (PlanAdapter::gapped)
};

// Whether an adapter can take a share of these stretches: it tunes their band, and its span is at least
// the 5 MHz step (a narrower one leaves gaps). A Realtek adapter still hears up to 6174 MHz (it
// tunes to 6155 on 40 MHz, less the span's edge): it takes stretches that end there.
constexpr double kMinStepFs = 5e6; // the narrowest span a plan steps with
inline bool can_take(const PlanAdapter &a, const std::vector<std::pair<double, double>> &stretches) {
  const Band b = band_of(stretches.front().first);
  return a.fs >= kMinStepFs && (b == Band::g24 ? a.has24 : b == Band::g5 ? a.has5 : a.has6 || (a.has5 && !a.mt && stretches.back().second <= 6174e6));
}

// stretches: [lo, hi] in whole Hz, ascending, not overlapping, all in one band (band_of). Adapters that cannot tune that
// band get nothing. Empty when no adapter can.
std::vector<Assignment> plan(const std::vector<std::pair<double, double>> &stretches, const std::vector<PlanAdapter> &adapters);

// An adapter on its own stretches (not shared out): it sweeps all of them, as plan()'s shares step, or
// nothing when it cannot take them (can_take) or they are empty. Channels that fit in its span it stares
// at, one step at their centre, where a share would take two: their outer MHz on the span's edges is the
// channels' guard band (a Wi-Fi signal keeps about 1 MHz inside its channel's edges), so their signals
// stay in the span's flat part (ch 36 + 40 on 40 MHz, ch 36 on 20 MHz).
std::optional<Assignment> own_share(const std::vector<std::pair<double, double>> &stretches, const PlanAdapter &a);

// The steps of one adapter (span fs; mt: a MediaTek card) over one stretch [lo, hi]: the web UI's sweepPlan for one stretch.
std::vector<double> centres_for(double lo, double hi, double fs, bool mt = false);

} // namespace studio
