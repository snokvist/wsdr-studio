// SPDX-License-Identifier: GPL-2.0-only
#include "planner.h"

#include <algorithm>
#include <cmath>

namespace studio {

namespace {
double snap(double f) { return std::round(f / 5e6) * 5e6; } // the 5 MHz grid (web util.snap)
double step_of(double fs) { return std::max(5e6, std::floor(fs * 0.875 / 5e6) * 5e6); }
// what the radio tunes: at 5 GHz a 40 MHz span centres within 5090-6155 MHz (web bands.ts)
double tunable(double c, double fs) {
  if (fs < 40e6 || c < 3.7e9)
    return c;
  return std::clamp(c, 5090e6, 6155e6);
}
} // namespace

std::vector<double> centres_for(double lo, double hi, double fs) {
  const double step = step_of(fs), m = fs >= 20e6 ? 1e6 : 0, a = lo + fs / 2 - m, b = hi - fs / 2 + m;
  double first = snap(a), last = snap(b);
  if (first > a && snap(first - 5e6) < first)
    first = snap(first - 5e6);
  if (last < b && snap(last + 5e6) > last)
    last = snap(last + 5e6);
  first = tunable(first, fs);
  last = tunable(last, fs);
  // a stretch no wider than the span's flat part (a > b): one step covers it (the web sweepPlan takes
  // two there, which a planner's narrow shares would hit often)
  const int n = a < b && last > first ? static_cast<int>(std::ceil((last - first) / step)) + 1 : 1;
  std::vector<double> c;
  for (int i = 0; i < n; i++) {
    const double v = n == 1 ? tunable(snap((lo + hi) / 2), fs)
                     : i == 0 ? first
                     : i == n - 1 ? last
                                  : tunable(snap(first + i * (last - first) / (n - 1)), fs);
    if (std::find(c.begin(), c.end(), v) == c.end())
      c.push_back(v);
  }
  return c;
}

std::vector<Assignment> plan(const std::vector<std::pair<double, double>> &stretches, const std::vector<PlanAdapter> &adapters) {
  std::vector<Assignment> out;
  if (stretches.empty())
    return out;
  const bool g24 = stretches.front().first < 3.7e9;
  std::vector<PlanAdapter> able;
  for (const auto &a : adapters)
    if (a.fs >= 1e6 && (g24 ? a.has24 : a.has5))
      able.push_back(a);
  if (able.empty())
    return out;
  // widest first: the faster adapters take the low end, the order is stable for a given set
  std::stable_sort(able.begin(), able.end(), [](const PlanAdapter &x, const PlanAdapter &y) {
    return x.fs != y.fs ? x.fs > y.fs : x.stream < y.stream;
  });
  double total = 0, weights = 0;
  for (const auto &[lo, hi] : stretches)
    total += hi - lo;
  for (const auto &a : able)
    weights += step_of(std::min(a.fs, 40e6));
  // walk the stretches, cutting each adapter's share (snapped to the grid; the last takes the rest)
  size_t si = 0;
  double at = stretches[0].first;
  for (size_t i = 0; i < able.size() && si < stretches.size(); i++) {
    const double fs = std::min(able[i].fs, 40e6);
    double want = i + 1 == able.size() ? INFINITY : std::max(5e6, snap(total * step_of(fs) / weights));
    Assignment as;
    as.stream = able[i].stream;
    as.fs = fs;
    as.rate_sel = static_cast<int>(std::lround(std::log2(80e6 / fs)));
    as.lo = at;
    while (want > 0.5 && si < stretches.size()) { // (whole Hz: what is left under half of one is nothing)
      const double end = std::min(stretches[si].second, at + want);
      if (end <= at && at < stretches[si].second - 1)
        break; // (cannot happen with whole-Hz stretches; never loop on it)
      for (double c : centres_for(at, end, fs))
        if (std::find(as.centres.begin(), as.centres.end(), c) == as.centres.end())
          as.centres.push_back(c);
      want -= end - at;
      as.hi = end;
      at = end;
      if (at >= stretches[si].second - 1) { // (this stretch is done: on to the next one)
        if (++si < stretches.size())
          at = stretches[si].first;
      }
    }
    if (!as.centres.empty())
      out.push_back(std::move(as));
  }
  return out;
}

} // namespace studio
