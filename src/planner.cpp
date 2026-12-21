// SPDX-License-Identifier: GPL-2.0-only
#include "planner.h"

#include <algorithm>
#include <cmath>

namespace studio {

namespace {
double snap(double f) { return std::round(f / 5e6) * 5e6; } // the 5 MHz grid (web util.snap)
double step_of(double fs) { return std::max(5e6, std::floor(fs * 0.875 / 5e6) * 5e6); }
// what the radio tunes: at 5 GHz a 40 MHz span centres within 5090-6155 MHz, a narrower one up to 6165; a MediaTek card (mt) centres any span
// within 5150-5945 or (MT7922) 5925-6440 MHz (web bands.ts; mt-wifi-sdr 0228e70 and later)
double tunable(double c, double fs, bool mt) {
  if (c < 3.7e9)
    return c;
  if (mt)
    return band_of(c) == Band::g5 ? std::clamp(c, 5150e6, 5945e6) : std::clamp(c, 5925e6, 6440e6);
  return fs < 40e6 ? std::min(c, 6165e6) : std::clamp(c, 5090e6, 6155e6);
}
} // namespace

std::vector<double> centres_for(double lo, double hi, double fs, bool mt) {
  const double step = step_of(fs), m = fs >= 20e6 ? 1e6 : 0, a = lo + fs / 2 - m, b = hi - fs / 2 + m;
  double first = snap(a), last = snap(b);
  if (first > a && snap(first - 5e6) < first)
    first = snap(first - 5e6);
  if (last < b && snap(last + 5e6) > last)
    last = snap(last + 5e6);
  first = tunable(first, fs, mt);
  last = tunable(last, fs, mt);
  // a stretch no wider than the span's flat part (b <= a): one step covers it if a grid centre lies in
  // [b, a] (the web sweepPlan takes two there, which a planner's narrow shares would hit often)
  const double mid = tunable(snap((lo + hi) / 2), fs, mt);
  if (b <= a && mid >= b && mid <= a)
    return {mid};
  // first <= a and last >= b cover both ends (only the 5 GHz tuning limit can bring them together)
  const int n = std::max(1, static_cast<int>(std::ceil((last - first) / step)) + 1);
  std::vector<double> c;
  for (int i = 0; i < n; i++) {
    const double v = i == 0 ? first : i == n - 1 ? last : tunable(snap(first + i * (last - first) / (n - 1)), fs, mt);
    if (std::find(c.begin(), c.end(), v) == c.end())
      c.push_back(v);
  }
  return c;
}

namespace {
using Stretches = std::vector<std::pair<double, double>>;
struct Pos {
  size_t si; // stretch
  double f;
};
// The steps an adapter takes over the range from a to b (stretch by stretch, no repeats).
// heard: cleared if they leave part of it unheard (a 40 MHz span past what the radio tunes at 5 GHz). A step
// moved so far back into what it tunes that it misses its stretch is left out (ch 177 on a MediaTek card).
std::vector<double> steps(const Stretches &st, Pos a, Pos b, const PlanAdapter &ad, bool &heard) {
  const double fs = ad.fs, flat = fs / 2 - (fs >= 20e6 ? 1e6 : 0); // (centres_for's flat part, each side)
  std::vector<double> out;
  heard = true;
  for (size_t s = a.si; s <= b.si; s++) {
    const double lo = s == a.si ? a.f : st[s].first, hi = s == b.si ? b.f : st[s].second;
    double at = lo; // (heard up to here)
    for (double x : centres_for(lo, hi, fs, ad.mt)) {
      if (x + fs / 2 <= lo || x - fs / 2 >= hi)
        continue;
      heard = heard && x - flat <= at + 0.5;
      at = std::max(at, x + flat);
      if (std::find(out.begin(), out.end(), x) == out.end())
        out.push_back(x);
    }
    heard = heard && at >= hi - 0.5;
  }
  return out;
}
// The index past the furthest end that an adapter reaches from at in k steps (next: none), and
// best its steps there. whole: only ends it hears all the way to.
size_t furthest(const Stretches &st, const std::vector<Pos> &ends, Pos at, size_t next, const PlanAdapter &ad, size_t k, bool whole,
                std::vector<double> &best) {
  size_t lo = next, hi = ends.size(); // (steps only grow with the end)
  while (lo < hi) {
    const size_t mid = (lo + hi) / 2;
    bool heard = true;
    if (auto c = steps(st, at, ends[mid], ad, heard); c.size() <= k && (heard || !whole)) {
      best = std::move(c);
      lo = mid + 1;
    } else {
      hi = mid;
    }
  }
  return lo;
}

// Each adapter in turn takes as much of the range as it covers in k steps. Empty unless all is covered.
// whole: every share must be heard whole (an adapter that cannot hear the next part waits for a later one);
// otherwise a step the radio cannot centre counts as covering (the best a fleet without a narrower
// adapter can do at the 5 GHz tuning limits).
std::vector<Assignment> fill(const Stretches &st, const std::vector<Pos> &ends, const std::vector<PlanAdapter> &able, size_t k,
                             bool whole) {
  std::vector<Assignment> out;
  Pos at{0, st[0].first};
  size_t next = 0; // the first end past at
  std::vector<PlanAdapter> left = able; // (widest first; one passed over may take a later share)
  while (!left.empty()) {
    size_t i = 0, lo = next; // of those left, the first that hears the next share from its start, else from the lowest
    std::vector<double> best;
    for (size_t j = 0; j < left.size(); j++) {
      std::vector<double> c;
      const size_t e = furthest(st, ends, at, next, left[j], k, whole, c);
      const auto from = [&](const std::vector<double> &x, size_t n) { return std::max(at.f, x.front() - left[n].fs / 2); };
      if (c.empty() || (!best.empty() && from(c, j) >= from(best, i)))
        continue;
      i = j, lo = e, best = std::move(c);
      if (whole || from(best, i) <= at.f)
        break;
    }
    if (best.empty())
      return {}; // no one can take the next part, or it would hear none of it
    const PlanAdapter ad = left[i];
    left.erase(left.begin() + static_cast<std::ptrdiff_t>(i));
    const double fs = ad.fs;
    const Pos end = ends[lo - 1];
    Assignment as;
    as.stream = ad.stream;
    as.fs = fs;
    as.rate_sel = static_cast<int>(std::lround(std::log2(80e6 / fs)));
    as.gapped = ad.gapped;
    as.lo = std::max(at.f, best.front() - fs / 2); // (what it hears of it: not past what the radio tunes)
    as.hi = std::min(end.f, best.back() + fs / 2);
    as.centres = std::move(best);
    out.push_back(std::move(as));
    next = lo;
    if (next == ends.size())
      return out;
    at = end.f == st[end.si].second ? Pos{end.si + 1, st[end.si + 1].first} : end;
  }
  return {};
}
} // namespace

void adapter_span(PlanAdapter &a, double cont, double gapped) {
  a.gapped = cont < kMinStepFs && gapped >= kMinStepFs;
  a.fs = std::min(a.gapped ? gapped : cont, 40e6);
}

std::vector<Assignment> plan(const Stretches &stretches, const std::vector<PlanAdapter> &adapters) {
  if (stretches.empty())
    return {};
  std::vector<PlanAdapter> able;
  for (const auto &a : adapters)
    if (can_take(a, stretches))
      able.push_back(a);
  if (able.empty())
    return {};
  // widest first: the faster adapters take the low end, the order is stable for a given set (of the same
  // span a MediaTek card first: at 5 GHz it reaches less far up)
  std::stable_sort(able.begin(), able.end(), [](const PlanAdapter &x, const PlanAdapter &y) {
    return x.fs != y.fs ? x.fs > y.fs : x.mt != y.mt ? x.mt : x.stream < y.stream;
  });
  // where a share may end: each whole MHz at least 1 MHz inside a stretch, and each stretch's end
  std::vector<Pos> ends;
  for (size_t s = 0; s < stretches.size(); s++) {
    const auto [lo, hi] = stretches[s];
    for (double f = std::ceil((lo + 1e6) / 1e6) * 1e6; f <= hi - 1e6; f += 1e6)
      ends.push_back({s, f});
    ends.push_back({s, hi});
  }
  // the fewest steps per adapter that covers the range: all adapters share the period, so this sets the
  // revisit time. Heard whole if any adapter can (the most steps any one alone takes is always enough
  // then); else as well as the radio tunes.
  size_t most = 0;
  for (const auto &a : able) {
    bool heard = true;
    most = std::max(most, steps(stretches, {0, stretches[0].first}, ends.back(), a, heard).size());
  }
  for (const bool whole : {true, false}) {
    std::vector<Assignment> best = fill(stretches, ends, able, most, whole);
    if (best.empty())
      continue;
    size_t lo = 1, hi = most;
    while (lo < hi) {
      const size_t mid = (lo + hi) / 2;
      if (auto f = fill(stretches, ends, able, mid, whole); f.empty()) {
        lo = mid + 1;
      } else {
        best = std::move(f);
        hi = mid;
      }
    }
    return best;
  }
  return {};
}

std::optional<Assignment> own_share(const Stretches &stretches, const PlanAdapter &a) {
  auto v = plan(stretches, {a}); // (one adapter: its share is all of them)
  if (v.empty())
    return std::nullopt;
  // channels that fit in its span (ch 36 + 40 on 40 MHz): it stares at them, one step at their centre,
  // their guard bands on its span's edges (a share keeps a margin there and would take two steps)
  Assignment &as = v.front();
  const double lo = stretches.front().first, hi = stretches.back().second, mid = tunable(snap((lo + hi) / 2), as.fs, a.mt);
  if (hi - lo <= as.fs && mid - as.fs / 2 <= lo && mid + as.fs / 2 >= hi)
    as.centres = {mid};
  return as;
}

} // namespace studio
