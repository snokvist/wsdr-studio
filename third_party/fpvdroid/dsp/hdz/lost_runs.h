// fpvDROID HDZero: the runs of placeholders among the samples the front end was lately given.
#pragma once
#include <cstddef>
#include <cstdint>

namespace hdz {

// The placeholders of a run, told with the samples they are among: `n` from the from-th of those on. They may go on past
// the last of them: the resampler hands its inputs on a block at a time (resample.h Resampler::process).
struct LostSpan {
  size_t from = 0, n = 0;
};

// Samples that never came reach the front end as placeholders (FrontEnd::push_lost, push_sync's `lost`), a run at a
// time: a lost bank or several, or a quarter of one (a bank the stream handed on with holes: two of them a quarter
// apart, or 16 samples apart across two banks). Whoever reads samples asks whether placeholders are among them: the
// symbol being taken (track), and the 8 symbols the cyclic prefix is asked about (prefix_move). Those reach back 9
// symbols, 2.8 banks in the narrow band, which can hold 7 runs: so the last kRuns are kept, not the last alone.
class LostRuns {
 public:
  static constexpr int kRuns = 8;
  // `n` placeholders from sample `at` on, as the front end counts its samples: one run with the last when they follow
  // on from it.
  void add(uint64_t at, size_t n) {
    if (at != runs_[last_].to) last_ = (last_ + 1) % kRuns, runs_[last_].from = at;
    runs_[last_].to = at + n;
  }
  // Placeholders among the samples from `from` up to `to`.
  bool among(double from, double to) const {
    for (const Run &r : runs_)
      if (from < static_cast<double>(r.to) && to > static_cast<double>(r.from)) return true;
    return false;
  }

 private:
  struct Run {
    uint64_t from = 0, to = 0;
  };
  Run runs_[kRuns];
  int last_ = 0;
};

}  // namespace hdz
