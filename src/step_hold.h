// SPDX-License-Identifier: GPL-2.0-only
// StepHold: a sweep step's rows -> one row per antenna, sent when the step ends. Its avg is the mean of
// the rows' averages and its max the largest of their maxima, so the step's peaks survive. Its first
// kSettle rows are left out because they carry the retune's transient (as in the Spectral Map). A grid
// sweep (wsdr::SweepGrid) then gives one row per slot from every adapter, which a band picture is made of.
#pragma once

#include <algorithm>
#include <cstdint>
#include <functional>

#include "dsp.h"

namespace studio {

class StepHold {
public:
  static constexpr int kSettle = 2;
  // the held row of (step, pass); t: the step's first sample (the rows' clock)
  using Emit = std::function<void(const Row &, int step, uint32_t pass, double t)>;

  // A row of sweep step `step` (pass, run gen; t: the step's first sample). A row of another run ends
  // the step held so far (emitted first).
  void add(const Row &r, uint32_t gen, int step, uint32_t pass, double t, const Emit &emit) {
    if (_on && gen != _gen)
      flush(emit);
    if (!_on) {
      _on = true;
      _gen = gen;
      _step = step;
      _pass = pass;
      _t = t;
    }
    Acc &a = _acc[r.path & 1];
    if (++a.seen <= kSettle)
      return;
    if (a.rows && a.row.avg.size() != r.avg.size())
      a.rows = 0; // the display's bins changed mid-step: start this antenna's row again
    if (!a.rows++) {
      a.row = r;
      return;
    }
    for (size_t i = 0; i < r.avg.size(); i++) {
      a.row.avg[i] += r.avg[i];
      a.row.max[i] = std::max(a.row.max[i], r.max[i]);
    }
  }
  // End the held step (a sweep stopped, or a row of another run): its rows go out, if any were kept.
  void flush(const Emit &emit) {
    if (!_on)
      return;
    for (Acc &a : _acc) {
      if (a.rows) {
        for (float &v : a.row.avg)
          v /= static_cast<float>(a.rows);
        emit(a.row, _step, _pass, _t);
      }
      a = {};
    }
    _on = false;
  }

private:
  struct Acc {
    int seen = 0, rows = 0;
    Row row; // avg: the sum until flush
  };
  bool _on = false;
  uint32_t _gen = 0, _pass = 0;
  int _step = -1;
  double _t = 0;
  Acc _acc[2];
};

} // namespace studio
