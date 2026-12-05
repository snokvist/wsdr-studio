// SPDX-License-Identifier: GPL-2.0-only
// StepHold: a sweep step's rows -> one row per antenna, sent when the step ends. Its avg is the mean of
// the rows' averages and its max the largest of their maxima, so the step's peaks survive. Rows of
// the step's first kSettle_s are left out: they carry the retune's transient (the Spectral Map leaves out
// two rows, 80 ms at its 25 rows/s). A grid
// sweep (wsdr::SweepGrid) then gives one row per slot from every adapter, which a band picture is made of.
#pragma once

#include <algorithm>
#include <cstdint>
#include <functional>

#include "dsp.h"

namespace studio {

class StepHold {
public:
  static constexpr double kSettle_s = 0.08;
  // Which step a row is of: its run, step and pass, and the step's first sample on the rows' clock (t)
  // and in UTC.
  struct Step {
    uint32_t gen = 0;
    int step = -1;
    uint32_t pass = 0;
    double t = 0, t_utc = 0;
  };
  using Emit = std::function<void(const Row &, const Step &)>;

  // A row of sweep step s whose last samples were captured at t_utc. A row of another run ends the step
  // held so far (emitted first).
  void add(const Row &r, const Step &s, double t_utc, const Emit &emit) {
    if (_on && s.gen != _s.gen)
      flush(emit);
    if (!_on) {
      _on = true;
      _s = s;
    }
    if (t_utc < _s.t_utc + kSettle_s)
      return;
    Acc &a = _acc[r.path & 1];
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
        emit(a.row, _s);
      }
      a.rows = 0; // (keeps the row's buffers for the next step)
    }
    _on = false;
  }

private:
  struct Acc {
    int rows = 0;
    Row row; // avg: the sum until flush
  };
  bool _on = false;
  Step _s;
  Acc _acc[2];
};

} // namespace studio
