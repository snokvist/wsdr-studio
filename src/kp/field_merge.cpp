// See field_merge.h.
#include "field_merge.h"
#include "line_quality.h"

#include <algorithm>
#include <cmath>

namespace kp {

namespace {
// An adapter whose last field is this much older than the newest field of any is not waited for (s): five fields.
constexpr double kAlive = 0.1;
// At most so many moments wait (beyond them the oldest goes out as it is)
constexpr size_t kMostPending = 8;
}  // namespace

FieldMerge::FieldMerge(int sources, FrameSink sink)
    : _sink(std::move(sink)), _n(std::max(1, sources)), _last(_n, 0), _began(_n, 0), _shares(_n, 0), _w(_n, 0),
      _taken(_n, 0), _wq(_n, 0) {}

bool FieldMerge::ready(const Pending &p) const {
  // Every adapter still giving fields has given its field of this moment, or gone past it (one that skipped it)
  double newest = 0;
  for (double t : _last) newest = std::max(newest, t);
  for (int s = 0; s < _n; s++)
    if (p.parts[s].rows == 0 && _last[s] > 0 && newest - _last[s] < kAlive && _last[s] < p.t - kMatch) return false;
  return true;
}

// The moment t's entry; null: none
FieldMerge::Pending *FieldMerge::find(double t) {
  auto it = std::find_if(_pending.begin(), _pending.end(), [&](const Pending &p) { return std::fabs(p.t - t) < kMatch; });
  return it == _pending.end() ? nullptr : &*it;
}

// The moment t's entry, or a new one in time order
FieldMerge::Pending &FieldMerge::moment(double t, double t_last, int width, int height) {
  if (Pending *p = find(t)) return *p;
  Pending p;  // (an entry used before, its storage kept: no new pages a field)
  if (!_spare.empty()) {
    p = std::move(_spare.back());
    _spare.pop_back();
  }
  p.t = t;
  p.t_last = t_last;
  p.width = width;
  p.height = height;
  p.out = 0;
  p.parts.resize(_n);
  for (Part &x : p.parts) x.rows = 0;
  return *_pending.insert(std::find_if(_pending.begin(), _pending.end(), [&](const Pending &o) { return o.t > t; }),
                          std::move(p));
}

void FieldMerge::field(int source, const Frame &f, std::span<const float> q, float weight) {
  if (source < 0 || source >= _n || !f.finished() || f.times.t_first <= 0) return;
  const double t = f.times.t_first;
  _last[source] = std::max(_last[source], t);
  if (t > _sent + kMatch) {  // (else its moment has gone out: too late for it)
    Pending &p = moment(t, f.times.t_last, f.width, f.height);
    Part &part = p.parts[source];
    if (part.rows == 0 && f.width == p.width && f.height == p.height) {
      part.weight = weight;
      part.px.resize(static_cast<size_t>(f.width) * f.height * 4);
      f.copy_rows(part.px.data(), 0, f.height);
      part.q.assign(f.height, 1e4f);
      std::copy_n(q.begin(), std::min<size_t>(q.size(), f.height), part.q.begin());
      part.rows = f.height;
      part.t0 = t, part.t1 = f.times.t_last;
    }
  }
  flush();
}

void FieldMerge::strip(int source, const Frame &f, std::span<const float> q, float weight) {
  if (source < 0 || source >= _n || f.y1 <= f.y0 || f.y1 > f.height || f.times.t_first <= 0) return;
  if (!_strips)  // (the first strip: times none() gave before it are not rows; whoever is searching is not waited for)
    _strips = true, std::fill(_last.begin(), _last.end(), 0.0);
  const double t_last = f.times.t_last > 0 ? f.times.t_last : f.times.t_first;
  _last[source] = std::max(_last[source], t_last);
  // Its moment's entry: a field's first strip finds or makes it (not for a moment gone out, nor one before a moment
  // part gone out: rows go out in order), and the rest of the field's strips go to it. A field not in hand (too late,
  // or a picture of another size) is not waited for.
  Pending *p = nullptr;
  if (f.y0 == 0) {
    const double t = f.times.t_first;
    _began[source] = 0;
    p = find(t);
    if (!p && t > _sent + kMatch && (_pending.empty() || _pending.front().out == 0 || t > _pending.front().t))
      p = &moment(t, t_last, f.width, f.height);
    if (p && (f.width != p->width || f.height != p->height || p->parts[source].rows != 0)) p = nullptr;
    if (p) _began[source] = t;
  } else if (_began[source] > 0) {
    p = find(_began[source]);
  }
  if (p && p->parts[source].rows == f.y0 && f.width == p->width && f.height == p->height) {
    Part &part = p->parts[source];
    if (f.y0 == 0) {
      part.weight = weight;
      part.px.resize(static_cast<size_t>(f.width) * f.height * 4);
      part.q.assign(f.height, 1e4f);
      part.t0 = f.times.t_first;
    }
    f.copy_rows(part.px.data(), f.y0, f.y1);
    for (int r = f.y0; r < f.y1 && r < static_cast<int>(q.size()); r++) part.q[r] = q[r];
    part.rows = f.y1;
    part.t1 = t_last;
    p->t_last = std::max(p->t_last, t_last);
  }
  flush_strips();
}

void FieldMerge::none(int source, double t) {
  if (source < 0 || source >= _n) return;
  if (_strips) {
    if (_began[source] == 0) return;  // (not waited for already: called every bank by an adapter on another job)
    _began[source] = 0;               // (no field in hand: not waited for until its next one begins)
  } else {
    _last[source] = std::max(_last[source], t);
  }
  _strips ? flush_strips() : flush();
}

void FieldMerge::leave(int source) {
  if (source < 0 || source >= _n) return;
  _last[source] = 0;
  _began[source] = 0;
  _strips ? flush_strips() : flush();
}

// The front moment has gone out whole: its storage to use again
void FieldMerge::done() {
  _sent = _pending.front().t;
  _spare.push_back(std::move(_pending.front()));
  _pending.erase(_pending.begin());
}

void FieldMerge::flush() {
  // Out in time order, each moment once no adapter that gives fields is still to give its field of it
  while (!_pending.empty() && (ready(_pending.front()) || _pending.size() > kMostPending)) {
    emit(_pending.front(), 0, _pending.front().height);
    done();
  }
}

void FieldMerge::flush_strips() {
  // The front moment's rows out as far as every adapter keeping up has given them: one giving this moment (or one
  // before it) whose newest row is within kStripLag of the newest of any
  double newest = 0;
  for (double t : _last) newest = std::max(newest, t);
  while (!_pending.empty()) {
    Pending &p = _pending.front();
    int y = p.height;
    if (_pending.size() <= kMostPending)
      for (int s = 0; s < _n; s++)
        if (_began[s] > 0 && _began[s] < p.t + kMatch && newest - _last[s] < kStripLag) y = std::min(y, p.parts[s].rows);
    if (y > p.out) emit(p, p.out, y);
    if (p.out < p.height) break;
    done();
  }
}

// When row r of moment p was captured, by an adapter that gave it (its rows drawn at an even pace)
double FieldMerge::row_time(const Pending &p, int r) const {
  for (const Part &x : p.parts)
    if (x.rows > r) return x.t0 + (x.t1 - x.t0) * r / std::max(1, x.rows - 1);
  return p.t;
}

// Rows [lo, hi) of moment p merged into _out (and _rowq, and each adapter's share into _taken) from the adapters that
// have them, and to the sink: the frame with those lines new (the lines below: the merged picture before's)
void FieldMerge::emit(Pending &p, int lo, int hi) {
  const int w = p.width, h = p.height;
  const size_t stride = static_cast<size_t>(w) * 4;
  if (_out.size() != stride * h) _out.assign(stride * h, 0);  // (another size: rows no adapter gives are black)
  _rowq.resize(h, LineQuality::kNone);
  _acc.resize(stride);
  if (lo == 0) std::fill(_taken.begin(), _taken.end(), 0.f);
  for (int r = lo; r < hi; r++) {
    // The row's weights, 0 for an adapter without it
    int best = -1;
    float sum = 0;
    for (int s = 0; s < _n; s++) {
      const Part &pt = p.parts[s];
      _w[s] = 0;
      if (r >= pt.rows) continue;
      const float nq = std::max(pt.q[r], kFloor);
      _w[s] = pt.weight / (nq * nq);
      sum += _w[s];
      if (best < 0 || _w[s] > _w[best]) best = s;
    }
    if (best < 0) {  // (strips, none keeping up has it: the picture before's row stays)
      _rowq[r] = LineQuality::kNone;
      continue;
    }
    float q = 0;
    bool known = false;
    for (int s = 0; s < _n; s++)
      if (_w[s] > 0) {
        q += _w[s] / sum * (_w[s] / sum) * p.parts[s].q[r];
        known |= p.parts[s].q[r] < LineQuality::kNone;
      }
    _rowq[r] = known ? q : LineQuality::kNone;
    uint8_t *o = _out.data() + r * stride;
    if (_w[best] >= sum * 0.999f) {
      std::copy_n(p.parts[best].px.data() + r * stride, stride, o);
    } else {
      // Weighted mean of the adapters with a part (RGB is a fixed matrix of Y, U and V: the mean of either is the
      // same picture), in 16-bit fixed point: weights in 256ths summing to exactly 256 (the rounding's left over to
      // the cleanest), so that 256 * 255 + 128 fits
      int left = 256;
      for (int s = 0; s < _n; s++) {
        _wq[s] = static_cast<uint16_t>(std::lround(256.f * _w[s] / sum));
        left -= _wq[s];
      }
      _wq[best] = static_cast<uint16_t>(_wq[best] + left);
      uint16_t *acc = _acc.data();
      std::fill_n(acc, stride, uint16_t{128});
      for (int s = 0; s < _n; s++) {
        const uint16_t k = _wq[s];
        if (k == 0) continue;
        const uint8_t *px = p.parts[s].px.data() + r * stride;
        for (size_t i = 0; i < stride; i++) acc[i] = static_cast<uint16_t>(acc[i] + k * px[i]);
      }
      for (size_t i = 0; i < stride; i++) o[i] = static_cast<uint8_t>(acc[i] >> 8);
    }
    for (int s = 0; s < _n; s++) _taken[s] += _w[s] / sum / static_cast<float>(h);
  }
  p.out = hi;
  if (hi >= h) std::copy(_taken.begin(), _taken.end(), _shares.begin());
  _sink(Frame{_out.data(), w, h, lo, hi,
              LineTimes{lo == 0 ? p.t : row_time(p, lo), hi >= h ? p.t_last : row_time(p, hi - 1)}});
}

}  // namespace kp
