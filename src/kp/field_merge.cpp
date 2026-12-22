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
    : _sink(std::move(sink)), _n(std::max(1, sources)), _last(_n, 0), _newest(_n, 0), _began(_n, 0), _shares(_n, 0),
      _w(_n, 0), _taken(_n, 0), _wq(_n, 0) {}

bool FieldMerge::ready(const Pending &p) const {
  // Every adapter still giving fields has given its field of this moment, or gone past it (one that skipped it)
  double newest = 0;
  for (double t : _last) newest = std::max(newest, t);
  for (int s = 0; s < _n; s++)
    if (!p.parts[s].have && _last[s] > 0 && newest - _last[s] < kAlive && _last[s] < p.t - kMatch) return false;
  return true;
}

// The moment t's entry, or a new one in time order
FieldMerge::Pending &FieldMerge::moment(double t, double t_last, int width, int height) {
  auto it = std::find_if(_pending.begin(), _pending.end(), [&](const Pending &p) { return std::fabs(p.t - t) < kMatch; });
  if (it != _pending.end()) return *it;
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
  for (Part &x : p.parts) x.have = false, x.rows = 0;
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
    if (!part.have && f.width == p.width && f.height == p.height) {
      part.have = true;
      part.weight = weight;
      part.px.resize(static_cast<size_t>(f.width) * f.height * 4);
      f.copy_rows(part.px.data(), 0, f.height);
      part.q.assign(f.height, 1e4f);
      std::copy_n(q.begin(), std::min<size_t>(q.size(), f.height), part.q.begin());
    }
  }
  flush();
}

void FieldMerge::strip(int source, const Frame &f, std::span<const float> q, float weight) {
  if (source < 0 || source >= _n || f.y1 <= f.y0 || f.y1 > f.height || f.times.t_first <= 0) return;
  _strips = true;
  if (f.y0 == 0) _began[source] = f.times.t_first;  // (a field's first strip: its moment)
  const double t = _began[source], t_last = f.times.t_last > 0 ? f.times.t_last : f.times.t_first;
  _last[source] = std::max(_last[source], f.times.t_first);
  _newest[source] = std::max(_newest[source], t_last);
  // Its moment's entry: made by a field's first strip; a later one of a moment not in hand (gone out, or its first
  // strip too late) is left out
  Pending *p = nullptr;
  if (t > _sent + kMatch) {
    if (f.y0 == 0) {
      p = &moment(t, t, f.width, f.height);
    } else {
      auto it = std::find_if(_pending.begin(), _pending.end(), [&](const Pending &o) { return std::fabs(o.t - t) < kMatch; });
      if (it != _pending.end()) p = &*it;
    }
  }
  if (p && f.width == p->width && f.height == p->height && p->parts[source].rows == f.y0) {
    Part &part = p->parts[source];
    if (!part.have) {
      part.have = true;
      part.weight = weight;
      part.px.resize(static_cast<size_t>(f.width) * f.height * 4);
      part.q.assign(f.height, 1e4f);
      part.t.assign(f.height, 0);
    }
    f.copy_rows(part.px.data(), f.y0, f.y1);
    for (int r = f.y0; r < f.y1 && r < static_cast<int>(q.size()); r++) part.q[r] = q[r];
    // (the rows' times: evenly from its first's to its last's, as the decoder draws them)
    const int n = f.y1 - f.y0;
    for (int r = f.y0; r < f.y1; r++)
      part.t[r] = f.times.t_first + (n > 1 ? (t_last - f.times.t_first) * (r - f.y0) / (n - 1) : 0);
    part.rows = f.y1;
    p->t_last = std::max(p->t_last, t_last);
  }
  flush_strips();
}

void FieldMerge::none(int source, double t) {
  if (source < 0 || source >= _n) return;
  _last[source] = std::max(_last[source], t);
  _newest[source] = std::max(_newest[source], t);
  _began[source] = std::max(_began[source], t + kMatch);  // (strips: past the moment t; its next field's first strip
                                                          // sets it again)
  _strips ? flush_strips() : flush();
}

void FieldMerge::leave(int source) {
  if (source < 0 || source >= _n) return;
  _last[source] = 0;
  _newest[source] = 0;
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
    emit(_pending.front());
    done();
  }
}

void FieldMerge::flush_strips() {
  // The front moment's rows out as far as every adapter keeping up has given them: alive (kAlive), within kStripLag
  // of the newest strip of any, and giving this moment (not one after it: it gave of this one all it will)
  double newest = 0, last = 0;
  for (int s = 0; s < _n; s++) newest = std::max(newest, _newest[s]), last = std::max(last, _last[s]);
  while (!_pending.empty()) {
    Pending &p = _pending.front();
    int y = p.height;
    if (_pending.size() <= kMostPending)
      for (int s = 0; s < _n; s++)
        if (_last[s] > 0 && last - _last[s] < kAlive && newest - _newest[s] < kStripLag && _began[s] > 0 &&
            _began[s] < p.t + kMatch)
          y = std::min(y, p.parts[s].have ? p.parts[s].rows : 0);
    if (y > p.out) {
      if (p.out == 0) std::fill(_taken.begin(), _taken.end(), 0.f);
      _out.resize(static_cast<size_t>(p.width) * p.height * 4);
      _rowq.resize(p.height, LineQuality::kNone);
      merge_rows(p, p.out, y);
      // (its times: of its first and last rows, as an adapter that gave them took them)
      LineTimes lt{p.t, p.t_last};
      for (const Part &x : p.parts)
        if (x.have && x.rows > p.out) {
          lt.t_first = x.t[p.out];
          break;
        }
      for (const Part &x : p.parts)
        if (x.have && x.rows >= y) {
          lt.t_last = x.t[y - 1];
          break;
        }
      const int y0 = p.out;
      p.out = y;
      if (y >= p.height) std::copy(_taken.begin(), _taken.end(), _shares.begin());
      _sink(Frame{_out.data(), p.width, p.height, y0, y, lt});
    }
    if (p.out < p.height) break;
    done();
  }
}

// Rows [lo, hi) of moment p into _out and _rowq, and each adapter's share of them into _taken, from the adapters that
// have them
void FieldMerge::merge_rows(const Pending &p, int lo, int hi) {
  const int h = p.height;
  const size_t stride = static_cast<size_t>(p.width) * 4;
  _acc.resize(stride);
  for (int r = lo; r < hi; r++) {
    // The row's weights, 0 for an adapter without it
    int best = -1;
    float sum = 0;
    for (int s = 0; s < _n; s++) {
      const Part &pt = p.parts[s];
      _w[s] = 0;
      if (!pt.have || (pt.rows > 0 && r >= pt.rows)) continue;
      const float nq = std::max(pt.q[r], kFloor);
      _w[s] = pt.weight / (nq * nq);
      sum += _w[s];
      if (best < 0 || _w[s] > _w[best]) best = s;
    }
    if (best < 0) {  // (strips: no adapter gave it; the picture before's row stays)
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
}

void FieldMerge::emit(const Pending &p) {
  const int w = p.width, h = p.height;
  _out.resize(static_cast<size_t>(w) * 4 * h);
  _rowq.resize(h);
  std::fill(_taken.begin(), _taken.end(), 0.f);
  merge_rows(p, 0, h);
  std::copy(_taken.begin(), _taken.end(), _shares.begin());
  _sink(Frame{_out.data(), w, h, 0, h, LineTimes{p.t, p.t_last}});
}

}  // namespace kp
