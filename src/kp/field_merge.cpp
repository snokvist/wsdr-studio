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
    : _sink(std::move(sink)), _n(std::max(1, sources)), _last(_n, 0), _shares(_n, 0), _w(_n, 0), _wq(_n, 0) {}

bool FieldMerge::ready(const Pending &p) const {
  // Every adapter still giving fields has given its field of this moment, or gone past it (one that skipped it)
  double newest = 0;
  for (double t : _last) newest = std::max(newest, t);
  for (int s = 0; s < _n; s++)
    if (!p.parts[s].have && _last[s] > 0 && newest - _last[s] < kAlive && _last[s] < p.t - kMatch) return false;
  return true;
}

void FieldMerge::field(int source, const Frame &f, std::span<const float> q, float weight) {
  if (source < 0 || source >= _n || !f.finished() || f.times.t_first <= 0) return;
  const double t = f.times.t_first;
  _last[source] = std::max(_last[source], t);
  if (t > _sent + kMatch) {  // (else its moment has gone out: too late for it)
    // Its moment's entry, or a new one in time order
    auto it = std::find_if(_pending.begin(), _pending.end(), [&](const Pending &p) { return std::fabs(p.t - t) < kMatch; });
    if (it == _pending.end()) {
      Pending p;  // (an entry used before, its storage kept: no new pages a field)
      if (!_spare.empty()) {
        p = std::move(_spare.back());
        _spare.pop_back();
      }
      p.t = t;
      p.t_last = f.times.t_last;
      p.width = f.width;
      p.height = f.height;
      p.parts.resize(_n);
      for (Part &x : p.parts) x.have = false;
      it = _pending.insert(std::find_if(_pending.begin(), _pending.end(), [&](const Pending &o) { return o.t > t; }),
                           std::move(p));
    }
    Part &part = it->parts[source];
    if (!part.have && f.width == it->width && f.height == it->height) {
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

void FieldMerge::none(int source, double t) {
  if (source < 0 || source >= _n) return;
  _last[source] = std::max(_last[source], t);
  flush();
}

void FieldMerge::leave(int source) {
  if (source < 0 || source >= _n) return;
  _last[source] = 0;
  flush();
}

void FieldMerge::flush() {
  // Out in time order, each moment once no adapter that gives fields is still to give its field of it
  while (!_pending.empty() && (ready(_pending.front()) || _pending.size() > kMostPending)) {
    emit(_pending.front());
    _sent = _pending.front().t;
    _spare.push_back(std::move(_pending.front()));
    _pending.erase(_pending.begin());
  }
}

void FieldMerge::emit(const Pending &p) {
  const int w = p.width, h = p.height;
  const size_t stride = static_cast<size_t>(w) * 4;
  _out.resize(stride * h);
  _acc.resize(stride);
  _rowq.resize(h);
  std::fill(_shares.begin(), _shares.end(), 0.f);
  for (int r = 0; r < h; r++) {
    // The row's weights, 0 for an adapter without this field
    int best = -1;
    float sum = 0;
    for (int s = 0; s < _n; s++) {
      const Part &pt = p.parts[s];
      _w[s] = 0;
      if (!pt.have) continue;
      const float nq = std::max(pt.q[r], kFloor);
      _w[s] = pt.weight / (nq * nq);
      sum += _w[s];
      if (best < 0 || _w[s] > _w[best]) best = s;
    }
    if (best < 0) return;  // (not reached: an entry has a part)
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
    for (int s = 0; s < _n; s++) _shares[s] += _w[s] / sum / static_cast<float>(h);
  }
  _sink(Frame{_out.data(), w, h, 0, h, LineTimes{p.t, p.t_last}});
}

}  // namespace kp
