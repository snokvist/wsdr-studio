// fpvDROID decoder: fields into frames. See deinterlace.h.
#include "deinterlace.h"

#include <algorithm>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <utility>

namespace kp {

namespace {

// Sixteen bytes at a time, which is four pixels, by the compilers' own vector type (as vec.h's floats).
typedef uint8_t v16b __attribute__((vector_size(16)));
typedef int32_t v4i __attribute__((vector_size(16)));
typedef int8_t v4c __attribute__((vector_size(4)));
typedef uint16_t v16w __attribute__((vector_size(32)));

inline v16b load16(const uint8_t *p) {
  v16b v;
  std::memcpy(&v, p, sizeof v);
  return v;
}
// per byte (a + b + 1) / 2. (Written in 16 bits and narrowed, the compilers make it their one instruction for it;
// as (a | b) - ((a ^ b) >> 1) in bytes the phone's makes four.)
inline v16b mean(v16b a, v16b b) {
  return __builtin_convertvector((__builtin_convertvector(a, v16w) + __builtin_convertvector(b, v16w) + 1) >> 1, v16b);
}

}  // namespace

void weave(const uint8_t *a, const uint8_t *b, int W, int A, uint8_t *frame) {
  const size_t rowb = static_cast<size_t>(W) * 4;
  for (int r = 0; r < A; r++) {
    std::memcpy(frame + (2 * r) * rowb, a + r * rowb, rowb);
    std::memcpy(frame + (2 * r + 1) * rowb, b + r * rowb, rowb);
  }
}

void double_lines(const uint8_t *f, const uint8_t *drawn, int W, int A, uint8_t *frame, int y0, int y1) {
  const size_t rowb = static_cast<size_t>(W) * 4;
  y0 = std::max(y0, 0);
  y1 = std::min(y1, 2 * A);
  for (int y = y0; y < y1; y++)
    if (drawn[y >> 1]) std::memcpy(frame + y * rowb, f + (y >> 1) * rowb, rowb);
}

void Deinterlacer::smooth(const uint8_t *f, const uint8_t *drawn, bool upper, int W, int A, uint8_t *out, int y0, int y1) {
  const size_t rowb = static_cast<size_t>(W) * 4;
  y0 = std::max(y0, 0);
  y1 = std::min(y1, 2 * A);
  if (y0 >= y1 || A <= 0) return;
  const int own = upper ? 0 : 1;  // the parity of the frame lines that are the field's own rows
  for (int y = y0 + ((y0 & 1) != own); y < y1; y += 2)
    if (drawn[y >> 1]) std::memcpy(out + y * rowb, f + (y >> 1) * rowb, rowb);
  // row r: the field's, or where it was not drawn the frame's own line there
  const auto row = [&](int r) { return drawn[r] ? f + r * rowb : out + (2 * r + own) * rowb; };
  // the brightness of each row the lines read, once: the search below compares 5 pairs of them per pixel
  const int r_lo = std::max(0, (y0 >> 1) - 1), r_hi = std::min(A - 1, ((y1 - 1) >> 1) + 1);
  _lum.resize(static_cast<size_t>(W) * A);
  uint16_t *lum = _lum.data();
  for (int r = r_lo; r <= r_hi; r++) {
    const uint8_t *px = row(r);
    uint16_t *l = lum + static_cast<size_t>(r) * W;
    for (int x = 0; x < W; x++) {
      // (the pixel as one word, its bytes R, G, B, X from the low end: taken byte by byte, three of every four, the
      // loop is left a pixel a pass on arm64, 9 instructions a pixel where this is 2.4)
      uint32_t v;
      std::memcpy(&v, px + x * 4, 4);
      l[x] = static_cast<uint16_t>((v & 0xff) + 2 * ((v >> 8) & 0xff) + ((v >> 16) & 0xff));
    }
  }
  _dir.resize(W);
  for (int line = y0 + ((y0 & 1) == own); line < y1; line += 2) {
    // the frame line between field rows rp (above it) and rq (below it); at the frame's edge, one row twice
    const int r = line >> 1;
    const int rp = upper ? r : std::max(r - 1, 0), rq = upper ? std::min(r + 1, A - 1) : r;
    if (!drawn[rp] && !drawn[rq]) continue;
    const uint8_t *p = row(rp), *q = row(rq);
    const uint16_t *lp = _lum.data() + static_cast<size_t>(rp) * W, *lq = _lum.data() + static_cast<size_t>(rq) * W;
    uint8_t *dst = out + line * rowb;
    int8_t *best = _dir.data();
    // The direction d (p at x + d against q at x - d) with the lowest cost, straight down preferred; ties go
    // to the first of -2, -1, 0, 1, 2. Away from the row's ends all five exist: no branches, so it vectorises.
    const auto edge = [&](int x) {
      int b = 0, bc = 1 << 30;
      for (int d = std::max(-2, std::max(-x, x - (W - 1))), de = std::min(2, std::min(x, W - 1 - x)); d <= de; d++) {
        const int c = std::abs(lp[x + d] - lq[x - d]) + (d ? 24 + 8 * std::abs(d) : 0);
        if (c < bc) bc = c, b = d;
      }
      best[x] = static_cast<int8_t>(b);
    };
    for (int x = 0; x < std::min(2, W); x++) edge(x);
    for (int x = 2; x < W - 2; x++) {
      int bc = std::abs(lp[x - 2] - lq[x + 2]) + 40, b = -2;
      const int c1 = std::abs(lp[x - 1] - lq[x + 1]) + 32, c2 = std::abs(lp[x] - lq[x]);
      const int c3 = std::abs(lp[x + 1] - lq[x - 1]) + 32, c4 = std::abs(lp[x + 2] - lq[x - 2]) + 40;
      b = c1 < bc ? -1 : b, bc = std::min(bc, c1);
      b = c2 < bc ? 0 : b, bc = std::min(bc, c2);
      b = c3 < bc ? 1 : b, bc = std::min(bc, c3);
      b = c4 < bc ? 2 : b;
      best[x] = static_cast<int8_t>(b);
    }
    for (int x = std::max(2, W - 2); x < W; x++) edge(x);
    // The pixel at x: per byte the mean (a + b + 1) / 2 of p at x + d and q at x - d, d its direction. And kept
    // between the pixels straight above and below it, colour by colour: a direction that matched by chance (in
    // leaves, fine detail, noise) would otherwise bring in a value from across an edge, which smears texture and
    // makes fine detail jump from one field to the next; along a real edge the value is between them anyway.
    const auto one = [&](int x) {
      for (int i = x * 4; i < x * 4 + 4; i++) {
        const int d = best[x] * 4;
        const uint8_t m = static_cast<uint8_t>((p[i + d] + q[i - d] + 1) >> 1);
        dst[i] = std::min(std::max(m, std::min(p[i], q[i])), std::max(p[i], q[i]));
      }
    };
    // ... four pixels at once, x to x + 3 (it reads two pixels either side of them in both rows): the means for all
    // five directions, of which each pixel takes its own. (The four directions as 32-bit numbers, a pixel wide:
    // picked by masks of bytes, the phone's compiler widens the means and the picking to 16 bits instead.)
    const auto four = [&](int x) __attribute__((always_inline)) {
      const uint8_t *pp = p + x * 4, *qq = q + x * 4;
      const v16b p0 = load16(pp), q0 = load16(qq);
      v4c b4;
      std::memcpy(&b4, best + x, sizeof b4);
      const v4i b = __builtin_convertvector(b4, v4i);
      v16b r = mean(p0, q0);
      for (int d = -2; d <= 2; d += d == -1 ? 2 : 1) {
        const v16b is = reinterpret_cast<v16b>(b == d);  // (a pixel's four bytes all ones or none)
        r = (mean(load16(pp + d * 4), load16(qq - d * 4)) & is) | (r & ~is);
      }
      const v16b lo = p0 < q0 ? p0 : q0, hi = p0 < q0 ? q0 : p0;
      r = r < lo ? lo : r;
      r = hi < r ? hi : r;
      std::memcpy(dst + x * 4, &r, sizeof r);
    };
    // Sixteen pixels a pass. Where all sixteen go straight down, as most of a clean picture does (6 to 9 groups in
    // 10; of a noisy one's hardly any), they are the means of the pixels above and below them, which lie between
    // those by themselves. (Pixel by pixel, each fetched from where its direction says, the blend and the clamp
    // were 17 instructions a pixel on arm64; this is 1.3 straight down and 9.5 otherwise.)
    int x = 0;
    for (; x < std::min(2, W); x++) one(x);
    for (; x + 16 + 2 <= W; x += 16) {
      uint64_t d0, d1;
      std::memcpy(&d0, best + x, 8);
      std::memcpy(&d1, best + x + 8, 8);
      if ((d0 | d1) == 0) {
        for (int i = x * 4; i < x * 4 + 64; i += 16) {
          const v16b r = mean(load16(p + i), load16(q + i));
          std::memcpy(dst + i, &r, sizeof r);
        }
      } else {
        for (int i = x; i < x + 16; i += 4) four(i);
      }
    }
    for (; x + 4 + 2 <= W; x += 4) four(x);
    for (; x < W; x++) one(x);
  }
}

FieldFrames::FieldFrames(int width, bool fields, FrameSink sink, PictureKeeper keep)
    : _w(width), _fields(fields), _sink(std::move(sink)), _keep(std::move(keep)), _spare(width) {}

void FieldFrames::set_std(const VideoStd &s) {
  _std = &s;
  _a.assign(static_cast<size_t>(_w) * s.window.lines * 4, 0);
  _b = _a;
  _frame.before.reset();
  _frame.now = std::make_shared<std::vector<uint8_t>>(static_cast<size_t>(_w) * s.window.frame_lines() * 4, 0);
  _row_t.assign(s.window.lines, 0);
  _drawn.assign(s.window.lines, 0);
  _part_y = 0;
}

void FieldFrames::restart() {
  _field = -1;
  _strips = false;
  _have_a = _have_b = false;
}

void FieldFrames::begin(int field, PictureOpts pic) {
  const int H = _std->window.frame_lines();
  if (_field == 0) _have_a = true;
  if (_field == 1) _have_b = true;
  if (_fields && _field >= 0) put_part(H, pic);
  if (!_fields && _have_a && _have_b) {
    weave(_a.data(), _b.data(), _w, _std->window.lines, _frame.now->data());
    emit(0, H, {});
    _have_a = _have_b = false;
  }
  _field = field;
  if (field == 0) _have_b = false;  // a frame is A then B
  _strips = _fields && pic.strips;
  _part_y = 0;
  std::fill(_row_t.begin(), _row_t.end(), 0);
  std::fill(_drawn.begin(), _drawn.end(), 0);
}

uint32_t *FieldFrames::row(int64_t k, bool held) {
  _held = held;
  if (held) return _spare.data();
  return reinterpret_cast<uint32_t *>((_field == 0 ? _a : _b).data()) + static_cast<size_t>(k) * _w;
}

void FieldFrames::drawn(int64_t k, double t, PictureOpts pic) {
  _row_t[k] = t;
  _drawn[k] = !_held;
  if (!_strips) return;
  const int y1 = static_cast<int>(pic.smooth_lines && _field == 1 ? 2 * k + 1 : 2 * k + 2);
  if (y1 - _part_y >= 2 * kStripRows) put_part(y1, pic);
}

// Frame lines [_part_y, y1) of the field in hand into the frame, interpolated (smooth lines) or each of the field's
// lines twice, over the picture before, and the frame to the sink with those lines new.
void FieldFrames::put_part(int y1, PictureOpts pic) {
  const int A = _std->window.lines;
  y1 = std::min(y1, _std->window.frame_lines());
  if (y1 <= _part_y) return;
  const bool upper = _field == 1;
  const uint8_t *f = (upper ? _b : _a).data();
  uint8_t *frame = _frame.now->data();
  for (int y = _part_y; y < y1; y++)
    if (!_drawn[y >> 1]) _frame.keep(y, y + 1, static_cast<size_t>(_w) * 4);
  if (pic.smooth_lines) _deint.smooth(f, _drawn.data(), upper, _w, A, frame, _part_y, y1);
  else double_lines(f, _drawn.data(), _w, A, frame, _part_y, y1);
  const int y0 = _part_y;
  _part_y = y1;
  emit(y0, y1, times_of(y0, y1));
}

// When the field rows in frame lines [y0, y1) were taken (LineTimes: of the first and the last of them drawn)
LineTimes FieldFrames::times_of(int y0, int y1) const {
  LineTimes t;
  const int r0 = std::max(y0 >> 1, 0), r1 = std::min((y1 - 1) >> 1, _std->window.lines - 1);
  for (int r = r0; r <= r1 && t.t_first <= 0; r++) t.t_first = _row_t[r];
  for (int r = r1; r >= r0 && t.t_last <= 0; r--) t.t_last = _row_t[r];
  return t;
}

// The frame to the sink, its lines [y0, y1) new; a finished picture then to the keeper
void FieldFrames::emit(int y0, int y1, const LineTimes &t) {
  const int H = _std->window.frame_lines();
  const bool done = y1 >= H;
  if (done) {
    _frames++;
    _frame.finished();
  }
  if (!_sink) return;
  const Frame f{_frame.now->data(), _w, H, y0, y1, t, _frame.rest()};
  _sink(f);
  if (done && _keep) _frame.offer(_keep, f);  // kept: the next picture's lines below come from it
}

}  // namespace kp
