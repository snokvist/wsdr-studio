// fpvDROID decoder: fields into frames. See deinterlace.h.
#include "deinterlace.h"

#include <algorithm>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <utility>

#if defined(__aarch64__)
#include <arm_neon.h>
#elif defined(__SSE2__)
#include <emmintrin.h>
#endif

namespace kp {

namespace {

// Sixteen bytes at a time, which is four pixels, by the compilers' own vector type (as vec.h's floats).
typedef uint8_t v16b __attribute__((vector_size(16)));
typedef uint32_t v4u __attribute__((vector_size(16)));
typedef uint16_t v16w __attribute__((vector_size(32)));
typedef uint64_t v2q __attribute__((vector_size(16)));

inline v16b load16(const uint8_t *p) {
  v16b v;
  std::memcpy(&v, p, sizeof v);
  return v;
}
inline void store16(uint8_t *p, v16b v) { std::memcpy(p, &v, sizeof v); }
inline v16b all16(uint8_t x) { return v16b{} + x; }
// per byte (a + b + 1) / 2. (Written in 16 bits and narrowed, clang makes it its one instruction for it, and g++ for a
// PC a dozen; as (a | b) - ((a ^ b) >> 1) in bytes the phone's makes four.)
inline v16b mean(v16b a, v16b b) {
#if defined(__SSE2__)
  return reinterpret_cast<v16b>(_mm_avg_epu8(reinterpret_cast<__m128i>(a), reinterpret_cast<__m128i>(b)));
#else
  return __builtin_convertvector((__builtin_convertvector(a, v16w) + __builtin_convertvector(b, v16w) + 1) >> 1, v16b);
#endif
}
// ... and these are one instruction each too, or two or three without one for it
inline v16b least(v16b a, v16b b) { return a < b ? a : b; }
inline v16b most(v16b a, v16b b) { return a < b ? b : a; }
inline v16b less(v16b a, v16b b) { return most(a, b) - b; }                  // a - b, or 0
inline v16b more(v16b a, v16b b) { return a + least(b, ~a); }                // a + b, or 255
inline v16b apart(v16b a, v16b b) { return most(a, b) - least(a, b); }
inline bool none(v16b a) {
  const v2q h = reinterpret_cast<v2q>(a);
  return (h[0] | h[1]) == 0;
}

// A row of n bytes is wanted soon.
inline void fetch(const uint8_t *row, int n) {
  for (int i = 0; i < n; i += 64) __builtin_prefetch(row + i, 0, 2);
}

// RGBX pixels' brightness, (R + 2 G + B) / 4 (rounded down and up by turns), of a row of W
void brightness(const uint8_t *px, uint8_t *out, int W) {
  int x = 0;
#if defined(__aarch64__)
  for (; x + 16 <= W; x += 16) {
    const uint8x16x4_t p = vld4q_u8(px + x * 4);
    vst1q_u8(out + x, vrhaddq_u8(vhaddq_u8(p.val[0], p.val[2]), p.val[1]));
  }
#endif
  for (; x < W; x++) {
    // (the pixel as one word, its bytes R, G, B, X from the low end: byte by byte the compilers take one pixel a pass)
    uint32_t v;
    std::memcpy(&v, px + x * 4, 4);
    out[x] = static_cast<uint8_t>(((((v & 0xff) + ((v >> 16) & 0xff)) >> 1) + ((v >> 8) & 0xff) + 1) >> 1);
  }
}

// Four of the pixels made up between the rows p and q (both from the first of the four on): each the mean of p's pixel
// `d` bytes on and q's as far back, kept between the two straight above and below it. d: each pixel's in all four of its
// bytes, one of -8, -4, 0, 4 and 8 (which are two pixels either side that are read of the rows).
inline v16b along(const uint8_t *p, const uint8_t *q, v16b d) {
  const v16b p0 = load16(p), q0 = load16(q);
#if defined(__aarch64__)
  constexpr v16b kHere = {8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22, 23};
  const auto at = [](const uint8_t *row, v16b i) {
    return reinterpret_cast<v16b>(vqtbl2q_u8(vld1q_u8_x2(row - 8), reinterpret_cast<uint8x16_t>(i)));
  };
  const v16b r = mean(at(p, kHere + d), at(q, kHere - d));
#else
  // (the four directions as 32-bit numbers, a pixel wide)
  v16b r = mean(p0, q0);
  for (const int k : {-8, -4, 4, 8}) {
    const v16b is = reinterpret_cast<v16b>(reinterpret_cast<v4u>(d) == static_cast<uint8_t>(k) * 0x01010101u);
    r = (mean(load16(p + k), load16(q - k)) & is) | (r & ~is);
  }
#endif
  return least(most(r, least(p0, q0)), most(p0, q0));
}
// The entries I to I + 3 of v, each four times over: for a pixel's bytes
template <int I> inline v16b four_times(v16b v) {
  return __builtin_shufflevector(v, v, I, I, I, I, I + 1, I + 1, I + 1, I + 1, I + 2, I + 2, I + 2, I + 2, I + 3, I + 3,
                                 I + 3, I + 3);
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

// Row r of a field has come: its brightness, and how far it is from the row's when it was last drawn.
void Deinterlacer::see(Seen &s, int r, const uint8_t *row, bool drawn, int W) {
  const size_t at = static_cast<size_t>(r) * W;
  uint8_t *bright = s.bright.data() + at, *moved = s.moved.data() + at, *was = _was.data();
  uint8_t *off = _off.data() + 1;  // (an entry more at either end)
  std::copy_n(bright, W, was);
  brightness(row, bright, W);
  if (drawn && s.drawn[r]) {
    for (int x = 0; x < W; x++)
      off[x] = static_cast<uint8_t>(std::max(bright[x], was[x]) - std::min(bright[x], was[x]));
    off[-1] = off[0], off[W] = off[W - 1];
    for (int x = 0; x < W; x++) moved[x] = std::max(off[x], std::max(off[x - 1], off[x + 1]));
  } else {
    std::fill_n(moved, W, uint8_t{255});
  }
  s.drawn[r] = drawn;
}

void Deinterlacer::smooth(const uint8_t *f, const uint8_t *drawn, bool upper, int W, int A, uint8_t *out, int y0,
                          int y1) {
  const size_t rowb = static_cast<size_t>(W) * 4, size = static_cast<size_t>(W) * A;
  y0 = std::max(y0, 0);
  y1 = std::min(y1, 2 * A);
  if (y0 >= y1) return;
  const int own = upper ? 0 : 1;  // the parity of the frame lines that are the field's own rows
  for (int y = y0 + ((y0 & 1) != own); y < y1; y += 2)
    if (drawn[y >> 1]) std::memcpy(out + y * rowb, f + (y >> 1) * rowb, rowb);
  // row r: the field's, or where it was not drawn the frame's own line there
  const auto row = [&](int r) { return drawn[r] ? f + r * rowb : out + (2 * r + own) * rowb; };
  for (Seen &s : _seen)
    if (s.bright.size() != size) s.bright.assign(size, 0), s.moved.assign(size, 255), s.drawn.assign(A, 0);
  _was.resize(W);
  _off.resize(static_cast<size_t>(W) + 2);
  const auto of = [W, A](const std::vector<uint8_t> &v, int r) {
    return v.data() + static_cast<size_t>(std::clamp(r, 0, A - 1)) * W;
  };
  // (What was kept a field or two ago is long out of a small core's caches, so each row of it is fetched while the one
  // before is worked on. MEASURED, LG G7, a Cortex-A55: decode() 1350 -> 1262 ms a second of signal; a big core has it in
  // time by itself.)
  Seen &mine = _seen[upper], &other = _seen[!upper];
  if (y0 == 0) _rows = 0;
  for (const int rows = std::min(A, (upper ? y1 / 2 : (y1 - 1) / 2) + 1); _rows < rows; _rows++) {
    fetch(of(mine.bright, _rows + 1), W), fetch(of(mine.moved, _rows + 1), W);
    see(mine, _rows, row(_rows), drawn[_rows], W);
  }
  for (int line = y0 + ((y0 & 1) == own); line < y1; line += 2) {
    // the frame line between field rows rp (above it) and rq (below it); at the frame's edge, one row twice
    const int r = line >> 1;
    const int rp = upper ? r : std::max(r - 1, 0), rq = upper ? std::min(r + 1, A - 1) : r;
    if (!drawn[rp] && !drawn[rq]) continue;
    const uint8_t *p = row(rp), *q = row(rq), *lp = of(mine.bright, rp), *lq = of(mine.bright, rq);
    const uint8_t *mp = of(mine.moved, rp), *mq = of(mine.moved, rq), *mc = of(other.moved, r);
    // the picture before's own line here, the other field's row r, and that field's rows above and below it
    const uint8_t *lc = of(other.bright, r), *lu = of(other.bright, r - 1), *ld = of(other.bright, r + 1);
    fetch(of(other.bright, r + 2), W), fetch(of(other.moved, r + 1), W);
    uint8_t *dst = out + line * rowb;
    // Sixteen pixels, from x on (two pixels either side of them are read)
    const auto sixteen = [&](int x) __attribute__((always_inline)) {
      const v16b a = load16(lp + x), b = load16(lq + x), c = load16(lc + x), u = load16(lu + x), d = load16(ld + x);
      // How far from the picture before's the brightness may be: as far as the three rows have moved, or twice as far as
      // the other field's stands out from the two of this one, where its own neighbours do so too (every second line
      // brighter: the comb's teeth of a thing that was there for one field). MEASURED on 90 pictures a second of a race,
      // each taken for a field, an OSD's text over them, rms off the picture in levels, scene and text: from one field
      // alone 4.4 and 43, so 3.5 and 10; under noise of 4 levels, 6 in the colour, 8.6 and 44, 8.3 and 14.
      const v16b over = least(least(less(c, a), less(c, b)), most(less(u, a), less(d, b)));
      const v16b under = least(least(less(a, c), less(b, c)), most(less(a, u), less(b, d)));
      const v16b teeth = most(over, under), moved = most(most(load16(mp + x), load16(mq + x)), load16(mc + x));
      const v16b reach = most(moved, more(teeth, teeth));
      // ... and so what is put on the brightness y of the pixels as they are made from this field, or taken off it
      const auto draw = [&](v16b y, auto made) __attribute__((always_inline)) {
        const v16b up = less(less(c, reach), y), down = less(y, more(c, reach));
        constexpr v16b kX = {0, 0, 0, 255, 0, 0, 0, 255, 0, 0, 0, 255, 0, 0, 0, 255};
        const auto four = [&]<int I>() __attribute__((always_inline)) {
          const size_t at = static_cast<size_t>(x + I) * 4;
          const v16b px = made.template operator()<I>(p + at, q + at);
          store16(dst + at, less(more(px, four_times<I>(up)), four_times<I>(down)) | kX);
        };
        four.template operator()<0>();
        four.template operator()<4>();
        four.template operator()<8>();
        four.template operator()<12>();
      };
      // The direction (p at x + i against q at x - i) with the lowest cost, straight down preferred; ties go to the
      // first of -2, -1, 0, 1, 2. Every other costs kOne at the least, so where the rows are nearer than that all
      // sixteen go straight down, as most of a clean picture does.
      constexpr uint8_t kOne = 8, kTwo = 10;
      const v16b down = apart(a, b);
      if (none(reinterpret_cast<v16b>(down >= kOne))) {
        draw(mean(a, b), []<int I>(const uint8_t *pp, const uint8_t *qq) { return mean(load16(pp), load16(qq)); });
        return;
      }
      v16b cost = all16(255), y = mean(a, b), way{};  // (way: in bytes, for along())
      const auto look = [&](int i, uint8_t more_for_it) {
        const v16b pi = load16(lp + x + i), qi = load16(lq + x - i), costs = more(apart(pi, qi), all16(more_for_it));
        const v16b nearer = reinterpret_cast<v16b>(costs < cost);
        way = nearer ? all16(static_cast<uint8_t>(4 * i)) : way;
        y = nearer ? mean(pi, qi) : y;
        cost = least(cost, costs);
      };
      look(-2, kTwo), look(-1, kOne), look(0, 0), look(1, kOne), look(2, kTwo);
      y = least(most(y, least(a, b)), most(a, b));
      draw(y, [=]<int I>(const uint8_t *pp, const uint8_t *qq) { return along(pp, qq, four_times<I>(way)); });
    };
    for (int x = 2; x < W - 2; x += 16) sixteen(std::min(x, W - 18));
    // (the two pixels at either end: straight down)
    for (const int x : {0, 1, W - 2, W - 1})
      for (int i = x * 4; i < x * 4 + 4; i++) dst[i] = static_cast<uint8_t>((p[i] + q[i] + 1) >> 1);
  }
}

FieldFrames::FieldFrames(int width, bool fields, FrameSink sink, PictureKeeper keep)
    : _w(width), _fields(fields), _sink(std::move(sink)), _keep(std::move(keep)), _spare(width) {}

void FieldFrames::set_std(const VideoStd &s) {
  _std = &s;
  const auto black = [&](int lines) {
    std::vector<uint8_t> px(static_cast<size_t>(_w) * lines * 4, 0);
    for (size_t i = 3; i < px.size(); i += 4) px[i] = 0xff;
    return px;
  };
  _a = _b = black(s.window.lines);
  _frame.before.reset();
  _frame.now = std::make_shared<std::vector<uint8_t>>(black(s.window.frame_lines()));
  _deint.forget();
  _row_t.assign(s.window.lines, 0);
  _drawn.assign(s.window.lines, 0);
  _part_y = 0;
}

void FieldFrames::restart() {
  _field = -1;
  _strips = false;
  _have_a = _have_b = false;
  _deint.forget();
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
  _beside = held || k < _std->window.lit_from || k >= _std->window.lit_to;
  if (_beside) return _spare.data();
  return reinterpret_cast<uint32_t *>((_field == 0 ? _a : _b).data()) + static_cast<size_t>(k) * _w;
}

void FieldFrames::drawn(int64_t k, double t, PictureOpts pic) {
  _row_t[k] = t;
  _drawn[k] = !_beside;
  if (_fields && k == _std->window.lit_to - 1) put_part(_std->window.frame_lines(), pic);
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
  if (pic.smooth_lines) {
    // (of the rows that are not black: the picture's first and last are its edges)
    const int top = _std->window.lit_from, rows = _std->window.lit_to - top;
    const size_t skip = static_cast<size_t>(_w) * top * 4;
    _deint.smooth(f + skip, _drawn.data() + top, upper, _w, rows, frame + 2 * skip, _part_y - 2 * top, y1 - 2 * top);
  } else {
    _deint.forget();
    double_lines(f, _drawn.data(), _w, A, frame, _part_y, y1);
  }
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
