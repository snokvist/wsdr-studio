#include "osd_draw.h"

#include <cstring>

namespace kp {

bool OsdPainter::set_font(const uint32_t *argb, int w, int h) {
  if (!argb || w < kGlyphsAcross * kGlyphW || h < (kGlyphs / kGlyphsAcross) * kGlyphH) return false;
  auto f = std::make_shared<Font>();
  f->px.resize(size_t(kGlyphs) * kGlyphH * kGlyphW);
  for (int g = 0; g < kGlyphs; g++)
    for (int y = 0; y < kGlyphH; y++)
      for (int x = 0; x < kGlyphW; x++) {
        const uint32_t p = argb[size_t(g / kGlyphsAcross * kGlyphH + y) * w + g % kGlyphsAcross * kGlyphW + x];
        const uint32_t rgb = p & 0xffffff;
        f->px[(size_t(g) * kGlyphH + y) * kGlyphW + x] =
            rgb == 0x7f7f7f || (p >> 24) == 0 ? 0 : 0xff000000u | (rgb & 0xff) << 16 | (rgb & 0xff00) | rgb >> 16;
      }
  std::lock_guard<std::mutex> l(_m);
  _font = std::move(f);
  _font_serial++;
  return true;
}

unsigned OsdPainter::font_serial() const {
  std::lock_guard<std::mutex> l(_m);
  return _font_serial;
}

std::pair<int, int> OsdPainter::row_lines(const hdz::Osd &osd, int r) {
  const int top = (osd.rows == 18 ? 40 : kScreenH / 2 - osd.rows * kGlyphH / 2) + r * kGlyphH;
  return {top, top + kGlyphH};
}

void OsdPainter::draw_row(const hdz::Osd &osd, int r, uint8_t *screen) const {
  static_assert(hdz::Osd::ROWS * kGlyphH <= kScreenH && hdz::Osd::COLS * kGlyphW <= kScreenW);
  std::shared_ptr<const Font> font;
  {
    std::lock_guard<std::mutex> l(_m);
    font = _font;
  }
  if (!font) return;
  constexpr size_t kLine = size_t(kScreenW) * 4;
  const int left = osd.cols == 50 ? 20 : kScreenW / 2 - osd.cols * kGlyphW / 2;
  uint8_t *at = screen + row_lines(osd, r).first * kLine + size_t(left) * 4;
  for (int c = 0; c < osd.cols; c++, at += kGlyphW * 4) {
    const int v = osd.cell[r][c] & (kGlyphs - 1);
    if (v == 0) continue;
    const uint32_t *glyph = &font->px[size_t(v) * kGlyphH * kGlyphW];
    for (int y = 0; y < kGlyphH; y++) std::memcpy(at + y * kLine, glyph + y * kGlyphW, kGlyphW * 4);
  }
}

std::shared_ptr<const PictureLayer> OsdLayer::update(const OsdPainter &painter, const hdz::Osd &osd) {
  const unsigned font = painter.font_serial();
  if (!font || osd.cols <= 0 || osd.rows <= 0) return nullptr;
  if (!_layer || font != _font || osd.cols != _drawn.cols || osd.rows != _drawn.rows) {
    // clear: every row that is not empty is still to draw
    _layer = std::make_shared<PictureLayer>(OsdPainter::kScreenW, OsdPainter::kScreenH);
    _font = font;
    _drawn = {};
    _drawn.cols = osd.cols, _drawn.rows = osd.rows;
  }
  for (int r = 0; r < osd.rows; r++) {
    if (!std::memcmp(osd.cell[r], _drawn.cell[r], sizeof osd.cell[r])) continue;
    const auto [lo, hi] = OsdPainter::row_lines(osd, r);
    // (a row not drawn, the layer's lines being taken just then, is drawn with the next frame)
    if (_layer->draw(lo, hi, [&](uint8_t *px, int, int) { painter.draw_row(osd, r, px); }))
      std::memcpy(_drawn.cell[r], osd.cell[r], sizeof osd.cell[r]);
  }
  return _layer;
}

}  // namespace kp
