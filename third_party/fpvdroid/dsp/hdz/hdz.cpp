#include "hdz.h"

#include "blocks.h"

namespace hdz {

Decoder::Decoder(Options o)
    : fe_(o.offset_hz, o.antennas, o.band, o.dc_corner_hz),
      rgbx_(size_t(MAX_W) * MAX_H * 4),
      hidden_(o.hide ? std::optional<HideState>(std::in_place) : std::nullopt),
      on_cells_([this](const uint8_t *cells, size_t n, const Mode &mode, int from, int to) {  // (set_strips: some rows)
        const Hide hide = hidden_ ? hidden_->from(mode, from, to) : Hide{};
        decode_rows(mode, cells, n, rgbx_.data() + size_t(8 * from) * mode.w * 4, 0, to - from, &prof_,
                    hidden_ ? &hide : nullptr);
        (*on_frame_)(rgbx_.data(), mode);
      }) {
  fe_.set_doubt(o.hide);
}

void Decoder::push(const int16_t *iq, size_t pairs, const FrameFn &on_frame, const int16_t *iq_b) {
  on_frame_ = &on_frame;
  fe_.push(iq, pairs, on_cells_, iq_b);
}

void Decoder::lost(size_t pairs, const FrameFn &on_frame) {
  on_frame_ = &on_frame;
  fe_.push_lost(pairs, on_cells_);
}

Profile Decoder::profile() const {
  Profile p = fe_.profile();
  p.blocks = prof_.blocks, p.colour = prof_.colour;
  return p;
}

}  // namespace hdz
