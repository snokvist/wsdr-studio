// kepyur-hd native decoder: 40 MS/s IQ of an HDZero VTX -> its frames (960 x 720 at 60 fps; 720 x 536 at 90: mode.h).
#pragma once
#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>
#include <vector>

#include "blocks.h"
#include "frontend.h"
#include "mode.h"

namespace hdz {

// Samples in, RGBX frames out. Single-threaded; nothing is allocated in push after the first. While unlocked nothing is
// delivered (the caller keeps showing its last frame).
struct DecoderOptions {  // outside Decoder: GCC rejects `= {}` of a nested struct with member initializers
  double offset_hz = 0;        // where the carrier sits in the input
  int antennas = 1;            // 2: push takes the second antenna's samples too (FrontEnd)
  Band band = Band::Wide;      // the band (FrontEnd): the narrow is 540p60's
  bool hide = false;           // blocks received badly are hidden (blocks.h Hide)
  double dc_corner_hz = 0;     // the adapter's DC filter, undone (resample.h kDcCornerHz); 0: left in
};

class Decoder {
 public:
  using Options = DecoderOptions;
  // mode.w * mode.h * 4 bytes, valid during the call
  using FrameFn = std::function<void(const uint8_t *rgbx, const Mode &mode)>;
  explicit Decoder(Options o = {});
  Decoder(const Decoder &) = delete;  // the front end's callback points at this object: hold it by pointer
  Decoder &operator=(const Decoder &) = delete;
  void push(const int16_t *iq, size_t pairs, const FrameFn &on_frame, const int16_t *iq_b = nullptr);
  Status status() const { return fe_.status(); }
  void set_strips(int rows) { fe_.set_strips(rows); }  // on_frame then with every strip drawn into the picture
  // `pairs` samples were lost here: placeholders stand in for them (FrontEnd::push_lost)
  void lost(size_t pairs, const FrameFn &on_frame);
  const Osd &osd() const { return fe_.osd(); }  // the data link's state (same thread as push)
  Profile profile() const;  // seconds per stage so far

 private:
  FrontEnd fe_;
  std::vector<uint8_t> rgbx_;
  std::optional<HideState> hidden_;  // Options::hide: blocks.h Hide's memory, of the picture in rgbx_
  const FrameFn *on_frame_ = nullptr;
  FrontEnd::FrameFn on_cells_;
  Profile prof_;  // blocks and colour
};

}  // namespace hdz
