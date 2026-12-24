// fpvDROID video decoder, as the front end has it (front_end.cpp): the discriminator's output in, frames out. The one
// there is, Decoder, is in video.cpp.
#pragma once
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <memory>

#include "channel_filter.h"
#include "demodulated.h"
#include "video.h"

namespace kp {

class AnalogDecoder {
public:
  // picture: the switches, which whoever owns the decoder may change at any time (FrontEnd::set_picture).
  static std::unique_ptr<AnalogDecoder> make(FrameSink sink, PictureKeeper keep, const DecoderOpts &o,
                                             const std::atomic<PictureOpts> &picture);
  virtual ~AnalogDecoder() = default;
  // Samples [from, to) of a block of discriminator output (Demodulated::d), kDecoderFs of them a second.
  virtual void push_block(const Demodulated &b, size_t from, size_t to) = 0;
  // cnt samples of the stream were lost before the next ones.
  virtual void lost(uint64_t cnt) = 0;
  // The stream was started again before the next ones, or more was lost than the grid runs on over (StreamCut::torn).
  virtual void restarted() = 0;
  // There is a line grid to run on over samples lost (lost()): not while acquiring.
  virtual bool has_grid() const = 0;
  virtual SignalLines signal_lines() const = 0;
  // The sync as the front end's channel filter steers by it (channel_filter.h).
  virtual ChannelFilter::Sync sync() const = 0;
  // ... and that filter as the samples about to come went through it (FrontEnd::decode, ahead of each block): what
  // it took of the colour is given back, unless that is switched off (DecoderOpts::filter_colour).
  virtual void filtered_by(ChannelFilter::Shape f) = 0;
  virtual DecoderStats stats() const = 0;
};

}  // namespace kp
