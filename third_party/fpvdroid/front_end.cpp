// fpvDROID front end: its two halves made (video.h), and decode()'s; demod()'s is in demod.cpp.
#include <cassert>
#include <cmath>
#include <utility>

#include "analog_decoder.h"
#include "carrier_track.h"
#include "channel_filter.h"
#include "half.h"
#include "half_demod.h"
#include "log.h"
#include "video.h"

namespace kp {

FrontEnd::FrontEnd(double fs_in, double shift_hz, FrameSink sink, const DecoderOpts &o, const PictureOpts &p,
                   PictureKeeper keep)
    : _fs_in(fs_in), _fs_out(fs_in >= 40e6 ? fs_in / 2 : fs_in), _decimate(fs_in >= 40e6), _picture(p) {
  for (int i = 0; i < kHb; i++) {
    const int k = i - kHb / 2;
    const double w = 0.5 - 0.5 * std::cos(2 * M_PI * (i + 0.5) / kHb);
    _h[i] = k == 0 ? 0.5f : static_cast<float>(std::sin(M_PI * k / 2) / (M_PI * k) * w);
  }
  const bool in16 = o.half_floats && half::cpu_has_fp16();  // (DecoderOpts::half_floats)
  if (_decimate) {  // (a chunk's outputs, the halfband's reach or the channel filter's room, a pass's overrun)
    for (auto *v : {&_er, &_ei, &_cr, &_ci, &_yr, &_yi}) v->assign(kTab / 2 + 2 * kHb + 4 * kHbGroups, 0.f);
  } else {
    _wr.assign(kHb + kTab, 0.f);
    _wi.assign(kHb + kTab, 0.f);
  }
  _dec = AnalogDecoder::make(_fs_out, std::move(sink), std::move(keep), o, _picture);
  // (the filter goes by the hold's measure of the sync's noise: without the hold there is none)
  if (o.channel_filter && o.hold) {
    _chan = std::make_unique<ChannelFilter>(_fs_out, fs_in, shift_hz, o.channel_filter_in, in16);
    _track = std::make_unique<CarrierTrack>(_fs_out, in16);
    static_assert(kTab <= CarrierTrack::kMost && kPast >= CarrierTrack::kKept);
    for (auto *v : {&_past_r, &_past_q}) *v = WithHistory<float, kPast>(kTab);
  }
#if defined(__aarch64__)
  if (in16 && _decimate) _half_demod = std::make_unique<HalfDemod>(_h, _chan.get(), _track.get());
#endif
  _half = _half_demod || (_chan && in16);
  KP_LOGI("video: the %s in %s floats",
          !_half         ? "front end"
          : !_half_demod ? "front end's channel filter"
          : _chan        ? "front end's mixer, halfband, channel filter and discriminator"
                         : "front end's mixer, halfband and discriminator",
          _half ? "16-bit" : "32-bit");
  set_shift(shift_hz);
}

FrontEnd::~FrontEnd() = default;

DecoderStats FrontEnd::stats() const {
  DecoderStats s = _dec->stats();
  if (_chan) {
    s.filter_mhz = _chan->width();
    s.filter_centre = _chan->in_use().centre;
    s.filter_changes = _chan->changes();
  }
  return s;
}

void FrontEnd::decode(const Demodulated &b) {
  assert(b.noisy.empty() || b.noisy.size() * Demodulated::kMark >= b.d.size());
  if (!torn_by(b.cut)) _dec->lost(b.cut.lost);
  size_t at = 0;  // decoded up to here
  const auto decode_to = [&](size_t to) {
    if (to <= at) return;
    // (the filter demod() has in use now: this block's, or with the two halves on two threads that of a block
    // a moment after it, which matters to a few lines' colour when the filter changes)
    if (_chan) _dec->filtered_by(_chan->in_use());
    _dec->push_block(b, at, to);
    if (_chan) _chan->steer(_dec->sync(), static_cast<double>(to - at) / _fs_out);
    _period.store(static_cast<float>(_dec->period()), std::memory_order_relaxed);
    at = to;
  };
  // (While it acquires, the decoder has no grid to run on over a stretch and would join over it: taken as it comes,
  // what fills it keeps the stream's timing, which the acquisition goes by. With a bank in 37 holed, joined over
  // the holes a weak signal took a quarter of a second longer to acquire: kp_replay --holes on ant-155036.)
  const auto lose = [&](Demodulated::Stretch s) {
    const size_t from = std::max(s.from, at), to = std::min(s.to, b.d.size());  // (within d, after the one before)
    if (from >= to) return;
    decode_to(from);
    if (!_dec->has_grid()) return;  // (decoded with what comes after it)
    _dec->lost(to - from);
    at = to;
  };
  lose({0, std::exchange(_lost_ahead, 0)});
  for (const Demodulated::Stretch &s : b.holes) {
    lose(s);
    if (s.to > b.d.size()) _lost_ahead = s.to - b.d.size();
  }
  decode_to(b.d.size());
}

// At 40 MS/s output j's halfband window is the input's 2j - 22 to 2j (from where the stream's first window began, 0 or
// 1): a sample reaches from its own half place to kHb / 2 outputs after it. The channel filter's window is the
// kHistory outputs before each and the output itself, the discriminator's the one before, and what follows a weak
// signal's carrier between the two has a reach of its own (CarrierTrack::kReach).
Demodulated::Stretch FrontEnd::reached(size_t from, size_t to) const {
  const size_t k = _decimate ? 2 : 1;
  return {from / k, (to + k - 1) / k + (_decimate ? kHb / 2 : 0) + (_chan ? ChannelFilter::kHistory : 0) + 1 +
                        (_track ? CarrierTrack::kReach : 0)};
}

void FrontEnd::feed(const cf *xs, size_t n) {
  demod(xs, n, _fed);
  decode(_fed);
}

}  // namespace kp
