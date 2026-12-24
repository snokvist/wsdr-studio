// fpvDROID front end: its two halves (video.h): demod()'s is a Demodulator (demodulator.h), decode()'s is here.
#include <algorithm>
#include <cassert>
#include <stdexcept>
#include <utility>

#include "analog_decoder.h"
#include "channel_filter.h"
#include "demodulator.h"
#include "unfold.h"
#include "video.h"

namespace kp {

FrontEnd::FrontEnd(double fs_in, double shift_hz, FrameSink sink, const DecoderOpts &o, const PictureOpts &p,
                   PictureKeeper keep)
    : _shift(shift_hz), _picture(p) {
  if (!takes(fs_in)) throw std::invalid_argument("FrontEnd: takes 40, 20 or 5 MS/s: resample another stream to 20");
  if (!(o.full_scale >= 1 && o.full_scale <= 32768))
    throw std::invalid_argument("FrontEnd: takes samples of 1 to 32768 at full scale");
  _dec = AnalogDecoder::make(std::move(sink), std::move(keep), o, _picture);
  // (the filter goes by the hold's measure of the sync's noise: without the hold there is none. Nor is there for a
  // folded stream)
  if (o.channel_filter && o.hold && fs_in != Unfolder::kFs)
    _chan = std::make_unique<ChannelFilter>(kDecoderFs, fs_in, shift_hz, o.channel_filter_in);
  _demod = Demodulator::make(fs_in, shift_hz, o.full_scale, o.half_floats, _chan.get());
}

FrontEnd::~FrontEnd() = default;

bool FrontEnd::takes(double fs_in) {
  static_assert(Unfolder::kFs * Unfolder::kUp == kDecoderFs);
  return fs_in == 2 * kDecoderFs || fs_in == kDecoderFs || fs_in == Unfolder::kFs;
}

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
  if (b.cut.torn()) _dec->restarted();
  else _dec->lost(b.cut.lost);
  size_t at = 0;  // decoded up to here
  const auto decode_to = [&](size_t to) {
    if (to <= at) return;
    // (the filter demod() has in use now: this block's, or with the two halves on two threads that of a block
    // a moment after it, which matters to a few lines' colour when the filter changes)
    if (_chan) _dec->filtered_by(_chan->in_use());
    _dec->push_block(b, at, to);
    if (_chan) _chan->steer(_dec->sync(), static_cast<double>(to - at) / kDecoderFs);
    _lines.store(_dec->signal_lines(), std::memory_order_relaxed);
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
  lose(std::exchange(_lost_ahead, {}));
  for (const Demodulated::Stretch &s : b.holes) {
    lose(s);
    const size_t end = b.d.size();  // (an output that is late may have all of the stretch in the next block)
    if (s.to > end) _lost_ahead = {std::max(s.from, end) - end, s.to - end};
  }
  decode_to(b.d.size());
}

// The lines a weak signal's carrier is to be followed by (without a period: it is not, or there is no lock).
SignalLines FrontEnd::follow() const {
  return _picture.load(std::memory_order_relaxed).follow_carrier ? _lines.load(std::memory_order_relaxed) : SignalLines{};
}

void FrontEnd::demod(const cf *x, size_t n, Demodulated &out, const StreamCut &cut) {
  _demod->demod({x, n}, out, cut, follow());
}

void FrontEnd::demod(const IqBlock &x, Demodulated &out, const StreamCut &cut) { _demod->demod(x, out, cut, follow()); }

bool FrontEnd::takes_halves() const { return _demod->takes_halves(); }

size_t FrontEnd::outputs(size_t n) const { return _demod->outputs(n); }

Demodulated::Stretch FrontEnd::reached(size_t from, size_t to) const { return _demod->reached(from, to); }

double FrontEnd::late_s() const { return _demod->late_s(); }

void FrontEnd::feed(const cf *x, size_t n) {
  demod(x, n, _fed);
  decode(_fed);
}

}  // namespace kp
