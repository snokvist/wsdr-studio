// SPDX-License-Identifier: GPL-2.0-only
#include "video.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <map>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <utility>

#include "../third_party/fpvdroid/combine.h"
#include "../third_party/fpvdroid/video.h"
#include "kp/field_merge.h"
#include "kp/line_quality.h"
#include "protocol.h"

namespace studio {

using json = nlohmann::json;

// One field of the line-doubled RGBX picture (its even lines) as Y and 4:2:0 U, V: BT.601 full range, in
// 8-bit fixed point (Y's weights sum to 256: no clamp needed).
std::vector<uint8_t> encode_video(const kp::Frame &f, uint32_t seq, double t, float lock, bool colour, std::span<const float> q) {
  const bool pal = f.height == kp::kPal.window.frame_lines(); // (576 lines; NTSC 484)
  const int w = f.width & ~1, h = (f.height / 2) & ~1;
  const size_t ny = static_cast<size_t>(w) * h, nc = ny / 4;
  std::vector<uint8_t> b(kVideoHeader + ny + 2 * nc + h);
  put_le<uint32_t>(b, 0, kVideoMagic);
  put_le<uint16_t>(b, 4, 2);
  // (6: the view slot and 8: the watch, the Tap writes them)
  put_le<uint8_t>(b, 7, static_cast<uint8_t>((colour ? 1 : 0) | (pal ? 2 : 0)));
  put_le<uint16_t>(b, 12, static_cast<uint16_t>(w));
  put_le<uint16_t>(b, 14, static_cast<uint16_t>(h));
  put_le<double>(b, 16, t);
  put_le<float>(b, 24, lock);
  put_le<uint32_t>(b, 28, seq);
  uint8_t *Y = b.data() + kVideoHeader, *U = Y + ny, *V = U + nc, *Q = V + nc;
  for (int r = 0; r < h; r++) { // (the frame row the field row is drawn from, as below)
    const size_t k = 2 * static_cast<size_t>(std::max(r, 1));
    const float x = k < q.size() ? q[k] : kp::LineQuality::kNone;
    Q[r] = x < kp::LineQuality::kNone && x == x ? static_cast<uint8_t>(std::clamp(std::lround(-40 * std::log10(std::max(x, 1e-7f))), 1L, 255L)) : 0;
  }
  const size_t stride = static_cast<size_t>(f.width) * 4;
  // Field line 0 is line 1 again: one of the two fields begins a line early, its first one still blanking (black), so
  // the picture's top edge shook by a line from field to field (docs/FPV.md (7))
  for (int r = 0; r < h; r++) {
    const uint8_t *p = f.data + 2 * std::max(r, 1) * stride; // field line r (0: 1)
    uint8_t *y = Y + static_cast<size_t>(r) * w;
    for (int x = 0; x < w; x++, p += 4)
      y[x] = static_cast<uint8_t>((77 * p[0] + 150 * p[1] + 29 * p[2] + 128) >> 8);
  }
  if (!colour) {
    std::memset(U, 128, 2 * nc);
    return b;
  }
  const auto c8 = [](int v) { return static_cast<uint8_t>(std::clamp(128 + ((v + 512) >> 10), 0, 255)); };
  for (int r = 0; r < h; r += 2) {
    const uint8_t *l0 = f.data + 2 * std::max(r, 1) * stride, *l1 = f.data + 2 * (r + 1) * stride; // field lines r (0: 1), r + 1
    for (int x = 0; x < w; x += 2) {
      int su = 0, sv = 0; // 256 x the sum of four pixels' Cb, Cr
      for (const uint8_t *p : {l0 + x * 4, l0 + x * 4 + 4, l1 + x * 4, l1 + x * 4 + 4}) {
        su += -43 * p[0] - 85 * p[1] + 128 * p[2];
        sv += 128 * p[0] - 107 * p[1] - 21 * p[2];
      }
      const size_t c = static_cast<size_t>(r / 2) * (w / 2) + x / 2;
      U[c] = c8(su);
      V[c] = c8(sv);
    }
  }
  return b;
}

bool decode_video(const uint8_t *p, size_t n, DecodedVideo &o) {
  if (n < kVideoHeader || get_le<uint32_t>(p, 0) != kVideoMagic || get_le<uint16_t>(p, 4) != 2)
    return false;
  o.slot = get_le<uint8_t>(p, 6);
  const uint8_t fl = get_le<uint8_t>(p, 7);
  o.colour = fl & 1;
  o.pal = fl & 2;
  o.watch = get_le<uint32_t>(p, 8);
  o.seq = get_le<uint32_t>(p, 28);
  o.width = get_le<uint16_t>(p, 12);
  o.height = get_le<uint16_t>(p, 14);
  o.t = get_le<double>(p, 16);
  o.lock = get_le<float>(p, 24);
  const size_t ny = static_cast<size_t>(o.width) * o.height;
  if (n != kVideoHeader + ny + ny / 2 + o.height)
    return false;
  o.y = p + kVideoHeader;
  o.u = o.y + ny;
  o.v = o.u + ny / 4;
  o.q = o.v + ny / 4;
  return true;
}

namespace {
// Several adapters' decoders on one transmitter, one picture of them (kp::FieldMerge): the taps whose params carry the
// same "merge" key. The one with "lead" sends the merged fields as its own; the others send none. Each decoder's
// fields go in on its own thread, under the group's lock, and the merged one goes out on the thread that completed
// it, through the lead's sink (under the lock too: the lead leaves only under it).
class MergeGroup {
public:
  static constexpr int kMost = 8; // decoders a group (an adapter's next decoder takes the place its last one left)

  static std::shared_ptr<MergeGroup> join(const std::string &key) {
    static std::mutex m;
    static std::map<std::string, std::weak_ptr<MergeGroup>> groups;
    std::lock_guard<std::mutex> l(m);
    std::erase_if(groups, [](const auto &g) { return g.second.expired(); });
    auto &w = groups[key];
    auto g = w.lock();
    if (!g)
      w = g = std::make_shared<MergeGroup>();
    return g;
  }

  MergeGroup() : _merge(kMost, [this](const kp::Frame &f) { out(f); }) {}

  // A place for a decoder (-1: all taken: it goes on alone); lead: its sink sends the merged fields
  int enter(const BinarySink *lead) {
    std::lock_guard<std::mutex> l(_m);
    for (int i = 0; i < kMost; i++)
      if (!_used[i]) {
        _used[i] = true;
        if (lead)
          _lead = lead;
        return i;
      }
    return -1;
  }
  void leave(int i, const BinarySink *lead) {
    std::lock_guard<std::mutex> l(_m);
    _used[i] = false;
    _merge.leave(i);
    if (lead && _lead == lead)
      _lead = nullptr;
  }
  // A finished field of place i, its rows' noise q, and whether its decoder found the colour; lock: the lead's
  // decoder's, for the merged field
  void field(int i, const kp::Frame &f, std::span<const float> q, bool colour, const float *lock = nullptr) {
    std::lock_guard<std::mutex> l(_m);
    if (lock)
      _lock = *lock;
    _colour[i] = colour;
    // A decoder that has lost the colour while another has it weighs a hundredth (its rows are grey and would pale
    // the colour), but still wins where the other's row is lost
    bool other = false;
    for (int j = 0; j < kMost; j++)
      other |= j != i && _used[j] && _colour[j];
    _merge.field(i, f, q, !colour && other ? 0.01f : 1.f);
  }
  // Place i has no field of the moment t (its decoder lost the signal)
  void none(int i, double t) {
    std::lock_guard<std::mutex> l(_m);
    _merge.none(i, t);
  }
  // Place i's share of the last merged field, and how many places gave to it (0: none merged yet)
  std::pair<double, int> share(int i) {
    std::lock_guard<std::mutex> l(_m);
    const auto sh = _merge.shares();
    return {sh[i], static_cast<int>(std::count_if(sh.begin(), sh.end(), [](float x) { return x > 0; }))};
  }

private:
  void out(const kp::Frame &f) {
    if (!_lead)
      return;
    // in colour when an adapter that gave to it decoded the colour (one that did not gave its rows in grey)
    const auto sh = _merge.shares();
    bool colour = false;
    for (int i = 0; i < kMost; i++)
      colour |= _colour[i] && sh[i] > 0;
    (*_lead)(encode_video(f, _seq++, now_s(), _lock, colour, _merge.rows()));
  }

  std::mutex _m;
  kp::FieldMerge _merge; // (its sink: out(), under _m)
  const BinarySink *_lead = nullptr;
  bool _used[kMost] = {};
  uint32_t _seq = 0;
  float _lock = 0;
  bool _colour[kMost] = {}; // each place's last field's
};

// fpvDROID's Combiner over the two antennas, then its FrontEnd: DC block, mixer to the carrier, halfband to 20 MS/s (from 40), FM discriminator,
// sync and colour decoder; each field goes to the page as it is finished.
class VideoDecoder : public TapDecoder {
public:
  // comb: the tap's, kept from one decoder to the next: the adapter's time offset between its antennas, once measured,
  // holds for the next picture, which may have too little in it to measure one
  // params: "merge" (a key: the taps with the same one merge their pictures, MergeGroup), "lead" (this one sends
  // the merged picture) and "comb" (the comb filter, on unless false)
  VideoDecoder(double fs, double shift_hz, const json &params, const BinarySink &out, std::shared_ptr<kp::Combiner> comb)
      : _out(out), _fs(fs), _t0(now_s()), _comb(std::move(comb)),
        // (with the comb filter a PAL line is drawn two lines later)
        _lq(fs, kp::LineQuality::kLag + (params.value("comb", true) ? 2 * kp::LineQuality::kLine : 0)),
        // The comb filter and smooth lines: docs/FPV.md (6, 7). Held torn lines: a line torn by interference keeps
        // the picture before (fpvDROID's default too).
        _fe(fs, shift_hz, [this](const kp::Frame &f) { field(f); }, kp::DecoderOpts{},
            kp::PictureOpts{.comb = params.value("comb", true), .smooth_lines = true, .hold_torn = true}) {
    _comb->new_adapter(); // (maybe: the tap's Combiner outlives an adapter)
    // (the carrier within the stream: outside it the antennas' weights come out NaN)
    _comb->reset(kp::Combiner::Stream{fs, std::clamp(shift_hz, -fs / 2, fs / 2)});
    if (params.contains("merge")) {
      _lead = params.value("lead", false);
      _group = MergeGroup::join(params["merge"].get<std::string>());
      _place = _group->enter(_lead ? &_out : nullptr);
      if (_place < 0)
        _group.reset();
    }
  }
  ~VideoDecoder() override {
    if (_group)
      _group->leave(_place, _lead ? &_out : nullptr);
  }

  void feed(const std::complex<float> *x, size_t n, const std::complex<float> *b, double t) override {
    _both = b != nullptr;
    if (b) {
      _iq.assign(x, x + n); // (the samples are shared, read-only)
      _comb->process(_iq.data(), b, n);
      x = _iq.data();
    }
    // The capture time of the block's last sample, for the fields' LineTimes (by which pictures are merged)
    const double t_end = t > 0 ? t + static_cast<double>(n) / _fs : 0;
    _lq.feed(x, n, t_end); // (for the merge's weights, and each row's quality in the picture)
    _fe.demod(x, n, _d, std::exchange(_cut, {}));
    _d.t_end = t_end;
    _fe.decode(_d);
    if (_group && t_end > 0 && _fe.stats().acquiring) // (searching gives no fields: the others are not to wait for it, the lead's either)
      _group->none(_place, t_end);
  }

  // The decoder runs its line grid on over a short hole, and the lines it cuts into keep the picture before.
  void lost(uint64_t n) override {
    _lq.lost();
    _comb->cut();
    _cut.lost += _fe.outputs(n); // (over a long hole it joins the stream: FrontEnd::torn_by)
  }

  json stats() const override {
    const kp::DecoderStats s = _fe.stats();
    const double now = now_s();
    json j = {{"state", s.acquiring ? "searching" : "locked"},
              {"std", s.acquiring ? "" : s.std_name},
              {"colour", !s.acquiring && s.colour},
              {"lock", s.acquiring ? 0.0 : s.lock_recent},
              {"held", !s.acquiring && s.holding},
              {"coasted", s.fields_coasted},
              {"fields", now > _t0 ? (_fields - _fields_at) / (now - _t0) : 0.0}};
    if (!s.acquiring && s.sync_snr > 0) // the sync's depth over the noise on its tip and porch (fpvDROID's sync_noise.h), dB
      j["sync_snr"] = 20 * std::log10(s.sync_snr);
    if (_both) {
      const kp::Combiner::Stats c = _comb->take_stats();
      j["antennas"] = {{"a", c.snr_a_db}, {"b", c.snr_b_db}};
    }
    if (_group) { // its share of the last merged field, and of how many adapters that was
      const auto [share, of] = _group->share(_place);
      if (of > 0)
        j["merge"] = {{"share", share}, {"of", of}};
    }
    _fields_at = _fields;
    _t0 = now;
    return j;
  }

private:
  void field(const kp::Frame &f) {
    // Whole fields only: with the decoder's low-latency strips (PictureOpts::strips, not asked for here) a field
    // would come in parts, the lines below the newest part still the field before's.
    if (!f.finished())
      return;
    const kp::DecoderStats s = _fe.stats();
    _fields++;
    // Merged: a locked decoder's fields with their capture times go to the group (the lead's always: alone it
    // passes them through); without times (a stream that has none) or a group, its own picture as it is
    _q.assign(f.height, kp::LineQuality::kNone); // (without capture times: not known)
    _lq.rows(f, _q);
    if (_group && f.times.t_first > 0 && (_lead || !s.acquiring)) {
      _group->field(_place, f, _q, s.colour, _lead ? &s.lock_recent : nullptr);
    } else if (!_group || _lead) {
      _out(encode_video(f, _seq++, now_s(), s.lock_recent, s.colour, _q));
    }
  }

  BinarySink _out;
  double _fs;
  uint32_t _seq = 0;
  uint64_t _fields = 0;
  mutable uint64_t _fields_at = 0;
  mutable double _t0;
  bool _both = false; // the samples come from two antennas
  std::vector<std::complex<float>> _iq;
  kp::Demodulated _d;    // the discriminator's output
  kp::StreamCut _cut;    // samples lost before the next block
  std::vector<float> _q; // the rows' noise of a field
  std::shared_ptr<kp::Combiner> _comb;
  kp::LineQuality _lq;
  std::shared_ptr<MergeGroup> _group; // merged with other adapters' decoders (null: alone)
  int _place = -1;
  bool _lead = false;
  kp::FrontEnd _fe; // (last: its sink uses the members above)
};
} // namespace

TapKind video_tap() {
  TapKind k;
  k.name = "video";
  k.rate_ok = continuous_rate;
  k.margin_hz = 4e6; // the sync tip (~4 MHz below the mean) must be inside the span
  k.make = [comb = std::make_shared<kp::Combiner>()](double fs, double shift, const json &p, const BinarySink &out) -> std::unique_ptr<TapDecoder> {
    return std::make_unique<VideoDecoder>(fs, shift, p, out, comb);
  };
  k.check = [](const json &p) {
    if (p.contains("merge") && !p["merge"].is_string())
      throw std::invalid_argument("merge: a string");
    if (p.contains("lead") && !p["lead"].is_boolean())
      throw std::invalid_argument("lead: true or false");
    if (p.contains("comb") && !p["comb"].is_boolean())
      throw std::invalid_argument("comb: true or false");
  };
  return k;
}

} // namespace studio
