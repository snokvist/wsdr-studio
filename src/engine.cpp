// SPDX-License-Identifier: GPL-2.0-only
#include "engine.h"

#include "step_hold.h"
#include "video.h"
#include "usbmode.h"
#include "signals.h"
#include "stream88xx.h"
#include "elrs.h"
#include "wifi.h"

#include <set>

#include <optional>
#include <sys/statvfs.h>

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>

#include "logger.h"
#include "mt_chip.h"
#include "protocol.h"

namespace studio {

namespace {
using clk = std::chrono::steady_clock;

const char *open_kind(wsdr::OpenError::Kind k) {
  switch (k) {
  case wsdr::OpenError::NotFound: return "not_found";
  case wsdr::OpenError::Permission: return "permission";
  case wsdr::OpenError::Busy: return "busy";
  default: return "other";
  }
}

struct CmdError : std::runtime_error {
  std::string kind;
  CmdError(std::string k, const std::string &m) : std::runtime_error(m), kind(std::move(k)) {}
};

constexpr char kTxMayBeOn[] = "The card failed and MAY STILL BE TRANSMITTING. Switch SDR mode off now: sudo tools/sdr-down.sh in mt-wifi-sdr.";
constexpr char kNo160[] = "160 MHz needs a newer mt-wifi-sdr module on this PC";

// Validated field access for client JSON: wrong types and out-of-range values are request errors.
int integer(const json &c, const char *k, int lo, int hi) {
  const json &v = c.at(k);
  if (!v.is_number_integer() || v.get<int64_t>() < lo || v.get<int64_t>() > hi)
    throw CmdError("bad_request", std::string(k) + " must be an integer in [" + std::to_string(lo) + ", " +
                                      std::to_string(hi) + "]");
  return static_cast<int>(v.get<int64_t>());
}
double num(const json &c, const char *k, double lo, double hi) {
  const json &v = c.at(k);
  if (!v.is_number() || !std::isfinite(v.get<double>()) || v.get<double>() < lo || v.get<double>() > hi)
    throw CmdError("bad_request", std::string(k) + " must be a number in [" + std::to_string(lo) + ", " +
                                      std::to_string(hi) + "]");
  return v.get<double>();
}
bool flag(const json &c, const char *k) {
  if (!c.at(k).is_boolean())
    throw CmdError("bad_request", std::string(k) + " must be true or false");
  return c.at(k).get<bool>();
}
int paths_from(const json &c) {
  const json &v = c.at("paths");
  const std::string s = v.is_string() ? v.get<std::string>() : "";
  if (s == "a") return 1;
  if (s == "b") return 2;
  if (s == "ab") return 3;
  throw CmdError("bad_request", "paths must be \"a\", \"b\" or \"ab\"");
}
// The highest frequency a command may ask for: on a MediaTek card its highest centre (MT7922 6440 MHz, MT7921 5850)
double max_freq(uint16_t pid) { return wsdr::mt_pid(pid) ? wsdr::mt_chip(pid).bands.back().hi * 1e6 : 6.2e9; }
// What an adapter's front end receives (caps, devices)
json bands_json(bool five_only, uint16_t pid) {
  return five_only ? json::array({"5"}) : pid == wsdr::kPidMt7922 ? json::array({"2.4", "5", "6"}) : json::array({"2.4", "5"});
}
const char *paths_name(int p) { return p == 2 ? "b" : p == 3 ? "ab" : "a"; }
// The frequency must lie in the band the radio captures around the centre it tunes for it. Outside,
// e.g. 5.0 GHz (the radio sits at 5080 MHz) or 5182 MHz at 2.5 MS/s, the view would show another
// frequency under this one's name. hw: the radio's settings as the Receiver takes them (normalized():
// a rate the link does not carry is clamped first). Empty: in reach.
std::string reach_error(const wsdr::RxSettings &hw, const wsdr::RxCaps &caps) {
  using R = wsdr::Receiver;
  const bool cu = caps.cu, mt = wsdr::mt_pid(caps.pid);
  if (R::in_reach(hw, cu, mt))
    return {};
  char m[160];
  std::snprintf(m, sizeof m, "%.3f MHz is out of reach at this span: the radio would centre at %.0f MHz and capture "
                "+-%.2f MHz", hw.freq / 1e6, R::centre_for(hw, cu, mt) / 1e6, R::rate_of(hw.rate_sel) / 2e6);
  return m;
}
} // namespace

Engine::Engine(Callbacks cb, std::string record_dir, int slot, std::shared_ptr<Claims> claims)
    : _cb(std::move(cb)), _slot(slot), _claims(claims ? std::move(claims) : std::make_shared<Claims>()),
      _rec_dir(std::move(record_dir)) {
  static std::once_flag warm; // measured FFT plans for all sizes, once per process, off the DSP thread
  std::call_once(warm, [] { std::thread(Spectrum::warm_plans).detach(); });
  for (TapKind k : {video_tap()}) // (an audio receiver would join here)
    _taps.push_back(std::make_unique<Tap>(std::move(k), _slot, _cb.row, _cb.event));
  _cmd = std::thread([this] { cmd_loop(); });
  _dsp = std::thread([this] { dsp_loop(); });
  _wifi = std::thread([this] { wifi_loop(); });
  // free disk space every 2 s, on a thread of its own: a slow or hung file system must stall neither
  // the I/O thread (status) nor the DSP thread (the recording)
  _disk = std::thread([this] {
    std::unique_lock<std::mutex> l(_qm);
    while (!_quit) {
      l.unlock();
      const double free = disk_free();
      _disk_free = free;
      // A recording ends before the disk is full: below 1 GiB, or 10 s of data, the file is finalised
      // the normal way (complete metadata, the view says why), and the rest of the system keeps room.
      if (_recording && free >= 0) {
        const json r = rec_json(_rec.info()); // (the rate written so far, after a second; before it the format's bound)
        const double secs = r["seconds"].get<double>(), bps = secs > 1 ? r["bytes"].get<double>() / secs : _rec_bps.load();
        if (free < std::max(double(1) * 1024 * 1024 * 1024, 10 * bps) && !_rec_stop_requested.exchange(true))
          submit({{"cmd", "_rec_stop"}, {"reason", "the disk is nearly full"}, {"rec", _rec_id.load()}}, nullptr);
      }
      l.lock();
      _diskcv.wait_for(l, std::chrono::seconds(2), [&] { return _quit; });
    }
  });
}

Engine::~Engine() {
  {
    std::lock_guard<std::mutex> l(_qm);
    _quit = true;
  }
  _qcv.notify_all();
  _diskcv.notify_all();
  if (_cmd.joinable())
    _cmd.join();
  close_adapter("the app closed"); // stops the recorder and the stream; the DSP thread then idles
  if (_disk.joinable())
    _disk.join(); // (after the recording is saved: a slow file system may hold it)
  _dsp_quit = true;
  _ring.wake();
  if (_dsp.joinable())
    _dsp.join();
  {
    std::lock_guard<std::mutex> l(_wm);
    _wquit = true;
  }
  _wcv.notify_all();
  if (_wifi.joinable())
    _wifi.join();
}

void Engine::submit(json cmd, std::function<void(const json &)> reply, std::weak_ptr<void> from) {
  {
    std::lock_guard<std::mutex> l(_qm);
    _q.push_back({std::move(cmd), std::move(reply), std::move(from)});
  }
  _qcv.notify_one();
}

void Engine::poll() {
  const auto r = rx();
  if (!r)
    return;
  // Fatal only when the worker has ended (a retune error is retried and passes).
  const wsdr::RxStatus st = r->status();
  if (st.restarts > _seen_restarts) { // (the only record of why: the stream restarts by itself)
    std::fprintf(stderr, "wsdr-studiod: stream %d: stream fault %llu, restarted: %s\n", _slot, static_cast<unsigned long long>(st.restarts), st.last_fault.c_str());
    _seen_restarts = st.restarts;
  }
  if (st.reopens > _seen_reopens) {
    std::fprintf(stderr, "wsdr-studiod: stream %d: adapter re-opened after repeated stream faults (%llu so far)\n", _slot,
                 static_cast<unsigned long long>(st.reopens));
    _seen_reopens = st.reopens;
  }
  // (banks a run dropped instead of restarting: the host collected them too late; stale: sent before the
  // ADC had rewritten all of the bank)
  if (st.drops > _seen_drops) {
    std::fprintf(stderr, "wsdr-studiod: stream %d: %llu banks dropped, collected too late (%llu since open)\n", _slot,
                 static_cast<unsigned long long>(st.drops - _seen_drops), static_cast<unsigned long long>(st.drops));
    _seen_drops = st.drops;
  }
  if (st.stale > _seen_stale) {
    std::fprintf(stderr, "wsdr-studiod: stream %d: %llu stale banks (%llu since open)\n", _slot,
                 static_cast<unsigned long long>(st.stale - _seen_stale), static_cast<unsigned long long>(st.stale));
    _seen_stale = st.stale;
  }
  if (!st.running && (st.state == wsdr::RxState::Lost || st.state == wsdr::RxState::Error) &&
      !_lost_requested.exchange(true))
    submit({{"cmd", "_lost"}}, nullptr);
}

void Engine::note_failure(const std::string &msg) {
  std::lock_guard<std::mutex> l(_sm);
  if (_state == "closed")
    _error = msg;
}

void Engine::cmd_loop() {
  for (;;) {
    Cmd item;
    {
      std::unique_lock<std::mutex> l(_qm);
      _qcv.wait(l, [&] { return !_q.empty() || _quit; });
      if (_quit)
        return;
      item = std::move(_q.front());
      _q.pop_front();
    }
    const json &c = item.cmd;
    json r;
    try {
      const auto tuning = [this] {
        const auto x = rx();
        return x && x->is_open() ? std::make_pair(x->settings().freq, x->settings().rate_sel) : std::make_pair(0.0, -1);
      };
      const auto before = tuning();
      r = run(c, item.from);
      r["type"] = "ack";
      // The tuning a hub's planner gave this stream (MULTISTATION.md): the version of the last accepted
      // open / set / sweep / close that carries one. Without one (a local change) it is cleared by an
      // open, a close, a sweep, or a set that moves the tuning (not by a gain change).
      if (const std::string k = c["cmd"]; k == "open" || k == "set" || k == "sweep" || k == "close") {
        if (c.contains("assignment") && c["assignment"].is_number_integer())
          _assignment = c["assignment"].get<int>();
        else if (k != "set" || tuning() != before)
          _assignment = -1;
      }
    } catch (const CmdError &e) {
      r = {{"type", "error"}, {"kind", e.kind}, {"msg", e.what()}};
    } catch (const json::exception &e) {
      r = {{"type", "error"}, {"kind", "bad_request"}, {"msg", e.what()}};
    } catch (const std::exception &e) {
      r = {{"type", "error"}, {"kind", "other"}, {"msg", e.what()}};
    }
    if (c.contains("id"))
      r["id"] = c["id"];
    if (c.contains("cmd"))
      r["cmd"] = c["cmd"];
    if (item.reply)
      item.reply(r);
  }
}

json Engine::run(const json &c, const std::weak_ptr<void> &from) {
  if (!c.contains("cmd") || !c["cmd"].is_string())
    throw CmdError("bad_request", "missing cmd");
  const std::string cmd = c["cmd"].get<std::string>();
  if (_tx_on && (cmd == "set" || cmd == "sweep" || cmd == "record"))
    throw CmdError("busy", "transmitting: stop that first");
  if (cmd == "scan") {
    json d = devices_json(scan_devices());
    _cb.event(d);
    return {{"devices", d["devices"]}};
  }
  if (cmd == "open") {
    open_adapter(static_cast<uint16_t>(integer(c, "pid", 0, 65535)), c);
    return {};
  }
  if (cmd == "close") {
    close_adapter("the view was stopped");
    _cb.event(caps());
    return {};
  }
  if (cmd == "set") {
    const auto r = rx();
    if (!r || !r->is_open())
      throw CmdError("closed", "no adapter open");
    std::optional<bool> offset;
    const wsdr::RxSettings s = parse_set(c, offset);
    const bool was_offset = offset ? _offset_tuning.exchange(*offset) : _offset_tuning.load();
    const wsdr::RxSettings hw = hw_for(s);
    if (const std::string e = reach_error(r->normalized(hw), r->caps()); !e.empty()) {
      _offset_tuning = was_offset; // (a refused set changes nothing)
      throw CmdError("bad_request", e);
    }
    // the spans' captured rates (hw_fs) follow the offset switch, and the band it applies in
    double was_freq;
    {
      std::lock_guard<std::mutex> l(_sm);
      was_freq = _view.freq;
    }
    const bool cu = r->caps().cu;
    const bool caps_changed = was_offset != _offset_tuning.load() ||
                              offset_at(s, was_freq, cu, _offset_tuning) != offset_at(s, s.freq, cu, _offset_tuning);
    // a new tuning (not a gain change) ends a sweep: the view goes where it was told
    if (r->sweeping() && (c.contains("freq") || c.contains("rate_sel") || c.contains("wide") ||
                          c.contains("allow_gapped") || offset)) {
      r->sweep({}, 0);
      _cb.event({{"type", "sweep"}, {"active", false}});
    }
    r->set(hw);
    set_view(s, r->settings());
    _cb.event(settings());
    if (caps_changed)
      _cb.event(caps()); // the spans' captured rates (hw_fs) changed
    return {};
  }
  // {"centres": [Hz, ...], "dwell_ms", and any "set" field but freq}: step the radio through the
  // centres, dwell_ms each (gap_ms idle between steps, default 0), round and round; no centres (or an
  // empty list) stops it. Every step is a
  // stream run of its own: a "sweep_step" event names the step before the first row of its run, and
  // every row of that run carries its run byte. When a step ends, its held rows follow (step_hold.h).
  // "period_ms" (and "t0", s since the Unix epoch; default: the second after next) puts the steps on a
  // shared clock instead (wsdr::SweepGrid): slot n is step n mod centres, and dwell_ms is not used.
  // Adapters given the same t0 and period step together.
  if (cmd == "sweep") {
    const auto r = rx();
    if (!r || !r->is_open())
      throw CmdError("closed", "no adapter open");
    if (!c.contains("centres") || (c["centres"].is_array() && c["centres"].empty())) {
      r->sweep({}, 0);
      _cb.event({{"type", "sweep"}, {"active", false}});
      return {};
    }
    if (!c["centres"].is_array() || c["centres"].size() > kSweepMaxCentres)
      throw CmdError("bad_request", "centres must be a list of up to " + std::to_string(kSweepMaxCentres) + " frequencies");
    if (c.contains("freq"))
      throw CmdError("bad_request", "a sweep takes centres, not freq");
    std::vector<double> centres;
    for (const auto &f : c["centres"]) {
      if (!f.is_number())
        throw CmdError("bad_request", "centres must be numbers (Hz)");
      centres.push_back(f.get<double>());
    }
    const double dwell_ms = c.contains("dwell_ms") ? num(c, "dwell_ms", kSweepDwellMs[0], kSweepDwellMs[1]) : 150.0;
    // idle between steps. MEASURED (8812BU, 40 MS/s): on one host port (a known bad one) 5 RX-DMA stalls
    // in 5 min with no gap, 2 with 30 ms (0.17 % of runs); on a good port, with the receiver's FastRetune
    // steps, 1000 steps without a gap and no fault (wifi-sdr evidence/fast-retune/). 0 by default: a step
    // then costs ~21 ms without listening at 40 MS/s instead of ~51. A stall is recovered by a restart.
    const double gap_ms = c.contains("gap_ms") ? num(c, "gap_ms", 0, 1000) : 0.0;
    wsdr::SweepGrid grid;
    if (c.contains("period_ms")) {
      grid.period_s = num(c, "period_ms", gap_ms + 51, 60000) / 1e3;
      grid.t0_utc = c.contains("t0") ? num(c, "t0", 0, 1e11) : wsdr::SweepGrid::default_t0();
    } else if (c.contains("t0")) {
      throw CmdError("bad_request", "t0 needs period_ms");
    }
    json sc = c;
    std::optional<bool> offset;
    wsdr::RxSettings s;
    for (const double f : centres) { // (each passes set's checks: range, 5 GHz-only adapters, reach)
      sc["freq"] = f;
      s = parse_set(sc, offset);
      if (const std::string e = reach_error(r->normalized(s), r->caps()); !e.empty())
        throw CmdError("bad_request", e);
    }
    s.freq = centres[0];
    // the sweep tunes the radio itself: no offset tuning (offset_tuning:false in the command turns it off)
    if (offset && *offset)
      throw CmdError("bad_request", "a sweep does not combine with offset tuning");
    if (!offset) {
      const wsdr::RxSettings hw = hw_for(s);
      if (hw.freq != s.freq || hw.rate_sel != s.rate_sel)
        throw CmdError("bad_request", "a sweep does not combine with offset tuning (send offset_tuning:false, or use rate_sel 1)");
    }
    double was_freq;
    {
      std::lock_guard<std::mutex> l(_sm);
      was_freq = _view.freq;
    }
    const bool cu = r->caps().cu;
    const bool band_moved = offset_at(s, was_freq, cu, _offset_tuning) != offset_at(s, s.freq, cu, _offset_tuning);
    const bool caps_changed = (offset && _offset_tuning.exchange(false)) || band_moved;
    r->set(s);
    set_view(s, r->settings());
    r->sweep(centres, dwell_ms / 1e3, gap_ms / 1e3, grid);
    const wsdr::RxSettings applied = r->settings();
    _cb.event(settings());
    json ev = {{"type", "sweep"}, {"active", true}, {"centres", centres}, {"dwell_ms", dwell_ms}, {"gap_ms", gap_ms},
               {"rate_sel", applied.rate_sel}, {"fs", wsdr::Receiver::rate_of(applied.rate_sel)}};
    if (grid.period_s > 0) {
      ev["t0"] = grid.t0_utc;
      ev["period_ms"] = grid.period_s * 1e3;
    }
    _cb.event(ev);
    if (caps_changed)
      _cb.event(caps());
    return {};
  }
  if (cmd == "tap") { // follow one signal with a tap: {"kind", "freq" (Hz; 0 stops: "watch" names the one to stop), "params"}
    if (!c.contains("kind") || !c["kind"].is_string())
      throw CmdError("bad_request", "kind must be a string");
    Tap *t = tap(c["kind"].get<std::string>());
    if (!t)
      throw CmdError("bad_request", "no tap of kind " + c["kind"].get<std::string>());
    const double f = num(c, "freq", 0, max_freq(wsdr::kPidMt7922)); // (the highest of any adapter)
    if (f > 0) {
      const auto r = rx();
      if (!r || !r->is_open())
        throw CmdError("closed", "no adapter open");
      if (f < 2.3e9)
        throw CmdError("bad_request", "freq must be 0 or 2.3-6.44 GHz");
    }
    if (f == 0 && c.contains("watch")) { // stop that watch, unless another has replaced it meanwhile
      if (!c["watch"].is_number_unsigned())
        throw CmdError("bad_request", "watch must be a watch id");
      return {{"watch", t->stop(c["watch"].get<uint32_t>())}};
    }
    try {
      return {{"watch", t->watch(f, c.value("params", json::object()))}}; // (its status events carry it)
    } catch (const std::invalid_argument &e) {
      throw CmdError("bad_request", e.what());
    }
  }
  if (cmd == "points") { // one frame's equalised points (the frame inspector)
    if (!c.contains("frame") || !c["frame"].is_number_unsigned())
      throw CmdError("bad_request", "frame must be a frame id");
    return points(c["frame"].get<uint64_t>());
  }
  if (cmd == "dsp") {
    DspConfig n;
    {
      std::lock_guard<std::mutex> l(_dm);
      n = _dsp_cfg;
    }
    // validate everything first, then apply
    if (c.contains("fft")) {
      n.fft = integer(c, "fft", 1024, 16384);
      if (n.fft & (n.fft - 1))
        throw CmdError("bad_request", "fft must be a power of two");
    }
    if (c.contains("rows_per_s"))
      n.rows_per_s = num(c, "rows_per_s", 1, 30);
    if (c.contains("paths")) {
      n.paths = paths_from(c);
      std::lock_guard<std::mutex> l(_sm);
      if (n.paths != 1 && _caps.paths < 2)
        throw CmdError("bad_request", "this adapter has one receive path (A)");
    }
    if (c.contains("dc_remove"))
      n.dc_remove = flag(c, "dc_remove");
    if (c.contains("light"))
      n.light = flag(c, "light");
    if (c.contains("wifi")) // (before "look": all or nothing)
      n.look = flag(c, "wifi") ? Look::all : Look::off;
    if (c.contains("look") && (!c["look"].is_string() || !look_from(c["look"].get<std::string>(), n.look)))
      throw CmdError("bad_request", "look must be off, all, wifi, analog or elrs");
    {
      std::lock_guard<std::mutex> l(_dm);
      _dsp_cfg = n;
      _dsp_dirty = true;
    }
    _look = n.look;
    _cb.event(settings());
    return {};
  }
  if (cmd == "record") {
    const std::string a = c.value("action", "");
    if (a == "stop") {
      const std::string file = _rec.info().path;
      stop_recording("");
      return {{"file", file}};
    }
    if (a != "start")
      throw CmdError("bad_request", "record action must be start or stop");
    // sigmf: the path shown, as int16 I,Q, for other SDR tools; pk48: the LA words packed losslessly,
    // every path (wifi-sdr README "Recording format")
    wsdr::RecFormat format;
    if (!wsdr::rec_format_parse(c.value("format", "sigmf"), format) ||
        (format != wsdr::RecFormat::sigmf && format != wsdr::RecFormat::pk48))
      throw CmdError("bad_request", "record format must be sigmf or pk48");
    const auto r = rx();
    if (!r || !r->is_open())
      throw CmdError("closed", "no adapter open");
    if (_rec.info().active)
      throw CmdError("busy", "already recording");
    const wsdr::RxStatus st = r->status();
    if (st.state != wsdr::RxState::Streaming)
      throw CmdError("not_streaming", "not streaming");
    if (st.settling)
      throw CmdError("busy", "settings are being applied; try again in a moment");
    if (st.gapped)
      throw CmdError("unsupported", "recording needs a continuous rate (gapped spans sample only part of the time)");
    if (st.step >= 0 || r->sweeping()) // (every sweep step is a new run: the file would end after one dwell)
      throw CmdError("unsupported", "recording needs one frequency (a sweep is running)");
    const wsdr::RxSettings s = r->settings();
    // The gain as the chip has it (its steps), which every bank of the file must carry: an 8812BU applies
    // a gain change while it streams, so banks from before it may still be on their way.
    const double gain = r->applied_gain_db(s); // (-1: agc)
    wsdr::RecOpts o;
    o.format = format;
    o.paths = wsdr::mt_pid(_caps.pid) && s.rate_sel < 1 ? 1 : _caps.paths; // (from 80 MS/s up: path A only)
    {
      std::lock_guard<std::mutex> l(_dm); // SigMF: B only when B alone is shown; A otherwise
      o.path = _dsp_cfg.paths == 2 && o.paths > 1 ? wsdr::RecPath::b : wsdr::RecPath::a;
    }
    {
      std::lock_guard<std::mutex> l(_sm);
      o.hw = _adapter;
    }
    o.cu = _caps.cu;
    o.bank_samples = wsdr::Stream8822b::kBankSamples; // (both chips' banks: Stream8822c's too)
    o.fs = st.fs;
    o.centre_hz = st.centre_hz;
    char g[32];
    std::snprintf(g, sizeof g, "%.1f dB (fixed)", gain);
    o.gain = s.agc ? "AGC" : g;
    o.recorder = "wsdr-studio";
    _recording = false;
    const std::string file = start_recording(_rec, _rec_dir, o);
    _rec_fs = st.fs;
    _rec_bps = st.fs * rec_bytes_per_sample(format);
    _rec_gen = st.gen; // only banks of this run (centre/fs as in st) go into the file
    _rec_cfg = st.cfg;
    _rec_gain = gain;
    _rec_id++;
    _rec_stop_requested = false;
    _recording = true;
    _cb.event(status());
    return {{"file", file}};
  }
  if (cmd == "_rec_stop") { // from the DSP thread; ignore requests about an earlier recording
    if (c.value("rec", uint64_t{0}) == _rec_id.load())
      stop_recording(c.value("reason", ""));
    return {};
  }
  // {"action":"files"}: what can be sent besides the tone. {"action":"start", "seconds", "gain_db" (above the lowest
  // power; default 0), "file" (one of those; none: the tone)}; {"action":"stop"}. A "tx_end" event says how it ended.
  if (cmd == "tx") {
    const std::string a = c.value("action", "");
    if (a == "files") {
      json files = json::array();
      for (const TxFile &f : tx_files(_rec_dir))
        files.push_back({{"name", f.name}, {"seconds", f.seconds}});
      return {{"files", files}};
    }
    if (a == "start")
      transmit(c, from);
    else if (a != "stop")
      throw CmdError("bad_request", "tx action must be files, start or stop");
    else if (_tx_on)
      resume_rx();
    return {};
  }
  if (cmd == "_tx_end") { // from the transmit thread
    if (_tx_on && c.value("tx", uint64_t{0}) == _tx_id)
      resume_rx();
    return {};
  }
  if (cmd == "_lost") { // from poll(); re-check: the user may have pressed Stop meanwhile
    const auto r = rx();
    const wsdr::RxStatus st = r ? r->status() : wsdr::RxStatus{};
    _lost_requested = false;
    if (!r || st.running || (st.state != wsdr::RxState::Lost && st.state != wsdr::RxState::Error))
      return {};
    _lost_requested = true;
    const bool lost = st.state == wsdr::RxState::Lost;
    stop_recording(lost ? "adapter disconnected" : "stream failed");
    close_adapter("");
    {
      std::lock_guard<std::mutex> l(_sm);
      _error = lost ? "Adapter disconnected. Plug it back in, then press Start."
                    : "The stream kept failing (" + st.error + "). Press Start to try again.";
    }
    _cb.event(caps());
    // kind "lost": the app waits for the adapter and starts it again when it is back
    _cb.event({{"type", "alert"}, {"kind", lost ? "lost" : "failed"}, {"msg", lost ? "Adapter disconnected. Plug it back in, then press Start."
                                                : "The stream kept failing. Press Start to try again."}});
    _cb.event(devices_json(scan_devices()));
    return {};
  }
  throw CmdError("bad_request", "unknown command '" + cmd + "'");
}

// {active, file, samples, seconds, bytes, error}: status's "record", and the "recorded" event
json Engine::rec_json(const wsdr::RecInfo &ri) const {
  const double fs = _rec_fs;
  return {{"active", ri.active}, {"file", ri.path}, {"samples", ri.samples},
          {"seconds", fs > 0 ? ri.samples / fs : 0.0}, {"bytes", ri.bytes}, {"error", ri.error}};
}

void Engine::start_rx(wsdr::Receiver &r) {
  r.start([this](const uint8_t *b, size_t n, const wsdr::BankMeta &m) { _ring.push(b, n, m); });
}

void Engine::transmit(const json &c, const std::weak_ptr<void> &from) {
  const auto r = rx();
  if (!r || !r->is_open())
    throw CmdError("closed", "no adapter open");
  const wsdr::RxCaps caps = r->caps();
  if (!caps.tx)
    throw CmdError("unsupported", "transmitting needs an MT7922 whose SDR mode was started with SDR_TX=1");
  if (_tx_on)
    throw CmdError("busy", "already transmitting");
  if (_rec.info().active)
    throw CmdError("busy", "end the recording first");
  if (r->sweeping())
    throw CmdError("busy", "stop the sweep first");
  const double seconds = num(c, "seconds", 1, 60);
  const double gain = c.contains("gain_db") ? num(c, "gain_db", 0, caps.tx_gain_max) : 0;
  const double freq = c.contains("freq") ? num(c, "freq", 0, 1e10) : wsdr::Receiver::kTxHz;
  const std::vector<double> freqs = r->tx_frequencies();
  if (std::find(freqs.begin(), freqs.end(), freq) == freqs.end())
    throw CmdError("bad_request", "transmitting is not allowed at this frequency");
  TxSignal signal = c.contains("file") ? TxSignal(_rec_dir, c["file"].get<std::string>(), seconds) : TxSignal();
  // Once in ~6200 starts a short receive stream right before a transmission took the card off its bus until a cold boot
  // (unexplained): so only after a run of a second, and not right after it.
  const auto late = clk::now() + std::chrono::seconds(4);
  uint32_t gen = 0;
  for (auto since = clk::now(); clk::now() - since < std::chrono::seconds(1); std::this_thread::sleep_for(std::chrono::milliseconds(50))) {
    const wsdr::RxStatus st = r->status();
    if (st.state != wsdr::RxState::Streaming || st.settling || st.gen != gen)
      since = clk::now();
    gen = st.gen;
    if (clk::now() > late)
      throw CmdError("busy", "receiving must run for a second first; try again");
  }
  r->stop();
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  if (from.expired() || stop_waiting()) {
    start_rx(*r);
    throw CmdError("busy", "stopped before it started");
  }
  _tx_quit = false;
  _tx_hz = freq;
  _tx_seconds = seconds;
  _tx_sent = 0;
  try {
    r->tx_start(signal.rate(), gain, 262144, freq);
    _tx = std::thread(&Engine::tx_loop, this, r, std::move(signal), seconds, from, ++_tx_id);
  } catch (const std::exception &e) { // (tx_start doesn't say whether the transmitter is off again)
    _tx_failed = true;
    resume_rx(); // (closes the adapter)
    throw CmdError("other", std::string(kTxMayBeOn) + " (" + e.what() + ")");
  }
  _tx_on = true;
  _cb.event(status());
}

// A command is queued that ends a transmission
bool Engine::stop_waiting() {
  std::lock_guard<std::mutex> l(_qm);
  return _quit || std::any_of(_q.begin(), _q.end(), [](const Cmd &x) {
    const json k = x.cmd.value("cmd", json());
    return k == "close" || k == "open" || (k == "tx" && x.cmd.value("action", json()) == "stop");
  });
}

void Engine::tx_loop(std::shared_ptr<wsdr::Receiver> r, TxSignal signal, double seconds, std::weak_ptr<void> from, uint64_t id) {
  const uint64_t total = static_cast<uint64_t>(seconds * signal.rate());
  const auto latest = clk::now() + std::chrono::duration<double>(seconds + 1); // (should the card take them too slowly)
  std::vector<int16_t> b;
  size_t off = 0;
  std::string why;
  for (uint64_t sent = 0; sent < total;) {
    if (_tx_quit)
      why = "stopped";
    else if (from.expired())
      why = "the page was closed";
    else if (clk::now() > latest)
      why = "the card was too slow";
    else if (off == b.size()) {
      b.resize(2 * std::min<uint64_t>(total - sent, 131072));
      off = 0;
      if (!signal.read(b))
        why = "the file can't be read any more";
    }
    if (!why.empty())
      break;
    const long n = r->tx_write(b.data() + off, (b.size() - off) / 2, 100000);
    if (n < 0)
      break; // (tx_stop says why)
    off += 2 * static_cast<size_t>(n);
    sent += static_cast<uint64_t>(n);
    _tx_sent = static_cast<double>(sent) / signal.rate();
  }
  const wsdr::TxResult t = r->tx_stop();
  _tx_failed = t.end == 0;
  char m[200];
  if (t.end == 0)
    std::snprintf(m, sizeof m, "%s", kTxMayBeOn);
  else if (t.end != 1)
    std::snprintf(m, sizeof m, "The transmission broke off after about %.1f s (%s). The transmitter is off.", t.samples / signal.rate(),
                  t.end == 4 ? "the PC was too busy" : ("the card stopped it, code " + std::to_string(t.end)).c_str());
  else if (!why.empty())
    std::snprintf(m, sizeof m, "Transmission ended after %.1f s: %s.", t.samples / signal.rate(), why.c_str());
  else
    std::snprintf(m, sizeof m, "Transmission complete: %.1f s sent%s.", t.samples / signal.rate(), t.gaps ? ", with gaps (the PC was too busy)" : "");
  std::fprintf(stderr, "wsdr-studiod: stream %d: %s\n", _slot, m);
  _cb.event({{"type", "tx_end"}, {"ok", t.end == 1 && t.gaps == 0 && (why.empty() || why == "stopped")}, {"msg", m}});
  submit({{"cmd", "_tx_end"}, {"tx", id}}, nullptr);
}

void Engine::end_tx() {
  _tx_quit = true;
  if (_tx.joinable())
    _tx.join();
  _tx_on = false;
}

void Engine::resume_rx() {
  end_tx();
  if (_tx_failed) { // (its device file closed: that cuts a stream off, too)
    close_adapter("");
    _cb.event(caps());
  } else if (const auto r = rx()) {
    start_rx(*r);
  }
  _cb.event(status());
}

void Engine::stop_recording(const std::string &why) {
  _recording = false;
  if (!_rec.info().active)
    return; // nothing was recording
  _rec.stop();
  json e = rec_json(_rec.info());
  e["type"] = "recorded";
  e.erase("active");
  if (!why.empty())
    e["reason"] = why;
  if (e["error"].get<std::string>().empty())
    e.erase("error");
  _cb.event(e);
  _cb.event(status());
}

void Engine::open_adapter(uint16_t pid, const json &c) {
  if (pid != wsdr::kPid8812bu && !wsdr::jaguar3_pid(pid) && !wsdr::mt_pid(pid))
    throw CmdError("bad_request", "pid must be 0xb812, 0xc812, 0xa81a, 0x0616 (MT7922) or 0x7961 (MT7921)");
  if (rx()) { // a second open (another window, a script): tell clients the old session is gone
    close_adapter("the view was started again (another window?)");
    _cb.event(caps());
  }
  wsdr::RxSettings s;
  s.freq = c.contains("freq") ? num(c, "freq", 2.3e9, max_freq(pid)) : 5180e6;
  s.rate_sel = c.contains("rate_sel") ? integer(c, "rate_sel", pid == wsdr::kPidMt7922 ? -1 : 0, 5)
                                       : (wsdr::jaguar3_pid(pid) ? 4 : wsdr::mt_pid(pid) ? 1 : 2);
  int bus = c.contains("bus") ? integer(c, "bus", 0, 255) : -1;
  std::string port;
  if (c.contains("port")) {
    if (!c["port"].is_string() || c["port"].get<std::string>().size() > 32)
      throw CmdError("bad_request", "port must be a string like \"1\" or \"1.2\"");
    port = c["port"].get<std::string>();
  }
  // Always open one specific device (the first match when bus/port are not given), so caps can say
  // which one is open (a client that did not start it shows the right adapter).
  // (an adapter another stream has open is skipped, or refused when asked for by bus/port)
  const auto key = claim_key;
  std::unique_lock<std::mutex> serial(_claims->open_mutex); // until this slot has claimed its adapter
  // a failure once 'opening' is shown: back to closed, with the reason (the view must not stay 'starting')
  const auto fail = [&](const char *kind, const std::string &msg) {
    _claims->drop(_slot);
    {
      std::lock_guard<std::mutex> l(_sm);
      _state = "closed";
      _error = msg;
    }
    _cb.event(status());
    throw CmdError(kind, msg);
  };
  DeviceInfo dev;
  bool skipped = false;
  for (const auto &d : scan_devices())
    if (d.pid == pid && (bus < 0 || d.bus == bus) && (port.empty() || d.port == port)) {
      if (_claims->held_by_other(key(d.bus, d.port), _slot)) {
        if (bus >= 0)
          throw CmdError("busy", "this adapter is in use in " + _claims->holder_name(key(d.bus, d.port)));
        skipped = true;
        continue;
      }
      dev = d;
      bus = d.bus;
      port = d.port;
      break;
    }
  if (bus < 0 && skipped)
    throw CmdError("busy", "every adapter of this kind is in use (a view or the fleet)");
  if (bus < 0)
    fail("not_found", "no such adapter is plugged in");
  if (dev.five_ghz_only && s.freq < 3.7e9) // (nothing claimed yet; the UI offers 5 GHz only for it)
    throw CmdError("bad_request", dev.model + " receives 5 GHz only");
  if (!_claims->take(key(bus, port), _slot))
    throw CmdError("busy", "this adapter is in use in " + _claims->holder_name(key(bus, port)));
  {
    std::lock_guard<std::mutex> l(_sm);
    _state = "opening";
    _error.clear();
  }
  _cb.event(status());
  // An 8812BU that came up at USB 2 (it does after a cold plug) is switched to USB 3 first, like the
  // kernel driver does: it disconnects and re-enumerates on the SuperSpeed side of its port (a new
  // device: one that was not there before the switch).
  const bool usb3 = c.contains("usb3") ? flag(c, "usb3") : _usb3_default.load();
  if (usb3 && dev.pid == wsdr::kPid8812bu && dev.speed_mbps > 0 && dev.speed_mbps < 5000) {
    std::string why;
    const wsdr::Usb3Switch sw = wsdr::request_usb3(pid, bus, port, &why);
    std::fprintf(stderr, "wsdr-studiod: USB 3 switch: %s %s\n", wsdr::usb3_switch_name(sw), why.c_str());
    if (sw == wsdr::Usb3Switch::Requested) {
      _cb.event({{"type", "notice"}, {"text", "Switching the 8812BU to USB 3…"}});
      std::set<std::string> before; // every 8812BU present before (bus, port, device number)
      const auto key = [](const DeviceInfo &d) { return std::to_string(d.bus) + "-" + d.port + "#" + std::to_string(d.devnum); };
      for (const auto &d : scan_devices())
        if (d.pid == pid && key(d) != key(dev))
          before.insert(key(d));
      bool super = false, back = false;
      for (int i = 0; i < 40 && !super && !back; i++) { // up to 8 s
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
        for (const auto &d : scan_devices()) {
          // new: not seen before and not the device we switched; usable: udev has set its permissions
          if (d.pid != pid || before.count(key(d)) || key(d) == key(dev) || !d.can_open ||
              _claims->held_by_other(std::to_string(d.bus) + "-" + d.port, _slot))
            continue;
          if (d.speed_mbps >= 5000 && (!super || d.controller == dev.controller)) {
            bus = d.bus;
            port = d.port;
            super = true;
          } else if (d.speed_mbps < 5000 && d.bus == dev.bus && d.port == dev.port) {
            back = true; // re-enumerated at USB 2 on the same port: no USB 3 here
          }
        }
      }
      if (!super && !back)
        fail("not_found", "the 8812BU did not come back after the USB 3 switch; replug it");
      _cb.event({{"type", "notice"},
                 {"text", super ? "The 8812BU now runs at USB 3 (until it is unplugged)"
                                : "The 8812BU stayed at USB 2: this port or cable may not carry USB 3"}});
      _cb.event(devices_json(scan_devices()));
    } else if (sw == wsdr::Usb3Switch::AlreadyTried) {
      _cb.event({{"type", "notice"},
                 {"text", "The 8812BU is at USB 2; switching to USB 3 already failed once on this plug-in "
                          "(USB 2 port or cable?). Replug it in a USB 3 port to try again."}});
    }
  }
  s.gain_db = c.contains("gain_db") ? num(c, "gain_db", 0, 100) : 20.0; // the web UI's first gain (Station.tsx)
  s.agc = c.contains("agc") ? flag(c, "agc") : false;
  s.wide = c.contains("wide") ? flag(c, "wide") : true;
  // gapped spans only when asked for (the user picked one); the command line opens without them
  s.allow_gapped = c.contains("allow_gapped") ? flag(c, "allow_gapped") : false;
  if (c.contains("offset_tuning"))
    _offset_tuning = flag(c, "offset_tuning");
  auto r = std::make_shared<wsdr::Receiver>(std::make_shared<Logger>());
  {
    std::lock_guard<std::mutex> l(_sm);
    _cu = wsdr::jaguar3_pid(pid);
    _pid = pid;
    _five_ghz_only = dev.five_ghz_only;
  }
  if (!_claims->take(key(bus, port), _slot)) // its bus may have changed (USB 3 switch)
    fail("busy", "this adapter is in use in " + _claims->holder_name(key(bus, port)));
  serial.unlock();
  try {
    r->limit_continuous(_cont_limit.load());
    r->open(pid, hw_for(s), bus, port);
  } catch (const wsdr::OpenError &e) {
    fail(open_kind(e.kind), e.what());
  } catch (const std::exception &e) {
    fail("bringup", std::string("bring-up failed: ") + e.what());
  }
  // (only now: the rate the link carries, and so the span, is known once the adapter is up)
  if (const std::string e = reach_error(r->settings(), r->caps()); !e.empty()) {
    r->close();
    fail("bad_request", e);
  }
  {
    std::lock_guard<std::mutex> l(_dm);
    if (r->caps().paths < 2)
      _dsp_cfg.paths = 1; // an adapter with one path (both supported ones have two)
    _dsp_dirty = true;
  }
  if (s.rate_sel < 0 && s.allow_gapped && r->caps().gapped_min_rate_sel >= 0)
    _cb.event({{"type", "notice"}, {"text", kNo160}});
  set_view(s, r->settings());
  _ring.clear();
  _lost_requested = false;
  start_rx(*r);
  {
    std::lock_guard<std::mutex> l(_sm);
    _caps = r->caps();
    _adapter = dev.model + " (" + _caps.chip + ")";
    _open_bus = bus;
    _open_port = port;
    _state = "open";
  }
  {
    std::lock_guard<std::mutex> l(_rxm);
    _rx = std::move(r);
    _seen_restarts = 0; // (the counts are per receiver)
    _seen_reopens = 0;
    _seen_drops = 0;
    _seen_stale = 0;
  }
  _cb.event(caps());
  _cb.event(settings());
}

Tap *Engine::tap(const std::string &kind) const {
  for (const auto &t : _taps)
    if (t->name() == kind)
      return t.get();
  return nullptr;
}

std::vector<json> Engine::tap_status() const {
  std::vector<json> v;
  for (const auto &t : _taps)
    v.push_back(t->status());
  return v;
}

// why: a recording still running ends with this reason (it is always saved)
void Engine::close_adapter(const std::string &why) {
  end_tx();
  stop_recording(why);
  for (const auto &t : _taps)
    t->watch(0); // nothing to follow without an adapter
  std::shared_ptr<wsdr::Receiver> old;
  {
    std::lock_guard<std::mutex> l(_rxm);
    old.swap(_rx);
  }
  if (old)
    old->close();
  _ring.clear();
  _claims->drop(_slot);
  std::lock_guard<std::mutex> l(_sm);
  _state = "closed";
  _caps = {};
  if (_tx_failed.exchange(false))
    _error = kTxMayBeOn;
}

// A "set" command's fields over the current view (freq, rate_sel, allow_gapped, gain_db, agc, wide;
// offset_tuning goes to `offset`). Throws on a bad field; changes nothing.
wsdr::RxSettings Engine::parse_set(const json &c, std::optional<bool> &offset) const {
  wsdr::RxSettings s;
  uint16_t pid;
  bool has160;
  {
    std::lock_guard<std::mutex> l(_sm);
    s = _view;
    pid = _pid;
    has160 = _caps.gapped_min_rate_sel < 0;
  }
  if (c.contains("freq")) {
    s.freq = num(c, "freq", 2.3e9, max_freq(pid));
    bool five;
    {
      std::lock_guard<std::mutex> l(_sm);
      five = _five_ghz_only;
    }
    if (five && s.freq < 3.7e9)
      throw CmdError("bad_request", "this adapter receives 5 GHz only");
  }
  if (c.contains("rate_sel"))
    s.rate_sel = integer(c, "rate_sel", pid == wsdr::kPidMt7922 ? -1 : 0, 5); // 0: 80 MS/s, -1: 160 (the Receiver clamps to its caps)
  // a gapped span only when asked for: a span change without it is a continuous one (the widest the
  // adapter carries, if it asks for more); a change of anything else keeps what the view has
  if (c.contains("allow_gapped"))
    s.allow_gapped = flag(c, "allow_gapped");
  else if (c.contains("rate_sel"))
    s.allow_gapped = false;
  if (s.rate_sel < 0 && s.allow_gapped && !has160)
    throw CmdError("bad_request", kNo160);
  offset = c.contains("offset_tuning") ? std::optional<bool>(flag(c, "offset_tuning")) : std::nullopt;
  if (c.contains("gain_db"))
    s.gain_db = num(c, "gain_db", 0, 100);
  if (c.contains("agc"))
    s.agc = flag(c, "agc");
  if (c.contains("wide"))
    s.wide = flag(c, "wide");
  return s;
}

wsdr::RxSettings Engine::hw_for(const wsdr::RxSettings &v) const {
  bool cu;
  {
    std::lock_guard<std::mutex> l(_sm);
    cu = _cu;
  }
  return offset_hw(v, cu, _offset_tuning);
}

bool Engine::offset_at(wsdr::RxSettings v, double f, bool cu, bool offset_tuning) {
  v.freq = f;
  v.rate_sel = 2;
  v.allow_gapped = true;
  return offset_hw(v, cu, offset_tuning).rate_sel != 2;
}

wsdr::RxSettings Engine::offset_hw(const wsdr::RxSettings &v, bool cu, bool offset_tuning) {
  if (!cu || !offset_tuning || !v.allow_gapped || (v.rate_sel != 2 && v.rate_sel != 3))
    return v;
  if (std::abs(v.freq - std::round(v.freq / 5e6) * 5e6) > 1)
    return v; // off the 5 MHz grid (the UI never sends that): no offset, the notch stays in view
  // 40 MHz capture (the 8822C's BW40 filter is flat to +-17 MHz), radio 10 MHz above the view (below
  // at the top of a band): the view is [-20, 0] or [-15, -5] MHz from the radio's centre, the notch
  // sits at the channel edge or outside. 5 GHz 40 MHz centres: 5090-6155 MHz (2.4 GHz never gets here:
  // its channels are off the 5 MHz grid checked above).
  const auto ok = [](double f) { return f >= 5090e6 && f <= 6155e6; };
  const double up = std::round((v.freq + 10e6) / 5e6) * 5e6, dn = std::round((v.freq - 10e6) / 5e6) * 5e6;
  const double c = ok(up) ? up : ok(dn) ? dn : 0;
  if (c == 0)
    return v; // outside the 5 GHz band (a script's request): no room, the notch stays in view
  wsdr::RxSettings h = v;
  h.rate_sel = 1;
  h.wide = true;
  h.freq = c;
  return h;
}

void Engine::set_view(const wsdr::RxSettings &view, const wsdr::RxSettings &hw) {
  // offset-tuned when the view maps to other radio settings (not when the receiver merely clamped)
  const wsdr::RxSettings want = hw_for(view);
  const bool offset = want.freq != view.freq || want.rate_sel != view.rate_sel;
  {
    std::lock_guard<std::mutex> l(_sm);
    _view = offset ? view : hw; // not offset: the radio's own (clamped) settings are the view
  }
  bool cu, mt;
  {
    std::lock_guard<std::mutex> l(_sm);
    mt = wsdr::mt_pid(_pid);
    cu = _cu; // (_caps is set once the receiver is open: after this, at a Start)
  }
  const int w = wsdr::Receiver::width_of(hw, cu);
  Crop c;
  c.hw_centre = wsdr::Receiver::centre_of(wsdr::Receiver::channel_for(hw.freq, w, mt));
  c.hw_fs = wsdr::Receiver::rate_of(hw.rate_sel);
  if (offset) {
    const double half = wsdr::Receiver::rate_of(view.rate_sel) / 2;
    c.lo = view.freq - half;
    c.hi = view.freq + half;
  }
  std::lock_guard<std::mutex> l(_dm);
  _crop = c;
  _crop_dirty = true;
}

json Engine::settings() const {
  json j = {{"type", "settings"}};
  if (const auto r = rx(); r && r->is_open()) {
    std::lock_guard<std::mutex> l(_sm);
    const wsdr::RxSettings &s = _view;
    j["rx"] = {{"freq", s.freq}, {"rate_sel", s.rate_sel}, {"wide", s.wide}, {"agc", s.agc}, {"gain_db", s.gain_db},
               {"allow_gapped", s.allow_gapped}};
  }
  std::lock_guard<std::mutex> l(_dm);
  j["dsp"] = {{"fft", _dsp_cfg.fft}, {"rows_per_s", _dsp_cfg.rows_per_s}, {"paths", paths_name(_dsp_cfg.paths)},
              {"dc_remove", _dsp_cfg.dc_remove}, {"look", look_name(_dsp_cfg.look)}, {"wifi", _dsp_cfg.look != Look::off},
              {"light", _dsp_cfg.light}};
  return j;
}

json Engine::caps() const {
  const auto dev = rx();
  const bool open = dev != nullptr;
  std::lock_guard<std::mutex> l(_sm);
  json j = {{"type", "caps"}, {"open", open}};
  if (open) {
    json rates = json::array();
    for (int r = _caps.max_rate_sel; r >= std::min(_caps.min_rate_sel, _caps.gapped_min_rate_sel); r--) {
      // hw_fs: what the radio captures at the view's frequency (offset tuning cuts 10/20 MHz gapped
      // views from a 40 MHz capture, on 5 GHz only)
      wsdr::RxSettings v = _view;
      v.rate_sel = r;
      v.allow_gapped = true;
      rates.push_back({{"rate_sel", r}, {"fs", wsdr::Receiver::rate_of(r)}, {"gapped", r < _caps.min_rate_sel},
                       {"hw_fs", wsdr::Receiver::rate_of(offset_hw(v, _caps.cu, _offset_tuning).rate_sel)}});
    }
    j["adapter"] = _adapter;
    j["mac"] = _caps.mac; // the adapter's efuse MAC: who it is wherever it is plugged ("" if unread)
    j["pid"] = _caps.pid;
    j["bands"] = bands_json(_five_ghz_only, _pid);
    j["bus"] = _open_bus;
    j["port"] = _open_port;
    j["chip"] = _caps.chip;
    j["superspeed"] = _caps.superspeed;
    j["paths"] = _caps.paths;
    j["ship_us"] = _caps.ship_us; // (USB 2: how long a bank took to ship when it opened; 0 not measured)
    j["rates"] = rates;
    j["gain_max"] = _caps.gain_max;
    j["gain_step"] = _caps.gain_step;
    if (_caps.tx)
      j["tx"] = {{"freq", wsdr::Receiver::kTxHz}, {"freqs", dev->tx_frequencies()}, {"gain_max", _caps.tx_gain_max}};
    j["sweep"] = {{"max_centres", kSweepMaxCentres}, {"dwell_ms", {kSweepDwellMs[0], kSweepDwellMs[1]}}};
  }
  return j;
}

std::string Engine::state() const {
  std::lock_guard<std::mutex> l(_sm);
  return _state;
}

json Engine::status() const {
  json j = {{"type", "status"}, {"assignment", _assignment.load()}};
  {
    std::lock_guard<std::mutex> l(_sm);
    j["state"] = _state;
    j["adapter"] = _adapter;
    j["error"] = _error;
  }
  if (const auto r = rx(); r && r->is_open()) {
    const wsdr::RxStatus st = r->status();
    j["rx"] = {{"state", wsdr::rx_state_name(st.state)}, {"banks", st.banks}, {"restarts", st.restarts}, {"settling", st.settling},
               {"channel", st.channel}, {"width", st.width}, {"centre", st.centre_hz}, {"fs", st.fs},
               {"gapped", st.gapped}, {"error", st.error}, {"reopens", st.reopens},
               {"drops", st.drops}, {"stale", st.stale}};
    if (st.step >= 0)
      j["rx"]["sweep"] = {{"step", st.step}, {"pass", st.pass}};
    wsdr::RxSettings v;
    bool cu, mt;
    {
      std::lock_guard<std::mutex> l(_sm);
      v = _view;
      mt = wsdr::mt_pid(_pid);
      cu = _cu;
    }
    const wsdr::RxSettings hw = hw_for(v);
    if (hw.freq != v.freq || hw.rate_sel != v.rate_sel) { // offset-tuned: report the view, and the radio
      j["rx"]["offset"] = true;
      const int w = wsdr::Receiver::width_of(hw, cu); // the radio's settings (not the run still ending)
      j["rx"]["hw_centre"] = wsdr::Receiver::centre_of(wsdr::Receiver::channel_for(hw.freq, w, mt));
      j["rx"]["hw_fs"] = wsdr::Receiver::rate_of(hw.rate_sel);
      j["rx"]["centre"] = v.freq;
      j["rx"]["fs"] = wsdr::Receiver::rate_of(v.rate_sel);
    }
  }
  if (_tx_on) {
    j["rx"]["state"] = "transmitting";
    j["tx"] = {{"freq", _tx_hz.load()}, {"seconds", _tx_seconds.load()}, {"sent", _tx_sent.load()}};
  }
  j["ring_dropped"] = _ring.dropped();
  j["rows"] = _rows.load();
  j["dsp_load"] = _dsp_load.load();
  j["record"] = rec_json(_rec.info());
  if (const double f = _disk_free; f >= 0) // (sampled on its own thread)
    j["disk_free"] = f;
  j["t"] = now_s();
  return j;
}

// free space where recordings go (the nearest existing directory); -1 when unknown
double Engine::disk_free() const {
  std::error_code ec;
  std::filesystem::path d = _rec_dir;
  while (!d.empty() && !std::filesystem::exists(d, ec) && d.has_parent_path() && d != d.parent_path())
    d = d.parent_path();
  struct statvfs v {};
  return statvfs(d.c_str(), &v) == 0 ? static_cast<double>(v.f_bavail) * v.f_frsize : -1;
}

json Engine::devices_json(const std::vector<DeviceInfo> &d) {
  json arr = json::array();
  for (const auto &x : d)
    arr.push_back({{"pid", x.pid}, {"model", x.model}, {"chip", x.chip}, {"bus", x.bus}, {"port", x.port},
                   {"speed_mbps", x.speed_mbps}, {"controller", x.controller}, {"driver", x.driver},
                   {"can_open", x.can_open}, {"max_msps", x.max_msps}, {"gapped_msps", x.gapped_msps},
                   {"min_msps", x.min_msps},
                   {"bands", bands_json(x.five_ghz_only, x.pid)}});
  return {{"type", "devices"}, {"devices", arr}};
}

static std::string mac_text(const std::array<uint8_t, 6> &a) {
  char b[18];
  std::snprintf(b, sizeof b, "%02x:%02x:%02x:%02x:%02x:%02x", a[0], a[1], a[2], a[3], a[4], a[5]);
  return b;
}

// A vendor protocol's frame (wifi::Frame::vendor): what it is, where to, and (with_data, for the one
// frame the inspector asks for) its payload as hex, which the JSON writer cannot refuse.
static json vendor_json(const wifi::Frame &f, bool with_data) {
  json j = {{"name", f.vendor.name}, {"version", f.vendor.version}, {"to", mac_text(f.ra)}, {"seq", f.seq}, {"retry", f.retry},
            {"enc", f.vendor.encrypted}, {"len", f.vendor.data.size()}};
  if (with_data) {
    static const char *kHex = "0123456789abcdef";
    std::string h;
    h.reserve(2 * f.vendor.data.size());
    for (uint8_t b : f.vendor.data) {
      h += kHex[b >> 4];
      h += kHex[b & 15];
    }
    j["hex"] = std::move(h);
  }
  return j;
}

// A kept frame and its points: {"frame", "t", "mhz", "bw", "fmt", "rate", "len", "snr", "cfo_hz",
// "cfo_ppm" (against the channel's frequency), "evm_lsig_db", "evm_db" (payload; null: none), "bits"
// (payload bits per subcarrier, 0 none), "n_lsig", "n_sig2" (then the payload's), "scale" (unit
// power), "z": [I, Q, I, Q, ...] as integers; an HT / VHT frame adds from its SIG "mcs", "nss",
// "width" (MHz), "sgi", "ldpc", "stbc" and "skip" (why no payload points: Points::skip); a frame decoded whole adds "ta" (its sender) and
// a beacon "ssid"; a vendor protocol's frame (vendor_frames.h) "proto": {"name", "version", "to", "seq", "retry", "enc", "len",
// "hex": its payload (empty when encrypted)}}.
json Engine::points(uint64_t id) {
  std::lock_guard<std::mutex> l(_km);
  const auto it = std::lower_bound(_kept.begin(), _kept.end(), id, [](const auto &k, uint64_t v) { return k.first < v; });
  if (it == _kept.end() || it->first != id)
    throw CmdError("gone", "that frame is no longer kept");
  const wifi::Frame &f = it->second;
  const wifi::Points &P = f.pts;
  std::vector<int> z;
  z.reserve(2 * P.z.size());
  for (const auto &v : P.z) {
    z.push_back(v.real());
    z.push_back(v.imag());
  }
  const auto r1 = [](double v) { return std::round(v * 10) / 10; };
  json who = json::object();
  if (f.mac && f.has_ta)
    who["ta"] = mac_text(f.ta);
  if (f.beacon)
    who["ssid"] = f.ssid;
  if (f.vendor.name)
    who["proto"] = vendor_json(f, true);
  json j = {{"frame", id}, {"t", f.t}, {"mhz", f.centre_hz / 1e6}, {"bw", f.bw_mhz}, {"fmt", std::string(1, f.fmt)},
          {"rate", f.rate_mbps}, {"len", f.length}, {"snr", r1(f.snr_db)}, {"cfo_hz", std::round(f.cfo_hz)},
          {"cfo_ppm", std::round(f.cfo_hz / f.centre_hz * 1e8) / 100}, {"evm_lsig_db", r1(P.evm_lsig_db)},
          {"evm_db", P.bits ? json(r1(P.evm_db)) : json(nullptr)}, {"bits", P.bits}, {"n_lsig", P.n_lsig},
          {"n_sig2", P.n_sig2}, {"scale", wifi::kPointScale}, {"z", z}};
  if (f.fmt == 'H' || f.fmt == 'V' || f.fmt == 'X') {
    j["skip"] = P.skip;
    if (P.width) { // (the SIG was read; a multi-user frame has no MCS: -1)
      j.update({{"nss", P.nss}, {"width", P.width}, {"sgi", P.sgi}, {"ldpc", P.ldpc}, {"stbc", P.stbc}});
      if (P.mcs >= 0)
        j["mcs"] = P.mcs;
    }
  }
  j.update(who);
  return j;
}

// Wi-Fi frames from the samples the DSP thread hands over: found frames go out in batches as
// {"type":"wifi","frames":[[t, centre MHz, width MHz, format, rate Mb/s, length, airtime us, SNR dB
// (, sender, BSSID, network name, channel: frames decoded whole (, vendor protocol: {"name",
// "version", "to", "seq", "retry", "enc", "len"}, no payload: see points())]...],
// "other":[[t, centre MHz, width MHz, kind (T Bluetooth, N narrowband, M microwave oven, E BLE
// advertising, C steady carrier, A analog video), us (, E: address, random, name; C: null, null, null,
// comb kHz; A: null, null, null, line rate kHz, band low MHz, band high MHz)]...],
// "dropped": banks skipped because this thread fell behind, "id0": the first frame's id (the others
// count on; see points()), "kept0": the oldest frame whose points are still kept}.
void Engine::wifi_loop() {
  wifi::Decoder dec;
  dec.keep_points(true); // for the frame inspector (points())
  // Other signals in the same samples (Bluetooth, narrowband, a microwave oven, analog video). Their finder
  // has a thread of its own: it and the Wi-Fi decoder share only the samples, and one after the other on this
  // thread they took most of a core under "All" on a busy band, so banks were skipped. This thread hands it
  // every bank in order, and a restart in the same order; it waits while the finder is 64 banks behind, so
  // the finder skips none of its own. The finder takes them 8 or more at a time (or what there is after
  // 100 ms): woken for every bank, 4900 times a second, it took half as much again.
  struct FinderJob {
    Samples x; // (none: restart at fs, centre)
    double t_end = 0, fs = 0, centre = 0;
  };
  std::mutex fm;
  std::condition_variable fcv;
  std::deque<FinderJob> fq;
  bool fbusy = false, fquit = false;
  std::vector<sig::Burst> ffound; // what it found and this thread has not taken yet
  std::thread finder([&] {
    sig::Finder sf;
    std::vector<sig::Burst> got;
    std::deque<FinderJob> jobs;
    for (;;) {
      {
        std::unique_lock<std::mutex> l(fm);
        ffound.insert(ffound.end(), std::make_move_iterator(got.begin()), std::make_move_iterator(got.end()));
        fbusy = false;
        fcv.notify_all(); // (this thread, waiting for room or for the finder to be done)
        fcv.wait_for(l, std::chrono::milliseconds(100), [&] { return fquit || fq.size() >= 8; });
        if (fquit)
          return;
        jobs.swap(fq);
        fbusy = !jobs.empty();
      }
      fcv.notify_all(); // (there is room again: this thread may have filled the queue before the finder woke)
      got.clear();
      for (; !jobs.empty(); jobs.pop_front()) { // (a bank goes back to the pool when it is done, not 64 at once)
        const FinderJob &j = jobs.front();
        if (j.x)
          sf.feed(j.x->data(), j.x->size(), j.t_end, got);
        else
          sf.reset(j.fs, j.centre);
      }
    }
  });
  // hand it a job, once fewer than 64 wait
  const auto to_finder = [&](FinderJob j) {
    bool wake;
    {
      std::unique_lock<std::mutex> l(fm);
      fcv.wait(l, [&] { return fq.size() < 64; });
      fq.push_back(std::move(j));
      wake = fq.size() == 8;
    }
    if (wake)
      fcv.notify_all();
  };
  std::vector<sig::Burst> other;
  elrs::Scanner es;
  std::vector<elrs::Packet> links;
  uint64_t missed[2] = {0, 0}; // by rate: 50, 250 Hz
  double scanned = 0;          // the samples scanned so far end here (BankMeta::t_utc's clock)
  bool fresh = false;          // ... and more since the last event
  Look look = Look::off;
  uint32_t gen = ~0u;
  uint64_t next = 0;
  double fs = 0, centre = 0, sent = 0;
  std::vector<wifi::Frame> found;
  uint64_t dropped = 0;
  for (;;) {
    WifiChunk w;
    {
      std::unique_lock<std::mutex> l(_wm);
      _wcv.wait_for(l, std::chrono::milliseconds(100), [&] { return _wquit || !_wq.empty(); });
      if (_wquit)
        break;
      if (!_wq.empty()) {
        w = std::move(_wq.front());
        _wq.pop_front();
      }
    }
    if (w.x) {
      // a new run, or a gap in the samples (banks dropped): no frame spans it
      const Look now_look = _look;
      if (w.gen == gen && w.fs == fs && w.centre == centre && now_look == look && w.seq != next && look == Look::elrs) {
        es.gap(); // banks dropped: the scanner keeps its channels' floors and its links
      } else if (w.gen != gen || w.fs != fs || w.centre != centre || w.seq != next || now_look != look) {
        gen = w.gen;
        fs = w.fs;
        centre = w.centre;
        if (look != now_look) { // (what the other look had found and not yet sent; its banks the finder has not begun)
          std::unique_lock<std::mutex> l(fm);
          fq.clear();
          fcv.wait(l, [&] { return !fbusy; });
          found.clear(), other.clear(), ffound.clear(), links.clear();
        }
        look = now_look;
        dec.reset(fs, centre);
        if (look == Look::all || look == Look::analog)
          to_finder({nullptr, 0, fs, centre});
        if (look == Look::elrs) // (its ring and demodulators only when it is what is looked for)
          es.reset(fs, centre);
      }
      scanned = w.utc_end;
      fresh = true;
      next = w.seq + 1;
      if (look == Look::all || look == Look::analog) // (first: it works on the bank while the decoder does)
        to_finder({w.x, w.t_end, 0, 0});
      if (look == Look::all || look == Look::wifi)
        dec.feed(w.x->data(), w.x->size(), w.t_end, found);
      if (look == Look::elrs)
        es.feed(w.x->data(), w.x->size(), w.t_end, w.utc_end, links);
      w.x.reset(); // (back to the pool once the taps are done with it too)
    }
    const double now = now_s();
    const uint64_t d = _wifi_dropped.load();
    if (look == Look::elrs) {
      // Every 0.04 s while samples come: {"type":"elrs","t_utc": the samples scanned so far end here (s),
      // "channels": the band's channels inside the span, "packets":[[t (s, the rows' clock), t_utc (s), channel
      // MHz, link (the seed its CRC is right with), rate Hz, type (0 sticks, 1 data, 2 sync, 3 telemetry: the
      // receiver's), dB over the channel's floor, airtime us, then for sticks: ch1, ch2, ch3, ch4 (0..1023), the
      // switch byte; for telemetry: its 6 content bytes as they are (the page reads them: web/src/look/elrs.ts)]...],
      // "missed": [at 50 Hz, at 250 Hz]: bursts of that rate's length that gave no packet since
      // the last event, "dropped": banks skipped (as "wifi")}
      if (fresh && now - sent > 0.04) {
        json arr = json::array();
        for (const auto &p : links) {
          json e = {std::round(p.t * 1e6) / 1e6, std::round(p.t_utc * 1e6) / 1e6, std::round(p.mhz * 10) / 10, p.seed, p.rate_hz,
                    elrs::packet_type(p.bytes), std::round(static_cast<double>(p.db) * 10) / 10, std::round(p.dur_us)};
          if (elrs::packet_type(p.bytes) == elrs::kSticks) {
            int ch[4];
            elrs::sticks_of(p.bytes, ch);
            e.insert(e.end(), {ch[0], ch[1], ch[2], ch[3], p.bytes[6]});
          } else if (elrs::packet_type(p.bytes) == elrs::kTelemetry) {
            e.insert(e.end(), {p.bytes[1], p.bytes[2], p.bytes[3], p.bytes[4], p.bytes[5], p.bytes[6]});
          }
          arr.push_back(e);
        }
        const uint64_t ms[2] = {es.missed(50), es.missed(250)};
        _cb.event({{"type", "elrs"}, {"t_utc", std::round(scanned * 1e6) / 1e6}, {"channels", es.channels()}, {"packets", arr},
                   {"missed", {ms[0] - missed[0], ms[1] - missed[1]}}, {"dropped", d}});
        links.clear();
        missed[0] = ms[0], missed[1] = ms[1];
        fresh = false;
        sent = now;
      }
      continue;
    }
    {
      std::lock_guard<std::mutex> l(fm);
      other.insert(other.end(), std::make_move_iterator(ffound.begin()), std::make_move_iterator(ffound.end()));
      ffound.clear();
    }
    if ((!found.empty() || !other.empty() || d != dropped) && (now - sent > 0.2 || found.size() > 400)) {
      json arr = json::array();
      for (const auto &f : found) {
        json e = {std::round(f.t * 1e6) / 1e6, f.centre_hz / 1e6, f.bw_mhz, std::string(1, f.fmt), f.rate_mbps, f.length,
                  std::round(f.dur_us), std::round(f.snr_db * 10) / 10};
        if (f.mac) { // decoded whole: sender, and for beacons the network
          e.push_back(f.has_ta ? json(mac_text(f.ta)) : json(nullptr));
          e.push_back(f.beacon ? json(mac_text(f.bssid)) : json(nullptr));
          e.push_back(f.beacon ? json(f.ssid) : json(nullptr));
          e.push_back(f.channel);
          if (f.vendor.name)
            e.push_back(vendor_json(f, false));
        }
        arr.push_back(e);
      }
      json oth = json::array();
      for (const auto &o : other) {
        json e = {std::round(o.t * 1e6) / 1e6, std::round(o.mhz * 100) / 100, std::round(o.bw_mhz * 100) / 100, std::string(1, o.kind),
                  std::round(o.dur_us)};
        if (o.kind == 'E') { // a decoded BLE advertisement: who sent it
          e.push_back(o.addr);
          e.push_back(o.random);
          e.push_back(o.name);
        } else if (o.kind == 'C') { // a steady carrier: the comb around it
          e.insert(e.end(), {nullptr, nullptr, nullptr, std::round(o.comb_khz * 10) / 10});
        } else if (o.kind == 'A') { // analog video: its line rate (PAL/SECAM and NTSC are 0.11 kHz apart), its band
          e.insert(e.end(), {nullptr, nullptr, nullptr, std::round(o.line_khz * 1000) / 1000, std::round(o.lo_mhz * 10) / 10,
                             std::round(o.hi_mhz * 10) / 10});
        }
        oth.push_back(e);
      }
      try {
        uint64_t id0, kept0;
        {
          std::lock_guard<std::mutex> l(_km);
          // (a point is 4 bytes; a vendor payload counts by the same measure)
          const auto cost = [](const wifi::Frame &f) { return std::max(f.pts.z.size() + f.vendor.data.size() / 4, kKeptMin); };
          id0 = _next_frame;
          for (auto &f : found) {
            _kept_points += cost(f);
            _kept.emplace_back(_next_frame++, std::move(f));
          }
          while (_kept_points > kKeptPoints && !_kept.empty()) {
            _kept_points -= cost(_kept.front().second);
            _kept.pop_front();
          }
          kept0 = _kept.empty() ? _next_frame : _kept.front().first;
        }
        _cb.event({{"type", "wifi"}, {"frames", arr}, {"other", oth}, {"dropped", d}, {"id0", id0}, {"kept0", kept0}});
      } catch (const std::exception &) {
        // a frame's text the JSON writer refused: this batch is lost, the thread goes on
      }
      found.clear();
      other.clear();
      dropped = d;
      sent = now;
    }
  }
  {
    std::lock_guard<std::mutex> l(fm);
    fquit = true;
  }
  fcv.notify_all();
  finder.join();
}

void Engine::dsp_loop() {
  Spectrum sp;
  bool catching_up = false; // the look's queue ran full: banks are dropped until it is half empty (ELRS)
  uint32_t gen = ~0u, cfg = ~0u;
  double busy = 0;
  auto win = clk::now();
  // Ask the command thread to stop the recording (once); stop feeding it right away.
  uint64_t rec_seen = 0; // the recording rec_next belongs to
  auto request_stop = [&](const char *reason) {
    _recording = false;
    if (!_rec_stop_requested.exchange(true))
      submit({{"cmd", "_rec_stop"}, {"reason", reason}, {"rec", rec_seen}}, nullptr); // the file the bank was checked for
  };
  uint64_t rec_next = 0; // next bank seq expected in the file (0 = not started)
  Crop applied;          // the crop window in use, and the hardware run it belongs to
  // sweep steps' held rows (step_hold.h), stamped with the step's first sample
  StepHold hold;
  StepHold::Step step; // the run's
  const auto emit_step = [&](const Row &r, const StepHold::Step &s) {
    _cb.row(encode_row(r, {s.t, s.t_utc, _slot, s.step, s.pass, true}));
  };
  while (!_dsp_quit) {
    Bank *b = _ring.pop(std::chrono::milliseconds(100));
    if (!b) // 100 ms without a bank: the run has ended (a grid step waits for its slot, a stop, a fault)
      hold.flush(emit_step);
    const auto t0 = clk::now();
    if (b) {
      {
        std::lock_guard<std::mutex> l(_dm);
        if (_dsp_dirty) {
          sp.configure(_dsp_cfg);
          _dsp_dirty = false;
        }
        // A crop window belongs to one hardware run (centre, fs): it is taken over from the first bank
        // of that run, and banks of any other run are not cropped (fast retunes: no stale window).
        const auto same = [&](const Crop &c) {
          return std::abs(b->meta.centre_hz - c.hw_centre) < 1 && std::abs(b->meta.fs - c.hw_fs) < 1;
        };
        if (_crop_dirty && same(_crop)) {
          applied = _crop;
          _crop_dirty = false;
        }
        const bool crop = applied.hi > applied.lo && same(applied);
        sp.set_crop(crop ? applied.lo : 0, crop ? applied.hi : 0);
      }
      if (b->meta.gen != gen) {
        hold.flush(emit_step); // the step before ends with its run
        if (b->meta.step >= 0) {
          step = {b->meta.gen, b->meta.step, b->meta.pass, utc_to_now_s(b->meta.t_utc), b->meta.t_utc};
          // (posted before the rows of the run: one queue per client)
          _cb.event({{"type", "sweep_step"}, {"step", b->meta.step}, {"pass", b->meta.pass}, {"run", b->meta.gen & 0xff},
                     {"centre", b->meta.centre_hz}, {"freq", b->meta.centre_hz + b->meta.shift_hz}, {"fs", b->meta.fs},
                     {"t", now_s()}});
        }
      }
      gen = b->meta.gen;
      cfg = b->meta.cfg;
      // (a row's t_utc: the bank's last sample, as t is when the row's last samples are processed)
      const double row_utc = b->meta.t_utc + static_cast<double>(b->bytes / 8) / b->meta.fs;
      sp.process(b->data.data(), b->bytes, b->meta, [&](const Row &r) {
        _rows++;
        _cb.row(encode_row(r, {now_s(), row_utc, _slot, b->meta.step, b->meta.pass}));
        if (b->meta.step >= 0)
          hold.add(r, step, row_utc, emit_step);
      });
      // Path A (and path B for a tap that takes both), unpacked once into a pooled buffer that the Wi-Fi finder and the taps that want it share
      // (read-only, no copies; not unpacked at all when nobody takes it). Wi-Fi frames are stamped on the
      // rows' clock (a row is stamped when its last samples are processed, here, so a frame lands in
      // the row that holds it).
      {
        const bool wifi = _look != Look::off && !b->meta.gapped && (continuous_rate(b->meta.fs) || _look == Look::elrs);
        bool tapping = false, tapping_b = false;
        for (const auto &t : _taps) {
          tapping = tapping || t->accepts(b->meta);
          tapping_b = tapping_b || t->accepts_b(b->meta);
        }
        bool room = false;
        if (wifi) {
          std::lock_guard<std::mutex> l(_wm);
          room = _wq.size() < 1024; // ~200 ms at 40 MS/s, 100 at 80: a burst of traffic is decoded after it, not dropped
          // (an ELRS packet is 16 to 106 banks in a row: once behind, a stretch is dropped, not every other bank)
          if (_look == Look::elrs) {
            if (!room)
              catching_up = true;
            else if (catching_up && _wq.size() >= 512)
              room = false;
            else
              catching_up = false;
          }
        }
        if (wifi && !room)
          _wifi_dropped++;
        const size_t na = b->bytes / 8;
        const auto unpacked = [&](int path) -> Samples {
          auto buf = _samples.get(na);
          Spectrum::unpack(b->data.data(), na, path, b->meta.cu, buf->data());
          return buf;
        };
        const Samples a = room || tapping ? unpacked(0) : Samples{}, pb = tapping_b ? unpacked(1) : Samples{};
        for (const auto &t : _taps)
          t->push(a, b->meta, pb);
        if (room) {
          WifiChunk w{a, now_s(), b->meta.t_utc + static_cast<double>(na) / b->meta.fs, b->meta.fs, b->meta.centre_hz, b->meta.gen, b->meta.seq};
          std::lock_guard<std::mutex> l(_wm);
          _wq.push_back(std::move(w));
          _wcv.notify_one();
        }
      }
      // Every file has one centre, one rate, one gain and no gaps. Banks of the run the recording belongs
      // to go in; older ones (still queued from before a retune) are skipped, and so are banks at another
      // gain before the first one (a gain change the stream applies while it runs, still on its way); a
      // newer run, a gain change, or a gap in the bank sequence (the DSP fell behind and the ring dropped
      // banks), ends the file.
      // read _recording before _rec_id: start() bumps the id before setting _recording, so a bank that
      // sees the recording also sees its id
      const bool recording = _recording;
      if (_rec_id != rec_seen) { // a new recording: its first bank starts the sequence
        rec_seen = _rec_id;
        rec_next = 0;
      }
      if (!recording) {
        rec_next = 0;
      } else if (gen > _rec_gen) {
        request_stop(cfg != _rec_cfg ? "settings changed" : "the stream restarted after a fault");
      } else if (const double g = _rec_gain; gen == _rec_gen && g >= 0 && std::abs(b->meta.gain_db - g) > 0.01) {
        if (rec_next)
          request_stop("settings changed (gain)");
      } else if (gen == _rec_gen && rec_next && b->meta.seq != rec_next) {
        request_stop("samples were lost (the computer could not keep up); the file ends before the gap");
      } else if (gen == _rec_gen) {
        rec_next = b->meta.seq + 1;
        // (the words: the recorder unpacks SigMF's path itself; a push refused for neither reason is a
        // recording that was just stopped)
        if (!_rec.push(b->data.data(), b->bytes) && (_rec.failed() || _rec.dropped()))
          request_stop(_rec.failed() ? "the recording could not be written"
                                     : "the disk could not keep up; the file ends before the first lost sample");
      }
      _ring.release(b);
      busy += std::chrono::duration<double>(clk::now() - t0).count();
    }
    const double el = std::chrono::duration<double>(clk::now() - win).count();
    if (el >= 1.0) {
      _dsp_load = busy / el;
      busy = 0;
      win = clk::now();
    }
  }
}

} // namespace studio
