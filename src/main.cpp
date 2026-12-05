// SPDX-License-Identifier: GPL-2.0-only
// wsdr-studiod — the wsdr-studio backend: owns the adapter (via wifi-sdr/devourer), computes the
// spectrum and serves the web UI on http://127.0.0.1:PORT/ to the desktop shell (desktop/, Electron).
// See server.h for the security model.
//
//   wsdr-studiod --ui-pipe [options]   started by the desktop shell: prints {"port","token"} as one JSON
//       line on stdout and exits when stdin closes. If an instance is already running it prints that
//       one's port and token with "attached":true and exits.
//   wsdr-studiod [options]             server only (scripts, tests); the token is in the instance file
//   options: [--port 8073] [--web DIR] [--pid 0xb812] [--freq 5190e6] [--rate 40] [--record-dir DIR]
//            [--no-usb3] (leave an 8812BU at USB 2; by default Start switches it to USB 3)
//            [--dev-origin http://localhost:5173]
//            [--hub] (also serve nodes on the LAN, TCP/UDP 8090) [--node] (join the hub whose beacon is heard)
//            [--node-url ws://HOST:8090] (join that hub) [--lan-token FILE] (the shared secret; lan_auth.h)
//   wsdr-studiod --headless-seconds 20 --pid 0xb812 [--freq ..] [--rate ..] [--fft 8192]
//       engine + DSP only (no server); prints status JSON each second and a summary.
#include <fcntl.h>
#include <signal.h>
#include <sys/prctl.h>
#include <sys/stat.h>
#include <unistd.h>

#include <boost/asio/io_context.hpp>
#include <boost/asio/post.hpp>
#include <boost/asio/signal_set.hpp>
#include <boost/asio/steady_timer.hpp>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <map>
#include <optional>
#include <random>
#include <set>
#include <string>
#include <thread>
#include <vector>

#include "engine.h"
#include "lan.h"
#include "lan_auth.h"
#include "planner.h"
#include "protocol.h"
#include "server.h"

using namespace studio;
namespace fs = std::filesystem;
namespace net = boost::asio;

namespace {

struct Args {
  uint16_t port = 8073;
  bool ui_pipe = false;
  bool usb3 = true; // switch an 8812BU found at USB 2 to USB 3 at Start
  std::string web, record_dir;
  std::vector<std::string> dev_origins;
  uint16_t pid = 0;
  double freq = 0, rate_msps = 0, headless = 0;
  int fft = 0;
  bool hub = false, node = false; // docs/MULTISTATION.md step 4 (lan.h)
  std::string node_url, lan_token;
};

int rate_sel_for(double msps) {
  int best = 5;
  for (int r = 1; r <= 5; r++)
    if (std::abs(80.0 / (1 << r) - msps) < std::abs(80.0 / (1 << best) - msps))
      best = r;
  return best;
}

std::string exe_dir() {
  std::error_code ec;
  return fs::read_symlink("/proc/self/exe", ec).parent_path().string();
}

std::string default_webroot() {
  for (const fs::path &p : {fs::path(exe_dir()) / "../share/wsdr-studio/web", fs::path(WSDR_STUDIO_SOURCE_DIR) / "web/dist"}) {
    std::error_code ec;
    if (fs::exists(p / "index.html", ec))
      return fs::weakly_canonical(p, ec).string();
  }
  return (fs::path(WSDR_STUDIO_SOURCE_DIR) / "web/dist").string();
}

std::string data_dir() {
  const char *x = std::getenv("XDG_DATA_HOME");
  const char *h = std::getenv("HOME");
  return x && *x ? std::string(x) + "/wsdr-studio" : std::string(h ? h : "/tmp") + "/.local/share/wsdr-studio";
}

// Private per-user file "pid port token" for the running instance (never in a shared /tmp).
std::string private_dir();
std::string instance_file() { return private_dir() + "/instance"; }

bool write_instance(const std::string &text) {
  const int fd = ::open(instance_file().c_str(), O_WRONLY | O_CREAT | O_TRUNC | O_NOFOLLOW | O_CLOEXEC, 0600);
  if (fd < 0)
    return false;
  ::fchmod(fd, 0600);
  const bool ok = ::write(fd, text.data(), text.size()) == static_cast<ssize_t>(text.size());
  ::close(fd);
  return ok;
}

struct Instance {
  long pid;
  unsigned port;
  std::string token;
};
// The running instance from the instance file, if its pid is alive, ours, and wsdr-studiod (a stale
// file after a crash is ignored).
std::optional<Instance> running_instance() {
  std::ifstream f(instance_file());
  long pid = 0;
  unsigned port = 0;
  std::string token;
  if (!(f >> pid >> port >> token) || port == 0 || port > 65535 || pid <= 0)
    return {};
  struct stat ps {};
  const std::string proc = "/proc/" + std::to_string(pid);
  std::ifstream comm(proc + "/comm");
  std::string name;
  if (::stat(proc.c_str(), &ps) != 0 || ps.st_uid != getuid() || !std::getline(comm, name) || name != "wsdr-studiod")
    return {};
  return Instance{pid, port, token};
}

// Remove the instance file only if it still describes us (another instance may have replaced it).
void remove_instance_if_ours(const std::string &token) {
  std::ifstream f(instance_file());
  long pid = 0;
  unsigned port = 0;
  std::string t;
  if (f >> pid >> port >> t && t == token) {
    std::error_code ec;
    fs::remove(instance_file(), ec);
  }
}

// Private per-user directory for the instance file (0700).
std::string private_dir() {
  const char *r = std::getenv("XDG_RUNTIME_DIR");
  const char *h = std::getenv("HOME");
  const std::string dir = r && *r ? std::string(r) + "/wsdr-studio" : std::string(h ? h : ".") + "/.cache/wsdr-studio";
  std::error_code ec;
  fs::create_directories(dir, ec);
  ::chmod(dir.c_str(), 0700);
  return dir;
}

bool parse(int argc, char **argv, Args &a) try {
  for (int i = 1; i < argc; i++) {
    const std::string k = argv[i];
    auto v = [&]() -> std::string { return i + 1 < argc ? argv[++i] : ""; };
    if (k == "--port") {
      const int p = std::stoi(v());
      if (p < 1 || p > 65535 - 9)
        throw std::invalid_argument("port");
      a.port = static_cast<uint16_t>(p);
    }
    else if (k == "--ui-pipe") a.ui_pipe = true;
    else if (k == "--no-usb3") a.usb3 = false;
    else if (k == "--web") a.web = v();
    else if (k == "--record-dir") a.record_dir = v();
    else if (k == "--dev-origin") a.dev_origins.push_back(v());
    else if (k == "--pid") a.pid = static_cast<uint16_t>(std::stoul(v(), nullptr, 0));
    else if (k == "--freq") a.freq = std::stod(v());
    else if (k == "--rate") a.rate_msps = std::stod(v());
    else if (k == "--fft") a.fft = std::stoi(v());
    else if (k == "--headless-seconds") a.headless = std::stod(v());
    else if (k == "--hub") a.hub = true;
    else if (k == "--node") a.node = true;
    else if (k == "--node-url") a.node = true, a.node_url = v();
    else if (k == "--lan-token") a.lan_token = v();
    else if (k == "-h" || k == "--help") return false;
    else {
      std::fprintf(stderr, "unknown option %s\n", k.c_str());
      return false;
    }
  }
  if (a.hub && a.node) {
    std::fprintf(stderr, "--hub and --node exclude each other (a hub runs its own adapters already)\n");
    return false;
  }
  if (!a.node_url.empty() && !valid_hub_url(a.node_url)) {
    std::fprintf(stderr, "--node-url must be ws://HOST[:PORT]\n");
    return false;
  }
  return true;
} catch (const std::exception &) {
  std::fprintf(stderr, "bad option value\n");
  return false;
}

json open_cmd(const Args &a) {
  json c = {{"cmd", "open"}, {"pid", a.pid}, {"id", 0}};
  if (a.freq > 0)
    c["freq"] = a.freq;
  if (a.rate_msps > 0)
    c["rate_sel"] = rate_sel_for(a.rate_msps);
  // From the command line, rates the link cannot carry fall back to the fastest continuous one (the
  // 8812CU's gapped spans are chosen in the app, where they are labelled).
  c["allow_gapped"] = false;
  c["usb3"] = a.usb3;
  if (wsdr::jaguar3_pid(a.pid) && a.rate_msps > 5)
    std::fprintf(stderr, "wsdr-studiod: the 8812CU / 8812EU stream up to 5 MS/s; wider spans (gapped) are in Span / rate\n");
  return c;
}

int run_headless(const Args &a) {
  if (!a.pid) {
    std::fprintf(stderr, "--headless-seconds needs --pid\n");
    return 2;
  }
  std::atomic<uint64_t> frames{0}, bytes{0};
  Engine eng({[&](std::vector<uint8_t> &&f) { frames++; bytes += f.size(); },
              [&](const json &e) {
                if (e.value("type", "") != "status")
                  std::printf("%s\n", e.dump().c_str());
              }},
             a.record_dir.empty() ? data_dir() + "/recordings" : a.record_dir);
  if (a.fft)
    eng.submit({{"cmd", "dsp"}, {"fft", a.fft}}, nullptr);
  std::atomic<int> open_rc{-1};
  eng.submit(open_cmd(a), [&](const json &r) {
    std::printf("%s\n", r.dump().c_str());
    open_rc = r.value("type", "") == "ack" ? 0 : 1;
  });
  while (open_rc < 0)
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  if (open_rc != 0)
    return 3;
  const auto t0 = std::chrono::steady_clock::now();
  uint64_t f0 = 0;
  while (std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() < a.headless) {
    std::this_thread::sleep_for(std::chrono::seconds(1));
    eng.poll();
    json s = eng.status();
    s["row_frames_per_s"] = frames - f0;
    f0 = frames;
    std::printf("%s\n", s.dump().c_str());
    std::fflush(stdout);
  }
  const json s = eng.status();
  std::printf("{\"ev\":\"headless\",\"rows\":%llu,\"frames\":%llu,\"bytes_per_s\":%.0f,\"ring_dropped\":%llu,"
              "\"dsp_load\":%.3f,\"state\":%s}\n",
              static_cast<unsigned long long>(eng.rows_emitted()), static_cast<unsigned long long>(frames.load()),
              bytes / a.headless, static_cast<unsigned long long>(eng.ring_dropped()), eng.dsp_load(),
              s["state"].dump().c_str());
  // A lost or failed adapter is closed by the engine, which leaves its reason in "error".
  const bool failed = s["state"] != "open" || !s.value("error", std::string()).empty();
  return failed ? 1 : 0;
}

} // namespace

int main(int argc, char **argv) {
  Args a;
  if (!parse(argc, argv, a)) {
    std::fprintf(stderr, "usage: wsdr-studiod [--ui-pipe] [--port N] [--web DIR] [--pid 0xb812|0xc812|0xa81a] [--freq HZ] "
                         "[--rate MSPS] [--record-dir DIR] [--no-usb3] [--hub | --node | --node-url ws://HOST:8090] "
                         "[--lan-token FILE] | --headless-seconds N --pid ...\n");
    return 2;
  }
  if (!a.record_dir.empty()) {
    std::error_code ec;
    a.record_dir = fs::absolute(a.record_dir, ec).string();
  }
  if (a.headless > 0)
    return run_headless(a);
  std::string lan_secret;
  if (a.hub || a.node) { // (before anything starts: a missing secret is a usage error)
    std::string err;
    if (!load_lan_token(a.lan_token.empty() ? default_lan_token_file() : a.lan_token, a.hub, lan_secret, err)) {
      std::fprintf(stderr, "wsdr-studiod: %s\n", err.c_str());
      return 2;
    }
  }

  // Single instance (one process owns the adapters): the shell attaches to a running one.
  if (const auto inst = running_instance()) {
    if (a.ui_pipe) {
      std::printf("%s\n",
                  json{{"port", inst->port}, {"token", inst->token}, {"pid", inst->pid}, {"attached", true}}.dump().c_str());
      std::fflush(stdout);
      return 0;
    }
    std::fprintf(stderr, "wsdr-studiod: already running (pid %ld, port %u)\n", inst->pid, inst->port);
    return 1;
  }
  ::signal(SIGPIPE, SIG_IGN); // a closed stdout/stderr (the shell is gone) must not kill a finalising recording
  static std::atomic<bool> finished{false};
  if (a.ui_pipe) {
    prctl(PR_SET_PDEATHSIG, SIGTERM); // backup: the shell died (its pipe to our stdin also closes)
    // The shell stops us by closing our stdin; started now, so a shell that is already gone is noticed.
    std::thread([] {
      char b[256];
      while (::read(0, b, sizeof b) > 0) {
      }
      if (!finished)
        ::kill(::getpid(), SIGTERM);
    }).detach();
  }

  net::io_context io;
  ServerOptions so;
  so.token = random_hex(16);
  so.webroot = a.web.empty() ? default_webroot() : a.web;
  so.extra_origins = a.dev_origins;
  std::unique_ptr<Server> srv;
  // Engines ("streams"), each owning at most one adapter. Streams 0 and 1 are the app's views A and B and
  // always exist; an "open" naming another stream (up to kMaxStreams - 1) creates that engine (each holds
  // a 32 MiB bank ring, so only when it opens an adapter), and every other command to a stream that does
  // not exist is refused. Commands name their stream ("stream", or "slot" as the app sends it; default 0);
  // events carry it as both; row frames in their header (protocol.h). An engine's adapter is known by its
  // efuse MAC ("caps": "mac") wherever it is plugged.
  constexpr int kSlots = 2; // (kMaxStreams: protocol.h)
  std::map<int, std::unique_ptr<Engine>> engs; // (I/O thread only, like every use of it below)
  // Step 4 (lan.h): a hub relays its nodes' streams as streams kFirstRemoteStream and up. A node's link to
  // its hub is one more client of srv once it is up.
  std::unique_ptr<Hub> hub;
  std::unique_ptr<NodeLink> link;
  const auto streams = [&] {
    json ids = json::array();
    for (const auto &kv : engs)
      ids.push_back(kv.first);
    if (hub)
      for (int s : hub->streams())
        ids.push_back(s);
    return ids;
  };
  const auto tagged = [](json e, int stream) {
    e["slot"] = stream;
    e["stream"] = stream;
    return dump_safe(e);
  };
  const auto claims = std::make_shared<Claims>();
  const auto add_engine = [&](int i) {
    engs[i] = std::make_unique<Engine>(
        Engine::Callbacks{[&](std::vector<uint8_t> &&f) { srv->broadcast_binary(std::move(f)); },
                          [&, i](const json &e) {
                            // the adapter list is everyone's; the rest is this stream's
                            srv->broadcast_text(e.value("type", "") == "devices" ? e.dump() : tagged(e, i));
                          }},
        a.record_dir.empty() ? data_dir() + "/recordings" : a.record_dir, i, claims);
    engs[i]->set_usb3_default(a.usb3); // also for Start pressed in the app
  };
  // The planner (planner.h, MULTISTATION.md step 5): {"cmd":"plan","stretches":[[lo,hi],...],"period_ms":P}
  // shares a range between the fleet's adapters (this host's streams kSlots.. and the hub's nodes'; never
  // views A and B), sweeping on one grid, and plans again (a new version) whenever that set of adapters
  // changes; {"cmd":"plan","stop":true} ends it.
  struct ActivePlan {
    bool on = false;
    std::vector<std::pair<double, double>> stretches;
    double period_ms = 300;
    int version = 0;
    std::string sig; // the adapters it was made for
    json event;      // the last "plan" event, for a new client
  } pl;
  pl.event = {{"type", "plan"}, {"on", false}};
  // The adapters a plan may use now: open, with their widest continuous span (at most 40 MHz), and
  // their part of the signature that notices a change.
  const auto plan_adapters = [&] {
    std::vector<std::pair<PlanAdapter, std::string>> v;
    const auto add = [&](int s, const json &c) {
      try {
        double fs = 0;
        for (const auto &r : c.value("rates", json::array()))
          if (r.is_object() && !r.value("gapped", false))
            fs = std::max(fs, r.value("fs", 0.0));
        if (fs < 1e6)
          return;
        const bool eu = c.value("pid", 0) == 0xa81a; // (the 8812EU receives 5 GHz only)
        v.push_back({PlanAdapter{s, std::min(fs, 40e6), !eu, true}, std::to_string(s) + ":" + std::to_string(fs) + ":" + c.value("mac", "")});
      } catch (const json::exception &) { // (a node's caps of the wrong shape: not an adapter to plan with)
      }
    };
    for (const auto &[i, e] : engs) // (the fleet: never views A and B, streams 0 .. kSlots-1)
      if (const json c = e->caps(); i >= kSlots && c.value("open", false))
        add(i, c);
    if (hub)
      for (const auto &[s, c] : hub->adapters())
        add(s, c);
    return v;
  };
  // A command to a stream, here or on a node; an error is logged (the plan goes on without it).
  const auto send_to = [&](int stream, json cmd) {
    const auto done = [stream](const json &r) {
      if (r.value("type", "") == "error")
        std::fprintf(stderr, "wsdr-studiod: plan: stream %d: %s\n", stream, r.value("msg", "").c_str());
    };
    if (stream >= kFirstRemoteStream) {
      if (hub && hub->has_stream(stream))
        hub->submit(stream, std::move(cmd), done);
    } else if (engs.count(stream)) {
      engs[stream]->submit(std::move(cmd), done);
    }
  };
  // Streams told to stop sweeping while their node was away: told again once it is back.
  std::set<int> stop_owed;
  // Clients that show the fleet ({"cmd":"fleet","watch":true}): the hub's nodes send rows only while one does
  // (~5.6 Mbit/s per node adapter at 40 MS/s, of no use to a client showing its own views).
  std::map<const WsClient *, std::weak_ptr<WsClient>> fleet_watch;
  const auto fleet_watched = [&] {
    for (auto it = fleet_watch.begin(); it != fleet_watch.end();)
      it = it->second.expired() ? fleet_watch.erase(it) : std::next(it); // (gone without saying so)
    return !fleet_watch.empty();
  };
  const auto stop_sweep = [&](int stream) {
    if (stream >= kFirstRemoteStream && !(hub && hub->reachable(stream)))
      stop_owed.insert(stream);
    else
      send_to(stream, {{"cmd", "sweep"}, {"stream", stream}, {"centres", json::array()}});
  };
  const auto apply_plan = [&] {
    // adapters of the plan before this one, and every adapter that could take a share (one sweeping on
    // its own too): those that get no share now stop
    std::set<int> before;
    for (const auto &a : pl.event.value("assignments", json::array()))
      before.insert(a.value("stream", -1));
    const bool g24 = !pl.stretches.empty() && pl.stretches.front().first < 3.7e9;
    std::vector<PlanAdapter> ad;
    std::string sig;
    for (const auto &[a, part] : plan_adapters()) {
      ad.push_back(a), sig += part + ";";
      if (g24 ? a.has24 : a.has5)
        before.insert(a.stream);
    }
    pl.sig = sig;
    const auto as = plan(pl.stretches, ad);
    pl.version++;
    const double t0 = std::floor(std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count()) + 2;
    json list = json::array();
    size_t most = 0;
    for (const auto &x : as) {
      before.erase(x.stream);
      stop_owed.erase(x.stream);
      json c = json::array();
      for (double f : x.centres)
        c.push_back(f);
      most = std::max(most, x.centres.size());
      list.push_back({{"stream", x.stream}, {"lo", x.lo}, {"hi", x.hi}, {"fs", x.fs}, {"rate_sel", x.rate_sel}, {"centres", c}});
      send_to(x.stream, {{"cmd", "set"}, {"stream", x.stream}, {"freq", x.centres.front()}, {"rate_sel", x.rate_sel}, {"wide", true},
                         {"assignment", pl.version}});
      // more than one step: it sweeps on the plan's grid (all adapters change step together); one: it stares
      send_to(x.stream, x.centres.size() > 1
                            ? json{{"cmd", "sweep"}, {"stream", x.stream}, {"centres", c}, {"period_ms", pl.period_ms}, {"t0", t0},
                                   {"assignment", pl.version}}
                            : json{{"cmd", "sweep"}, {"stream", x.stream}, {"centres", json::array()}, {"assignment", pl.version}});
    }
    for (int s : before)
      stop_sweep(s);
    pl.event = {{"type", "plan"}, {"on", true}, {"version", pl.version}, {"period_ms", pl.period_ms},
                {"revisit_s", static_cast<double>(most) * pl.period_ms / 1e3}, {"stretches", pl.stretches}, {"assignments", list}};
    srv->broadcast_text(dump_safe(pl.event));
  };
  const auto stop_plan = [&] {
    if (pl.on)
      for (const auto &a : pl.event.value("assignments", json::array()))
        stop_sweep(a.value("stream", -1));
    pl.on = false;
    pl.event = {{"type", "plan"}, {"on", false}, {"version", pl.version}};
    srv->broadcast_text(dump_safe(pl.event));
  };
  Server::Handlers h;
  h.on_open = [&](const Server::ClientPtr &c) {
    std::weak_ptr<WsClient> w = c;
    const char *home = std::getenv("HOME");
    srv->send_text(w, json{{"type", "hello"}, {"version", kProtocolVersion}, {"app", "wsdr-studio"}, {"home", home ? home : ""},
                           {"slots", kSlots}, {"streams", streams()}, {"max_streams", kMaxStreams}}.dump());
    engs[0]->submit({{"cmd", "scan"}}, nullptr); // broadcasts "devices"; USB enumeration stays off the I/O thread
    for (const auto &[i, e] : engs) {
      srv->send_text(w, tagged(e->caps(), i));
      srv->send_text(w, tagged(e->settings(), i));
      srv->send_text(w, tagged(e->status(), i));
      for (const json &t : e->tap_status())
        srv->send_text(w, tagged(t, i));
    }
    if (hub)
      for (std::string &l : hub->snapshot())
        srv->send_text(w, std::move(l));
    srv->send_text(w, dump_safe(pl.event));
  };
  h.on_text = [&](const Server::ClientPtr &c, const std::string &t) {
    try {
      std::weak_ptr<WsClient> w = c;
      json cmd = json::parse(t, nullptr, false);
      if (cmd.is_discarded() || !cmd.is_object()) {
        srv->send_text(w, json{{"type", "error"}, {"kind", "bad_request"}, {"msg", "not a JSON object"}}.dump());
        return;
      }
      const auto reply = [&srv, w](const json &r) { srv->send_text(w, dump_safe(r)); };
      const auto refuse = [&](const std::string &kind, const std::string &msg) {
        json e = {{"type", "error"}, {"kind", kind}, {"msg", msg}};
        if (cmd.contains("id"))
          e["id"] = cmd["id"];
        reply(e);
      };
      if (!cmd.contains("cmd") || !cmd["cmd"].is_string())
        return refuse("bad_request", "cmd must be a string");
      const std::string name = cmd["cmd"];
      if (name.rfind('_', 0) == 0)
        return refuse("bad_request", "unknown command"); // internal commands (_lost, _rec_stop) are the engine's own
      if (name == "fleet") { // {"cmd":"fleet","watch":bool}: this client shows the fleet (its nodes' rows flow)
        if (cmd.value("watch", false))
          fleet_watch[c.get()] = c;
        else
          fleet_watch.erase(c.get());
        if (hub)
          hub->want_rows(fleet_watched());
        json r = {{"type", "ack"}, {"cmd", "fleet"}};
        if (cmd.contains("id"))
          r["id"] = cmd["id"];
        return srv->send_text(c, r.dump());
      }
      if (name == "rows") { // this client's row frames on or off (a hub pauses its nodes' rows: lan.h)
        srv->set_rows(c, !cmd.contains("on") || !cmd["on"].is_boolean() || cmd["on"].get<bool>());
        json r = {{"type", "ack"}, {"cmd", "rows"}};
        if (cmd.contains("id"))
          r["id"] = cmd["id"];
        return reply(r);
      }
      if (name == "plan") {
        json r = {{"type", "ack"}, {"cmd", "plan"}};
        if (cmd.contains("id"))
          r["id"] = cmd["id"];
        if (cmd.contains("stop") && cmd["stop"].is_boolean() && cmd["stop"].get<bool>()) {
          stop_plan();
          return reply(r);
        }
        // stretches: whole Hz, each within 2.3-2.6 GHz or 5.0-6.2 GHz (all in the same one), at least 1 MHz;
        // sorted, and ones that overlap merged
        std::vector<std::pair<double, double>> st;
        bool ok = cmd.contains("stretches") && cmd["stretches"].is_array() && !cmd["stretches"].empty() && cmd["stretches"].size() <= 16;
        for (const auto &x : ok ? cmd["stretches"] : json::array()) {
          if (!x.is_array() || x.size() != 2 || !x[0].is_number() || !x[1].is_number()) {
            ok = false;
            break;
          }
          const double lo = std::round(x[0].get<double>()), hi = std::round(x[1].get<double>());
          const bool g24 = lo >= 2.3e9 && hi <= 2.6e9, g5 = lo >= 5.0e9 && hi <= 6.2e9;
          if (!(g24 || g5) || hi - lo < 1e6 || (!st.empty() && (st.front().first < 3.7e9) != g24)) {
            ok = false;
            break;
          }
          st.emplace_back(lo, hi);
        }
        if (!ok)
          return refuse("bad_request", "stretches must be 1..16 [lo, hi] pairs in Hz, at least 1 MHz, all within 2.3-2.6 or 5.0-6.2 GHz");
        std::sort(st.begin(), st.end());
        std::vector<std::pair<double, double>> merged;
        for (const auto &x : st)
          if (!merged.empty() && x.first <= merged.back().second)
            merged.back().second = std::max(merged.back().second, x.second);
          else
            merged.push_back(x);
        st = std::move(merged);
        const double period = cmd.contains("period_ms") && cmd["period_ms"].is_number() ? cmd["period_ms"].get<double>() : 300;
        if (period < 100 || period > 60000)
          return refuse("bad_request", "period_ms must be 100..60000");
        pl.stretches = std::move(st);
        pl.period_ms = period;
        pl.on = true;
        apply_plan();
        r["version"] = pl.version;
        r["assignments"] = pl.event["assignments"];
        return reply(r);
      }
      int stream = 0;
      for (const char *k : {"stream", "slot"}) {
        if (!cmd.contains(k))
          continue;
        if (!cmd[k].is_number_integer() || cmd[k].get<int>() < 0 || cmd[k].get<int>() >= kFirstRemoteStream + kMaxRemoteStreams)
          return refuse("bad_request", std::string(k) + " must be 0.." + std::to_string(kMaxStreams - 1) +
                                           (hub ? " or a node's stream" : ""));
        stream = cmd[k].get<int>();
      }
      if (cmd.contains("stream") && cmd.contains("slot") && cmd["stream"] != cmd["slot"])
        return refuse("bad_request", "stream and slot name different engines");
      if (stream >= kFirstRemoteStream) {
        if (!hub || !hub->has_stream(stream))
          return refuse("closed", "no stream " + std::to_string(stream));
        return hub->submit(stream, std::move(cmd), reply); // (its node answers)
      }
      if (!engs.count(stream)) {
        if (name != "open")
          return refuse("closed", "no stream " + std::to_string(stream) + " (an open creates it)");
        add_engine(stream);
        srv->broadcast_text(tagged(engs[stream]->caps(), stream)); // a new stream: every client learns of it
        // an open that fails takes the stream away again (an engine holds a ~32 MiB ring and 4 threads:
        // failed opens must not pile them up); its reply comes on the engine's thread, the I/O thread
        // removes it
        Engine *const made = engs[stream].get();
        return made->submit(std::move(cmd), [&, reply, stream, made](const json &r) {
          reply(r);
          if (r.value("type", "") == "error")
            net::post(io, [&, stream, made] {
              if (const auto it = engs.find(stream); it != engs.end() && it->second.get() == made && !made->caps().value("open", false)) {
                engs.erase(it);
                srv->broadcast_text(tagged({{"type", "caps"}, {"open", false}}, stream));
              }
            });
        });
      }
      // (a reply may carry a path with bytes that are not UTF-8: replaced, never thrown on)
      engs[stream]->submit(std::move(cmd), reply);
    } catch (const json::exception &e) { // (a malformed command is refused, never the end of the process)
      srv->send_text(c, dump_safe({{"type", "error"}, {"kind", "bad_request"}, {"msg", e.what()}}));
    }
  };
  std::string err;
  bool ok = false;
  for (int k = 0; k < 10 && !ok; k++) {
    so.port = static_cast<uint16_t>(a.port + k);
    srv = std::make_unique<Server>(io, so, h);
    ok = srv->listen(err);
  }
  if (!ok) {
    std::fprintf(stderr, "wsdr-studiod: cannot listen on 127.0.0.1:%u..%u: %s\n", a.port, a.port + 9, err.c_str());
    return 1;
  }
  if (a.hub) { // (before the engines: their callbacks may run as soon as they exist)
    hub = std::make_unique<Hub>(io, lan_secret,
                                Hub::Callbacks{[&](std::string t) { srv->broadcast_text(std::move(t)); },
                                               [&](std::vector<uint8_t> &&f) { srv->broadcast_binary(std::move(f)); }});
    if (!hub->listen(err)) {
      std::fprintf(stderr, "wsdr-studiod: --hub: cannot listen on TCP/UDP %u: %s\n", kLanPort, err.c_str());
      return 1;
    }
    std::fprintf(stderr, "wsdr-studiod: hub %s: nodes join on TCP %u (beacon UDP %u)\n", hub->id().c_str(), kLanPort, kLanPort);
  }
  if (a.node) {
    link = std::make_unique<NodeLink>(io, *srv, lan_secret, a.node_url, load_or_create_node_id());
    link->start();
  }
  for (int i = 0; i < kSlots; i++)
    add_engine(i);
  Engine *eng = engs[0].get(); // the command line opens view A

  if (!write_instance(std::to_string(getpid()) + " " + std::to_string(srv->port()) + " " + so.token + "\n"))
    std::fprintf(stderr, "wsdr-studiod: cannot write %s (a second launch will not find this one)\n",
                 instance_file().c_str());
  std::fprintf(stderr, "wsdr-studiod: serving http://127.0.0.1:%u/ from %s\n", srv->port(), so.webroot.c_str());
  if (a.pid) // (no client is there yet for the reply: a failure goes to stderr and the view's status)
    eng->submit(open_cmd(a), [eng](const json &r) {
      if (r.value("type", "") != "error")
        return;
      const std::string msg = "--pid/--freq/--rate: " + r.value("msg", "");
      std::fprintf(stderr, "wsdr-studiod: %s\n", msg.c_str());
      eng->note_failure(msg);
    });

  net::signal_set sig(io, SIGINT, SIGTERM, SIGHUP); // SIGHUP: the terminal closed; finalise cleanly
  sig.async_wait([&](const boost::system::error_code &, int) { io.stop(); });

  if (a.ui_pipe) {
    // The shell reads this one line (a private pipe: the token is never on a command line).
    std::printf("%s\n", json{{"port", srv->port()}, {"token", so.token}}.dump().c_str());
    std::fflush(stdout);
    const int null = ::open("/dev/null", O_WRONLY | O_CLOEXEC); // nothing else may reach that pipe
    if (null >= 0) {
      ::dup2(null, 1);
      ::close(null);
    }
  }

  // 2 Hz status to all clients.
  net::steady_timer tick(io);
  std::function<void()> on_tick = [&] {
    tick.expires_after(std::chrono::milliseconds(500));
    tick.async_wait([&](const boost::system::error_code &ec) {
      if (ec)
        return;
      if (hub)
        hub->want_rows(fleet_watched()); // (nobody shows the fleet: the nodes pause their rows)
      try {
        if (pl.on) { // an adapter came or went (plugged, unplugged, a node joined or left): plan again
          std::string sig;
          for (const auto &[a, part] : plan_adapters())
            sig += part + ";";
          if (sig != pl.sig)
            apply_plan();
        }
        for (auto it = stop_owed.begin(); it != stop_owed.end();) // (its node is back: stop it now)
          if (hub && hub->reachable(*it)) {
            send_to(*it, {{"cmd", "sweep"}, {"stream", *it}, {"centres", json::array()}});
            it = stop_owed.erase(it);
          } else {
            ++it;
          }
      } catch (const std::exception &x) {
        std::fprintf(stderr, "wsdr-studiod: plan: %s\n", x.what());
      }
      for (const auto &[i, e] : engs) {
        e->poll(); // notices an unplugged adapter
        if (srv->clients()) {
          json st = e->status();
          st["client_drops"] = srv->frames_dropped();
          srv->broadcast_text(tagged(st, i));
        }
      }
      on_tick();
    });
  };
  on_tick();
  io.run();
  finished = true; // a late stdin EOF must not signal us during the shutdown below

  remove_instance_if_ours(so.token);
  for (auto &kv : engs)
    kv.second.reset(); // closes the adapters before the server goes away
  link.reset();
  hub.reset();
  srv.reset();
  return 0;
}
