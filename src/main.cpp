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
//            [--max-cont-msps X] (no faster continuous rate here: faster ones are gapped; by default each
//            adapter on USB 2 measures its link when it opens)
//            [--dev-origin http://localhost:5173]
//            [--hub] (also serve nodes on the LAN, TCP/UDP 8090) [--node] (join the hub whose beacon is heard)
//            [--node-url ws://HOST:8090] (join that hub; a node pairs first: --pair [HOST], lan_auth.h)
//            [--pair-token FILE [--pair-group G]] (a node: a token, readable by G, good only for starting pairing
//            through POST /api/node/pair and .../cancel: a board's own app pairs its node)
//   wsdr-studiod --headless-seconds 20 --pid 0xb812 [--freq ..] [--rate ..] [--fft 8192]
//       engine + DSP only (no server); prints status JSON each second and a summary.
#include <fcntl.h>
#include <signal.h>
#include <sys/prctl.h>
#include <sys/resource.h>
#include <grp.h>
#include <sys/stat.h>
#include <unistd.h>

#include <boost/asio/io_context.hpp>
#include <boost/asio/post.hpp>
#include <boost/asio/signal_set.hpp>
#include <boost/asio/steady_timer.hpp>
#include <boost/asio/ip/tcp.hpp>
#include <boost/beast/core.hpp>
#include <boost/beast/http.hpp>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <future>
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

constexpr int kDefaultPort = 8073, kPortsTried = 10; // the UI server: 8073, or the next free one of ten

struct Args {
  uint16_t port = kDefaultPort;
  bool ui_pipe = false;
  bool usb3 = true; // switch an 8812BU found at USB 2 to USB 3 at Start
  double max_cont_msps = 0; // the fastest continuous rate on this host (0: as each adapter's link measures)
  std::string web, record_dir;
  std::vector<std::string> dev_origins;
  uint16_t pid = 0;
  double freq = 0, rate_msps = 0, headless = 0;
  int fft = 0;
  bool hub = false, node = false; // docs/MULTISTATION.md step 4 (lan.h)
  std::string node_url;
  std::string pair_token, pair_group; // a node: the pair token's file (0640, for this group) for a board's own app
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
    else if (k == "--max-cont-msps") a.max_cont_msps = std::stod(v());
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
    else if (k == "--pair-token") a.pair_token = v();
    else if (k == "--pair-group") a.pair_group = v();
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
    std::fprintf(stderr, "--node-url must be ws://HOST[:PORT] or HOST[:PORT]\n");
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
  eng.set_continuous_limit(a.max_cont_msps * 1e6);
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

// One request to the running backend's API on 127.0.0.1:port; its JSON answer with "http": the status.
// Throws when nothing answers there.
json local_api(int port, boost::beast::http::verb v, const std::string &target, std::chrono::milliseconds limit = std::chrono::seconds(5)) {
  namespace beast = boost::beast;
  namespace http = beast::http;
  net::io_context io;
  beast::tcp_stream st(io);
  st.expires_after(limit);
  st.connect(net::ip::tcp::endpoint(net::ip::make_address("127.0.0.1"), static_cast<uint16_t>(port)));
  http::request<http::string_body> req{v, target, 11};
  req.set(http::field::host, "127.0.0.1:" + std::to_string(port));
  req.prepare_payload();
  http::write(st, req);
  beast::flat_buffer b;
  http::response<http::string_body> res;
  http::read(st, b, res);
  json j = json::parse(res.body(), nullptr, false);
  if (!j.is_object())
    j = json::object();
  j["http"] = res.result_int();
  return j;
}

// wsdr-studiod --node-status: the running node's state in words (any user: GET /api/node is open on this
// host). It answers on 8073 or the next free port (Server). Exit 1 when no node answers.
int node_status() {
  for (int port = kDefaultPort; port < kDefaultPort + kPortsTried; port++) {
    json n;
    try {
      n = local_api(port, boost::beast::http::verb::get, "/api/node", std::chrono::seconds(1));
    } catch (const std::exception &) {
      continue;
    }
    if (n.value("http", 0) != 200 || !n.contains("node"))
      continue;
    const json h = n.value("hub", json::object());
    const std::string name = h.value("name", ""), host = h.value("host", "");
    if (!n.value("paired", false)) {
      std::printf("paired: no (sudo wsdr-node pair)\n");
    } else {
      std::printf("paired: yes, with %s%s\n", name.empty() ? "a hub" : name.c_str(),
                  host.empty() ? "" : (" (" + host + ")").c_str());
      std::printf("joined: %s\n", h.value("up", false) ? "yes"
                                   : h.contains("error") ? ("no: " + h.value("error", "")).c_str()
                                                        : "no (looking for its hub)");
    }
    std::string l;
    for (const json &d : n.value("adapters", json::array()))
      l += (l.empty() ? "" : ", ") + d.value("chip", std::string("?")) + " " + d.value("mac", "");
    std::printf("adapters lent: %s\n", l.empty() ? "none" : l.c_str());
    return 0;
  }
  std::printf("the node does not answer (not running, or still starting: wsdr-node logs)\n");
  return 1;
}

// wsdr-studiod --pair [HOST]: pairs this node. With a node running (the service, as the same user) it asks
// that one (POST /api/node/pair) and follows its steps (GET /api/node); else it pairs itself and keeps the
// secret for the next start. Exit 0 once paired.
int pair_cli(const std::string &host) {
  if (!valid_pair_host(host)) {
    std::fprintf(stderr, "usage: wsdr-studiod --pair [HOST[:PORT]]\n");
    return 2;
  }
  std::string last;
  const auto say = [&](const json &s) { // each step once, in words
    const std::string st = s.value("state", ""), hub = s.value("hub", ""), at = s.value("host", "");
    std::string line;
    if (st == "looking")
      line = "Looking for a hub that is pairing (in the studio: Fleet, Add a node)...";
    else if (st == "code") {
      const std::string c = s.value("code", "");
      line = "Pairing with " + hub + " (" + at + "). Code: " + c.substr(0, 3) + " " + c.substr(3) +
             ". Press Pair in the studio if it shows the same code.";
    } else if (st == "paired")
      line = "Paired with " + hub + ".";
    else if (st == "refused")
      line = hub + " refused.";
    else if (st == "failed")
      line = "Not paired: " + s.value("msg", "") + ".";
    else if (st == "cancelled")
      line = "Pairing cancelled.";
    if (!line.empty() && line != last)
      std::printf("%s\n", line.c_str()), std::fflush(stdout);
    last = line;
  };
  if (const auto inst = running_instance()) {
    namespace http = boost::beast::http;
    try {
      const json r = local_api(inst->port, http::verb::post, "/api/node/pair?t=" + inst->token + (host.empty() ? "" : "&host=" + host));
      if (r.value("http", 0) == 404) {
        std::fprintf(stderr, "wsdr-studiod: the running wsdr-studiod is not a node\n");
        return 1;
      }
      if (r.value("http", 0) != 202) {
        std::fprintf(stderr, "wsdr-studiod: %s\n", r.value("error", "the node did not start pairing").c_str());
        return 1;
      }
      for (const auto end = std::chrono::steady_clock::now() + std::chrono::minutes(3); std::chrono::steady_clock::now() < end;) {
        const json s = local_api(inst->port, http::verb::get, "/api/node").value("pairing", json::object());
        say(s);
        const std::string st = s.value("state", "");
        if (st == "paired" || st == "refused" || st == "failed" || st == "cancelled")
          return st == "paired" ? 0 : 1;
        std::this_thread::sleep_for(std::chrono::milliseconds(300));
      }
      return 1;
    } catch (const std::exception &e) {
      std::fprintf(stderr, "wsdr-studiod: the running node does not answer: %s\n", e.what());
      return 1;
    }
  }
  return pair_with_hub(host, load_or_create_node_id(), say, [](const std::string &secret, const NodeHub &hub, std::string &err) {
           return save_pairing(secret, hub, err);
         })
             ? 0
             : 1;
}

} // namespace

int main(int argc, char **argv) {
  if (argc >= 2 && argc <= 3 && !std::strcmp(argv[1], "--pair"))
    return pair_cli(argc == 3 ? argv[2] : "");
  if (argc == 2 && !std::strcmp(argv[1], "--node-status"))
    return node_status();
  if (argc == 3 && !std::strcmp(argv[1], "--check-hub-url")) // (wsdr-node hub: before it is kept)
    return valid_hub_url(argv[2]) ? 0 : 1;
  if (argc == 2 && !std::strcmp(argv[1], "--measure-fft")) { // (Spectrum::warm_plans' child: no hardware)
    prctl(PR_SET_PDEATHSIG, SIGKILL);  // (not left measuring when the backend is gone)
    setpriority(PRIO_PROCESS, 0, 10); // (below the streams it runs beside)
    std::fputs(studio::Spectrum::measure_plans().c_str(), stdout);
    return 0;
  }
  studio::Spectrum::measure_in_child = true; // (this program answers --measure-fft, above)
  studio::Spectrum::wisdom_dir = studio::cache_dir();
  Args a;
  if (!parse(argc, argv, a)) {
    std::fprintf(stderr, "usage: wsdr-studiod [--ui-pipe] [--port N] [--web DIR] [--pid 0xb812|0xc812|0xa81a] [--freq HZ] "
                         "[--rate MSPS] [--record-dir DIR] [--no-usb3] [--max-cont-msps X] [--hub | --node | --node-url ws://HOST:8090 [--pair-token FILE [--pair-group G]]] "
                         "| --headless-seconds N --pid ... | --pair [HOST]\n");
    return 2;
  }
  if (!a.record_dir.empty()) {
    std::error_code ec;
    a.record_dir = fs::absolute(a.record_dir, ec).string();
  }
  if (a.headless > 0)
    return run_headless(a);
  std::string node_secret; // (a node: empty until it is paired; it waits for that: POST /api/node/pair)
  if (a.node && fs::exists(default_node_secret_file())) {
    std::string err;
    if (!load_secret(default_node_secret_file(), node_secret, err)) { // (there but unusable: a usage error)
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
  if (!a.pair_token.empty()) { // (written whole, then readable by the group: its members may start pairing)
    so.pair_token = random_hex(16);
    std::string err;
    const struct group *g = a.pair_group.empty() ? nullptr : ::getgrnam(a.pair_group.c_str());
    if ((!a.pair_group.empty() && !g) || !save_secret(a.pair_token, so.pair_token, err) ||
        (g && ::chown(a.pair_token.c_str(), static_cast<uid_t>(-1), g->gr_gid) != 0) || ::chmod(a.pair_token.c_str(), 0640) != 0) {
      std::fprintf(stderr, "wsdr-studiod: cannot write the pair token %s%s%s\n", a.pair_token.c_str(),
                   a.pair_group.empty() ? "" : " for group ", a.pair_group.c_str());
      ::unlink(a.pair_token.c_str()); // (no token left behind that is not accepted)
      so.pair_token.clear();
    }
  }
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
    engs[i]->set_continuous_limit(a.max_cont_msps * 1e6);
    engs[i]->set_light(a.node); // (small boards: both of a node's adapters must fit)
  };
  // The planner (planner.h, MULTISTATION.md step 5): {"cmd":"plan","stretches":[[lo,hi],...],"period_ms":P,
  // "adapters":{mac:"out"|{"stretches":[...],"chans":[...]}|{"centres":[...]}}} shares a range between the fleet's adapters
  // (this host's streams kSlots.. and the hub's nodes'; never views A and B), sweeping on one grid, and
  // plans again (a new version) whenever that set of adapters changes. By MAC in "adapters", an adapter is
  // left out, or sweeps stretches of its own instead (on the same grid; they may overlap the shared range
  // or another's), or takes just these steps on its widest span without gaps (one: it stays there; the Fleet's ELRS and
  // analog jobs); the rest share the range. {"cmd":"plan","stop":true} ends it. With "dry_run":true it
  // only answers what it would do (the same build: what the UI previews is what runs).
  using Stretches = std::vector<std::pair<double, double>>;
  struct ActivePlan {
    bool on = false;
    Stretches stretches;
    std::set<std::string> out;            // MACs left out
    std::map<std::string, Stretches> own; // MAC -> the stretches that adapter sweeps on its own
    std::map<std::string, std::vector<double>> steps; // MAC -> the steps that adapter was given
    double period_ms = 300;
    double t0 = 0; // the grid's start (UTC s): kept while the period is, so a re-plan moves only what changed
    json chans = json::array(); // the UI's picks the stretches came from (echoed for its Revert; the hub does not read them)
    json adapters = json::object();       // "adapters" as accepted (echoed for the UI's Revert)
    int version = 0;
    std::string sig;                   // the adapters it was made for
    std::map<int, std::string> shares; // each adapter that could take a share: what it was sent ("" none)
    std::map<int, std::string> parts;  // and which adapter it was (its part of sig): another one there is sent its share
    std::set<int> resend;              // ones with a share that went away: sent it again when they are back
    std::chrono::steady_clock::time_point left{}; // since when an adapter is gone (re-planned after kLeftWait)
    json event;                        // the last "plan" event, for a new client
  } pl;
  constexpr auto kLeftWait = std::chrono::seconds(3); // (a flapping link does not retune the fleet twice a flap)
  pl.event = {{"type", "plan"}, {"on", false}};
  // The adapters a plan may use now: open, not left out, with the span they take part on (adapter_span:
  // continuous from 5 MHz, else their widest gapped one; at most 40 MHz), and their part of the
  // signature that notices a change.
  struct FleetAdapter {
    PlanAdapter a;
    std::string mac, part;
    double cont = 0; // its widest span without gaps
  };
  const auto plan_adapters = [&](const std::set<std::string> &out) {
    std::vector<FleetAdapter> v;
    const auto add = [&](int s, const json &c) {
      try {
        const std::string mac = c.value("mac", "");
        if (!mac.empty() && out.count(mac))
          return;
        // its widest continuous and gapped spans (the planner picks: adapter_span)
        double cont = 0, gapped = 0;
        for (const auto &r : c.value("rates", json::array()))
          if (r.is_object()) {
            double &m = r.value("gapped", false) ? gapped : cont;
            m = std::max(m, r.value("fs", 0.0));
          }
        // its bands (caps "bands"; a node of before that: the 8812EU, pid a81a, receives 5 GHz only)
        const json bands = c.value("bands", c.value("pid", 0) == 0xa81a ? json::array({"5"}) : json::array({"2.4", "5"}));
        const auto has = [&](const char *b) { return std::find(bands.begin(), bands.end(), b) != bands.end(); };
        PlanAdapter pa{s, 0, has("2.4"), has("5")};
        pa.has6 = has("6");
        pa.mt = wsdr::mt_pid(static_cast<uint16_t>(c.value("pid", 0)));
        adapter_span(pa, cont, gapped);
        if (pa.fs < 1e6)
          return;
        v.push_back({pa, mac, std::to_string(s) + ":" + std::to_string(pa.fs) + (pa.gapped ? "g:" : ":") + mac, cont});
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
  // What a plan gives the fleet now: the assignments, the most steps any adapter takes (every MHz of the plan
  // is heard at least that many periods apart), the adapters' signature, each adapter that hears the shared
  // band or has its own stretches with its share ("" none) and who it is, and how many could share the range.
  struct Built {
    json list = json::array();
    size_t most = 0, able = 0;
    std::string sig;
    std::map<int, std::string> shares, parts;
  };
  const auto build = [&](const Stretches &stretches, const std::set<std::string> &out, const std::map<std::string, Stretches> &own,
                         const std::map<std::string, std::vector<double>> &steps) {
    Built b;
    const auto add = [&](const Assignment &x, bool alone) {
      json c = json::array();
      for (double f : x.centres)
        c.push_back(f);
      b.most = std::max(b.most, x.centres.size());
      json a = {{"stream", x.stream}, {"lo", x.lo}, {"hi", x.hi}, {"fs", x.fs}, {"rate_sel", x.rate_sel}, {"centres", c}, {"own", alone}, {"gapped", x.gapped}};
      b.shares[x.stream] = a.dump();
      b.list.push_back(std::move(a));
    };
    std::vector<PlanAdapter> ad;
    for (const auto &[a, mac, part, cont] : plan_adapters(out)) {
      b.sig += part + ";";
      b.parts[a.stream] = part;
      if (const auto c = steps.find(mac); !mac.empty() && c != steps.end()) {
        b.shares[a.stream] = "";
        if (const double fs = std::min(cont, 40e6); fs > 0)
          add({a.stream, static_cast<int>(std::lround(std::log2(80e6 / fs))), fs, c->second.front() - fs / 2, c->second.back() + fs / 2, c->second, false}, true);
      } else if (const auto o = own.find(mac); !mac.empty() && o != own.end()) {
        b.shares[a.stream] = "";
        if (const auto x = own_share(o->second, a))
          add(*x, true);
      } else {
        ad.push_back(a);
        if (stretches.empty() || can_take(a, stretches)) // (nothing shared: it stops)
          b.shares[a.stream] = "", b.able++;
      }
    }
    for (const auto &x : plan(stretches, ad))
      add(x, false);
    return b;
  };
  // Plans again and sends each adapter its share: all of them when the plan starts or its period changes
  // (a new grid), else only those whose share changed or that came back. Those left without one stop.
  const auto apply_plan = [&](bool all) {
    Built b = build(pl.stretches, pl.out, pl.own, pl.steps);
    pl.version++;
    if (all) // (the second after next: every adapter has the command by then)
      pl.t0 = wsdr::SweepGrid::default_t0();
    const auto send = [&](int s) { // (all; one that came back; a new share, or a new adapter on that stream)
      const auto was = pl.shares.find(s), who = pl.parts.find(s);
      return all || pl.resend.count(s) || was == pl.shares.end() || was->second != b.shares[s] || who == pl.parts.end() ||
             who->second != b.parts[s];
    };
    for (const auto &a : b.list) {
      const int s = a["stream"];
      if (!send(s))
        continue;
      stop_owed.erase(s);
      const json &c = a["centres"];
      send_to(s, {{"cmd", "set"}, {"stream", s}, {"freq", c.front()}, {"rate_sel", a["rate_sel"]}, {"allow_gapped", a["gapped"]}, {"wide", true},
                  {"assignment", pl.version}});
      // more than one step: it sweeps on the plan's grid (all adapters change step together); one: it stares
      send_to(s, c.size() > 1 ? json{{"cmd", "sweep"}, {"stream", s}, {"centres", c}, {"period_ms", pl.period_ms}, {"t0", pl.t0},
                                     {"assignment", pl.version}}
                              : json{{"cmd", "sweep"}, {"stream", s}, {"centres", json::array()}, {"assignment", pl.version}});
    }
    for (const auto &[s, share] : b.shares) // (one sweeping on its own too, when the plan starts)
      if (share.empty() && send(s))
        stop_sweep(s);
    for (const auto &[s, share] : pl.shares) // gone or excluded: it stops (now, or once its node is back)
      if (!share.empty() && !b.shares.count(s))
        stop_sweep(s);
    pl.sig = std::move(b.sig);
    pl.shares = std::move(b.shares);
    pl.parts = std::move(b.parts);
    pl.resend.clear();
    pl.left = {};
    pl.event = {{"type", "plan"},
                {"on", true},
                {"version", pl.version},
                {"period_ms", pl.period_ms},
                {"revisit_s", static_cast<double>(b.most) * pl.period_ms / 1e3},
                {"stretches", pl.stretches},
                {"chans", pl.chans},
                {"adapters", pl.adapters},
                {"assignments", b.list}};
    srv->broadcast_text(dump_safe(pl.event));
  };
  const auto stop_plan = [&] {
    for (const auto &[s, share] : pl.shares)
      if (!share.empty())
        stop_sweep(s);
    pl.on = false;
    pl.shares.clear();
    pl.parts.clear();
    pl.resend.clear();
    pl.event = {{"type", "plan"}, {"on", false}, {"version", pl.version}};
    srv->broadcast_text(dump_safe(pl.event));
  };
  // An open in a stream that is not there yet makes it, and takes it away again when the open fails (an
  // engine holds a ~32 MiB ring and 4 threads: failed opens must not pile them up). The reply comes on the
  // engine's thread; the I/O thread removes a failed one.
  const auto open_new = [&](int stream, json cmd, std::function<void(const json &)> reply) {
    add_engine(stream);
    srv->broadcast_text(tagged(engs[stream]->caps(), stream)); // a new stream: every client learns of it
    Engine *const made = engs[stream].get();
    made->submit(std::move(cmd), [&, reply = std::move(reply), stream, made](const json &r) {
      reply(r);
      if (r.value("type", "") == "error")
        net::post(io, [&, stream, made] {
          if (const auto it = engs.find(stream); it != engs.end() && it->second.get() == made && !made->caps().value("open", false)) {
            engs.erase(it);
            srv->broadcast_text(tagged({{"type", "caps"}, {"open", false}}, stream));
          }
        });
    });
  };
  // The hub (lan.h): with --hub, or once it has a paired node (keyring_file()), from the start; else when
  // the user first adds a node (the pair command). Its listener and beacon: TCP/UDP kLanPort.
  const auto start_hub = [&](std::string &err) -> bool {
    if (hub)
      return true;
    auto made = std::make_unique<Hub>(io, Hub::Callbacks{[&](std::string t) { srv->broadcast_text(std::move(t)); },
                                                         [&](std::vector<uint8_t> &&f) { srv->broadcast_binary(std::move(f)); }});
    if (!made->listen(err))
      return false;
    hub = std::move(made);
    std::fprintf(stderr, "wsdr-studiod: hub %s: nodes join on TCP %u (beacon UDP %u)\n", hub->id().c_str(), kLanPort, kLanPort);
    for (std::string &l : hub->snapshot()) // (the clients already there learn of it)
      srv->broadcast_text(std::move(l));
    return true;
  };
  // A node's pairing (POST /api/node/pair, which wsdr-studiod --pair and a board's own app send): on a
  // thread of its own (it waits for the user at the hub); its steps are kept for GET /api/node. The state
  // is shared with that thread, which may outlive main's locals: it posts to io only while alive.
  struct PairRun {
    std::mutex m;
    json state = {{"state", "idle"}};
    bool running = false, alive = true;
    std::atomic<bool> cancel{false}; // POST /api/node/pair/cancel
    std::chrono::steady_clock::time_point at; // when state came (its "left" counts from then)
  };
  const auto pr = std::make_shared<PairRun>();
  const std::string node_id = load_or_create_node_id();
  const auto start_pairing = [&](const std::string &host) -> bool { // (I/O thread)
    {
      std::lock_guard<std::mutex> l(pr->m);
      if (pr->running)
        return false;
      pr->running = true;
      pr->cancel = false;
      pr->state = {{"state", "looking"}};
    }
    std::thread([pr, host, &io, &link, node_id] {
      std::string secret;
      NodeHub mine;
      bool ok = false;
      try {
        ok = pair_with_hub(host, node_id, [&](const json &st) {
          std::fprintf(stderr, "wsdr-studiod: pairing: %s\n", dump_safe(st).c_str());
          std::lock_guard<std::mutex> l(pr->m);
          pr->state = st;
          pr->at = std::chrono::steady_clock::now();
        }, [&](const std::string &s, const NodeHub &hub, std::string &err) { // (kept before "paired" is reported)
          secret = s, mine = hub;
          return save_pairing(s, hub, err);
        }, &pr->cancel);
      } catch (const std::exception &e) { // (never std::terminate the node)
        std::lock_guard<std::mutex> l(pr->m);
        pr->state = {{"state", "failed"}, {"msg", e.what()}};
      }
      std::lock_guard<std::mutex> l(pr->m);
      pr->running = false;
      if (ok && pr->alive)
        net::post(io, [&link, secret, mine] {
          if (link)
            link->set_secret(secret, mine); // (and GET /api/node says paired: it reads the link's)
        });
    }).detach();
    return true;
  };
  Server::Handlers h;
  // GET /api/node: this node's state, for its own UI (a board's display); POST /api/node/pair[?host=H] and
  // POST /api/node/pair/cancel
  h.on_api = [&](bool post, const std::string &path, const auto &arg) -> std::pair<int, std::string> {
    if (!a.node || !link)
      return {404, R"({"error":"not a node"})"};
    if (path == "/api/node/pair" && post) {
      const std::string host = arg("host");
      if (!valid_pair_host(host))
        return {400, R"({"error":"host: a name or address, [:PORT]"})"};
      if (!start_pairing(host))
        return {409, R"({"error":"pairing already"})"};
      return {202, R"({"state":"looking"})"};
    }
    if (path == "/api/node/pair/cancel" && post) {
      std::lock_guard<std::mutex> l(pr->m);
      if (const std::string st = pr->state.value("state", ""); !pr->running || (st != "looking" && st != "code"))
        return {409, R"({"error":"not pairing"})"}; // (or it has just ended)
      pr->cancel = true; // (the pairing thread stops within 0.1 s)
      return {202, R"({"state":"cancelling"})"};
    }
    if (path == "/api/node" && !post) {
      json adapters = json::array();
      for (const auto &[i, e] : engs)
        if (const json c = e->caps(); c.value("open", false))
          adapters.push_back({{"stream", i}, {"adapter", c.value("adapter", "")}, {"chip", c.value("chip", "")}, {"mac", c.value("mac", "")}});
      const json ls = link->state();
      json r = {{"node", node_id}, {"paired", ls.value("paired", false)}, {"hub", ls}, {"adapters", adapters}};
      {
        std::lock_guard<std::mutex> l(pr->m);
        r["pairing"] = pr->state;
        if (json &p = r["pairing"]; p.contains("left")) // (the time left to answer at the hub, now)
          p["left"] = std::max<long long>(0, p["left"].get<long long>() -
                                               std::chrono::duration_cast<std::chrono::seconds>(std::chrono::steady_clock::now() - pr->at).count());
      }
      return {200, dump_safe(r)};
    }
    return {404, R"({"error":"no such call"})"};
  };
  h.on_open = [&](const Server::ClientPtr &c) {
    std::weak_ptr<WsClient> w = c;
    const bool view = Server::is_view(c); // (the overview: no USB scan for it)
    const char *home = std::getenv("HOME");
    srv->send_text(w, json{{"type", "hello"}, {"version", kProtocolVersion}, {"app", "wsdr-studio"}, {"home", home && !view ? home : ""},
                           {"slots", kSlots}, {"streams", streams()}, {"max_streams", kMaxStreams}}.dump());
    if (!view)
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
      // the overview's socket (server.h /ws/view) only watches: what its rows are, nothing else
      static const std::set<std::string> kWatchCommands = {"fleet", "rows"};
      if (Server::is_view(c) && !kWatchCommands.count(name))
        return refuse("view_only", "this connection only watches: the wsdr-studio app runs the radios");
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
      if (name == "clock") { // this host's time, for its hub (protocol.h NodeClock)
        json r = {{"type", "ack"}, {"cmd", "clock"}, {"utc", wsdr::utc_now()}};
        if (cmd.contains("id"))
          r["id"] = cmd["id"];
        return reply(r);
      }
      // pairing nodes (lan.h): {"cmd":"pair","open":bool} (the hub starts for the first), {"cmd":"pair",
      // "node":ID,"accept":bool}, {"cmd":"forget","node":ID}; the hub's {"type":"pairing",...} says the rest
      if (name == "pair" || name == "forget") {
        json r = {{"type", "ack"}, {"cmd", name}};
        if (cmd.contains("id"))
          r["id"] = cmd["id"];
        if (a.node)
          return refuse("bad_request", "a node pairs with a hub (wsdr-studiod --pair), it pairs none");
        if (name == "pair" && cmd.contains("open")) {
          std::string err;
          if (cmd["open"].get<bool>() && !start_hub(err))
            return refuse("hub", "cannot listen on TCP/UDP " + std::to_string(kLanPort) + ": " + err);
          if (hub)
            hub->pairing(cmd["open"].get<bool>());
          return reply(r);
        }
        const std::string node = cmd.value("node", "");
        if (!hub || node.empty())
          return refuse("bad_request", "no such node");
        if (name == "pair" ? !hub->answer(node, cmd.value("accept", false)) : !hub->forget(node))
          return refuse("closed", name == "pair" ? "that node is not asking now" : "no such node");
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
        // stretches: whole Hz, each within 2.3-2.6, 5.0-6.2 or 5.925-6.46 GHz (all in one band: band_of), at least 1 MHz;
        // sorted, and ones that overlap merged. The shared ones may be none when some adapter has its own.
        const auto parse = [](const json &x, Stretches &out) {
          Stretches st;
          if (!x.is_array() || x.size() > 16)
            return false;
          for (const auto &y : x) {
            if (!y.is_array() || y.size() != 2 || !y[0].is_number() || !y[1].is_number())
              return false;
            const double lo = std::round(y[0].get<double>()), hi = std::round(y[1].get<double>());
            const Band b = band_of(lo);
            const bool in = b == Band::g24 ? lo >= 2.3e9 && hi <= 2.6e9 : b == Band::g5 ? lo >= 5.0e9 && hi <= 6.2e9 : hi <= 6.46e9;
            if (!in || hi - lo < 1e6 || (!st.empty() && band_of(st.front().first) != b))
              return false;
            st.emplace_back(lo, hi);
          }
          std::sort(st.begin(), st.end());
          for (const auto &y : st)
            if (!out.empty() && y.first <= out.back().second)
              out.back().second = std::max(out.back().second, y.second);
            else
              out.push_back(y);
          return true;
        };
        const auto chans_ok = [](const json &c) { // (opaque: echoed in the event, at most 64 numbers)
          return c.is_array() && c.size() <= 64 && std::all_of(c.begin(), c.end(), [](const json &x) { return x.is_number_integer(); });
        };
        // adapters: by MAC, "out" or its own {stretches, chans}
        std::set<std::string> out;
        std::map<std::string, Stretches> own;
        std::map<std::string, std::vector<double>> steps;
        json adapters = cmd.value("adapters", json::object());
        bool good = adapters.is_object() && adapters.size() <= 64;
        if (!good)
          adapters = json::object();
        for (auto &[mac, v] : adapters.items()) {
          Stretches os;
          if (!good || mac.empty() || mac.size() > 32)
            good = false;
          else if (v == "out")
            out.insert(mac);
          else if (v.is_object() && v.contains("centres") && v["centres"].is_array() && !v["centres"].empty() && v["centres"].size() <= kSweepMaxCentres &&
                   std::all_of(v["centres"].begin(), v["centres"].end(), [](const json &x) { return x.is_number() && x >= 2.3e9 && x <= 6.46e9; })) {
            auto &c = steps[mac] = v["centres"].get<std::vector<double>>();
            std::sort(c.begin(), c.end());
            v = {{"centres", c}};
          } else if (v.is_object() && v.contains("stretches") && parse(v["stretches"], os) && !os.empty() && chans_ok(v.value("chans", json::array())))
            v = {{"stretches", os}, {"chans", v.value("chans", json::array())}}, own[mac] = std::move(os);
          else
            good = false;
        }
        if (!good)
          return refuse("bad_request", "adapters must map at most 64 MACs to \"out\" or {stretches: 1..16 [lo, hi] pairs, chans} or {centres: Hz}");
        Stretches st;
        if (!cmd.contains("stretches") || !parse(cmd["stretches"], st) || (st.empty() && own.empty() && steps.empty()))
          return refuse("bad_request", "stretches must be 1..16 [lo, hi] pairs in Hz, at least 1 MHz, all within 2.3-2.6, 5.0-6.2 or 5.925-6.46 GHz");
        const double period = cmd.contains("period_ms") && cmd["period_ms"].is_number() ? cmd["period_ms"].get<double>() : 300;
        if (period < 100 || period > 60000)
          return refuse("bad_request", "period_ms must be 100..60000");
        const json chans = cmd.value("chans", json::array());
        if (!chans_ok(chans))
          return refuse("bad_request", "chans must be at most 64 channel numbers");
        if (cmd.value("dry_run", false)) { // (touches nothing): the assignments, and how many adapters could
          const Built b = build(st, out, own, steps); // share the range
          r["able"] = b.able;
          r["assignments"] = b.list;
          return reply(r);
        }
        // all: a new grid (started, or a new period), or the same plan again: every adapter is put back on it
        const bool all = !pl.on || period != pl.period_ms || (st == pl.stretches && out == pl.out && own == pl.own && steps == pl.steps);
        pl.stretches = std::move(st);
        pl.out = std::move(out);
        pl.chans = chans;
        pl.own = std::move(own);
        pl.steps = std::move(steps);
        pl.adapters = std::move(adapters);
        pl.period_ms = period;
        pl.on = true;
        apply_plan(all);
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
      // only the views on this PC transmit: no fleet adapter, and no node for its hub
      if (name == "tx" && (a.node || stream > 1))
        return refuse("unsupported", "only a view on this PC transmits");
      if (!engs.count(stream)) {
        if (name != "open")
          return refuse("closed", "no stream " + std::to_string(stream) + " (an open creates it)");
        return open_new(stream, std::move(cmd), reply);
      }
      // (a reply may carry a path with bytes that are not UTF-8: replaced, never thrown on)
      engs[stream]->submit(std::move(cmd), reply, w);
    } catch (const json::exception &e) { // (a malformed command is refused, never the end of the process)
      srv->send_text(c, dump_safe({{"type", "error"}, {"kind", "bad_request"}, {"msg", e.what()}}));
    }
  };
  std::string err;
  bool ok = false;
  for (int k = 0; k < kPortsTried && !ok; k++) {
    so.port = static_cast<uint16_t>(a.port + k);
    srv = std::make_unique<Server>(io, so, h);
    ok = srv->listen(err);
  }
  if (!ok) {
    std::fprintf(stderr, "wsdr-studiod: cannot listen on 127.0.0.1:%u..%u: %s\n", a.port, a.port + kPortsTried - 1, err.c_str());
    return 1;
  }
  if (a.hub || (!a.node && fs::exists(keyring_file()))) { // (a node is never a hub too)
    if (!start_hub(err)) {
      std::fprintf(stderr, "wsdr-studiod: hub: cannot listen on TCP/UDP %u: %s\n", kLanPort, err.c_str());
      if (a.hub)
        return 1;
    }
  }
  if (a.node) {
    link = std::make_unique<NodeLink>(io, *srv, node_secret, load_node_hub(), a.node_url, node_id);
    link->start();
    if (node_secret.empty())
      std::fprintf(stderr, "wsdr-studiod: node not paired yet: sudo wsdr-node pair\n");
  }
  for (int i = 0; i < kSlots; i++)
    add_engine(i);
  Engine *eng = engs[0].get(); // the command line opens view A

  if (!write_instance(std::to_string(getpid()) + " " + std::to_string(srv->port()) + " " + so.token + "\n"))
    std::fprintf(stderr, "wsdr-studiod: cannot write %s (a second launch will not find this one)\n",
                 instance_file().c_str());
  std::fprintf(stderr, "wsdr-studiod: serving http://127.0.0.1:%u/ from %s\n", srv->port(), so.webroot.c_str());
  if (a.pid && !a.node) // (no client is there yet for the reply: a failure goes to stderr and the view's status)
    eng->submit(open_cmd(a), [eng](const json &r) {
      if (r.value("type", "") != "error")
        return;
      const std::string msg = "--pid/--freq/--rate: " + r.value("msg", "");
      std::fprintf(stderr, "wsdr-studiod: %s\n", msg.c_str());
      eng->note_failure(msg);
    });

  // A node lends its adapters (those of --pid, when given) while it is joined to a hub: one plugged in and
  // held by no stream opens in a fleet stream (kSlots..: a closed one again, else a new one); the hub's plan
  // then tunes it. Looked for every 3 s (a replug, a new one), the USB scan off the I/O thread; one whose
  // open failed (in use) is tried again after 30 s. 30 s without the hub closes them (a link that drops
  // for a moment keeps them; with no fleet they would load the host, and its USB, for nothing).
  net::steady_timer lend_timer(io);
  std::map<std::string, std::chrono::steady_clock::time_point> lend_after; // claim key: not tried before
  std::chrono::steady_clock::time_point hub_seen = std::chrono::steady_clock::now();
  std::future<void> lend_scan; // a scan under way
  const auto lend_stream = [&]() -> int { // a closed fleet stream, else the first number free; -1: none
    for (const auto &[i, e] : engs)
      if (i >= kSlots && e->state() == "closed")
        return i;
    for (int s = kSlots; s < kMaxStreams; s++)
      if (!engs.count(s))
        return s;
    return -1;
  };
  const auto lend_open = [&](const std::vector<DeviceInfo> &devs) { // (I/O thread)
    const auto now = std::chrono::steady_clock::now();
    for (const auto &d : devs) {
      const std::string k = claim_key(d.bus, d.port);
      if ((a.pid && d.pid != a.pid) || !d.can_open || claims->held(k) || now < lend_after[k])
        continue;
      const int s = lend_stream();
      if (s < 0 || !link || !link->up())
        return;
      lend_after[k] = now + std::chrono::seconds(30);
      const json cmd = {{"cmd", "open"}, {"pid", d.pid}, {"bus", d.bus}, {"port", d.port}, {"freq", d.five_ghz_only ? 5190e6 : 2437e6}};
      const auto said = [k](const json &r) {
        if (r.value("type", "") == "error")
          std::fprintf(stderr, "wsdr-studiod: adapter at %s: %s\n", k.c_str(), r.value("msg", "").c_str());
      };
      if (engs.count(s))
        engs[s]->submit(cmd, said);
      else
        open_new(s, cmd, said);
      return; // (one a look: a closed stream reused shows "opening" only once its engine takes the open)
    }
  };
  std::function<void()> lend = [&] {
    const auto now = std::chrono::steady_clock::now();
    if (link && link->up()) {
      hub_seen = now;
      if (lend_stream() >= 0 && (!lend_scan.valid() || lend_scan.wait_for(std::chrono::seconds(0)) == std::future_status::ready))
        lend_scan = std::async(std::launch::async, [&] {
          auto devs = scan_devices();
          net::post(io, [&, devs = std::move(devs)] { lend_open(devs); });
        });
    } else {
      for (const auto &[i, e] : engs)
        if (i >= kSlots && e->state() != "closed") {
          e->submit({{"cmd", "dsp"}, {"look", "off"}}, nullptr); // (nobody reads what it finds)
          if (now - hub_seen > std::chrono::seconds(30))
            e->submit({{"cmd", "close"}}, nullptr);
        }
    }
    lend_timer.expires_after(std::chrono::seconds(3));
    lend_timer.async_wait([&](const boost::system::error_code &ec) {
      if (!ec)
        lend();
    });
  };
  if (a.node)
    lend();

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
          std::set<int> here;
          for (const auto &[a, mac, part, cont] : plan_adapters(pl.out))
            sig += part + ";", here.insert(a.stream);
          bool left = false;
          for (const auto &[s, share] : pl.shares)
            if (!here.count(s)) {
              left = true;
              if (!share.empty())
                pl.resend.insert(s); // (its node may have restarted: what it had is sent again)
            }
          const auto now = std::chrono::steady_clock::now();
          if (sig == pl.sig) { // all back (or a flap): only those that were away hear from the plan
            pl.left = {};
            if (!pl.resend.empty())
              apply_plan(false);
          } else if (!left) { // only joined: at once
            apply_plan(false);
          } else if (pl.left == std::chrono::steady_clock::time_point{}) {
            pl.left = now;
          } else if (now - pl.left >= kLeftWait) {
            apply_plan(false);
          }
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
  {
    std::lock_guard<std::mutex> l(pr->m); // (a pairing thread still waiting posts nothing now)
    pr->alive = false;
  }
  finished = true; // a late stdin EOF must not signal us during the shutdown below

  remove_instance_if_ours(so.token);
  if (!so.pair_token.empty())
    ::unlink(a.pair_token.c_str());
  // Transmissions end first: closing one view may wait for its recording to be saved, the other must not stay on the air meanwhile
  for (auto &kv : engs)
    kv.second->submit({{"cmd", "tx"}, {"action", "stop"}}, nullptr);
  for (auto &kv : engs)
    kv.second.reset(); // closes the adapters before the server goes away
  link.reset();
  hub.reset();
  srv.reset();
  return 0;
}
