// SPDX-License-Identifier: GPL-2.0-only
#include "lan.h"
#include "lan_auth.h"
#include "protocol.h"
#include "receiver.h"
#include "server.h"

#include <unistd.h>
#include <arpa/inet.h>
#include <ifaddrs.h>
#include <net/if.h>

#include <boost/asio/ip/tcp.hpp>
#include <boost/asio/ip/udp.hpp>
#include <boost/asio/steady_timer.hpp>
#include <boost/beast/core.hpp>
#include <boost/beast/http.hpp>
#include <boost/beast/websocket.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <deque>
#include <fstream>
#include <map>
#include <set>
#include <string_view>
#include <optional>

namespace studio {

namespace beast = boost::beast;
namespace http = beast::http;
namespace websocket = beast::websocket;
namespace net = boost::asio;
using tcp = net::ip::tcp;
using udp = net::ip::udp;

namespace {

constexpr size_t kMaxQueuedText = 1024;  // hub -> node commands waiting: a node this far behind is dropped
constexpr size_t kMaxMessage = 1 << 20;  // a row frame of the largest FFT fits
constexpr size_t kMaxAuthMessage = 4096; // until the secret is proved
constexpr int kMaxUnauthed = 16;         // hub: connections not yet authenticated
constexpr auto kAuthTimeout = std::chrono::seconds(5);
constexpr auto kPairWindow = std::chrono::seconds(120); // Add a node
constexpr auto kMinAsk = std::chrono::seconds(60);      // left at least, once a node shows its code

// Both ends: a peer that stops answering (pings included) is noticed within ~30 s.
websocket::stream_base::timeout link_timeout() {
  websocket::stream_base::timeout t{};
  t.handshake_timeout = std::chrono::seconds(10);
  t.idle_timeout = std::chrono::seconds(30);
  t.keep_alive_pings = true;
  return t;
}

const std::string *str(const json &j, const char *k) {
  const auto it = j.find(k);
  return it != j.end() && it->is_string() ? &it->get_ref<const std::string &>() : nullptr;
}

std::string endpoint(const tcp::endpoint &e) { return e.address().to_string() + ":" + std::to_string(e.port()); }

json error_reply(const char *kind, const std::string &msg, const json &id) {
  json e = {{"type", "error"}, {"kind", kind}, {"msg", msg}};
  if (!id.is_null())
    e["id"] = id;
  return e;
}

// This host's LAN addresses (IPv4, up, not loopback; container, VM bridge and VPN interfaces left out):
// what a node on another network dials
std::vector<std::string> lan_addresses() {
  std::vector<std::string> out;
  ifaddrs *list = nullptr;
  if (::getifaddrs(&list) != 0)
    return out;
  static const char *skip[] = {"lo",    "docker", "br-",    "virbr",   "veth",   "vnet", "vboxnet", "vmnet", "lxcbr", "lxdbr",
                               "incusbr", "podman", "cni", "flannel", "tun", "tap", "wg", "zt", "tailscale", "nordlynx", "ppp"};
  std::string route; // the default route's interface: its address first (/proc/net/route: Iface Destination ...)
  {
    std::ifstream f("/proc/net/route");
    for (std::string iface, dest, rest; f >> iface >> dest && std::getline(f, rest);)
      if (dest == "00000000") {
        route = iface;
        break;
      }
  }
  for (const ifaddrs *i = list; i; i = i->ifa_next) {
    const std::string_view name(i->ifa_name);
    if (!i->ifa_addr || i->ifa_addr->sa_family != AF_INET || !(i->ifa_flags & IFF_UP) || !(i->ifa_flags & IFF_RUNNING) ||
        (i->ifa_flags & IFF_LOOPBACK) ||
        (name != route && std::any_of(std::begin(skip), std::end(skip), [&](const char *p) { return name.starts_with(p); })))
      continue;
    const uint32_t a = ntohl(reinterpret_cast<const sockaddr_in *>(i->ifa_addr)->sin_addr.s_addr);
    if ((a >> 16) == 0xa9fe) // (169.254/16: link-local, no DHCP there)
      continue;
    char b[INET_ADDRSTRLEN] = {};
    if (::inet_ntop(AF_INET, &reinterpret_cast<const sockaddr_in *>(i->ifa_addr)->sin_addr, b, sizeof b))
      out.insert(name == route ? out.begin() : out.end(), b);
  }
  ::freeifaddrs(list);
  out.resize(std::min<size_t>(out.size(), 3));
  return out;
}

std::string hostname() {
  char b[256] = {};
  return ::gethostname(b, sizeof b - 1) == 0 && b[0] ? b : "node";
}

// A hub's beacon (lan.h), checked: its port, name and whether it is pairing
struct Beacon {
  unsigned port = 0;
  std::string hub, name;
  bool pairing = false;
};
std::optional<Beacon> parse_beacon(const char *p, size_t n) {
  const json b = json::parse(p, p + n, nullptr, false);
  if (!b.is_object())
    return std::nullopt;
  const auto v = b.find("wsdr_hub"), pt = b.find("port"), pa = b.find("pairing");
  if (v == b.end() || *v != 1 || pt == b.end() || !pt->is_number_unsigned() || *pt == 0u || *pt > 65535u)
    return std::nullopt;
  const std::string *nm = str(b, "name"), *hb = str(b, "hub");
  return Beacon{pt->get<unsigned>(), hb ? hb->substr(0, 64) : "", nm ? nm->substr(0, 64) : "",
                pa != b.end() && pa->is_boolean() && pa->get<bool>()};
}

} // namespace

std::string hub_url(const std::string &url) { return url.rfind("ws://", 0) == 0 ? url : "ws://" + url; }

bool valid_hub_url(const std::string &url_in) {
  const std::string p = "ws://", url = hub_url(url_in);
  if (url.size() == p.size() || url.find('/', p.size()) != std::string::npos)
    return false;
  const auto c = url.rfind(':');
  if (c < p.size())
    return true;
  const std::string port = url.substr(c + 1);
  return c > p.size() && !port.empty() && port.size() <= 5 && port.find_first_not_of("0123456789") == std::string::npos &&
         std::stoi(port) > 0 && std::stoi(port) < 65536;
}

long long wall_ms() {
  return std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::system_clock::now().time_since_epoch()).count();
}

// An id kept in config_dir()/file (made the first time)
std::string load_or_create_id(const char *file) {
  const std::string f = config_dir() + "/" + file;
  std::ifstream in(f);
  std::string id;
  if (std::getline(in, id) && id.size() >= 8 && id.size() <= 64)
    return id;
  id = random_hex(8);
  if (std::string err; !write_private(f, id + "\n", err)) // (a hub's: its nodes trust it by this id)
    std::fprintf(stderr, "wsdr-studiod: %s: the id is not kept\n", err.c_str());
  return id;
}

std::string load_or_create_node_id() { return load_or_create_id("node-id"); }

// ---------------------------------------------------------------------------------------------- hub

class NodeSession;

struct Hub::Impl {
  net::io_context &io;
  std::string id;
  Callbacks cb;
  tcp::acceptor acc;
  udp::socket beacon;
  net::steady_timer beacon_timer, accept_timer, pair_timer;
  std::vector<PairedNode> keyring; // the nodes paired with this hub, and their secrets

  // Pairing (lan_auth.h): a window (open until), one node asking at a time, and the last outcome.
  enum class Stage { keyed, asking, accepted }; // the hub's key sent; the user asked; Pair pressed (done awaited)
  struct Request {
    std::shared_ptr<NodeSession> s;
    std::string node, name, host, commit;
    PairKey key;
    PairSecret secret;
    Stage stage = Stage::keyed;
  };
  bool pair_open = false;
  bool pair_heard = false; // a node asked (or one not paired knocked) while it was open
  std::vector<std::string> pair_addrs; // this PC's LAN addresses when it opened (a node on another network dials one)
  std::chrono::system_clock::time_point pair_until; // (wall clock: the UI shows the time left)
  std::optional<Request> req;
  json pair_result; // {"what":"paired"|"refused"|"left"|"timeout"|"ended"|"closed","name":N,"at_ms":T}: for the UI to say
  json stranger;    // {"node":ID,"name":N,"host":H,"at_ms":T}: the last node that tried to join, not paired here
  std::chrono::steady_clock::time_point stranger_logged, stranger_sent; // (any node: logged once a minute, sent every 5 s)

  // A remote stream is an adapter, known by its efuse MAC wherever it is plugged (MULTISTATION.md), or
  // a node's stream while it holds no adapter ("NODE/N"). Its number stays while the hub runs.
  struct Remote {
    std::string key;
    std::string node;     // the node it is on (kept while that node is away)
    int node_stream = -1; // its stream there; -1: on no node now
    json caps, settings, status; // last seen, for a new UI client
  };
  std::map<int, Remote> remotes;                              // hub stream -> where it is
  std::map<std::string, int> by_key;                          // key -> hub stream
  std::map<std::string, std::map<int, int>> bound;            // node -> its stream -> hub stream
  std::map<std::string, std::shared_ptr<NodeSession>> nodes; // connected (authenticated) nodes
  std::map<std::string, std::chrono::steady_clock::time_point> clash_logged; // node-ids two hosts share: last logged
  std::map<std::string, json> node_info;                     // node -> last {"type":"node",...}
  struct Pending {
    std::function<void(const json &)> reply;
    json id; // the UI client's own id
    const NodeSession *session;
    int stream; // the hub stream it was for (an answer names this one, whatever the node stream holds by then)
  };
  std::map<uint64_t, Pending> pending;
  uint64_t next_rid = 1;
  int unauthed = 0;
  bool rows_on = false;

  Impl(net::io_context &io, Callbacks c)
      : io(io), id(load_or_create_id("hub-id")), cb(std::move(c)), acc(io), beacon(io), beacon_timer(io), accept_timer(io),
        pair_timer(io) {
    std::string err;
    keyring = load_keyring(err);
    if (!err.empty())
      std::fprintf(stderr, "wsdr-studiod: hub: %s: no node can join until it is paired again\n", err.c_str());
  }
  const PairedNode *paired(const std::string &node) const {
    for (const auto &p : keyring)
      if (p.id == node)
        return &p;
    return nullptr;
  }
  void save_keyring_logged() {
    std::string err;
    if (!save_keyring(keyring, err))
      std::fprintf(stderr, "wsdr-studiod: hub: %s\n", err.c_str());
  }
  json pairing_json() const;
  void pairing_changed() { cb.event(dump_safe(pairing_json())); }
  void drop_request(const char *what); // the node asking goes (its link closes); what: the outcome, or null
  void close_window(const char *what);  // pairing closes (a request not yet accepted goes too)
  bool pair_msg(NodeSession &s, const json &j); // a pairing message before any secret; false closes the link
  void pair_lost(const NodeSession *s);
  void arm_window(std::chrono::seconds d); // pairing open for d from now
  // when the window closes once a code shows (it stays open kMinAsk at least then); sent to the node as
  // seconds left (its clock may be off)
  std::chrono::system_clock::time_point ask_until() const {
    return std::max(pair_until, std::chrono::system_clock::now() + std::chrono::duration_cast<std::chrono::system_clock::duration>(kMinAsk));
  }
  void not_paired(const std::string &node, const std::string &name, const std::string &host);

  // The hub stream now on (node, node stream); -1 for a node stream out of range or when all are taken.
  int stream_for(const std::string &node, int ns) {
    if (ns < 0 || ns >= kMaxStreams)
      return -1;
    const auto &b = bound[node];
    const auto it = b.find(ns);
    return it != b.end() ? it->second : bind(node, ns, node + "/" + std::to_string(ns));
  }
  // (node, node stream) now carries key (its caps named the adapter): the stream numbered for key moves
  // there, and what was there before, or where key was before, is left on no node.
  // mac: key is an efuse MAC. Two open adapters reporting one MAC (clones) are told apart by where they
  // are, rather than taking the number from each other at every caps.
  int bind(const std::string &node, int ns, std::string key, bool mac = false) {
    if (const auto k = by_key.find(key); mac && k != by_key.end()) {
      const Remote &o = remotes[k->second];
      const std::string *om = str(o.caps, "mac");
      if (o.node_stream >= 0 && (o.node != node || o.node_stream != ns) && open_caps(o.caps) && om && *om == key)
        key += "@" + node + "/" + std::to_string(ns);
    }
    int s;
    if (const auto k = by_key.find(key); k != by_key.end()) {
      s = k->second;
    } else {
      if (remotes.size() >= static_cast<size_t>(kMaxRemoteStreams)) {
        if (const auto it = bound[node].find(ns); it != bound[node].end())
          detach(it->second); // (what was there is not there now; the new one gets no number)
        return -1;
      }
      s = kFirstRemoteStream + static_cast<int>(remotes.size());
      remotes[s].key = key;
      by_key[key] = s;
    }
    auto &b = bound[node];
    if (const auto it = b.find(ns); it != b.end() && it->second != s)
      detach(it->second);
    Remote &r = remotes[s];
    if (r.node_stream >= 0 && (r.node != node || r.node_stream != ns))
      detach(s); // (it moved: another port or node)
    r.node = node;
    r.node_stream = ns;
    b[ns] = s;
    return s;
  }
  void detach(int s) {
    Remote &r = remotes[s];
    if (r.node_stream < 0)
      return;
    bound[r.node].erase(r.node_stream);
    r.node_stream = -1;
    r.caps = r.settings = r.status = json();
    cb.event(dump_safe({{"type", "caps"}, {"open", false}, {"stream", s}, {"slot", s}, {"node", r.node}, {"node_name", node_name(r.node)},
                        {"detached", true}}));
  }
  static bool open_caps(const json &c) {
    if (!c.is_object())
      return false;
    const auto o = c.find("open");
    return o != c.end() && o->is_boolean() && o->get<bool>();
  }
  std::string node_name(const std::string &node) const {
    const auto it = node_info.find(node);
    const std::string *n = it == node_info.end() ? nullptr : str(it->second, "name");
    return n ? *n : node;
  }
  void accept();
  void send_beacon(); // (and asks the nodes for their time)
  bool admit(const std::string &node, const std::string &host);
  void node_up(const std::shared_ptr<NodeSession> &s);
  void node_down(const NodeSession *s);
  void fail_pending(const NodeSession *s);
  void from_node(const NodeSession &s, json e);
  void row_from_node(NodeSession &s, std::vector<uint8_t> &&frame);
};

class NodeSession : public std::enable_shared_from_this<NodeSession> {
public:
  NodeSession(tcp::socket &&s, Hub::Impl &hub) : _ws(std::move(s)), _hub(hub), _timer(hub.io) {}
  std::string node, name, host; // host: the node's address (a reconnect comes from the same one)
  NodeClock clock;
  double ahead = 0; // its monotonic clock less this host's, as its latest row says (retag_row)

  // (counted in hub.unauthed until it authenticates or closes)
  void accept(http::request<http::string_body> req) {
    _ws.set_option(link_timeout());
    _ws.read_message_max(kMaxAuthMessage);
    _ws.async_accept(req, [self = shared_from_this()](beast::error_code ec) {
      if (ec)
        return self->close();
      self->_nonce = random_hex(16);
      self->send_text(dump_safe({{"type", "challenge"}, {"hub", self->_hub.id}, {"nonce", self->_nonce}}));
      self->_timer.expires_after(kAuthTimeout);
      self->_timer.async_wait([w = std::weak_ptr<NodeSession>(self)](beast::error_code e) {
        if (auto s = w.lock(); s && !e && !s->_authed)
          s->close();
      });
      self->read();
    });
  }
  void send_text(std::string t) {
    if (_closed)
      return;
    if (_q.size() >= kMaxQueuedText)
      return close();
    _q.push_back(std::make_shared<const std::string>(std::move(t)));
    if (_q.size() == 1)
      write();
  }
  void close() {
    if (_closed)
      return;
    _closed = true;
    _timer.cancel();
    beast::error_code ignored;
    beast::get_lowest_layer(_ws).socket().close(ignored);
    if (_authed) {
      _hub.node_down(this);
    } else {
      _hub.unauthed--;
      _hub.pair_lost(this);
    }
  }
  // a pairing node may take until t (the user answers), not just the handshake's few seconds
  void hold_until(std::chrono::steady_clock::time_point t) {
    _timer.expires_at(t);
    _timer.async_wait([w = std::weak_ptr<NodeSession>(shared_from_this())](beast::error_code e) {
      if (auto s = w.lock(); s && !e && !s->_authed)
        s->close();
    });
  }
  std::string remote_host() const {
    beast::error_code ec;
    const auto ep = beast::get_lowest_layer(_ws).socket().remote_endpoint(ec);
    return ec ? std::string() : ep.address().to_string();
  }

private:
  void write() {
    _ws.text(true);
    _ws.async_write(net::buffer(*_q.front()), [self = shared_from_this()](beast::error_code ec, size_t) {
      if (self->_closed)
        return;
      self->_q.pop_front();
      if (ec)
        return self->close();
      if (!self->_q.empty())
        self->write();
    });
  }
  void read() {
    _ws.async_read(_buf, [self = shared_from_this()](beast::error_code ec, size_t) {
      if (ec)
        return self->close();
      const auto d = self->_buf.data();
      const auto *p = static_cast<const uint8_t *>(d.data());
      bool ok = true;
      try {
        if (!self->_ws.got_text()) {
          if (self->_authed && is_whole_row(p, d.size()))
            self->_hub.row_from_node(*self, std::vector<uint8_t>(p, p + d.size()));
        } else {
          json j = json::parse(p, p + d.size(), nullptr, false);
          if (!self->_authed)
            ok = j.is_object() && self->authenticate(j);
          else if (j.is_object())
            self->_hub.from_node(*self, std::move(j));
        }
      } catch (const std::exception &) { // (a malformed message ends this link, never the process)
        ok = false;
      }
      self->_buf.consume(self->_buf.size());
      if (!ok)
        return self->close();
      if (!self->_closed)
        self->read();
    });
  }
  bool authenticate(const json &j) {
    const std::string *type = str(j, "type"), *n = str(j, "node"), *nn = str(j, "nonce"), *proof = str(j, "proof"),
                      *nm = str(j, "name");
    if (_refused) // (told it is not paired: it hangs up)
      return false;
    if (type && type->rfind("pair", 0) == 0)
      return _hub.pair_msg(*this, j);
    if (!type || *type != "auth" || !n || n->empty() || n->size() > 64 || !nn || !is_nonce(*nn) || !proof)
      return false;
    beast::error_code e1, e2;
    const auto &sock = beast::get_lowest_layer(_ws).socket();
    const std::string link = endpoint(sock.remote_endpoint(e1)) + ">" + endpoint(sock.local_endpoint(e2));
    const PairedNode *pn = _hub.paired(*n);
    if (!pn) { // not paired here (forgotten, or the hub's keyring is gone): told so; the node only shows it
      _refused = true;
      _hub.not_paired(n->substr(0, 64), nm && !nm->empty() ? nm->substr(0, 64) : n->substr(0, 64), remote_host());
      send_text(dump_safe({{"type", "not_paired"}}));
      hold_until(std::chrono::steady_clock::now() + kAuthTimeout);
      return true;
    }
    const std::string secret = pn->secret; // (a copy: forget() may drop the entry later)
    if (e1 || e2 || !same_secret(*proof, node_proof(secret, _nonce, *nn, *n, link)))
      return false; // (a wrong proof, or a relay between: the endpoints differ)
    host = sock.remote_endpoint(e1).address().to_string();
    if (!_hub.admit(*n, host))
      return false;
    node = *n;
    name = nm && !nm->empty() ? nm->substr(0, 64) : node;
    _authed = true;
    _hub.unauthed--;
    _timer.cancel();
    _ws.read_message_max(kMaxMessage);
    send_text(dump_safe({{"type", "welcome"}, {"proof", hub_proof(secret, *nn, _nonce, _hub.id, link)}}));
    _hub.node_up(shared_from_this());
    return true;
  }

  websocket::stream<beast::tcp_stream> _ws;
  Hub::Impl &_hub;
  net::steady_timer _timer;
  beast::flat_buffer _buf;
  std::deque<std::shared_ptr<const std::string>> _q; // text out (the front is being written)
  std::string _nonce;
  bool _authed = false, _closed = false, _refused = false;
};

namespace {
// The hub's LAN listener: one request, which must be a WebSocket upgrade to /node from a non-browser.
class HubHttp : public std::enable_shared_from_this<HubHttp> {
public:
  HubHttp(tcp::socket &&s, Hub::Impl &hub) : _stream(std::move(s)), _hub(hub) {} // (counted in hub.unauthed)
  void run() {
    _stream.expires_after(std::chrono::seconds(10));
    http::async_read(_stream, _buf, _req, [self = shared_from_this()](beast::error_code ec, size_t) {
      if (ec || !websocket::is_upgrade(self->_req) || self->_req.target() != "/node" ||
          !self->_req[http::field::origin].empty()) {
        self->_hub.unauthed--;
        beast::error_code ignored;
        self->_stream.socket().close(ignored); // nothing else lives here
        return;
      }
      self->_stream.expires_never();
      std::make_shared<NodeSession>(self->_stream.release_socket(), self->_hub)->accept(std::move(self->_req));
    });
  }

private:
  beast::tcp_stream _stream;
  Hub::Impl &_hub;
  beast::flat_buffer _buf;
  http::request<http::string_body> _req;
};
} // namespace

void Hub::Impl::accept() {
  acc.async_accept([this](beast::error_code ec, tcp::socket s) {
    if (ec == net::error::operation_aborted || !acc.is_open())
      return;
    if (ec) { // (e.g. out of file descriptors: back off rather than spin the I/O thread)
      accept_timer.expires_after(std::chrono::milliseconds(100));
      accept_timer.async_wait([this](beast::error_code e) {
        if (!e)
          accept();
      });
      return;
    }
    if (unauthed >= kMaxUnauthed) {
      beast::error_code ignored;
      s.close(ignored);
    } else {
      unauthed++;
      std::make_shared<HubHttp>(std::move(s), *this)->run();
    }
    accept();
  });
}

void Hub::Impl::send_beacon() {
  const auto msg = std::make_shared<std::string>(
      dump_safe({{"wsdr_hub", 1}, {"hub", id}, {"name", hostname()}, {"port", kLanPort}, {"pairing", pair_open}}));
  beacon.async_send_to(net::buffer(*msg), udp::endpoint(net::ip::address_v4::broadcast(), kLanPort),
                       [msg](beast::error_code, size_t) {});
  for (const auto &[n, s] : std::map(nodes)) { // (a copy: a link that fails leaves nodes)
    const uint64_t rid = next_rid++;
    pending[rid] = {[&c = s->clock, sent = now_s()](const json &r) { // (a node of 0.6.0 or before refuses)
                      if (const auto t = r.find("utc"); t != r.end() && t->is_number())
                        c.answer(now_s() - sent, t->get<double>(), wsdr::utc_now());
                    },
                    json(), s.get(), -1};
    s->send_text(dump_safe({{"cmd", "clock"}, {"id", rid}}));
  }
  beacon_timer.expires_after(std::chrono::seconds(2));
  beacon_timer.async_wait([this](beast::error_code ec) {
    if (!ec)
      send_beacon();
  });
}

// A second link of a node-id from another host while the first one is up: two nodes share the id (a
// cloned SD card or VM image copies config_dir()/node-id). The first keeps its place; the second is
// refused (each would otherwise drop the other's link, over and over). From the same host it is a
// reconnect: node_up() replaces the old link.
bool Hub::Impl::admit(const std::string &node, const std::string &host) {
  const auto it = nodes.find(node);
  if (it == nodes.end() || it->second->host == host)
    return true;
  const auto now = std::chrono::steady_clock::now();
  auto &logged = clash_logged[node];
  if (now - logged > std::chrono::minutes(1)) {
    logged = now;
    std::fprintf(stderr,
                 "wsdr-studiod: hub: node-id %s is already up from %s; %s, which uses it too, is refused. Two nodes "
                 "share a node-id (a copied image?): on one, delete ~/.config/wsdr-studio/node-id and restart it\n",
                 node.c_str(), it->second->host.c_str(), host.c_str());
  }
  return false;
}

void Hub::Impl::node_up(const std::shared_ptr<NodeSession> &s) {
  if (auto it = nodes.find(s->node); it != nodes.end()) { // the same node again (or two sharing a node-id)
    std::fprintf(stderr, "wsdr-studiod: hub: node %s joined again; its previous link is dropped\n", s->node.c_str());
    const auto old = it->second;
    nodes.erase(it);
    fail_pending(old.get());
    old->close();
  }
  nodes[s->node] = s;
  node_info[s->node] = {{"type", "node"}, {"node", s->node}, {"name", s->name}, {"state", "up"}};
  cb.event(dump_safe(node_info[s->node]));
  s->send_text(dump_safe({{"cmd", "rows"}, {"on", rows_on}}));
  pairing_changed(); // (its "up")
}

void Hub::Impl::node_down(const NodeSession *s) {
  const auto it = nodes.find(s->node);
  if (it == nodes.end() || it->second.get() != s)
    return; // (replaced by a newer link of the same node)
  nodes.erase(it);
  fail_pending(s);
  // its adapters are on no node now (back, they bind again by MAC and keep their numbers)
  std::vector<int> held;
  for (const auto &[ns, hs] : bound[s->node])
    held.push_back(hs);
  for (int hs : held)
    detach(hs);
  node_info[s->node]["state"] = "down";
  cb.event(dump_safe(node_info[s->node]));
  pairing_changed();
}

void Hub::Impl::fail_pending(const NodeSession *s) {
  for (auto p = pending.begin(); p != pending.end();)
    if (p->second.session == s) {
      p->second.reply(error_reply("away", "the node went away", p->second.id));
      p = pending.erase(p);
    } else {
      ++p;
    }
}

void Hub::Impl::from_node(const NodeSession &s, json e) {
  if (const auto rid = e.find("id"); rid != e.end()) { // the answer to a command we sent
    if (!rid->is_number_unsigned())
      return;
    const auto p = pending.find(rid->get<uint64_t>());
    if (p == pending.end() || p->second.session != &s)
      return;
    e.erase("id");
    if (!p->second.id.is_null())
      e["id"] = p->second.id;
    if (const auto st = e.find("stream"); st != e.end() && st->is_number_integer())
      e["stream"] = e["slot"] = p->second.stream;
    p->second.reply(e);
    pending.erase(p);
    return;
  }
  const std::string *type = str(e, "type");
  if (!type || *type == "hello")
    return;
  if (*type == "devices") { // the node's adapters
    const auto d = e.find("devices");
    node_info[s.node]["devices"] = d != e.end() && d->is_array() ? *d : json::array();
    cb.event(dump_safe(node_info[s.node]));
    return;
  }
  const auto st = e.find("stream");
  if (st == e.end() || !st->is_number_integer() || st->get<int>() < 0 || st->get<int>() >= kMaxStreams)
    return;
  const int ns = st->get<int>();
  int hs;
  if (*type == "caps") { // which adapter the node's stream holds now
    const std::string *mac = str(e, "mac");
    const auto &b = bound[s.node];
    if (mac && !mac->empty())
      hs = bind(s.node, ns, *mac, true);
    else if (const auto it = b.find(ns); it != b.end() && !open_caps(e))
      hs = it->second; // closed (stopped, unplugged): still the adapter it held, until another opens there
    else
      hs = bind(s.node, ns, s.node + "/" + std::to_string(ns));
  } else {
    hs = stream_for(s.node, ns);
  }
  if (hs < 0)
    return;
  e["stream"] = e["slot"] = hs;
  e["node"] = s.node;
  e["node_name"] = s.name;
  if (*type == "wifi")
    retag_marks(e, s.ahead);
  if (*type == "elrs") { // its UTC times, on this host's clock
    e.at("t_utc") = e.at("t_utc").get<double>() - s.clock.ahead;
    for (json &p : e.at("packets"))
      p.at(1) = p.at(1).get<double>() - s.clock.ahead;
  }
  std::string text = dump_safe(e);
  Remote &r = remotes[hs];
  if (*type == "caps")
    r.caps = std::move(e);
  else if (*type == "settings")
    r.settings = std::move(e);
  else if (*type == "status")
    r.status = std::move(e);
  cb.event(std::move(text));
}

void Hub::Impl::row_from_node(NodeSession &s, std::vector<uint8_t> &&frame) {
  const int hs = stream_for(s.node, get_le<uint16_t>(frame.data(), 56));
  if (hs < 0)
    return;
  s.ahead = retag_row(frame, hs);
  cb.row(std::move(frame));
}

// ------------------------------------------------------------------------------------- hub: pairing

json Hub::Impl::pairing_json() const {
  json nodes_ = json::array();
  for (const auto &p : keyring) {
    const auto up = nodes.find(p.id);
    nodes_.push_back({{"id", p.id}, {"name", p.name}, {"up", up != nodes.end()}, {"host", up != nodes.end() ? up->second->host : ""}});
  }
  json r = {{"type", "pairing"}, {"open", pair_open}, {"nodes", nodes_}, {"request", nullptr}, {"result", pair_result},
            {"stranger", stranger}};
  if (pair_open) {
    r["until_ms"] = std::chrono::duration_cast<std::chrono::milliseconds>(pair_until.time_since_epoch()).count();
    r["addrs"] = pair_addrs;
  }
  if (req && req->stage != Stage::keyed)
    r["request"] = {{"node", req->node}, {"name", req->name}, {"host", req->host}, {"code", req->secret.code},
                    {"accepted", req->stage == Stage::accepted}};
  return r;
}

void Hub::Impl::drop_request(const char *what) {
  if (!req)
    return;
  if (what)
    pair_result = {{"what", what}, {"name", req->name}, {"at_ms", wall_ms()}};
  const auto s = std::move(req->s);
  req.reset();
  if (s)
    s->close(); // (pair_lost finds nothing left to drop)
}

void Hub::Impl::close_window(const char *what) {
  pair_open = false;
  pair_timer.cancel();
  if (req && req->stage != Stage::accepted) // (one already accepted finishes)
    drop_request(what);
  else if (!req && what)
    pair_result = {{"what", what}, {"name", ""}, {"at_ms", wall_ms()}};
  pairing_changed();
}

void Hub::Impl::arm_window(std::chrono::seconds d) {
  pair_until = std::chrono::system_clock::now() + d;
  pair_timer.expires_after(d); // (a wait already set ends: operation_aborted)
  pair_timer.async_wait([this](beast::error_code ec) {
    if (!ec)
      close_window(req ? "timeout" : pair_heard ? "ended" : "closed");
  });
}

void Hub::Impl::not_paired(const std::string &node, const std::string &name, const std::string &host) {
  pair_heard = pair_heard || pair_open;
  const auto now = std::chrono::steady_clock::now(); // (a node retries every 30 s: shown while it knocks)
  if (now - stranger_logged > std::chrono::minutes(1)) {
    stranger_logged = now;
    std::fprintf(stderr, "wsdr-studiod: hub: node %s (%s) is not paired with this hub (Fleet: Add a node)\n", name.c_str(),
                 host.c_str());
  }
  if (now - stranger_sent < std::chrono::seconds(5))
    return;
  stranger_sent = now;
  stranger = {{"node", node}, {"name", name}, {"host", host}, {"at_ms", wall_ms()}};
  pairing_changed();
}

void Hub::Impl::pair_lost(const NodeSession *s) {
  if (!req || req->s.get() != s)
    return;
  req->s.reset();
  drop_request(req->stage == Stage::keyed ? nullptr : "left"); // (one that never showed a code: nothing to say)
  pairing_changed();
}

bool Hub::Impl::pair_msg(NodeSession &s, const json &j) {
  const std::string type = *str(j, "type");
  if (type == "pair") {
    pair_heard = pair_heard || pair_open;
    const std::string *n = str(j, "node"), *nm = str(j, "name"), *c = str(j, "commit");
    if (!n || n->empty() || n->size() > 64 || !c || !is_key(*c))
      return false;
    if (!pair_open || req) {
      s.send_text(dump_safe({{"type", pair_open ? "pair_busy" : "pair_closed"}, {"name", hostname()}}));
      return true; // (the node closes; until then it holds an unauthenticated slot for the handshake's time)
    }
    req = Request{s.shared_from_this(), *n, nm && !nm->empty() ? nm->substr(0, 64) : *n, s.remote_host(), *c, pair_key(), {}, Stage::keyed};
    // its key at once (a node that sits on the slot without it is dropped like any unauthenticated link)
    s.hold_until(std::chrono::steady_clock::now() + kAuthTimeout);
    const auto left = std::chrono::duration_cast<std::chrono::seconds>(ask_until() - std::chrono::system_clock::now());
    s.send_text(dump_safe({{"type", "pair_key"}, {"hub", id}, {"name", hostname()}, {"key", req->key.pub}, {"left", left.count()}}));
    return true;
  }
  if (!req || req->s.get() != &s)
    return false;
  if (type == "pair_reveal" && req->stage == Stage::keyed) {
    const std::string *k = str(j, "key");
    if (!k || !is_key(*k) || !same_secret(pair_commit(*k), req->commit) ||
        !pair_derive(req->key.priv, *k, pair_transcript(req->node, id, req->commit, *k, req->key.pub), req->secret))
      return false;
    req->stage = Stage::asking;
    s.hold_until(std::chrono::steady_clock::now() + std::chrono::seconds(150)); // (the window ends it sooner)
    if (ask_until() > pair_until) // (time to compare the codes)
      arm_window(kMinAsk);
    std::fprintf(stderr, "wsdr-studiod: hub: %s (%s) asks to pair, code %s\n", req->name.c_str(), req->host.c_str(),
                 req->secret.code.c_str());
    pairing_changed();
    return true;
  }
  if (type == "pair_done" && req->stage == Stage::accepted) {
    const std::string *proof = str(j, "proof");
    if (!proof || !same_secret(*proof, pair_proof(req->secret, "node")))
      return false;
    std::erase_if(keyring, [&](const PairedNode &p) { return p.id == req->node; }); // (paired again: replaced)
    keyring.push_back({req->node, req->name, req->secret.secret,
                       std::chrono::duration_cast<std::chrono::seconds>(std::chrono::system_clock::now().time_since_epoch()).count()});
    std::string err;
    if (!save_keyring(keyring, err)) {
      std::fprintf(stderr, "wsdr-studiod: hub: %s\n", err.c_str());
      keyring.pop_back();
      return false; // (the node is not told it is paired: it keeps no secret)
    }
    std::fprintf(stderr, "wsdr-studiod: hub: paired %s (%s)\n", req->name.c_str(), req->node.c_str());
    if (stranger.is_object() && stranger["node"] == req->node) // (that one is paired now)
      stranger = nullptr;
    s.send_text(dump_safe({{"type", "pair_saved"}})); // (the node keeps its secret now, and hangs up)
    s.hold_until(std::chrono::steady_clock::now() + kAuthTimeout);
    req->s.reset(); // (its link ends by itself: the message above still goes out)
    drop_request("paired");
    close_window(nullptr); // (one node per Add a node)
    return true;
  }
  return false;
}

void Hub::pairing(bool open) {
  auto &im = *_impl;
  if (!open)
    return im.close_window(nullptr); // (the user closed it: nothing to say)
  im.pair_open = true;
  im.pair_result = nullptr;
  im.pair_heard = false;
  im.pair_addrs = lan_addresses();
  im.arm_window(kPairWindow);
  im.pairing_changed();
}

bool Hub::answer(const std::string &node, bool accept) {
  auto &im = *_impl;
  if (!im.req || im.req->stage != Impl::Stage::asking || im.req->node != node || !im.req->s)
    return false;
  if (accept) {
    im.req->s->send_text(dump_safe({{"type", "pair_ok"}, {"proof", pair_proof(im.req->secret, "hub")}}));
    im.req->stage = Impl::Stage::accepted;
    im.req->s->hold_until(std::chrono::steady_clock::now() + std::chrono::seconds(10)); // (its done, past the window too)
  } else {
    im.req->s->send_text(dump_safe({{"type", "pair_refused"}}));
    im.req->s->hold_until(std::chrono::steady_clock::now() + kAuthTimeout);
    im.req->s.reset(); // (the message goes out; its link ends by itself)
    im.drop_request("refused");
  }
  im.pairing_changed();
  return true;
}

bool Hub::forget(const std::string &node) {
  auto &im = *_impl;
  if (!std::erase_if(im.keyring, [&](const PairedNode &p) { return p.id == node; }))
    return false;
  im.save_keyring_logged();
  if (const auto it = im.nodes.find(node); it != im.nodes.end())
    it->second->close(); // (it can no longer prove a secret: it does not join again)
  std::fprintf(stderr, "wsdr-studiod: hub: forgot node %s\n", node.c_str());
  im.pairing_changed();
  return true;
}

bool Hub::has_paired() const { return !_impl->keyring.empty(); }

Hub::Hub(net::io_context &io, Callbacks cb) : _impl(std::make_unique<Impl>(io, std::move(cb))) {}

Hub::~Hub() {
  beast::error_code ignored;
  _impl->acc.close(ignored);
  _impl->beacon_timer.cancel();
  _impl->accept_timer.cancel();
  _impl->pair_timer.cancel();
  _impl->drop_request(nullptr);
  for (auto &[n, s] : std::map(_impl->nodes))
    s->close();
}

const std::string &Hub::id() const { return _impl->id; }

bool Hub::listen(std::string &err) {
  beast::error_code ec;
  const tcp::endpoint ep(net::ip::address_v4::any(), kLanPort);
  auto &a = _impl->acc;
  a.open(ep.protocol(), ec);
  if (!ec)
    a.set_option(net::socket_base::reuse_address(true), ec);
  if (!ec)
    a.bind(ep, ec);
  if (!ec)
    a.listen(net::socket_base::max_listen_connections, ec);
  if (!ec)
    _impl->beacon.open(udp::v4(), ec);
  if (!ec)
    _impl->beacon.set_option(net::socket_base::broadcast(true), ec);
  if (ec) {
    err = ec.message();
    return false;
  }
  _impl->accept();
  _impl->send_beacon();
  return true;
}

bool Hub::has_stream(int stream) const { return _impl->remotes.count(stream) != 0; }

std::vector<int> Hub::streams() const {
  std::vector<int> v;
  for (const auto &kv : _impl->remotes)
    v.push_back(kv.first);
  return v;
}

void Hub::submit(int stream, json cmd, std::function<void(const json &)> reply) {
  const auto &r = _impl->remotes.at(stream);
  const json id = cmd.contains("id") ? cmd["id"] : json();
  const auto n = _impl->nodes.find(r.node);
  if (r.node_stream < 0)
    return reply(error_reply("away", "adapter " + r.key + " is on no node now", id));
  if (n == _impl->nodes.end())
    return reply(error_reply("away", "node " + _impl->node_name(r.node) + " is not connected", id));
  const uint64_t rid = _impl->next_rid++;
  _impl->pending[rid] = {std::move(reply), id, n->second.get(), stream};
  cmd.erase("slot");
  cmd["id"] = rid;
  cmd["stream"] = r.node_stream;
  n->second->send_text(dump_safe(cmd));
}

std::vector<std::string> Hub::snapshot() const {
  std::vector<std::string> v = {dump_safe(_impl->pairing_json())};
  for (const auto &[n, info] : _impl->node_info)
    v.push_back(dump_safe(info));
  for (const auto &[s, r] : _impl->remotes)
    for (const json *e : {&r.caps, &r.settings, &r.status}) // (empty for one on no node now)
      if (!e->is_null())
        v.push_back(dump_safe(*e));
  return v;
}

bool Hub::reachable(int stream) const {
  const auto it = _impl->remotes.find(stream);
  return it != _impl->remotes.end() && it->second.node_stream >= 0 && _impl->nodes.count(it->second.node);
}

std::vector<std::pair<int, json>> Hub::adapters() const {
  std::vector<std::pair<int, json>> v;
  for (const auto &[s, r] : _impl->remotes)
    if (r.node_stream >= 0 && _impl->nodes.count(r.node) && Impl::open_caps(r.caps))
      v.emplace_back(s, r.caps);
  return v;
}

void Hub::want_rows(bool on) {
  if (on == _impl->rows_on)
    return;
  _impl->rows_on = on;
  for (const auto &[n, s] : _impl->nodes)
    s->send_text(dump_safe({{"cmd", "rows"}, {"on", on}}));
}

// ------------------------------------------------------------------------------------- node: pairing

bool valid_pair_host(const std::string &h) {
  return h.size() <= 255 && h.find_first_not_of("ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789.:-") == std::string::npos;
}

bool pair_with_hub(const std::string &host_in, const std::string &node_id, const std::function<void(const json &)> &report,
                   const std::function<bool(const std::string &secret, const NodeHub &hub, std::string &err)> &keep,
                   const std::atomic<bool> *cancel) {
  json st = {{"state", "looking"}};
  const auto fail = [&](const std::string &msg) {
    st["state"] = "failed";
    st["msg"] = msg;
    report(st);
    return false;
  };
  if (!valid_pair_host(host_in))
    return fail("the hub: a name or address, [:PORT]");
  net::io_context io;
  std::string host = host_in, port = std::to_string(kLanPort), hub_name;
  bool reached = false; // (a hub answered: a step that fails after this is not the firewall)
  bool cancelled = false, committed = false; // committed: the hub's Pair checked out (a cancel no longer counts)
  // io's work until it is done or end; a cancel calls stop (which closes what is open: its handlers end)
  const auto run = [&](std::chrono::steady_clock::time_point end, const std::function<void()> &stop) {
    for (io.restart(); !io.stopped() && std::chrono::steady_clock::now() < end;) {
      io.run_for(std::chrono::milliseconds(100));
      if (cancel && *cancel && !cancelled && !committed)
        cancelled = true, stop();
    }
  };
  if (const auto c = host.rfind(':'); c != std::string::npos && host.find(':') == c) // (HOST:PORT, not IPv6)
    port = host.substr(c + 1), host = host.substr(0, c);
  try {
    if (host.empty()) { // a hub that is pairing, by its beacon (two at once: the user names one)
      report(st);
      udp::socket u(io);
      u.open(udp::v4());
      u.set_option(net::socket_base::reuse_address(true));
      u.bind(udp::endpoint(net::ip::address_v4::any(), kLanPort));
      std::map<std::string, std::pair<std::string, unsigned>> found; // host -> name, port
      auto end = std::chrono::steady_clock::now() + std::chrono::seconds(10);
      while (std::chrono::steady_clock::now() < end) {
        std::array<char, 512> b{};
        udp::endpoint from;
        beast::error_code ec;
        size_t n = 0;
        bool got = false;
        u.async_receive_from(net::buffer(b), from, [&](beast::error_code e, size_t k) { ec = e, n = k, got = true; });
        run(end, [&] { u.cancel(); });
        if (cancelled)
          throw std::runtime_error("cancelled");
        if (!got) { // (time is up)
          u.cancel();
          io.restart();
          io.run();
          break;
        }
        const auto bc = ec ? std::nullopt : parse_beacon(b.data(), n);
        if (!bc || !bc->pairing)
          continue;
        if (found.empty())
          end = std::min(end, std::chrono::steady_clock::now() + std::chrono::seconds(3)); // (another one too?)
        const std::string h = from.address().to_string();
        found[h] = {bc->name.empty() ? h : bc->name, bc->port};
      }
      if (found.empty())
        return fail("no hub is pairing: in the studio, Fleet, press Add a node (a hub on another network: give its address; "
                    "none heard at all: is UDP " + std::to_string(kLanPort) + " open on this host?)");
      if (found.size() > 1) {
        std::string l;
        for (const auto &[h, np] : found)
          l += (l.empty() ? "" : ", ") + np.first + " (" + h + ")";
        return fail("more than one hub is pairing: " + l + ". Give the address of yours");
      }
      host = found.begin()->first;
      hub_name = found.begin()->second.first;
      port = std::to_string(found.begin()->second.second);
    }
    // every step runs with a deadline (the stream's expiry ends a step that takes longer: a hub gone silent)
    websocket::stream<beast::tcp_stream> ws(io);
    const auto step = [&](std::chrono::seconds limit, const auto &start) {
      beast::error_code ec;
      beast::get_lowest_layer(ws).expires_after(limit);
      start([&ec](beast::error_code e, auto &&...) { ec = e; });
      run(std::chrono::steady_clock::time_point::max(), [&] { beast::get_lowest_layer(ws).close(); });
      if (cancelled) // (also when the step ended in the same slice)
        throw std::runtime_error("cancelled");
      if (ec)
        throw boost::system::system_error(ec);
    };
    tcp::resolver r(io);
    const auto eps = r.resolve(host, port);
    if (cancel && *cancel) // (the name took its time)
      cancelled = true, throw std::runtime_error("cancelled");
    step(std::chrono::seconds(5), [&](auto h) { beast::get_lowest_layer(ws).async_connect(eps, h); });
    step(std::chrono::seconds(10), [&](auto h) { ws.async_handshake(host + ":" + port, "/node", h); });
    std::chrono::seconds wait{10}; // (for the next answer)
    const auto read = [&]() -> json {
      beast::flat_buffer b;
      step(wait, [&](auto h) { ws.async_read(b, h); });
      const auto d = b.data();
      const auto *p = static_cast<const char *>(d.data());
      const json j = json::parse(p, p + d.size(), nullptr, false);
      return j.is_object() ? j : json::object();
    };
    const auto write = [&](const json &j) {
      const std::string t = dump_safe(j);
      ws.text(true);
      step(std::chrono::seconds(10), [&](auto h) { ws.async_write(net::buffer(t), h); });
    };
    const auto type = [](const json &j) {
      const std::string *t = str(j, "type");
      return t ? *t : std::string();
    };
    const json ch = read(); // (the challenge, for nodes that join: its hub id)
    reached = true;
    const std::string *hub_id = str(ch, "hub");
    if (!hub_id || hub_id->empty() || hub_id->size() > 64)
      return fail(host + " is not a wsdr-studio hub");
    const std::string hub = *hub_id;
    const PairKey k = pair_key();
    const std::string commit = pair_commit(k.pub);
    write({{"type", "pair"}, {"node", node_id}, {"name", hostname()}, {"commit", commit}});
    const json pk = read();
    if (const std::string *nm = str(pk, "name"); nm && !nm->empty())
      hub_name = nm->substr(0, 64);
    if (hub_name.empty())
      hub_name = host;
    st["hub"] = hub_name;
    st["host"] = host;
    if (type(pk) == "pair_closed")
      return fail(hub_name + " is not pairing: in its studio, Fleet, press Add a node");
    if (type(pk) == "pair_busy")
      return fail(hub_name + " is pairing another node: try again in a moment");
    const std::string *hk = str(pk, "key");
    if (type(pk) != "pair_key" || !hk || !is_key(*hk))
      return fail(hub_name + " answered something else");
    write({{"type", "pair_reveal"}, {"key", k.pub}});
    PairSecret ps;
    if (!pair_derive(k.priv, *hk, pair_transcript(node_id, hub, commit, k.pub, *hk), ps))
      return fail(hub_name + " sent a key that is no key");
    st["state"] = "code";
    st["code"] = ps.code;
    if (const auto l = pk.find("left"); l != pk.end() && l->is_number_unsigned())
      st["left"] = std::min<long long>(l->get<long long>(), 600); // (the seconds the hub waits, from now)
    report(st);
    wait = std::chrono::seconds(150); // (the user answers there: the hub's window is 2 minutes)
    const json a = read();
    wait = std::chrono::seconds(10);
    st.erase("code");
    st.erase("left");
    if (type(a) == "pair_refused") {
      st["state"] = "refused";
      report(st);
      return false;
    }
    const std::string *proof = str(a, "proof");
    if (type(a) != "pair_ok" || !proof || !same_secret(*proof, pair_proof(ps, "hub")))
      return fail(hub_name + "'s answer did not check out");
    committed = true; // (the hub keeps it once it has our pair_done: we finish too)
    write({{"type", "pair_done"}, {"proof", pair_proof(ps, "node")}});
    if (type(read()) != "pair_saved") // (the hub keeps it first: a node never holds a secret its hub lacks)
      return fail(hub_name + " did not keep the pairing");
    beast::get_lowest_layer(ws).close(); // (the hub hangs up too)
    if (std::string err; !keep(ps.secret, NodeHub{hub, hub_name, host, port}, err))
      return fail(err);
    st["state"] = "paired";
    report(st);
    return true;
  } catch (const std::exception &e) {
    if (cancelled) {
      report({{"state", "cancelled"}});
      return false;
    }
    if (st.value("state", "") == "code")
      return fail(hub_name + " ended the pairing (time ran out, or it was cancelled)");
    const auto *se = dynamic_cast<const boost::system::system_error *>(&e); // (its words, not where it was thrown)
    return fail("cannot pair with " + (host.empty() ? std::string("a hub") : host + ":" + port) + ": " +
                (se ? se->code().message() : std::string(e.what())) +
                (reached || host.empty() ? ""
                 : se && se->code() == net::error::connection_refused ? " (nothing listens there: in its studio, Fleet, press Add a node)"
                                                                       : " (is TCP " + port + " open in the hub PC's firewall?)"));
  }
}

// --------------------------------------------------------------------------------------------- node

struct NodeLink::Impl : std::enable_shared_from_this<NodeLink::Impl> {
  struct Conn { // one dial, until it is adopted or fails; its handlers hold it
    explicit Conn(net::io_context &io) : ws(io), timer(io) {}
    WsStream ws;
    net::steady_timer timer;
    beast::flat_buffer buf;
    std::string out;
    std::string link; // "NODE_IP:PORT>HUB_IP:PORT"
  };
  net::io_context &io;
  Server &srv;
  std::string secret, url, node_id, name;
  NodeHub mine; // the hub it is paired with: the only one it dials (no id: paired before hubs were kept, any)
  tcp::resolver resolver;
  udp::socket listen_sock;
  net::steady_timer retry;
  std::shared_ptr<Conn> conn;
  std::string host, port, hub_id, hub_nonce, my_nonce;
  std::string error;       // why the last dial failed (for /api/node); cleared once joined
  bool not_paired = false; // the hub said it does not know this node
  std::string beacon_name; // the name in the last beacon it followed
  std::set<std::string> refused_by; // (no hub id kept yet: paired before hubs were kept) hubs that said so
  int backoff_s = 1;
  bool busy = false; // dialling, or the link is up
  std::atomic<bool> adopted{false};
  Server::ClientPtr client; // the link, once the Server has it
  udp::endpoint from;
  std::array<char, 512> beacon_buf{};

  Impl(net::io_context &io, Server &srv, std::string s, NodeHub h, std::string u, std::string id)
      : io(io), srv(srv), secret(std::move(s)), url(std::move(u)), node_id(std::move(id)), name(hostname()),
        mine(std::move(h)), resolver(io), listen_sock(io), retry(io) {}

  void start() {
    if (!url.empty()) { // (valid_hub_url checked it)
      const std::string hp = hub_url(url).substr(5);
      const auto c = hp.rfind(':');
      host = c == std::string::npos ? hp : hp.substr(0, c);
      port = c == std::string::npos ? std::to_string(kLanPort) : hp.substr(c + 1);
      connect();
      return;
    }
    // its hub where it was last (another network's, too), and by its beacon wherever it is now
    host = mine.host, port = mine.port;
    connect();
    beast::error_code ec;
    listen_sock.open(udp::v4(), ec);
    if (!ec)
      listen_sock.set_option(net::socket_base::reuse_address(true), ec);
    if (!ec)
      listen_sock.bind(udp::endpoint(net::ip::address_v4::any(), kLanPort), ec);
    if (ec) {
      std::fprintf(stderr, "wsdr-studiod: cannot listen for a hub's beacon on UDP %u: %s\n", kLanPort, ec.message().c_str());
      return;
    }
    std::fprintf(stderr, "wsdr-studiod: node %s: looking for %s (UDP %u)\n", node_id.c_str(),
                 mine.name.empty() ? "its hub" : mine.name.c_str(), kLanPort);
    listen_beacon();
  }

  void listen_beacon() {
    listen_sock.async_receive_from(net::buffer(beacon_buf), from, [self = shared_from_this()](beast::error_code ec, size_t n) {
      if (ec == net::error::operation_aborted)
        return;
      const auto b = ec || self->busy || self->secret.empty() ? std::nullopt : parse_beacon(self->beacon_buf.data(), n);
      if (b && (self->mine.id.empty() ? !self->refused_by.count(b->hub) : b->hub == self->mine.id)) { // (only its own hub)
        self->host = self->from.address().to_string(); // (the retry dials there too)
        self->port = std::to_string(b->port);
        self->beacon_name = b->name;
        if (std::chrono::steady_clock::now() >= self->retry.expiry()) // (no sooner than the retry)
          self->connect();
      }
      self->listen_beacon();
    });
  }

  void connect() {
    if (secret.empty() || busy || host.empty()) // (not paired: set_secret dials; nowhere yet: a beacon)
      return;
    retry.cancel();
    busy = true;
    resolver.async_resolve(host, port, [self = shared_from_this()](beast::error_code ec, tcp::resolver::results_type r) {
      if (ec)
        return self->failed(self->unreachable(ec));
      auto c = self->conn = std::make_shared<Conn>(self->io);
      beast::get_lowest_layer(c->ws).expires_after(std::chrono::seconds(5));
      beast::get_lowest_layer(c->ws).async_connect(r, [self, c](beast::error_code ec, const tcp::endpoint &) {
        if (c != self->conn)
          return;
        if (ec)
          return self->failed(self->unreachable(ec));
        auto &sock = beast::get_lowest_layer(c->ws);
        sock.expires_never();
        beast::error_code e1, e2;
        c->link = endpoint(sock.socket().local_endpoint(e1)) + ">" + endpoint(sock.socket().remote_endpoint(e2));
        c->ws.set_option(link_timeout());
        c->ws.read_message_max(kMaxAuthMessage);
        c->ws.async_handshake(self->host + ":" + self->port, "/node", [self, c](beast::error_code ec) {
          if (c != self->conn)
            return;
          if (ec)
            return self->failed("handshake: " + ec.message());
          c->timer.expires_after(kAuthTimeout);
          c->timer.async_wait([self, c](beast::error_code e) {
            if (!e && c == self->conn)
              self->failed("the hub did not complete the handshake");
          });
          self->read(c);
        });
      });
    });
  }

  std::string unreachable(const beast::error_code &ec) const {
    return "cannot reach " + (mine.name.empty() ? std::string("the hub") : mine.name) + " at " + host + ":" + port + ": " +
           ec.message() + (ec == net::error::connection_refused ? " (is its studio running?)"
                                                                 : " (is its studio running? TCP " + port + " open in its firewall?)");
  }

  void reset_tries() { // (joined, or paired again)
    backoff_s = 1;
    error.clear();
    not_paired = false;
  }

  void failed(const std::string &why) {
    std::fprintf(stderr, "wsdr-studiod: hub link %s:%s: %s\n", host.c_str(), port.c_str(), why.c_str());
    error = why;
    busy = false;
    hub_nonce.clear();
    if (const auto c = std::move(conn)) {
      c->timer.cancel();
      beast::error_code ignored;
      beast::get_lowest_layer(c->ws).socket().close(ignored); // (its handlers end with an error; they hold c)
    }
    const auto wait = std::chrono::seconds(not_paired && !mine.id.empty() ? 30 : backoff_s); // (not paired: until it is again)
    backoff_s = std::min(backoff_s * 2, 10);
    retry.expires_after(wait);
    retry.async_wait([self = shared_from_this()](beast::error_code ec) {
      if (!ec)
        self->connect();
    });
  }

  void read(const std::shared_ptr<Conn> &c) {
    c->ws.async_read(c->buf, [self = shared_from_this(), c](beast::error_code ec, size_t) {
      if (c != self->conn)
        return; // an old dial's last read
      if (ec && !self->hub_nonce.empty() && self->mine.id.empty()) // (a hub that hangs up after our proof did not accept it)
        self->refused_by.insert(self->hub_id);
      if (ec)
        return self->failed(self->hub_nonce.empty() ? ec.message() : "the hub closed the link (not paired with this hub?)");
      const auto d = c->buf.data();
      const auto *p = static_cast<const char *>(d.data());
      const json j = c->ws.got_text() ? json::parse(p, p + d.size(), nullptr, false) : json();
      c->buf.consume(c->buf.size());
      if (!j.is_object())
        return self->failed("not a JSON object from the hub");
      self->handshake(c, j);
    });
  }

  // The two handshake messages from the hub; then the link goes to the Server.
  void handshake(const std::shared_ptr<Conn> &c, const json &j) {
    const std::string *type = str(j, "type"), *nonce = str(j, "nonce"), *hub = str(j, "hub"), *proof = str(j, "proof");
    if (type && *type == "challenge" && hub_nonce.empty() && nonce && is_nonce(*nonce) && hub && !hub->empty() &&
        hub->size() <= 64) {
      hub_nonce = *nonce;
      hub_id = *hub;
      my_nonce = random_hex(16);
      c->out = dump_safe({{"type", "auth"}, {"node", node_id}, {"name", name}, {"nonce", my_nonce},
                          {"proof", node_proof(secret, hub_nonce, my_nonce, node_id, c->link)}});
      c->ws.text(true);
      // (read again only once this is written: no operation may be pending when the stream is adopted)
      c->ws.async_write(net::buffer(c->out), [self = shared_from_this(), c](beast::error_code ec, size_t) {
        if (c != self->conn)
          return;
        if (ec)
          return self->failed(ec.message());
        self->read(c);
      });
      return;
    }
    if (type && *type == "not_paired" && !hub_nonce.empty()) {
      not_paired = true;
      if (mine.id.empty()) // (which hub is its own is not known: the others are skipped, not waited for)
        refused_by.insert(hub_id);
      return failed("the hub does not know this node (forgotten there, or its studio was reset): sudo wsdr-node pair");
    }
    if (type && *type == "welcome" && !hub_nonce.empty() && proof &&
        same_secret(*proof, hub_proof(secret, my_nonce, hub_nonce, hub_id, c->link))) {
      c->timer.cancel();
      conn.reset();
      hub_nonce.clear();
      reset_tries();
      const std::string name_now = mine.name.empty() ? beacon_name : mine.name; // (paired before hubs were kept: learnt)
      if (mine.id != hub_id || mine.host != host || mine.port != port || mine.name != name_now) { // (found at a new address: kept)
        mine.id = hub_id, mine.host = host, mine.port = port, mine.name = name_now;
        if (std::string err; !save_node_hub(mine, err))
          std::fprintf(stderr, "wsdr-studiod: %s\n", err.c_str());
      }
      adopted = true;
      std::fprintf(stderr, "wsdr-studiod: node %s: joined hub %s at %s:%s\n", node_id.c_str(), hub_id.c_str(),
                   host.c_str(), port.c_str());
      c->ws.read_message_max(64 * 1024); // (the hub sends commands only)
      client = srv.adopt(std::move(c->ws), [w = std::weak_ptr<Impl>(shared_from_this())] {
        if (auto self = w.lock()) {
          self->adopted = false;
          self->client.reset();
          self->failed("the link to the hub closed");
        }
      });
      return;
    }
    failed("the hub did not prove the node's secret (another hub?)");
  }
};

NodeLink::NodeLink(net::io_context &io, Server &srv, std::string secret, NodeHub hub, std::string hub_url, std::string node_id)
    : _impl(std::make_shared<Impl>(io, srv, std::move(secret), std::move(hub), std::move(hub_url), std::move(node_id))) {}
NodeLink::~NodeLink() {
  beast::error_code ignored;
  _impl->retry.cancel();
  _impl->listen_sock.close(ignored);
  if (_impl->conn)
    beast::get_lowest_layer(_impl->conn->ws).socket().close(ignored);
}
void NodeLink::start() { _impl->start(); }
void NodeLink::set_secret(std::string secret, NodeHub hub) {
  auto &im = *_impl;
  im.secret = std::move(secret);
  im.mine = std::move(hub);
  im.refused_by.clear();
  if (const auto c = im.client) // (joined to a hub before: that link ends, this one is dialled; a copy: on_close drops it)
    im.srv.close(c);
  else if (im.busy)
    im.failed("paired again");
  if (im.url.empty())
    im.host = im.mine.host, im.port = im.mine.port;
  im.reset_tries();
  im.retry.cancel();
  im.connect();
}
bool NodeLink::up() const { return _impl->adopted; }
json NodeLink::state() const {
  json j = {{"up", _impl->adopted.load()}, {"paired", !_impl->secret.empty()}};
  if (!_impl->host.empty())
    j["host"] = _impl->host, j["port"] = _impl->port;
  if (!_impl->hub_id.empty())
    j["hub"] = _impl->hub_id;
  if (!_impl->mine.name.empty())
    j["name"] = _impl->mine.name;
  if (!_impl->error.empty())
    j["error"] = _impl->error;
  if (_impl->not_paired)
    j["not_paired"] = true;
  return j;
}

} // namespace studio
