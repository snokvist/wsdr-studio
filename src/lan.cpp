// SPDX-License-Identifier: GPL-2.0-only
#include "lan.h"
#include "lan_auth.h"
#include "protocol.h"
#include "server.h"

#include <unistd.h>

#include <boost/asio/ip/tcp.hpp>
#include <boost/asio/ip/udp.hpp>
#include <boost/asio/steady_timer.hpp>
#include <boost/beast/core.hpp>
#include <boost/beast/http.hpp>
#include <boost/beast/websocket.hpp>

#include <array>
#include <atomic>
#include <chrono>
#include <deque>
#include <fstream>
#include <map>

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

std::string hostname() {
  char b[256] = {};
  return ::gethostname(b, sizeof b - 1) == 0 && b[0] ? b : "node";
}

} // namespace

bool valid_hub_url(const std::string &url) {
  const std::string p = "ws://";
  if (url.rfind(p, 0) != 0 || url.size() == p.size() || url.find('/', p.size()) != std::string::npos)
    return false;
  const auto c = url.rfind(':');
  if (c < p.size())
    return true;
  const std::string port = url.substr(c + 1);
  return c > p.size() && !port.empty() && port.size() <= 5 && port.find_first_not_of("0123456789") == std::string::npos &&
         std::stoi(port) > 0 && std::stoi(port) < 65536;
}

std::string load_or_create_node_id() {
  const std::string f = config_dir() + "/node-id";
  std::ifstream in(f);
  std::string id;
  if (std::getline(in, id) && id.size() >= 8 && id.size() <= 64)
    return id;
  id = random_hex(8);
  std::ofstream(f) << id << "\n";
  return id;
}

// ---------------------------------------------------------------------------------------------- hub

class NodeSession;

struct Hub::Impl {
  net::io_context &io;
  std::string secret, id;
  Callbacks cb;
  tcp::acceptor acc;
  udp::socket beacon;
  net::steady_timer beacon_timer, accept_timer;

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

  Impl(net::io_context &io, std::string s, Callbacks c)
      : io(io), secret(std::move(s)), id(random_hex(8)), cb(std::move(c)), acc(io), beacon(io), beacon_timer(io),
        accept_timer(io) {}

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
  void send_beacon();
  bool admit(const std::string &node, const std::string &host);
  void node_up(const std::shared_ptr<NodeSession> &s);
  void node_down(const NodeSession *s);
  void fail_pending(const NodeSession *s);
  void from_node(const NodeSession &s, json e);
  void row_from_node(const NodeSession &s, std::vector<uint8_t> &&frame);
};

class NodeSession : public std::enable_shared_from_this<NodeSession> {
public:
  NodeSession(tcp::socket &&s, Hub::Impl &hub) : _ws(std::move(s)), _hub(hub), _timer(hub.io) {}
  std::string node, name, host; // host: the node's address (a reconnect comes from the same one)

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
    if (_authed)
      _hub.node_down(this);
    else
      _hub.unauthed--;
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
    if (!type || *type != "auth" || !n || n->empty() || n->size() > 64 || !nn || !is_nonce(*nn) || !proof)
      return false;
    beast::error_code e1, e2;
    const auto &sock = beast::get_lowest_layer(_ws).socket();
    const std::string link = endpoint(sock.remote_endpoint(e1)) + ">" + endpoint(sock.local_endpoint(e2));
    if (e1 || e2 || !same_secret(*proof, node_proof(_hub.secret, _nonce, *nn, *n, link)))
      return false;
    host = sock.remote_endpoint(e1).address().to_string();
    if (!_hub.admit(*n, host))
      return false;
    node = *n;
    name = nm && !nm->empty() ? nm->substr(0, 64) : node;
    _authed = true;
    _hub.unauthed--;
    _timer.cancel();
    _ws.read_message_max(kMaxMessage);
    send_text(dump_safe({{"type", "welcome"}, {"proof", hub_proof(_hub.secret, *nn, _nonce, _hub.id, link)}}));
    _hub.node_up(shared_from_this());
    return true;
  }

  websocket::stream<beast::tcp_stream> _ws;
  Hub::Impl &_hub;
  net::steady_timer _timer;
  beast::flat_buffer _buf;
  std::deque<std::shared_ptr<const std::string>> _q; // text out (the front is being written)
  std::string _nonce;
  bool _authed = false, _closed = false;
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
  const auto msg = std::make_shared<std::string>(dump_safe({{"wsdr_hub", 1}, {"hub", id}, {"port", kLanPort}}));
  beacon.async_send_to(net::buffer(*msg), udp::endpoint(net::ip::address_v4::broadcast(), kLanPort),
                       [msg](beast::error_code, size_t) {});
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

void Hub::Impl::row_from_node(const NodeSession &s, std::vector<uint8_t> &&frame) {
  const int hs = stream_for(s.node, get_le<uint16_t>(frame.data(), 56));
  if (hs < 0)
    return;
  retag_row(frame, hs);
  cb.row(std::move(frame));
}

Hub::Hub(net::io_context &io, std::string secret, Callbacks cb)
    : _impl(std::make_unique<Impl>(io, std::move(secret), std::move(cb))) {}

Hub::~Hub() {
  beast::error_code ignored;
  _impl->acc.close(ignored);
  _impl->beacon_timer.cancel();
  _impl->accept_timer.cancel();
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
  std::vector<std::string> v;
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
  std::string token_file, secret, url, node_id, name;
  bool told_unpaired = false;
  tcp::resolver resolver;
  udp::socket listen_sock;
  net::steady_timer retry;
  std::shared_ptr<Conn> conn;
  std::string host, port, hub_id, hub_nonce, my_nonce;
  int backoff_s = 1;
  bool busy = false; // dialling, or the link is up
  std::atomic<bool> adopted{false};
  udp::endpoint from;
  std::array<char, 512> beacon_buf{};

  Impl(net::io_context &io, Server &srv, std::string f, std::string u, std::string id)
      : io(io), srv(srv), token_file(std::move(f)), url(std::move(u)), node_id(std::move(id)), name(hostname()),
        resolver(io), listen_sock(io), retry(io) {}

  void start() {
    if (!url.empty()) { // (valid_hub_url checked it)
      const std::string hp = url.substr(5);
      const auto c = hp.rfind(':');
      host = c == std::string::npos ? hp : hp.substr(0, c);
      port = c == std::string::npos ? std::to_string(kLanPort) : hp.substr(c + 1);
      connect();
      return;
    }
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
    std::fprintf(stderr, "wsdr-studiod: node %s: looking for a hub (UDP %u)\n", node_id.c_str(), kLanPort);
    listen_beacon();
  }

  void listen_beacon() {
    listen_sock.async_receive_from(net::buffer(beacon_buf), from, [self = shared_from_this()](beast::error_code ec, size_t n) {
      if (ec == net::error::operation_aborted)
        return;
      if (!ec && !self->busy) {
        const json b = json::parse(self->beacon_buf.data(), self->beacon_buf.data() + n, nullptr, false);
        const auto v = b.is_object() ? b.find("wsdr_hub") : b.end(), p = b.is_object() ? b.find("port") : b.end();
        if (b.is_object() && v != b.end() && *v == 1 && p != b.end() && p->is_number_unsigned() && *p > 0u && *p < 65536u) {
          self->host = self->from.address().to_string();
          self->port = std::to_string(p->get<unsigned>());
          self->connect();
        }
      }
      self->listen_beacon();
    });
  }

  // the secret, read again at each dial (a node set up before it was paired joins once it is)
  bool load_secret() {
    std::string err;
    if (load_lan_token(token_file, false, secret, err)) {
      told_unpaired = false;
      return true;
    }
    if (!told_unpaired)
      std::fprintf(stderr, "wsdr-studiod: node not paired yet (%s): waiting\n", err.c_str());
    told_unpaired = true;
    return false;
  }

  void connect() {
    if (!load_secret()) {
      busy = false;
      if (!url.empty())
        retry_later();
      return;
    }
    busy = true;
    resolver.async_resolve(host, port, [self = shared_from_this()](beast::error_code ec, tcp::resolver::results_type r) {
      if (ec)
        return self->failed("resolve: " + ec.message());
      auto c = self->conn = std::make_shared<Conn>(self->io);
      beast::get_lowest_layer(c->ws).expires_after(std::chrono::seconds(5));
      beast::get_lowest_layer(c->ws).async_connect(r, [self, c](beast::error_code ec, const tcp::endpoint &) {
        if (c != self->conn)
          return;
        if (ec)
          return self->failed("connect: " + ec.message());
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

  void failed(const std::string &why) {
    std::fprintf(stderr, "wsdr-studiod: hub link %s:%s: %s\n", host.c_str(), port.c_str(), why.c_str());
    busy = false;
    hub_nonce.clear();
    if (const auto c = std::move(conn)) {
      c->timer.cancel();
      beast::error_code ignored;
      beast::get_lowest_layer(c->ws).socket().close(ignored); // (its handlers end with an error; they hold c)
    }
    if (url.empty()) // rediscover: the next beacon dials again
      return;
    retry_later();
  }

  void retry_later() {
    retry.expires_after(std::chrono::seconds(backoff_s));
    backoff_s = std::min(backoff_s * 2, 10);
    retry.async_wait([self = shared_from_this()](beast::error_code ec) {
      if (!ec)
        self->connect();
    });
  }

  void read(const std::shared_ptr<Conn> &c) {
    c->ws.async_read(c->buf, [self = shared_from_this(), c](beast::error_code ec, size_t) {
      if (c != self->conn)
        return; // an old dial's last read
      if (ec) // (a hub that hangs up after our proof did not accept it)
        return self->failed(self->hub_nonce.empty() ? ec.message() : "the hub closed the link (another lan-token?)");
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
    if (type && *type == "welcome" && !hub_nonce.empty() && proof &&
        same_secret(*proof, hub_proof(secret, my_nonce, hub_nonce, hub_id, c->link))) {
      c->timer.cancel();
      conn.reset();
      hub_nonce.clear();
      backoff_s = 1;
      adopted = true;
      std::fprintf(stderr, "wsdr-studiod: node %s: joined hub %s at %s:%s\n", node_id.c_str(), hub_id.c_str(),
                   host.c_str(), port.c_str());
      c->ws.read_message_max(64 * 1024); // (the hub sends commands only)
      srv.adopt(std::move(c->ws), [w = std::weak_ptr<Impl>(shared_from_this())] {
        if (auto self = w.lock()) {
          self->adopted = false;
          self->failed("the link to the hub closed");
        }
      });
      return;
    }
    failed("the hub did not prove the shared secret");
  }
};

NodeLink::NodeLink(net::io_context &io, Server &srv, std::string token_file, std::string hub_url, std::string node_id)
    : _impl(std::make_shared<Impl>(io, srv, std::move(token_file), std::move(hub_url), std::move(node_id))) {}
NodeLink::~NodeLink() {
  beast::error_code ignored;
  _impl->retry.cancel();
  _impl->listen_sock.close(ignored);
  if (_impl->conn)
    beast::get_lowest_layer(_impl->conn->ws).socket().close(ignored);
}
void NodeLink::start() { _impl->start(); }
bool NodeLink::up() const { return _impl->adopted; }

} // namespace studio
