// SPDX-License-Identifier: GPL-2.0-only
#include "server.h"
#include "lan_auth.h" // same_secret
#include "protocol.h" // is_row

#include <boost/asio/ip/tcp.hpp>
#include <boost/asio/post.hpp>
#include <boost/beast/core.hpp>
#include <boost/beast/http.hpp>
#include <boost/beast/websocket.hpp>

#include <chrono>
#include <cstring>
#include <deque>
#include <set>
#include <filesystem>

namespace studio {

namespace beast = boost::beast;
namespace http = beast::http;
namespace websocket = beast::websocket;
namespace net = boost::asio;
using tcp = net::ip::tcp;
namespace fs = std::filesystem;

namespace {

constexpr size_t kMaxQueuedBinary = 32;
constexpr size_t kMaxQueuedTap = 4; // a tap's frames (video fields, 520-620 KB each) wait in a queue of their own:
                                    // a slow page skips fields, never spectrum rows, for them
constexpr size_t kMaxQueuedText = 1024; // a client this far behind is dropped

// The text a view (/ws/view, no token) gets: the state the overview draws and the answers to its watch
// commands. Of what the decoders find, only the ELRS links: the rest (wifi, tap, ...) carries devices' and
// networks' names and addresses.
bool view_may_see(const std::string &text) {
  static const std::set<std::string> kTypes = {"hello", "caps", "settings", "status", "plan", "elrs", "ack", "error"};
  const nlohmann::json j = nlohmann::json::parse(text, nullptr, false);
  return j.is_object() && j.contains("type") && j["type"].is_string() && kTypes.count(j["type"].get<std::string>());
}

bool host_ok(const ServerOptions &o, beast::string_view host) {
  const std::string p = ":" + std::to_string(o.port);
  return host == "127.0.0.1" + p || host == "localhost" + p;
}

bool origin_ok(const ServerOptions &o, beast::string_view origin) {
  if (origin.empty())
    return true; // non-browser client (browsers always send Origin on WebSocket requests)
  const std::string p = ":" + std::to_string(o.port);
  if (origin == "http://127.0.0.1" + p || origin == "http://localhost" + p)
    return true;
  for (const auto &e : o.extra_origins)
    if (origin == e)
      return true;
  return false;
}

// Value of `key` in a query string "a=1&b=2".
std::string param(beast::string_view list, const std::string &key) {
  for (size_t i = 0; i <= list.size();) {
    size_t e = list.find('&', i);
    if (e == beast::string_view::npos)
      e = list.size();
    auto kv = list.substr(i, e - i);
    while (!kv.empty() && kv.front() == ' ')
      kv.remove_prefix(1);
    if (kv.size() > key.size() && kv.substr(0, key.size()) == key && kv[key.size()] == '=')
      return std::string(kv.substr(key.size() + 1));
    i = e + 1;
  }
  return {};
}

std::string query(beast::string_view target) {
  const auto q = target.find('?');
  return q == beast::string_view::npos ? std::string() : std::string(target.substr(q + 1));
}

bool token_ok(const ServerOptions &o, beast::string_view target) { return same_secret(param(query(target), "t"), o.token); }

const char *mime(const std::string &ext) {
  if (ext == ".html") return "text/html; charset=utf-8";
  if (ext == ".js") return "text/javascript";
  if (ext == ".css") return "text/css";
  if (ext == ".svg") return "image/svg+xml";
  if (ext == ".png") return "image/png";
  if (ext == ".ico") return "image/x-icon";
  if (ext == ".json") return "application/json";
  if (ext == ".woff2") return "font/woff2";
  if (ext == ".map") return "application/json";
  return "application/octet-stream";
}

} // namespace

class WsClient : public std::enable_shared_from_this<WsClient> {
public:
  // view: a /ws/view client (no token): rows and state only, no taps' frames
  WsClient(tcp::socket &&s, Server &srv, bool view = false) : _ws(std::move(s)), _srv(srv), _rows_only(view), _view(view) {}
  // An adopted, already-open WebSocket (Server::adopt): rows only, and on_close when it ends.
  WsClient(WsStream &&ws, Server &srv, std::function<void()> on_close)
      : _ws(std::move(ws)), _srv(srv), _rows_only(true), _on_close(std::move(on_close)) {}

  void hang_up() {
    beast::error_code ignored;
    beast::get_lowest_layer(_ws).socket().close(ignored); // (its pending handlers end with an error)
    close();
  }

  void start_adopted() {
    _ws.read_message_max(64 * 1024);
    _srv.add(shared_from_this());
    if (_srv.handlers().on_open)
      _srv.handlers().on_open(shared_from_this());
    read();
  }
  void set_rows(bool on) { _rows = on; } // I/O thread
  bool view() const { return _view; }

  void accept(http::request<http::string_body> req) {
    _ws.set_option(websocket::stream_base::timeout::suggested(beast::role_type::server));
    // a small socket buffer: a page that stops reading (its thread busy) fills it in a fraction of a
    // second, and the queue above then skips rows instead of the loopback buffering seconds of them
    beast::error_code ignored;
    beast::get_lowest_layer(_ws).socket().set_option(net::socket_base::send_buffer_size(256 * 1024), ignored);
    // each message out at once: with Nagle a video field's tail (a field is 620 KB for PAL) waited for the page's ACK or
    // the next write, so every second field came 20 ms late, together with the next, and the page drew only one of the two
    beast::get_lowest_layer(_ws).socket().set_option(net::ip::tcp::no_delay(true), ignored);
    _ws.read_message_max(64 * 1024);
    _ws.async_accept(req, [self = shared_from_this()](beast::error_code ec) {
      if (ec)
        return;
      self->_srv.add(self);
      if (self->_srv.handlers().on_open)
        self->_srv.handlers().on_open(self);
      self->read();
    });
  }

  // I/O thread only.
  void send(std::shared_ptr<const std::string> text, std::shared_ptr<const std::vector<uint8_t>> bin) {
    if (_closed)
      return;
    if (bin && (!_rows || (_rows_only && !is_row(bin->data(), bin->size()))))
      return; // (rows paused by the client; an adopted link or a view carries no taps' frames)
    if (text && _view && !view_may_see(*text))
      return;
    if (text && _q.size() >= kMaxQueuedText) {
      close();
      beast::error_code ignored;
      beast::get_lowest_layer(_ws).socket().close(ignored);
      return;
    }
    const bool tap = bin && !is_row(bin->data(), bin->size()); // (which queue: decided here, once)
    if (tap ? _queued_tap >= kMaxQueuedTap : bin && _queued_bin >= kMaxQueuedBinary) {
      // a slow page: the oldest row (or tap frame) still waiting goes, so what it gets next is the newest
      // picture (the front may be in flight: the one after it)
      if (!tap)
        _srv.count_drop();
      for (auto it = _q.begin() + 1; it != _q.end(); ++it)
        if (it->bin && it->tap == tap) {
          (tap ? _queued_tap : _queued_bin)--;
          _q.erase(it);
          break;
        }
    }
    _q.push_back({std::move(text), std::move(bin), tap});
    if (_q.back().bin)
      (tap ? _queued_tap : _queued_bin)++;
    if (!_writing)
      write();
  }

private:
  struct Out {
    std::shared_ptr<const std::string> text;
    std::shared_ptr<const std::vector<uint8_t>> bin;
    bool tap = false; // a tap's frame (its own queue), not a spectrum row
  };

  void read() {
    _ws.async_read(_buf, [self = shared_from_this()](beast::error_code ec, size_t) {
      if (ec) {
        self->close();
        return;
      }
      if (self->_ws.got_text() && self->_srv.handlers().on_text) {
        const std::string s = beast::buffers_to_string(self->_buf.data());
        self->_srv.handlers().on_text(self, s);
      }
      self->_buf.consume(self->_buf.size());
      self->read();
    });
  }

  void write() {
    _writing = true;
    Out &o = _q.front();
    _ws.binary(o.bin != nullptr);
    auto done = [self = shared_from_this()](beast::error_code ec, size_t) {
      if (const Out &o = self->_q.front(); o.bin)
        (o.tap ? self->_queued_tap : self->_queued_bin)--;
      self->_q.pop_front();
      if (ec) {
        self->close();
        return;
      }
      if (!self->_q.empty())
        self->write();
      else
        self->_writing = false;
    };
    if (o.bin)
      _ws.async_write(net::buffer(*o.bin), std::move(done));
    else
      _ws.async_write(net::buffer(*o.text), std::move(done));
  }

  void close() {
    if (_closed)
      return;
    _closed = true;
    _srv.remove(shared_from_this());
    if (_on_close)
      _on_close();
  }

  WsStream _ws;
  Server &_srv;
  beast::flat_buffer _buf;
  std::deque<Out> _q;
  size_t _queued_bin = 0, _queued_tap = 0; // spectrum rows / taps' frames waiting
  bool _writing = false, _closed = false;
  bool _rows_only = false, _rows = true, _view = false;
  std::function<void()> _on_close;
};

class HttpSession : public std::enable_shared_from_this<HttpSession> {
public:
  HttpSession(tcp::socket &&s, Server &srv, std::string webroot)
      : _stream(std::move(s)), _srv(srv), _root(std::move(webroot)) {}
  void run() { read(); }

private:
  void read() {
    _req = {};
    _stream.expires_after(std::chrono::seconds(30));
    http::async_read(_stream, _buf, _req, [self = shared_from_this()](beast::error_code ec, size_t) {
      if (ec)
        return;
      self->handle();
    });
  }

  template <class Body> void reply(http::response<Body> &&res) {
    auto sp = std::make_shared<http::response<Body>>(std::move(res));
    http::async_write(_stream, *sp, [self = shared_from_this(), sp](beast::error_code ec, size_t) {
      if (ec || !sp->keep_alive()) {
        beast::error_code ignored;
        self->_stream.socket().shutdown(tcp::socket::shutdown_send, ignored);
        return;
      }
      self->read();
    });
  }

  void text(http::status st, std::string body, const char *type = "text/plain") {
    http::response<http::string_body> res{st, _req.version()};
    res.set(http::field::content_type, type);
    res.set(http::field::cache_control, "no-store");
    res.keep_alive(_req.keep_alive());
    if (_req.method() != http::verb::head) // a HEAD response never carries a body
      res.body() = std::move(body);
    res.prepare_payload();
    reply(std::move(res));
  }

  void handle() {
    const ServerOptions &o = _srv.options();
    if (!host_ok(o, _req[http::field::host]))
      return text(http::status::forbidden, "bad host\n");
    const std::string target(_req.target());
    const std::string path = target.substr(0, target.find('?'));
    if (websocket::is_upgrade(_req)) {
      const bool view = path == "/ws/view"; // (no token: it only watches, as GET /api reads)
      if ((path != "/ws" && !view) || (!view && !token_ok(o, _req.target())) || !origin_ok(o, _req[http::field::origin]))
        return text(http::status::forbidden, "forbidden\n");
      std::make_shared<WsClient>(_stream.release_socket(), _srv, view)->accept(std::move(_req));
      return;
    }
    const bool post = _req.method() == http::verb::post;
    if (path.rfind("/api/", 0) == 0 && path != "/api/hello" && _srv.handlers().on_api) {
      if (!post && _req.method() != http::verb::get)
        return text(http::status::method_not_allowed, "GET or POST\n");
      const bool pair_ok = (path == "/api/node/pair" || path == "/api/node/pair/cancel") && !o.pair_token.empty() && same_secret(param(query(_req.target()), "t"), o.pair_token);
      if (post && !token_ok(o, _req.target()) && !pair_ok)
        return text(http::status::forbidden, "forbidden\n");
      const std::string q = query(_req.target());
      auto [st, body] = _srv.handlers().on_api(post, path, [&q](const std::string &k) { return param(q, k); });
      return text(static_cast<http::status>(st), std::move(body) + "\n", "application/json");
    }
    if (_req.method() != http::verb::get)
      return text(http::status::method_not_allowed, "GET only\n");
    if (path == "/api/hello")
      return text(http::status::ok, "{\"app\":\"wsdr-studio\",\"protocol\":1}\n", "application/json");
    if (path.find("..") != std::string::npos || path.find('%') != std::string::npos ||
        path.find('\\') != std::string::npos || path.empty() || path[0] != '/')
      return text(http::status::bad_request, "bad path\n");
    std::error_code ec;
    const fs::path root = fs::weakly_canonical(_root, ec);
    fs::path file = fs::weakly_canonical(root / (path == "/" ? std::string("index.html") : path.substr(1)), ec);
    std::error_code ec2; // (no such page: not an error for the file itself)
    if (!ec && file.extension().empty() && fs::is_regular_file(file.string() + ".html", ec2))
      file += ".html"; // (a page by its name: /overview is overview.html)
    const std::string rs = root.string() + "/";
    if (ec || file.string().compare(0, rs.size(), rs) != 0 || !fs::is_regular_file(file))
      return text(http::status::not_found, "not found\n");
    http::file_body::value_type body;
    beast::error_code bec;
    body.open(file.c_str(), beast::file_mode::scan, bec);
    if (bec)
      return text(http::status::not_found, "not found\n");
    http::response<http::file_body> res{std::piecewise_construct, std::make_tuple(std::move(body)),
                                        std::make_tuple(http::status::ok, _req.version())};
    res.set(http::field::content_type, mime(file.extension().string()));
    res.set(http::field::cache_control, path.rfind("/assets/", 0) == 0 ? "max-age=31536000, immutable" : "no-cache");
    res.set("X-Content-Type-Options", "nosniff");
    res.keep_alive(_req.keep_alive());
    res.prepare_payload();
    reply(std::move(res));
  }

  beast::tcp_stream _stream;
  Server &_srv;
  std::string _root;
  beast::flat_buffer _buf;
  http::request<http::string_body> _req;
};

struct Server::Impl {
  tcp::acceptor acc;
  explicit Impl(net::io_context &io) : acc(io) {}
};

Server::Server(net::io_context &io, ServerOptions o, Handlers h)
    : _io(io), _o(std::move(o)), _h(std::move(h)), _impl(std::make_unique<Impl>(io)) {}

Server::~Server() = default;

bool Server::listen(std::string &err) {
  beast::error_code ec;
  const tcp::endpoint ep(net::ip::make_address("127.0.0.1"), _o.port);
  _impl->acc.open(ep.protocol(), ec);
  if (!ec)
    _impl->acc.set_option(net::socket_base::reuse_address(true), ec);
  if (!ec)
    _impl->acc.bind(ep, ec);
  if (!ec)
    _impl->acc.listen(net::socket_base::max_listen_connections, ec);
  if (ec) {
    err = ec.message();
    beast::error_code ignored;
    _impl->acc.close(ignored);
    return false;
  }
  accept_next();
  return true;
}

void Server::accept_next() {
  // One I/O thread runs everything, so no strands are needed.
  _impl->acc.async_accept([this](beast::error_code ec, tcp::socket s) {
    if (!ec)
      std::make_shared<HttpSession>(std::move(s), *this, _o.webroot)->run();
    if (_impl->acc.is_open())
      accept_next();
  });
}

void Server::close(const ClientPtr &c) { c->hang_up(); }

bool Server::is_view(const ClientPtr &c) { return c && c->view(); }

Server::ClientPtr Server::adopt(WsStream &&ws, std::function<void()> on_close) {
  auto c = std::make_shared<WsClient>(std::move(ws), *this, std::move(on_close));
  c->start_adopted();
  return c;
}

void Server::set_rows(const ClientPtr &c, bool on) {
  net::post(_io, [c, on] { c->set_rows(on); });
}

void Server::add(const ClientPtr &c) {
  std::lock_guard<std::mutex> l(_cm);
  _clients.insert(c);
  _nclients = _clients.size();
}

void Server::remove(const ClientPtr &c) {
  std::lock_guard<std::mutex> l(_cm);
  _clients.erase(c);
  _nclients = _clients.size();
}

void Server::broadcast_binary(std::vector<uint8_t> &&frame) {
  if (!_nclients)
    return;
  auto f = std::make_shared<const std::vector<uint8_t>>(std::move(frame));
  net::post(_io, [this, f] {
    std::set<ClientPtr> cs;
    {
      std::lock_guard<std::mutex> l(_cm);
      cs = _clients;
    }
    for (const auto &c : cs)
      c->send(nullptr, f);
  });
}

void Server::broadcast_text(std::string text) {
  if (!_nclients)
    return;
  auto t = std::make_shared<const std::string>(std::move(text));
  net::post(_io, [this, t] {
    std::set<ClientPtr> cs;
    {
      std::lock_guard<std::mutex> l(_cm);
      cs = _clients;
    }
    for (const auto &c : cs)
      c->send(t, nullptr);
  });
}

void Server::send_text(const std::weak_ptr<WsClient> &wc, std::string text) {
  auto t = std::make_shared<const std::string>(std::move(text));
  net::post(_io, [wc, t] {
    if (auto c = wc.lock())
      c->send(t, nullptr);
  });
}

} // namespace studio
