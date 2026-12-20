// SPDX-License-Identifier: GPL-2.0-only
// HTTP + WebSocket server (Boost.Beast, one I/O thread) for the web UI.
//
// Security model: local only. Binds 127.0.0.1. Every request must carry Host 127.0.0.1:PORT or
// localhost:PORT (DNS rebinding). The WebSocket /ws needs the session token as ?t=TOKEN plus, when a
// browser sends one, an Origin from the same two hosts (cross-site WebSocket). The token never appears
// in a URL the server hands out or on a command line: the desktop shell reads it from the backend's
// stdout and gives it to its own page over IPC; scripts read it from the private instance file. The
// WebSocket /ws/view needs no token, as GET /api: it only receives (rows and state: no taps' frames, and of what the
// decoders find the ELRS links only; server.cpp view_may_see) and
// may send only watch commands (main.cpp: the overview page, /overview: a view of what runs). Static
// files (the UI, no secrets) come from one directory, canonicalised; a path with no extension is its
// .html page. /api/... (on_api): GET for anyone on
// this host (state, no secrets), POST only with the token or the pair token (?t=TOKEN): it changes something.
//
// Thread safety: broadcast_* and send_text may be called from any thread; they post to the I/O thread.
// Each client has a bounded queue of binary frames: a slow client loses rows, nobody blocks.
#pragma once

#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <vector>

#include <boost/asio/io_context.hpp>
#include <boost/beast/core/tcp_stream.hpp>
#include <boost/beast/websocket/stream.hpp>

namespace studio {

class WsClient;
using WsStream = boost::beast::websocket::stream<boost::beast::tcp_stream>;

struct ServerOptions {
  uint16_t port = 8073;
  std::string token;
  std::string pair_token; // good for POST /api/node/pair and .../cancel only: a board's own app pairs its node with it
  std::string webroot;
  std::vector<std::string> extra_origins; // e.g. the Vite dev server
};

class Server {
public:
  using ClientPtr = std::shared_ptr<WsClient>;
  struct Handlers {
    std::function<void(const ClientPtr &)> on_open;
    std::function<void(const ClientPtr &, const std::string &text)> on_text;
    // /api/PATH other than /api/hello (I/O thread): its status and JSON body; arg(K): the query's K= value
    std::function<std::pair<int, std::string>(bool post, const std::string &path,
                                              const std::function<std::string(const std::string &)> &arg)> on_api;
  };
  Server(boost::asio::io_context &io, ServerOptions o, Handlers h);
  ~Server();
  // Bind and start accepting. false + err if the port is taken.
  bool listen(std::string &err);
  uint16_t port() const { return _o.port; }

  void broadcast_binary(std::vector<uint8_t> &&frame);
  void broadcast_text(std::string text);
  void send_text(const std::weak_ptr<WsClient> &c, std::string text);
  // A WebSocket already open and authenticated elsewhere (a node's link to its hub, lan.h) becomes one more
  // client: on_open, on_text and the broadcasts reach it like a UI's. It gets row frames, never taps'
  // frames. on_close runs (I/O thread) when it ends. I/O thread only.
  ClientPtr adopt(WsStream &&ws, std::function<void()> on_close);
  void close(const ClientPtr &c); // hang up on it (an adopted one's on_close runs)
  static bool is_view(const ClientPtr &c); // a /ws/view client: it only watches (main's on_text refuses its commands)
  // Rows on or off for one client ("rows" command): a hub with nobody watching pauses its nodes' rows.
  void set_rows(const ClientPtr &c, bool on);
  size_t clients() const { return _nclients; }
  uint64_t frames_dropped() const { return _dropped; }

  // used by the session classes
  const ServerOptions &options() const { return _o; }
  const Handlers &handlers() const { return _h; }
  void add(const ClientPtr &c);
  void accept_next();
  void remove(const ClientPtr &c);
  void count_drop() { _dropped++; }

private:
  struct Impl;
  boost::asio::io_context &_io;
  ServerOptions _o;
  Handlers _h;
  std::unique_ptr<Impl> _impl;
  std::mutex _cm;
  std::set<ClientPtr> _clients;
  std::atomic<size_t> _nclients{0};
  std::atomic<uint64_t> _dropped{0};
};

} // namespace studio
