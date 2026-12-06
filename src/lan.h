// SPDX-License-Identifier: GPL-2.0-only
// Hub and node: several wsdr-studiod on one LAN as one receiver (docs/MULTISTATION.md, step 4).
//
// A node (wsdr-studiod --node) runs its engines as always and also dials a hub (--hub). Once both sides
// have proved the shared secret (lan_auth.h), the node hands the connection to its own Server as one more
// client: the hub then sees what any UI client sees (hello, caps, settings, status, events, row frames;
// not taps' frames) and sends the same commands a UI sends. The node's own UI stays as it is. If the hub
// goes away the node keeps running what it was told last and dials again.
//
// The hub numbers each remote adapter from kFirstRemoteStream up, by its efuse MAC (a node's stream
// that holds none: by node and stream), stable while the hub runs and wherever the adapter is plugged,
// and relays it to its UI clients like a local stream with "node" and "node_name" added; commands to
// such a stream go to the node and stream that hold it now. One that leaves its stream is announced as
// {"type":"caps","open":false,"detached":true}. While no UI client shows the fleet ({"cmd":"fleet",
// "watch":true}, main.cpp) the hub tells its nodes to pause their rows ({"cmd":"rows","on":false}).
//
// Discovery: the hub broadcasts a UDP beacon every 2 s ({"wsdr_hub":1,"hub":ID,"port":P} to port
// kLanPort); a node without --node-url dials the first one it hears. Security: the hub's LAN listener is
// separate from the UI server (which stays on 127.0.0.1) and takes nothing but /node WebSockets without
// an Origin, at most kMaxUnauthed at a time, 4 KiB messages until the secret is proved.
#pragma once

#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include <boost/asio/io_context.hpp>
#include <nlohmann/json.hpp>

namespace studio {

using json = nlohmann::json;
class Server;

constexpr uint16_t kLanPort = 8090; // the hub's node listener (TCP) and its beacon (UDP)

class Hub {
public:
  struct Callbacks {
    std::function<void(std::string text)> event;           // a remote stream's or node's event, for all UI clients
    std::function<void(std::vector<uint8_t> &&frame)> row; // a remote row frame (stream and t rewritten)
  };
  Hub(boost::asio::io_context &io, std::string secret, Callbacks cb);
  ~Hub();
  bool listen(std::string &err); // the TCP listener on all interfaces, and the beacon
  const std::string &id() const;

  // I/O thread only.
  bool has_stream(int stream) const;
  // A UI client's command to a remote stream; reply gets the node's answer (or an error if it is away).
  void submit(int stream, json cmd, std::function<void(const json &)> reply);
  std::vector<std::string> snapshot() const; // what a new UI client needs: nodes, remote caps/settings/status
  std::vector<int> streams() const;
  void want_rows(bool on); // tell the nodes (now, and each that joins) whether anyone watches their rows
  bool reachable(int stream) const; // on a stream of a connected node now
  // The remote adapters reachable now (on a stream of a connected node, open): stream and its caps.
  std::vector<std::pair<int, json>> adapters() const;

  struct Impl;

private:
  std::unique_ptr<Impl> _impl;
};

class NodeLink {
public:
  // hub_url: ws://HOST:PORT, or empty to dial the first beacon heard. srv adopts the link once it is up.
  // token_file: the secret (lan_auth.h), read at each dial: until it is there (not paired yet) the node waits.
  NodeLink(boost::asio::io_context &io, Server &srv, std::string token_file, std::string hub_url, std::string node_id);
  ~NodeLink();
  void start();
  bool up() const;

  struct Impl;

private:
  std::shared_ptr<Impl> _impl;
};

bool valid_hub_url(const std::string &url); // ws://HOST[:PORT]
std::string load_or_create_node_id();      // persistent per user (config_dir()/node-id)

} // namespace studio
