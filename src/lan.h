// SPDX-License-Identifier: GPL-2.0-only
// Hub and node: several wsdr-studiod on one LAN as one receiver (docs/MULTISTATION.md, step 4).
//
// A node (wsdr-studiod --node) runs its engines as always and also dials a hub. Once both sides have
// proved the node's secret (made when it was paired: lan_auth.h), the node hands the connection to its own Server as one more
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
// Every 2 s it asks each for its time ({"cmd":"clock"}) and puts the UTC times of its ELRS packets on its own clock
// (protocol.h NodeClock).
//
// Discovery: the hub broadcasts a UDP beacon every 2 s ({"wsdr_hub":1,"hub":ID,"name":host,"port":P,
// "pairing":bool} to port kLanPort, its id kept in config_dir()/hub-id); a node without --node-url dials its own
// hub where it was last and wherever that hub's beacon is heard, and wsdr-studiod --pair looks for one that
// is pairing. A node the hub does not know is told {"type":"not_paired"} (it shows that, and waits). Security: the hub's LAN listener is
// separate from the UI server (which stays on 127.0.0.1) and takes nothing but /node WebSockets without
// an Origin, at most kMaxUnauthed at a time, 4 KiB messages until the secret is proved.
#pragma once

#include <atomic>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include <boost/asio/io_context.hpp>
#include <nlohmann/json.hpp>

#include "lan_auth.h"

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
  Hub(boost::asio::io_context &io, Callbacks cb); // its paired nodes: keyring_file()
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
  // Pairing (lan_auth.h): open for 2 minutes, or closed. A node that asks meanwhile is shown in the
  // {"type":"pairing",...} event with the code the hub derived, for the user to accept or refuse; one at a
  // time. forget: the node's secret goes from the keyring and its link drops.
  void pairing(bool open);
  bool answer(const std::string &node, bool accept); // false: that node is not asking now
  bool forget(const std::string &node);
  bool has_paired() const;

  struct Impl;

private:
  std::unique_ptr<Impl> _impl;
};

class NodeLink {
public:
  // hub_url: ws://HOST:PORT, or empty to dial the hubs whose beacons are heard. srv adopts the link once it
  // is up. secret: empty until the node is paired (it dials nothing until set_secret). I/O thread.
  // hub: the one it is paired with (lan_auth.h NodeHub): without hub_url it dials that one only, where it was
  // last and wherever its beacon is heard; a hub that answers at its address with another id is not trusted.
  NodeLink(boost::asio::io_context &io, Server &srv, std::string secret, NodeHub hub, std::string hub_url, std::string node_id);
  ~NodeLink();
  void start();
  void set_secret(std::string secret, NodeHub hub); // paired (again): dials that hub with it
  bool up() const;
  // {"up":bool,"paired":bool,"hub":ID,"name":N,"host":H,"port":P, "error":why (not up),"not_paired":true (the
  // hub said so)}: the hub last dialled, for /api/node
  json state() const;

  struct Impl;

private:
  std::shared_ptr<Impl> _impl;
};

bool valid_hub_url(const std::string &url); // ws://HOST[:PORT] or HOST[:PORT]
// The node's side of pairing (lan_auth.h): finds a hub that is pairing (host empty: by its beacon, else
// HOST[:PORT]), runs the exchange and waits for the user there. Blocking: a thread of its own. report gets
// each step: {"state":"looking"}, {"state":"code","code":"482913","hub":NAME,"host":H}, then
// {"state":"paired"|"refused"|"failed",...,"msg":why}. Once the hub has kept the pairing, keep gets the
// node's secret and its hub (false + err: failed); "paired" comes after it. Every step has a timeout.
// cancel (may be null): set from another thread, it stops pairing ({"state":"cancelled"}; the hub sees it leave).
// The code's step has "left": the seconds the hub waits for the user, from when it is reported.
bool pair_with_hub(const std::string &host, const std::string &node_id, const std::function<void(const json &)> &report,
                   const std::function<bool(const std::string &secret, const NodeHub &hub, std::string &err)> &keep,
                   const std::atomic<bool> *cancel = nullptr);
bool valid_pair_host(const std::string &host); // empty, or a name or address [:PORT]
std::string load_or_create_node_id();      // persistent per user (config_dir()/node-id)

} // namespace studio
