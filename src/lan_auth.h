// SPDX-License-Identifier: GPL-2.0-only
// A hub and its nodes: each node has a secret of its own, made when it was paired, and the HMAC
// handshake that proves it without sending it.
//
// Pairing (in the hub's app, Fleet -> Add a node; on the node, sudo wsdr-node pair): an X25519 exchange
// in which the node commits to its key first. Both sides derive a 6-digit code from what they saw; the node
// prints its own, the app shows its own, and the user presses Pair when they are the same. A man in the
// middle would see two different codes (one chance in a million to match, no second try: the commit stops
// him from choosing his key after seeing the hub's). Then both derive the node's secret from the exchange:
// it is never sent. The hub keeps it in its keyring (config_dir()/nodes.json, 0600), the node in
// config_dir()/node-secret (0600).
//   node -> hub  {"type":"pair","node":N,"name":host,"commit":sha256("wsdr-pair-commit|"+pubN)}
//   hub -> node  {"type":"pair_key","hub":H,"name":host,"key":pubH}
//   node -> hub  {"type":"pair_reveal","key":pubN}                 (both: the code; the app asks the user)
//   hub -> node  {"type":"pair_ok","proof":P(hub)} | {"type":"pair_refused"}
//   node -> hub  {"type":"pair_done","proof":P(node)}               (the hub saves the node in its keyring)
//
// Joining: a node connecting to a hub (or to anything answering the beacon) proves it knows its secret
// with an HMAC over both sides' fresh nonces and the connection's two endpoints, and the hub proves it back
// the same way. Neither a rogue hub nor a rogue node learns it or replays an old exchange, and a host that
// relays the handshake fails it: each side sees the relay's address where the other side's is expected.
// (After the handshake the link is plain TCP on the LAN: someone who can hijack TCP there is out of scope.)
//   hub -> node  {"type":"challenge","hub":H,"nonce":Nh}
//   node -> hub  {"type":"auth","node":N,"name":host,"nonce":Nn,"proof":hmac(secret,"node|"+Nh+"|"+Nn+"|"+N+"|"+L)}
//   hub -> node  {"type":"welcome","proof":hmac(secret,"hub|"+Nn+"|"+Nh+"|"+H+"|"+L)}
// L = "NODE_IP:PORT>HUB_IP:PORT", the TCP connection as each side sees it.
#pragma once

#include <string>
#include <vector>

namespace studio {

std::string sha256_hex(const std::string &data);
std::string hmac_sha256_hex(const std::string &key, const std::string &msg);
std::string random_hex(int bytes); // from std::random_device
bool same_secret(const std::string &a, const std::string &b); // constant time for equal lengths; never for empty

// ~/.config/wsdr-studio (XDG_CONFIG_HOME respected), created 0700 when missing.
std::string config_dir();
std::string default_node_secret_file(); // config_dir() + "/node-secret": a node's secret
std::string keyring_file();             // config_dir() + "/nodes.json": a hub's paired nodes
std::string cache_dir();                // ~/.cache/wsdr-studio (XDG_CACHE_HOME respected); not created here
bool is_nonce(const std::string &s);    // 32..128 lowercase hex digits
bool is_key(const std::string &s);      // 64 lowercase hex digits (an X25519 key, a commit)
// A node's secret in path (one line, at least 32 characters, not readable by others); false + err otherwise.
bool load_secret(const std::string &path, std::string &secret, std::string &err);
bool save_secret(const std::string &path, const std::string &secret, std::string &err);

std::string node_proof(const std::string &secret, const std::string &hub_nonce, const std::string &node_nonce,
                       const std::string &node_id, const std::string &link);
std::string hub_proof(const std::string &secret, const std::string &node_nonce, const std::string &hub_nonce,
                      const std::string &hub_id, const std::string &link);

// Pairing (above). Keys and commits are lowercase hex.
struct PairKey {
  std::string priv, pub;
};
PairKey pair_key(); // a fresh X25519 key pair
std::string pair_commit(const std::string &pub);
std::string pair_transcript(const std::string &node_id, const std::string &hub_id, const std::string &commit,
                            const std::string &node_pub, const std::string &hub_pub);
struct PairSecret {
  std::string key, code, secret; // the exchange's key, the 6-digit code, the node's secret
};
// false: peer_pub is no key (or a low-order point)
bool pair_derive(const std::string &priv, const std::string &peer_pub, const std::string &transcript, PairSecret &out);
std::string pair_proof(const PairSecret &p, const char *who); // who: "hub" or "node"

// The hub a node is paired with (config_dir()/node-hub): kept at pairing, and when the hub is found at
// another address. The node dials only this hub (lan.h).
struct NodeHub {
  std::string id, name, host, port;
};
// content to path, 0600, atomically (a temp file, fsync, rename); false + err otherwise
bool write_private(const std::string &path, const std::string &content, std::string &err);
std::string node_hub_file(); // config_dir() + "/node-hub"
NodeHub load_node_hub();     // none (or unreadable): all empty
bool save_node_hub(const NodeHub &h, std::string &err);
// A pairing: the hub first, then the secret (a node never holds a secret without its hub)
bool save_pairing(const std::string &secret, const NodeHub &h, std::string &err);

struct PairedNode {
  std::string id, name, secret;
  long long paired = 0; // when (Unix seconds)
};
std::vector<PairedNode> load_keyring(std::string &err); // none yet: empty, no err
bool save_keyring(const std::vector<PairedNode> &nodes, std::string &err);

} // namespace studio
