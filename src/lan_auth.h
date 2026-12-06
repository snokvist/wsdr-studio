// SPDX-License-Identifier: GPL-2.0-only
// The shared LAN secret of a hub and its nodes, and the HMAC handshake that proves it without sending it.
//
// The secret is a file (default ~/.config/wsdr-studio/lan-token, mode 0600): the hub creates it on first
// use; copy it to each node. It never travels: a node connecting to a hub (or to anything answering the
// beacon) proves it knows the secret with an HMAC over both sides' fresh nonces and the connection's two
// endpoints, and the hub proves it back the same way. Neither a rogue hub nor a rogue node learns it or
// replays an old exchange, and a host that relays the handshake between a node and the real hub fails it:
// each side sees the relay's address where the other side's is expected. (After the handshake the link
// is plain TCP on the LAN: someone who can hijack TCP there is out of scope.)
//   hub -> node  {"type":"challenge","hub":H,"nonce":Nh}
//   node -> hub  {"type":"auth","node":N,"name":host,"nonce":Nn,"proof":hmac(secret,"node|"+Nh+"|"+Nn+"|"+N+"|"+L)}
//   hub -> node  {"type":"welcome","proof":hmac(secret,"hub|"+Nn+"|"+Nh+"|"+H+"|"+L)}
// L = "NODE_IP:PORT>HUB_IP:PORT", the TCP connection as each side sees it.
#pragma once

#include <string>

namespace studio {

std::string sha256_hex(const std::string &data);
std::string hmac_sha256_hex(const std::string &key, const std::string &msg);
std::string random_hex(int bytes); // from std::random_device
bool same_secret(const std::string &a, const std::string &b); // constant time for equal lengths; never for empty

// ~/.config/wsdr-studio (XDG_CONFIG_HOME respected), created 0700 when missing.
std::string config_dir();
std::string default_lan_token_file(); // config_dir() + "/lan-token"
std::string cache_dir();              // ~/.cache/wsdr-studio (XDG_CACHE_HOME respected); not created here
bool is_nonce(const std::string &s);  // 32..128 lowercase hex digits
// The secret in path (one line, at least 32 characters). create: make it (0600, its directory 0700) when
// missing. false + err when it is missing (and not created), unreadable, too short or readable by others.
bool load_lan_token(const std::string &path, bool create, std::string &token, std::string &err);

std::string node_proof(const std::string &secret, const std::string &hub_nonce, const std::string &node_nonce,
                       const std::string &node_id, const std::string &link);
std::string hub_proof(const std::string &secret, const std::string &node_nonce, const std::string &hub_nonce,
                      const std::string &hub_id, const std::string &link);

} // namespace studio
