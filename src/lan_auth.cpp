// SPDX-License-Identifier: GPL-2.0-only
#include "lan_auth.h"
#include "../third_party/monocypher/monocypher.h"

#include <nlohmann/json.hpp>

#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <random>

namespace studio {

namespace {

// SHA-256 (FIPS 180-4), for the HMAC below; no crypto library needed for one handshake.
struct Sha256 {
  std::array<uint32_t, 8> h{0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a, 0x510e527f, 0x9b05688c, 0x1f83d9ab, 0x5be0cd19};
  uint8_t buf[64];
  size_t used = 0;
  uint64_t bits = 0;

  static uint32_t rotr(uint32_t x, int n) { return (x >> n) | (x << (32 - n)); }
  void block(const uint8_t *p) {
    static constexpr uint32_t k[64] = {
        0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4, 0xab1c5ed5, 0xd807aa98, 0x12835b01,
        0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174, 0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc,
        0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da, 0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147,
        0x06ca6351, 0x14292967, 0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85,
        0xa2bfe8a1, 0xa81a664b, 0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070, 0x19a4c116, 0x1e376c08,
        0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3, 0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208,
        0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2};
    uint32_t w[64];
    for (int i = 0; i < 16; i++)
      w[i] = uint32_t(p[4 * i]) << 24 | uint32_t(p[4 * i + 1]) << 16 | uint32_t(p[4 * i + 2]) << 8 | p[4 * i + 3];
    for (int i = 16; i < 64; i++) {
      const uint32_t s0 = rotr(w[i - 15], 7) ^ rotr(w[i - 15], 18) ^ (w[i - 15] >> 3);
      const uint32_t s1 = rotr(w[i - 2], 17) ^ rotr(w[i - 2], 19) ^ (w[i - 2] >> 10);
      w[i] = w[i - 16] + s0 + w[i - 7] + s1;
    }
    uint32_t a = h[0], b = h[1], c = h[2], d = h[3], e = h[4], f = h[5], g = h[6], hh = h[7];
    for (int i = 0; i < 64; i++) {
      const uint32_t t1 = hh + (rotr(e, 6) ^ rotr(e, 11) ^ rotr(e, 25)) + ((e & f) ^ (~e & g)) + k[i] + w[i];
      const uint32_t t2 = (rotr(a, 2) ^ rotr(a, 13) ^ rotr(a, 22)) + ((a & b) ^ (a & c) ^ (b & c));
      hh = g, g = f, f = e, e = d + t1, d = c, c = b, b = a, a = t1 + t2;
    }
    h[0] += a, h[1] += b, h[2] += c, h[3] += d, h[4] += e, h[5] += f, h[6] += g, h[7] += hh;
  }
  void add(const uint8_t *p, size_t n) {
    bits += uint64_t(n) * 8;
    while (n) {
      const size_t take = std::min(n, 64 - used);
      std::memcpy(buf + used, p, take);
      used += take, p += take, n -= take;
      if (used == 64)
        block(buf), used = 0;
    }
  }
  std::array<uint8_t, 32> done() {
    const uint64_t b = bits;
    const uint8_t one = 0x80, zero = 0;
    add(&one, 1);
    while (used != 56)
      add(&zero, 1);
    uint8_t len[8];
    for (int i = 0; i < 8; i++)
      len[i] = uint8_t(b >> (56 - 8 * i));
    add(len, 8);
    std::array<uint8_t, 32> out;
    for (int i = 0; i < 8; i++)
      for (int j = 0; j < 4; j++)
        out[4 * i + j] = uint8_t(h[i] >> (24 - 8 * j));
    return out;
  }
};

std::array<uint8_t, 32> sha256(const std::string &a, const std::string &b = {}) {
  Sha256 s;
  s.add(reinterpret_cast<const uint8_t *>(a.data()), a.size());
  s.add(reinterpret_cast<const uint8_t *>(b.data()), b.size());
  return s.done();
}

std::string hex(const uint8_t *p, size_t n) {
  static const char *d = "0123456789abcdef";
  std::string s(2 * n, '0');
  for (size_t i = 0; i < n; i++)
    s[2 * i] = d[p[i] >> 4], s[2 * i + 1] = d[p[i] & 15];
  return s;
}

} // namespace

std::string sha256_hex(const std::string &data) {
  const auto d = sha256(data);
  return hex(d.data(), d.size());
}

std::string hmac_sha256_hex(const std::string &key, const std::string &msg) {
  std::string k = key;
  if (k.size() > 64) {
    const auto d = sha256(k);
    k.assign(reinterpret_cast<const char *>(d.data()), d.size());
  }
  k.resize(64, '\0');
  std::string ipad(64, '\0'), opad(64, '\0');
  for (int i = 0; i < 64; i++)
    ipad[i] = char(k[i] ^ 0x36), opad[i] = char(k[i] ^ 0x5c);
  const auto inner = sha256(ipad, msg);
  const auto outer = sha256(opad, std::string(reinterpret_cast<const char *>(inner.data()), inner.size()));
  return hex(outer.data(), outer.size());
}

std::string random_hex(int bytes) {
  std::random_device rd;
  std::string raw(static_cast<size_t>(bytes), '\0');
  for (auto &c : raw)
    c = static_cast<char>(rd() & 0xff);
  return hex(reinterpret_cast<const uint8_t *>(raw.data()), raw.size());
}

bool same_secret(const std::string &a, const std::string &b) {
  if (a.size() != b.size() || a.empty())
    return false;
  unsigned char diff = 0;
  for (size_t i = 0; i < a.size(); i++)
    diff |= static_cast<unsigned char>(a[i] ^ b[i]);
  return diff == 0;
}

std::string config_dir() {
  const char *x = std::getenv("XDG_CONFIG_HOME");
  const char *h = std::getenv("HOME");
  const std::string d = (x && *x ? std::string(x) : std::string(h ? h : ".") + "/.config") + "/wsdr-studio";
  std::error_code ec;
  if (std::filesystem::create_directories(d, ec))
    ::chmod(d.c_str(), 0700);
  return d;
}

std::string default_node_secret_file() { return config_dir() + "/node-secret"; }
std::string keyring_file() { return config_dir() + "/nodes.json"; }

std::string cache_dir() {
  const char *x = std::getenv("XDG_CACHE_HOME");
  const char *h = std::getenv("HOME");
  return (x && *x ? std::string(x) : std::string(h ? h : ".") + "/.cache") + "/wsdr-studio";
}

static bool lower_hex(const std::string &s) {
  return std::all_of(s.begin(), s.end(), [](char c) { return (c >= '0' && c <= '9') || (c >= 'a' && c <= 'f'); });
}

bool is_nonce(const std::string &s) { return s.size() >= 32 && s.size() <= 128 && lower_hex(s); }

// path written whole (0600, then renamed over it: never half a file, never readable by others)
static bool write_private(const std::string &path, const std::string &content, std::string &err) {
  namespace fs = std::filesystem;
  std::error_code ec;
  const fs::path dir = fs::path(path).parent_path();
  if (!dir.empty() && fs::create_directories(dir, ec)) // (only a directory made here is narrowed)
    ::chmod(dir.c_str(), 0700);
  const std::string tmp = path + ".tmp";
  ::unlink(tmp.c_str());
  const int fd = ::open(tmp.c_str(), O_WRONLY | O_CREAT | O_EXCL | O_NOFOLLOW | O_CLOEXEC, 0600);
  bool ok = fd >= 0 && ::write(fd, content.data(), content.size()) == static_cast<ssize_t>(content.size());
  if (fd >= 0) {
    ok = ::fsync(fd) == 0 && ok;
    ::close(fd);
  }
  if (!ok || ::rename(tmp.c_str(), path.c_str()) != 0) {
    ::unlink(tmp.c_str());
    err = "cannot write " + path;
    return false;
  }
  return true;
}

bool load_secret(const std::string &path, std::string &secret, std::string &err) {
  struct stat st {};
  if (::stat(path.c_str(), &st) != 0) {
    err = path + " not found: not paired (sudo wsdr-node pair)";
    return false;
  }
  if (st.st_mode & 077) {
    err = path + " is readable by others (chmod 600 it)";
    return false;
  }
  std::ifstream f(path);
  std::string t;
  std::getline(f, t);
  while (!t.empty() && (t.back() == '\r' || t.back() == ' '))
    t.pop_back();
  if (t.size() < 32) {
    err = path + ": the secret must be at least 32 characters";
    return false;
  }
  secret = t;
  return true;
}

bool save_secret(const std::string &path, const std::string &secret, std::string &err) {
  return write_private(path, secret + "\n", err);
}

std::string node_hub_file() { return config_dir() + "/node-hub"; }

NodeHub load_node_hub() {
  std::ifstream f(node_hub_file());
  const nlohmann::json j = nlohmann::json::parse(f, nullptr, false);
  NodeHub h;
  if (!j.is_object())
    return h;
  const auto get = [&](const char *k) { return j.contains(k) && j[k].is_string() ? j[k].get<std::string>().substr(0, 255) : ""; };
  h.id = get("hub"), h.name = get("name"), h.host = get("host"), h.port = get("port");
  return h;
}

bool save_node_hub(const NodeHub &h, std::string &err) {
  return write_private(node_hub_file(),
                       nlohmann::json{{"hub", h.id}, {"name", h.name}, {"host", h.host}, {"port", h.port}}.dump() + "\n", err);
}

bool save_pairing(const std::string &secret, const NodeHub &h, std::string &err) {
  return save_node_hub(h, err) && save_secret(default_node_secret_file(), secret, err);
}

std::string node_proof(const std::string &secret, const std::string &hub_nonce, const std::string &node_nonce,
                       const std::string &node_id, const std::string &link) {
  return hmac_sha256_hex(secret, "node|" + hub_nonce + "|" + node_nonce + "|" + node_id + "|" + link);
}

std::string hub_proof(const std::string &secret, const std::string &node_nonce, const std::string &hub_nonce,
                      const std::string &hub_id, const std::string &link) {
  return hmac_sha256_hex(secret, "hub|" + node_nonce + "|" + hub_nonce + "|" + hub_id + "|" + link);
}

// ------------------------------------------------------------------------------------------- pairing

namespace {
bool unhex32(const std::string &h, uint8_t out[32]) {
  if (h.size() != 64)
    return false;
  for (size_t i = 0; i < 32; i++) {
    const auto nib = [](char c) { return c >= '0' && c <= '9' ? c - '0' : c >= 'a' && c <= 'f' ? c - 'a' + 10 : -1; };
    const int a = nib(h[2 * i]), b = nib(h[2 * i + 1]);
    if (a < 0 || b < 0)
      return false;
    out[i] = static_cast<uint8_t>(a << 4 | b);
  }
  return true;
}
} // namespace

PairKey pair_key() {
  uint8_t priv[32], pub[32];
  if (!unhex32(random_hex(32), priv))
    std::abort(); // (random_hex gives 64 hex digits)
  crypto_x25519_public_key(pub, priv);
  PairKey k{hex(priv, 32), hex(pub, 32)};
  crypto_wipe(priv, sizeof priv);
  return k;
}

std::string pair_commit(const std::string &pub) { return sha256_hex("wsdr-pair-commit|" + pub); }

std::string pair_transcript(const std::string &node_id, const std::string &hub_id, const std::string &commit,
                            const std::string &node_pub, const std::string &hub_pub) {
  return "wsdr-pair-v1|" + node_id + "|" + hub_id + "|" + commit + "|" + node_pub + "|" + hub_pub;
}

bool pair_derive(const std::string &priv, const std::string &peer_pub, const std::string &transcript, PairSecret &out) {
  uint8_t sk[32], pk[32], dh[32];
  if (!unhex32(priv, sk) || !unhex32(peer_pub, pk))
    return false;
  crypto_x25519(dh, sk, pk);
  uint8_t any = 0;
  for (uint8_t b : dh)
    any |= b;
  const std::string shared = hex(dh, 32);
  crypto_wipe(sk, sizeof sk);
  crypto_wipe(dh, sizeof dh);
  if (!any) // (a low-order point: no shared secret at all)
    return false;
  out.key = hmac_sha256_hex(shared, transcript);
  const unsigned long v = std::stoul(hmac_sha256_hex(out.key, "code").substr(0, 8), nullptr, 16);
  char c[8];
  std::snprintf(c, sizeof c, "%06lu", v % 1000000);
  out.code = c;
  out.secret = hmac_sha256_hex(out.key, "secret");
  return true;
}

std::string pair_proof(const PairSecret &p, const char *who) { return hmac_sha256_hex(p.key, std::string("confirm|") + who); }

bool is_key(const std::string &s) { return s.size() == 64 && lower_hex(s); }

std::vector<PairedNode> load_keyring(std::string &err) {
  std::vector<PairedNode> v;
  const std::string path = keyring_file();
  std::ifstream f(path);
  if (!f)
    return v; // (none paired yet)
  const nlohmann::json j = nlohmann::json::parse(f, nullptr, false);
  if (!j.is_object() || !j.contains("nodes") || !j["nodes"].is_array()) {
    err = path + " is not a keyring";
    return v;
  }
  for (const auto &n : j["nodes"])
    if (n.is_object() && n.value("id", "").size() && n.value("secret", "").size() >= 32)
      v.push_back({n.value("id", ""), n.value("name", ""), n.value("secret", ""), n.value("paired", 0LL)});
  return v;
}

bool save_keyring(const std::vector<PairedNode> &nodes, std::string &err) {
  nlohmann::json a = nlohmann::json::array();
  for (const auto &n : nodes)
    a.push_back({{"id", n.id}, {"name", n.name}, {"secret", n.secret}, {"paired", n.paired}});
  return write_private(keyring_file(), nlohmann::json{{"nodes", a}}.dump(1) + "\n", err);
}

} // namespace studio
