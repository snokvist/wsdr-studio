// SPDX-License-Identifier: GPL-2.0-only
#include "elrs.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <mutex>
#include <stdexcept>

#include <fftw3.h>

#include "dsp.h" // fftw_plan_mutex

namespace studio::elrs {

namespace {

const Mode kModes[] = {
    {50, 8, 12, 18, 8, 0, 2},
    {250, 6, 14, 22, 0, 2, 4},
};

const uint8_t kWhiten[kBytes] = {0xFF, 0xFE, 0xFC, 0xF8, 0xF0, 0xE1, 0xC2, 0x85}; // LoRa's, its first bytes

uint8_t hamming(int nib) { // LoRa's Hamming(8,4): d0 d1 d2 d3 p0 p1 p2 p3 from the top bit, d0 the nibble's low bit
  const int d0 = nib & 1, d1 = (nib >> 1) & 1, d2 = (nib >> 2) & 1, d3 = (nib >> 3) & 1;
  const int p0 = d0 ^ d1 ^ d2, p1 = d1 ^ d2 ^ d3, p2 = d0 ^ d1 ^ d3, p3 = d0 ^ d2 ^ d3;
  return uint8_t(d0 << 7 | d1 << 6 | d2 << 5 | d3 << 4 | p0 << 3 | p1 << 2 | p2 << 1 | p3);
}

int bits_of(const Mode &m, int i) { return i < m.short_syms ? m.sf - 2 : m.sf; }

// MD5 (RFC 1321), for the phrase's UID only
std::array<uint8_t, 16> md5(const std::string &s) {
  static const uint32_t k[64] = {
      0xd76aa478, 0xe8c7b756, 0x242070db, 0xc1bdceee, 0xf57c0faf, 0x4787c62a, 0xa8304613, 0xfd469501, 0x698098d8, 0x8b44f7af, 0xffff5bb1,
      0x895cd7be, 0x6b901122, 0xfd987193, 0xa679438e, 0x49b40821, 0xf61e2562, 0xc040b340, 0x265e5a51, 0xe9b6c7aa, 0xd62f105d, 0x02441453,
      0xd8a1e681, 0xe7d3fbc8, 0x21e1cde6, 0xc33707d6, 0xf4d50d87, 0x455a14ed, 0xa9e3e905, 0xfcefa3f8, 0x676f02d9, 0x8d2a4c8a, 0xfffa3942,
      0x8771f681, 0x6d9d6122, 0xfde5380c, 0xa4beea44, 0x4bdecfa9, 0xf6bb4b60, 0xbebfbc70, 0x289b7ec6, 0xeaa127fa, 0xd4ef3085, 0x04881d05,
      0xd9d4d039, 0xe6db99e5, 0x1fa27cf8, 0xc4ac5665, 0xf4292244, 0x432aff97, 0xab9423a7, 0xfc93a039, 0x655b59c3, 0x8f0ccc92, 0xffeff47d,
      0x85845dd1, 0x6fa87e4f, 0xfe2ce6e0, 0xa3014314, 0x4e0811a1, 0xf7537e82, 0xbd3af235, 0x2ad7d2bb, 0xeb86d391};
  static const int r[64] = {7, 12, 17, 22, 7, 12, 17, 22, 7, 12, 17, 22, 7, 12, 17, 22, 5, 9,  14, 20, 5, 9,  14, 20, 5, 9,  14, 20, 5, 9,  14, 20,
                            4, 11, 16, 23, 4, 11, 16, 23, 4, 11, 16, 23, 4, 11, 16, 23, 6, 10, 15, 21, 6, 10, 15, 21, 6, 10, 15, 21, 6, 10, 15, 21};
  std::vector<uint8_t> msg(s.begin(), s.end());
  const uint64_t bits = uint64_t(msg.size()) * 8;
  msg.push_back(0x80);
  while (msg.size() % 64 != 56)
    msg.push_back(0);
  for (int i = 0; i < 8; i++)
    msg.push_back(uint8_t(bits >> (8 * i)));
  uint32_t h[4] = {0x67452301, 0xefcdab89, 0x98badcfe, 0x10325476};
  for (size_t o = 0; o < msg.size(); o += 64) {
    uint32_t w[16], a = h[0], b = h[1], c = h[2], d = h[3];
    for (int i = 0; i < 16; i++)
      w[i] = uint32_t(msg[o + 4 * i]) | uint32_t(msg[o + 4 * i + 1]) << 8 | uint32_t(msg[o + 4 * i + 2]) << 16 | uint32_t(msg[o + 4 * i + 3]) << 24;
    for (int i = 0; i < 64; i++) {
      uint32_t f;
      int g;
      if (i < 16)
        f = (b & c) | (~b & d), g = i;
      else if (i < 32)
        f = (d & b) | (~d & c), g = (5 * i + 1) % 16;
      else if (i < 48)
        f = b ^ c ^ d, g = (3 * i + 5) % 16;
      else
        f = c ^ (b | ~d), g = (7 * i) % 16;
      const uint32_t t = a + f + k[i] + w[g];
      a = d, d = c, c = b;
      b += (t << r[i]) | (t >> (32 - r[i]));
    }
    h[0] += a, h[1] += b, h[2] += c, h[3] += d;
  }
  std::array<uint8_t, 16> out;
  for (int i = 0; i < 16; i++)
    out[i] = uint8_t(h[i / 4] >> (8 * (i % 4)));
  return out;
}

} // namespace

const Mode *mode_for(int rate_hz) {
  for (const Mode &m : kModes)
    if (m.rate_hz == rate_hz)
      return &m;
  return nullptr;
}

void symbols_from_bytes(const uint8_t bytes[kBytes], const Mode &m, std::vector<int> &syms) {
  uint8_t stream[16 * 8];
  for (int c = 0; c < 16; c++) {
    const uint8_t by = bytes[c / 2] ^ kWhiten[c / 2];
    const uint8_t w = hamming(c % 2 ? by >> 4 : by & 15);
    for (int b = 0; b < 8; b++)
      stream[16 * b + c] = (w >> (7 - b)) & 1;
  }
  syms.assign(m.payload_syms, 0);
  const int n = 1 << m.sf;
  for (int i = 0, at = 0; i < m.payload_syms; i++) {
    int g = 0;
    for (int j = 0; j < bits_of(m, i); j++, at++)
      g |= (at < 128 ? stream[at] : 0) << j;
    int s = 0;
    for (int v = g; v; v >>= 1) // undo g = s ^ s >> 1
      s ^= v;
    syms[i] = ((i < m.short_syms ? s << 2 : s) + 1) % n;
  }
}

bool bytes_from_symbols(const int *syms, const Mode &m, uint8_t bytes[kBytes], int *fixed) {
  uint8_t stream[16 * 8 + 16] = {0};
  const int n = 1 << m.sf;
  for (int i = 0, at = 0; i < m.payload_syms; i++) {
    int s = ((syms[i] - 1) % n + n) % n;
    if (i < m.short_syms)
      s = ((s + 2) % n) >> 2; // to the nearest of the values 4 apart
    const int g = s ^ (s >> 1);
    for (int j = 0; j < bits_of(m, i) && at < int(sizeof(stream)); j++, at++)
      stream[at] = (g >> j) & 1;
  }
  int nfix = 0;
  std::memset(bytes, 0, kBytes);
  for (int c = 0; c < 16; c++) {
    int w = 0;
    for (int b = 0; b < 8; b++)
      w |= stream[16 * b + c] << (7 - b);
    int best = -1, dist = 9;
    for (int x = 0; x < 16; x++) {
      const int d = __builtin_popcount(unsigned(w ^ hamming(x)));
      if (d < dist)
        dist = d, best = x;
    }
    if (dist > 1)
      return false;
    nfix += dist;
    bytes[c / 2] |= uint8_t(best << (c % 2 ? 4 : 0));
  }
  for (int i = 0; i < kBytes; i++)
    bytes[i] ^= kWhiten[i];
  if (fixed)
    *fixed = nfix;
  return true;
}

uint16_t crc14(const uint8_t *data, size_t n, uint16_t seed) { // ExpressLRS's Crc2Byte at 14 bits, poly 0x2E57
  uint32_t crc = seed & 0x3FFF;
  for (size_t i = 0; i < n; i++) {
    crc ^= uint32_t(data[i]) << 6;
    for (int k = 0; k < 8; k++)
      crc = (crc << 1) ^ (crc & 0x2000 ? 0x2E57 : 0);
    crc &= 0x3FFF;
  }
  return uint16_t(crc);
}

namespace {
void crc_input(const uint8_t bytes[kBytes], uint8_t in[7]) { // byte 0 without the CRC's own bits
  in[0] = bytes[0] & 3;
  std::memcpy(in + 1, bytes + 1, 6);
}
} // namespace

uint16_t seed_of(const uint8_t bytes[kBytes]) {
  // The CRC is linear in its seed: crc(data, seed) = crc(data, 0) ^ crc(zeros, seed), and the last term is one
  // to one, so the table of it turned round gives the seed.
  static std::vector<uint16_t> undo;
  static std::once_flag once;
  std::call_once(once, [] {
    undo.assign(1 << 14, 0);
    const uint8_t z[7] = {0};
    for (int s = 0; s < 1 << 14; s++)
      undo[crc14(z, 7, uint16_t(s))] = uint16_t(s);
  });
  uint8_t in[7];
  crc_input(bytes, in);
  const uint16_t sent = uint16_t((bytes[0] >> 2) << 8 | bytes[7]);
  return undo[crc14(in, 7, 0) ^ sent];
}

void set_crc(uint8_t bytes[kBytes], uint16_t seed) {
  uint8_t in[7];
  crc_input(bytes, in);
  const uint16_t c = crc14(in, 7, seed);
  bytes[0] = uint8_t((bytes[0] & 3) | (c >> 8) << 2);
  bytes[7] = uint8_t(c);
}

std::array<uint8_t, 6> uid_of_phrase(const std::string &phrase) {
  const auto h = md5("-DMY_BINDING_PHRASE=\"" + phrase + "\""); // as the firmware's build derives it
  std::array<uint8_t, 6> uid;
  std::copy(h.begin(), h.begin() + 6, uid.begin());
  return uid;
}

bool seed_matches(uint16_t seed, const std::string &phrase, int *ota_version) {
  const auto uid = uid_of_phrase(phrase);
  const int v = ((uid[4] << 8 | uid[5]) & 0x3FFF) ^ seed;
  if (v > 15)
    return false;
  if (ota_version)
    *ota_version = v;
  return true;
}

void sticks_of(const uint8_t bytes[kBytes], int ch[4]) {
  uint64_t w = 0;
  for (int i = 0; i < 5; i++)
    w |= uint64_t(bytes[1 + i]) << (8 * i);
  for (int c = 0; c < 4; c++)
    ch[c] = int((w >> (10 * c)) & 1023);
}

// ---- samples to symbols -----------------------------------------------------------------------------------------
// The channel is mixed to 0 Hz and brought to 2 samples a chip (1.625 MS/s) once: by an integer to 5 MS/s, then by
// 13/40. A symbol is then 2^(sf+1) samples: times a down-chirp it is a tone whose FFT bin is the symbol's value,
// plus the carrier's offset in bins, plus how far into the symbol the window starts. The preamble (value 0) gives
// offset + lateness, the down-chirps after the sync word offset - lateness: so both are known, to half a symbol,
// and of the two answers the one with the small carrier offset is taken. That bound (kMaxCfo) also keeps out the
// next channel, 1 MHz away: its chirps wrap to an offset of 187.5 kHz.
namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kMaxCfo = 150e3; // Hz: 60 ppm of 2.48 GHz between the two crystals
constexpr int kTaps2 = 32;        // of the 13/40 resampler, each phase

std::vector<float> lowpass(int len, double cutoff) { // Blackman-windowed sinc, cutoff in cycles a sample, sum 1
  std::vector<float> h(static_cast<size_t>(len));
  double sum = 0;
  for (int i = 0; i < len; i++) {
    const double t = i - (len - 1) / 2.0, w = 0.42 - 0.5 * std::cos(2 * kPi * i / (len - 1)) + 0.08 * std::cos(4 * kPi * i / (len - 1));
    const double v = (t == 0 ? 2 * cutoff : std::sin(2 * kPi * cutoff * t) / (kPi * t)) * w;
    h[static_cast<size_t>(i)] = static_cast<float>(v);
    sum += v;
  }
  for (float &v : h)
    v = static_cast<float>(v / sum);
  return h;
}
} // namespace

struct Demod::Impl {
  Mode m;
  double fs;
  int n, win, nfft, dec1;                // chips a symbol; samples a symbol at 2 a chip; the FFT; fs / 5 MS/s
  std::vector<float> h1, h2;             // the two low-passes (h2 for 13 phases)
  std::vector<std::complex<float>> up;   // one up-chirp of value 0, 2 samples a chip
  std::vector<std::complex<float>> mix, y1, y;
  fftwf_complex *in = nullptr, *out = nullptr;
  fftwf_plan plan = nullptr;

  struct Peak {
    double bin = 0;   // 0 .. n, in quarter bins
    double sharp = 0; // the peak's share of the spectrum's sum: high when one symbol fills the window
  };

  void decimate(const std::complex<float> *x, size_t nx, double f_off) {
    mix.resize(nx);
    const double step = -2 * kPi * f_off / fs;
    const std::complex<double> rot(std::cos(step), std::sin(step));
    std::complex<double> w(1, 0);
    for (size_t i = 0; i < nx; i++, w *= rot)
      mix[i] = x[i] * std::complex<float>(static_cast<float>(w.real()), static_cast<float>(w.imag()));
    const size_t l1 = h1.size(), n1 = nx >= l1 ? (nx - l1) / static_cast<size_t>(dec1) + 1 : 0;
    y1.resize(n1);
    for (size_t i = 0; i < n1; i++) {
      std::complex<float> acc = 0;
      const std::complex<float> *p = &mix[i * static_cast<size_t>(dec1)];
      for (size_t k = 0; k < l1; k++)
        acc += p[k] * h1[k];
      y1[i] = acc;
    }
    // y[j] = sum over q of h2[q] * (y1 with 12 zeros between its samples)[40 * j + last - q]
    const long last = 13L * kTaps2 - 1;
    const long count = n1 ? (13L * (static_cast<long>(n1) - 1) - last) / 40 + 1 : 0;
    y.resize(count > 0 ? static_cast<size_t>(count) : 0);
    for (size_t j = 0; j < y.size(); j++) {
      const long t = 40L * static_cast<long>(j) + last, r = t % 13, i0 = t / 13;
      std::complex<float> acc = 0;
      for (int k = 0; k < kTaps2; k++)
        acc += y1[static_cast<size_t>(i0 - k)] * h2[static_cast<size_t>(r + 13 * k)];
      y[j] = acc;
    }
  }
  // The window of one symbol from y[at], undone with a down-chirp (or, down = true, with an up-chirp)
  bool symbol(long at, bool down, Peak &p) {
    if (at < 0 || static_cast<size_t>(at + win) > y.size())
      return false;
    std::memset(in, 0, sizeof(fftwf_complex) * static_cast<size_t>(nfft));
    for (int o = 0; o < win; o++) {
      const std::complex<float> v = y[static_cast<size_t>(at + o)] * (down ? up[static_cast<size_t>(o)] : std::conj(up[static_cast<size_t>(o)]));
      in[o][0] = v.real(), in[o][1] = v.imag();
    }
    fftwf_execute(plan);
    double best = -1, sum = 0;
    int where = 0;
    for (int i = 0; i < nfft / 2; i++) { // the tone or its copy one bandwidth away: the two halves together
      const double a = std::hypot(out[i][0], out[i][1]) + std::hypot(out[i + nfft / 2][0], out[i + nfft / 2][1]);
      sum += a;
      if (a > best)
        best = a, where = i;
    }
    p.bin = where / 4.0;
    p.sharp = sum > 0 ? best / sum : 0;
    return true;
  }
  double off(double bin, double from) const { // bin - from, wrapped to -n/2 .. n/2
    double d = std::fmod(bin - from, static_cast<double>(n));
    if (d > n / 2.0)
      d -= n;
    if (d <= -n / 2.0)
      d += n;
    return d;
  }
  bool mean(long at, int count, double &bin) { // of `count` windows back from `at`: the preamble's value there
    double re = 0, im = 0;
    for (int b = 1; b <= count; b++) {
      Peak p;
      if (!symbol(at - static_cast<long>(b) * win, false, p))
        return false;
      re += std::cos(2 * kPi * p.bin / n), im += std::sin(2 * kPi * p.bin / n);
    }
    bin = std::atan2(im, re) / (2 * kPi) * n;
    return true;
  }
};

Demod::Demod(const Mode &m, double fs) : _d(new Impl) {
  Impl &d = *_d;
  d.m = m, d.fs = fs;
  d.dec1 = static_cast<int>(std::lround(fs / 5e6));
  if (d.dec1 < 1 || std::abs(fs - 5e6 * d.dec1) > 1)
    throw std::invalid_argument("elrs: the sample rate must be a multiple of 5 MS/s");
  d.n = 1 << m.sf, d.win = 2 * d.n, d.nfft = 8 * d.n;
  d.h1 = lowpass(6 * d.dec1, 2.2e6 / fs);       // 5 MS/s: flat to 0.6 MHz, down by 4.4 MHz
  d.h2 = lowpass(13 * kTaps2, 1.0e6 / (5e6 * 13)); // 1.625 MS/s: flat to 0.56 MHz, down by 1.45 MHz
  for (float &v : d.h2)
    v *= 13;
  d.up.resize(static_cast<size_t>(d.win));
  for (int k = 0; k < d.win; k++) {
    const double ph = kPi * (static_cast<double>(k) * k / (4.0 * d.n) - k / 2.0);
    d.up[static_cast<size_t>(k)] = {static_cast<float>(std::cos(ph)), static_cast<float>(std::sin(ph))};
  }
  std::lock_guard<std::mutex> g(fftw_plan_mutex());
  d.in = fftwf_alloc_complex(static_cast<size_t>(d.nfft)), d.out = fftwf_alloc_complex(static_cast<size_t>(d.nfft));
  d.plan = fftwf_plan_dft_1d(d.nfft, d.in, d.out, FFTW_FORWARD, FFTW_ESTIMATE);
}

Demod::~Demod() {
  std::lock_guard<std::mutex> g(fftw_plan_mutex());
  fftwf_destroy_plan(_d->plan);
  fftwf_free(_d->in), fftwf_free(_d->out);
}

bool Demod::run(const std::complex<float> *x, size_t n, double f_off_hz, std::vector<int> &syms, Info *info) {
  Impl &d = *_d;
  const Mode &m = d.m;
  d.decimate(x, n, f_off_hz);
  // 1. On any grid the preamble reads one steady value, and the sync word 8 and 16 above it, in the windows
  //    that hold more than half of each; on a grid half a symbol off both halves tie, so two grids are tried.
  long grid = 0, sync = -1;
  for (int half = 0; half < 2 && sync < 0; half++) {
    grid = static_cast<long>(half) * d.n;
    std::vector<Impl::Peak> pk;
    for (long i = 0;; i++) {
      Impl::Peak p;
      if (!d.symbol(grid + i * d.win, false, p))
        break;
      pk.push_back(p);
    }
    for (size_t j = 4; j + 1 < pk.size() && sync < 0; j++) {
      const double p0 = pk[j - 1].bin;
      bool steady = true;
      for (size_t b = 2; b <= 4; b++)
        steady = steady && std::abs(d.off(pk[j - b].bin, p0)) < 1.5;
      if (steady && std::abs(d.off(pk[j].bin, p0) - 8) < 1.5 && std::abs(d.off(pk[j + 1].bin, p0) - 16) < 1.5)
        sync = static_cast<long>(j);
    }
  }
  if (sync < 0)
    return false;
  const long coarse = grid + sync * d.win; // within half a symbol of the sync word's start
  // 2. How late that is: preamble value = offset + lateness, down-chirp value = offset - lateness (in chips).
  //    One of the two windows after the sync word lies wholly in the 2.25 down-chirps: the sharper one.
  double p0;
  Impl::Peak d2, d3;
  if (!d.mean(coarse, 4, p0) || !d.symbol(coarse + 2 * d.win, true, d2) || !d.symbol(coarse + 3 * d.win, true, d3))
    return false;
  const double dn = d2.sharp > d3.sharp ? d2.bin : d3.bin;
  double late = d.off(p0, dn) / 2;                        // or half a symbol from it
  if (std::abs(d.off(p0 - late, 0)) > d.n / 4.0)          // the carrier offset that goes with it: take the small one
    late += late > 0 ? -d.n / 2.0 : d.n / 2.0;
  long start = coarse - std::lround(2 * late);            // the sync word's first sample, or a symbol from it:
  // 3. Check it there (lateness is known to a whole symbol only when the coarse window held more than half of
  //    the sync word's first symbol; near a tie it may be the one before or after), then read the payload
  //    after the sync word, the 2.25 down-chirps and the fine symbols
  Impl::Peak s1, s2;
  double cfo = 0;
  for (int tries = 0;; tries++) {
    if (!d.mean(start, 4, p0) || !d.symbol(start, false, s1) || !d.symbol(start + d.win, false, s2))
      return false;
    cfo = d.off(p0, 0) * kBw / d.n;
    const double a = d.off(s1.bin, p0), b = d.off(s2.bin, p0);
    if (std::abs(a - 8) < 1.5 && std::abs(b - 16) < 1.5)
      break;
    if (tries == 1)
      return false;
    if (std::abs(a) < 1.5 && std::abs(b - 8) < 1.5)
      start += d.win;
    else if (std::abs(a - 16) < 1.5)
      start -= d.win;
    else
      return false;
  }
  if (std::abs(cfo) > kMaxCfo)
    return false;
  syms.resize(static_cast<size_t>(m.payload_syms));
  const long first = start + (2 + m.fine_syms) * d.win + (9 * d.win) / 4;
  double worst = 1;
  for (int i = 0; i < m.payload_syms; i++) {
    Impl::Peak p;
    if (!d.symbol(first + static_cast<long>(i) * d.win, false, p))
      return false;
    syms[static_cast<size_t>(i)] = ((static_cast<int>(std::lround(d.off(p.bin, p0))) % d.n) + d.n) % d.n;
    worst = std::min(worst, p.sharp);
  }
  if (info) {
    // y[j] sits at x[(40 * j + (13 * kTaps2 - 1) / 2) / 13 * dec1 + (h1.size() - 1) / 2], the filters' delays undone
    const double j = static_cast<double>(start - static_cast<long>(m.preamble) * d.win);
    info->first_sample = ((40 * j + (13 * kTaps2 - 1) / 2.0) / 13) * d.dec1 + (static_cast<double>(d.h1.size()) - 1) / 2;
    info->cfo_hz = cfo;
    info->sharp = static_cast<float>(worst);
  }
  return true;
}

} // namespace studio::elrs
