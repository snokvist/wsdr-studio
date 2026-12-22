// SPDX-License-Identifier: GPL-2.0-only
// Unit tests without hardware, plus `--bench`: the DSP at 40 MS/s on synthetic banks, and
// `--wifi <recording.sigmf-data>`: the Wi-Fi frame finder over a recording, summarised, and
// `--video <recording.sigmf-data> <MHz> [field.ppm]`: the analog video decoder over one.
#include <algorithm>
#include <array>
#include <chrono>
#include <complex>
#include <fstream>
#include <functional>
#include <map>
#include <set>
#include <random>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include "dsp.h"
#include "elrs.h"
#include "lan_auth.h"
#include "planner.h"
#include "protocol.h"
#include "receiver.h"
#include "pk48.h"
#include "recorder.h"
#include <filesystem>
#include <sys/wait.h>
#include <unistd.h>
#include "signals.h"
#include "step_hold.h"
#include "tap.h"
#include "tx.h"
#include "video.h"
#include "kp/field_merge.h"
#include "kp/line_quality.h"
#include "vendor_frames.h"
#include "wifi.h"
#include "../third_party/fpvdroid/video.h"
#include <atomic>
#include <mutex>
#include <thread>

#include <nlohmann/json.hpp>

using namespace studio;

static int g_fail = 0;
#define CHECK(c)                                                                                   \
  do {                                                                                             \
    if (!(c)) {                                                                                    \
      std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c);                                     \
      g_fail++;                                                                                    \
    }                                                                                              \
  } while (0)

// LA bank with a complex tone at f_hz (amplitude amp LSB) on path A, in the 8822C's word layout (cu)
// or the 8822B's (dma_type 4: B in [47:24]). Path B = path A * j, or with mirror_b its own tone: -f_hz
// at half the amplitude, so a path read from the wrong bits shows.
static std::vector<uint8_t> tone_bank(double f_hz, double fs, double amp, uint64_t start, bool cu,
                                      bool mirror_b = false) {
  std::vector<uint8_t> b(65536);
  for (size_t i = 0; i < 8192; i++) {
    const double ph = 2 * M_PI * f_hz * static_cast<double>(start + i) / fs;
    const int I = static_cast<int>(std::lround(amp * std::cos(ph))), Q = static_cast<int>(std::lround(amp * std::sin(ph)));
    const int Ib = mirror_b ? static_cast<int>(std::lround(amp / 2 * std::cos(ph))) : -Q;
    const int Qb = mirror_b ? static_cast<int>(std::lround(-amp / 2 * std::sin(ph))) : I;
    const uint64_t a = (static_cast<uint64_t>(I & 0xFFF)) | (static_cast<uint64_t>(Q & 0xFFF) << 12);
    const uint64_t w = cu ? a | (static_cast<uint64_t>(Ib & 0xFFF) << 44) | (static_cast<uint64_t>(Qb & 0xFFF) << 32)
                          : a | (static_cast<uint64_t>(Ib & 0xFFF) << 24) | (static_cast<uint64_t>(Qb & 0xFFF) << 36);
    std::memcpy(b.data() + 8 * i, &w, 8);
  }
  return b;
}

static void test_channels() {
  using R = wsdr::Receiver;
  // channel_for: the centre channel; primary_for: the primary + devourer ChannelOffset that tune it
  const auto prim = [](int centre, int width, int ch, int off) {
    const R::Primary p = R::primary_for(centre, width);
    return p.channel == ch && p.offset == off;
  };
  CHECK(R::channel_for(5180e6, 20) == 36);
  CHECK(prim(36, 20, 36, 0));
  CHECK(R::channel_for(5190e6, 40) == 38);
  CHECK(prim(38, 40, 36, 1)); // 5 GHz: the centre above the primary, as before
  CHECK(std::abs(R::centre_of(38) - 5190e6) < 1);
  CHECK(R::channel_for(5230e6, 40) == 46);
  CHECK(R::channel_for(5080e6, 40) == 18); // 5 GHz limits unchanged: primary 16..
  CHECK(R::channel_for(5210e6, 80) == 42);
  CHECK(prim(42, 80, 36, 1));
  CHECK(R::channel_for(5080e6, 80) == 22);
  CHECK(R::channel_for(6165e6, 80) == 227);
  CHECK(R::channel_for(2412e6, 20) == 1);
  CHECK(R::channel_for(2484e6, 20) == 14);
  CHECK(R::channel_for(5182e6, 20) == 36); // residual 2 MHz is shifted digitally
  // 2.4 GHz wide spans centre on any channel 1-14 (the band edges; formerly 3-11 / 7-11)
  CHECK(R::channel_for(2412e6, 40) == 1);
  CHECK(prim(1, 40, 3, 2)); // centre below the primary
  CHECK(prim(2, 40, 4, 2));
  CHECK(prim(3, 40, 1, 1));
  CHECK(R::channel_for(2484e6, 40) == 14);
  CHECK(prim(14, 40, 12, 1));
  CHECK(std::abs(R::centre_of(14) - 2484e6) < 1);
  CHECK(R::channel_for(2412e6, 80) == 1);
  CHECK(prim(1, 80, 3, 3)); // centre 2 below
  CHECK(prim(3, 80, 1, 2)); // centre 2 above
  CHECK(prim(6, 80, 4, 2));
  CHECK(prim(7, 80, 1, 1)); // centre 6 above, as before
  CHECK(prim(14, 80, 8, 1));
  for (int c = 1; c <= 14; c++) // every 2.4 GHz primary is a channel 1-13
    for (int w : {40, 80}) {
      const R::Primary p = R::primary_for(c, w);
      CHECK(p.channel >= 1 && p.channel <= 13);
    }
  CHECK(R::igi_for(0, false) == 0x50);
  CHECK(R::igi_for(100, false) == 0x1C);
  CHECK(R::width_of(wsdr::RxSettings{5190e6, 1, true, true, false, 30}, false) == 40);
  CHECK(R::width_of(wsdr::RxSettings{5190e6, 1, true, true, false, 30}, true) == 40); // 8822C gapped 40 MS/s
  // 8812BU at 20 MS/s: 40 MHz width (no frozen-sample runs), but not at the ends of 5 GHz, where the 40
  // MHz centres (18..231) would leave the frequency at fs/2 or past it; the 8822C stays at 20
  CHECK(R::width_of(wsdr::RxSettings{5190e6, 2, true, true, false, 30}, false) == 40);
  CHECK(R::width_of(wsdr::RxSettings{5190e6, 2, false, true, false, 30}, false) == 20);
  CHECK(R::width_of(wsdr::RxSettings{5190e6, 2, true, true, false, 30}, true) == 20);
  CHECK(R::width_of(wsdr::RxSettings{5080e6, 2, true, true, false, 30}, false) == 20);
  CHECK(R::width_of(wsdr::RxSettings{5085e6, 2, true, true, false, 30}, false) == 20);
  CHECK(R::width_of(wsdr::RxSettings{5090e6, 2, true, true, false, 30}, false) == 40);
  CHECK(R::width_of(wsdr::RxSettings{6155e6, 2, true, true, false, 30}, false) == 40);
  CHECK(R::width_of(wsdr::RxSettings{6165e6, 2, true, true, false, 30}, false) == 20);
  CHECK(R::width_of(wsdr::RxSettings{2484e6, 2, true, true, false, 30}, false) == 40);
  // 8812BU below 20 MS/s: the narrowband widths (wifi-sdr #36); 20 MHz with narrow off and on the 8822C
  CHECK(R::width_of(wsdr::RxSettings{5190e6, 3, true, true, false, 30}, false) == 10);
  CHECK(R::width_of(wsdr::RxSettings{5190e6, 4, true, true, false, 30}, false) == 5);
  CHECK(R::width_of(wsdr::RxSettings{5190e6, 5, true, true, false, 30}, false) == 5);
  CHECK(R::width_of(wsdr::RxSettings{5190e6, 3, true, false, false, 30}, false) == 20);
  CHECK(R::width_of(wsdr::RxSettings{5190e6, 3, true, true, false, 30}, true) == 20);
}

static void test_spectrum_tone(bool cu) {
  // fs 20 MS/s, centre 5180 MHz, tone on bin 614 of 4096 (~ +3 MHz), half scale (-6.02 dBFS) on path
  // A, and on path B at -f, quarter scale (-12.04 dBFS), in the given chip's word layout.
  // (Off a bin centre the Hann window reads up to 1.4 dB low: 3.000 MHz exactly gives -6.93.)
  const double fs = 20e6, f = 614 * fs / 4096;
  Spectrum sp;
  DspConfig c;
  c.fft = 4096;
  c.rows_per_s = 30;
  c.paths = 3;
  c.dc_remove = false;
  sp.configure(c);
  wsdr::BankMeta m;
  m.gen = 1;
  m.fs = fs;
  m.centre_hz = 5180e6;
  m.paths = 2;
  m.cu = cu;
  std::vector<Row> rows;
  for (int k = 0; k < 160; k++) { // >= 2 rows at the 30 rows/s cap
    auto b = tone_bank(f, fs, 1024, static_cast<uint64_t>(k) * 8192, cu, true);
    m.seq = k;
    sp.process(b.data(), b.size(), m, [&](const Row &r) { rows.push_back(r); });
  }
  CHECK(!rows.empty());
  for (const Row &r : rows) {
    size_t pk = 0;
    for (size_t i = 1; i < r.avg.size(); i++)
      if (r.avg[i] > r.avg[pk])
        pk = i;
    const double fpk = r.f0 + r.df * pk;
    const double want_f = r.path ? -f : f;
    const float want_db = r.path ? -12.04f : -6.02f;
    CHECK(std::abs(fpk - (5180e6 + want_f)) <= r.df);
    if (getenv("DUMP") || std::abs(r.avg[pk] - want_db) >= 0.5f)
      std::printf("  %s row seq %u path %d peak %.2f dBFS at %.0f Hz\n", cu ? "8822C" : "8822B", r.seq, r.path, r.avg[pk],
                  r.f0 + r.df * pk);
    CHECK(std::abs(r.avg[pk] - want_db) < 0.5f); // tone on a bin centre
    CHECK(r.avg.size() == 4096);
  }
  int a = 0, bcount = 0;
  for (const Row &r : rows)
    (r.path ? bcount : a)++;
  CHECK(a > 0 && bcount > 0);
}

static void test_offgrid() {
  // Requested 5182 MHz at 5 MS/s: the hardware sits at 5180 (5 MHz grid). The rows must show the
  // hardware band 5177.5..5182.5 (no wrap-around), with a tone at the hardware's +2 MHz at 5182.
  Spectrum sp;
  DspConfig c;
  c.fft = 2048;
  c.rows_per_s = 25;
  c.dc_remove = false;
  sp.configure(c);
  wsdr::BankMeta m;
  m.gen = 7;
  m.fs = 5e6;
  m.centre_hz = 5180e6;
  m.shift_hz = 2e6;
  std::vector<Row> rows;
  for (int k = 0; k < 64; k++) {
    auto b = tone_bank(2e6, 5e6, 1024, static_cast<uint64_t>(k) * 8192, true);
    sp.process(b.data(), b.size(), m, [&](const Row &r) { rows.push_back(r); });
  }
  CHECK(!rows.empty());
  if (rows.empty())
    return;
  const Row &r = rows.back();
  size_t pk = 0;
  for (size_t i = 1; i < r.avg.size(); i++)
    if (r.avg[i] > r.avg[pk])
      pk = i;
  CHECK(std::abs(r.f0 + r.df * pk - 5182e6) <= r.df);
  CHECK(std::abs(r.f0 - r.df / 2 - 5177.5e6) <= r.df); // band starts at centre - fs/2
}

static void test_level_vs_fft() {
  // A tone on a bin centre reads -6.02 dBFS at FFT 4096. At 16384 (reduced to 4096 display bins by
  // summing power) the display bin also holds the Hann window's leakage: up to +1.76 dB.
  for (int n : {4096, 16384}) {
    Spectrum sp;
    DspConfig c;
    c.fft = n;
    c.rows_per_s = 25;
    c.dc_remove = false;
    sp.configure(c);
    wsdr::BankMeta m;
    m.gen = 1;
    m.fs = 20e6;
    m.centre_hz = 5180e6;
    std::vector<Row> rows;
    const double f = 512 * 20e6 / 4096; // on a bin centre at both sizes
    for (int k = 0; k < 120; k++) {
      auto b = tone_bank(f, 20e6, 1024, static_cast<uint64_t>(k) * 8192, true);
      sp.process(b.data(), b.size(), m, [&](const Row &r) { rows.push_back(r); });
    }
    CHECK(!rows.empty());
    if (rows.empty())
      continue;
    float pk = -200, pkmax = -200;
    for (float v : rows.back().avg)
      pk = std::max(pk, v);
    for (float v : rows.back().max)
      pkmax = std::max(pkmax, v);
    CHECK(std::abs(pkmax - pk) < 0.3f); // a steady tone: peak trace = average trace (same units)
    const float hi = n > 4096 ? -6.02f + 1.8f : -6.02f + 0.3f;
    if (pk < -6.32f || pk > hi)
      std::printf("  fft %d peak %.2f dBFS\n", n, pk);
    CHECK(pk >= -6.32f && pk <= hi);
  }
}

// A node's light rows (DspConfig::light): as many, at the same level, from 10 MS/s worth of FFTs at any continuous span
static void test_light() {
  for (const auto &[fs, every] : {std::pair{80e6, 8}, std::pair{40e6, 4}, std::pair{20e6, 2}, std::pair{10e6, 1}, std::pair{5e6, 1}})
    for (int fft : {1024, 8192, 16384}) {
      uint64_t ffts[2];
      std::vector<Row> rows[2];
      for (int light = 0; light < 2; light++) {
        Spectrum sp;
        DspConfig c;
        c.fft = fft;
        c.paths = 3;
        c.light = light;
        sp.configure(c);
        wsdr::BankMeta m;
        m.gen = 1;
        m.fs = fs;
        m.centre_hz = 5190e6;
        m.paths = 2;
        for (int k = 0; k < 8 * 2 * 2 * 25; k++) { // (whole rounds of every span's share)
          const auto b = tone_bank(fs / 8, fs, 512, static_cast<uint64_t>(k) * 8192, true);
          sp.process(b.data(), b.size(), m, [&](const Row &r) { rows[light].push_back(r); });
        }
        ffts[light] = sp.ffts();
      }
      CHECK(ffts[1] * every == ffts[0]);
      CHECK(rows[0].size() == rows[1].size() && !rows[0].empty());
      const auto peak = [](const Row &r) { return *std::max_element(r.avg.begin(), r.avg.end()); };
      for (size_t i = 0; i < std::min(rows[0].size(), rows[1].size()); i++) { // (the tone is on path A)
        CHECK(rows[1][i].path == rows[0][i].path);
        CHECK(std::abs(peak(rows[1][i]) - peak(rows[0][i])) < 0.5f);
      }
      CHECK(!rows[1].empty() && rows[1][0].path == 0 && peak(rows[1][0]) > -12.5f);
    }
}

// Wi-Fi beacons come every 102.4 ms, a whole number of banks: the light rows' share must not stay in step with them.
// One bank of tone per beacon, at each place in the share's round, shows in some row.
static void test_light_beacon() {
  for (const auto &[fs, every, fft] : {std::tuple{80e6, 8, 8192}, std::tuple{40e6, 4, 8192}, std::tuple{40e6, 4, 16384}, std::tuple{20e6, 2, 8192}}) {
    const auto tone = tone_bank(fs / 8, fs, 512, 0, true);
    const std::vector<uint8_t> quiet(tone.size());
    const int beacon = static_cast<int>(std::lround(0.1024 * fs / 8192));
    for (int at = 0; at < every; at++) {
      Spectrum sp;
      DspConfig c;
      c.fft = fft;
      c.light = true;
      sp.configure(c);
      wsdr::BankMeta m;
      m.gen = 1;
      m.fs = fs;
      m.centre_hz = 5190e6;
      int seen = 0;
      for (int k = 0; k < 8 * beacon; k++) {
        const auto &b = k % beacon == at ? tone : quiet;
        sp.process(b.data(), b.size(), m, [&](const Row &r) { seen += *std::max_element(r.max.begin(), r.max.end()) > -40; });
      }
      CHECK(seen > 0);
    }
  }
}

// The share is for continuous spans only, and a new run starts with an FFT of its first samples.
static void test_light_runs() {
  const auto b = tone_bank(5e6, 40e6, 512, 0, true);
  const auto ffts = [&](bool gapped, int banks, int new_run_at) {
    Spectrum sp;
    DspConfig c;
    c.light = true;
    sp.configure(c);
    wsdr::BankMeta m;
    m.gen = 1;
    m.fs = 40e6;
    m.centre_hz = 5190e6;
    m.gapped = gapped;
    for (int k = 0; k < banks; k++) {
      if (k == new_run_at)
        m.gen++;
      sp.process(b.data(), b.size(), m, [](const Row &) {});
    }
    return sp.ffts();
  };
  CHECK(ffts(true, 16, -1) == 16);
  CHECK(ffts(false, 3, -1) == 1);
  CHECK(ffts(false, 3, 2) == 2); // (in the middle of what is left out)
}

static void test_reduce_and_frame() {
  Spectrum sp;
  DspConfig c;
  c.fft = 16384;
  c.rows_per_s = 50; // 800k samples per row at 40 MS/s: ~98 banks
  sp.configure(c);
  wsdr::BankMeta m;
  m.gen = 1;
  m.fs = 40e6;
  m.centre_hz = 5190e6;
  std::vector<Row> rows;
  for (int k = 0; k < 200; k++) {
    auto b = tone_bank(5e6, 40e6, 512, static_cast<uint64_t>(k) * 8192, true);
    sp.process(b.data(), b.size(), m, [&](const Row &r) { rows.push_back(r); });
  }
  CHECK(!rows.empty());
  if (rows.empty())
    return;
  CHECK(rows[0].avg.size() == kMaxBins);
  const auto frame = encode_row(rows[0], {1.25});
  DecodedRow d;
  CHECK(decode_row(frame.data(), frame.size(), d));
  CHECK(d.bins == kMaxBins && d.seq == rows[0].seq && d.f0 == rows[0].f0 && d.df == rows[0].df);
  CHECK(d.gen == 1); // the run byte (meta.gen & 0xff) travels with every row
  for (size_t i = 0; i < d.bins; i++) {
    if (rows[0].avg[i] > kDbMin && rows[0].avg[i] < kDbMin + 255 * kDbStep)
      CHECK(std::abs(d.avg[i] - rows[0].avg[i]) <= kDbStep / 2 + 1e-3f);
  }
  CHECK(!decode_row(frame.data(), frame.size() - 1, d));
}

// The wire format, byte for byte: the same frame is checked by the UI's decoder (web/tests/protocol.test.ts),
// so the two sides cannot drift apart unnoticed. Path B of stream 1, gapped and offset, run 7, seq 258,
// captured at 1700000000.25 UTC, sweep step 3 of pass 2.
static const char *kGoldenRow =
    "57535257" "0200" "c1" "07" "02010000" "04000000" "000000000000f83f" "00000070084cf341" "000000000040af40"
    "000016c3" "9a99193f" "00001040fc54d941" "0100" "0300" "02000000" "00" "53" "d9" "ff" "01" "54" "d9" "ff";
static void test_row_golden() {
  Row r;
  r.path = 1;
  r.gapped = r.offset = true;
  r.gen = 7;
  r.seq = 258;
  r.f0 = 5180e6;
  r.df = 4000;
  r.avg = {-150.f, -100.f, -20.f, 3.f};
  r.max = {-149.4f, -99.7f, -19.9f, 10.f};
  const auto fr = encode_row(r, {1.5, 1700000000.25, 1, 3, 2});
  std::string hex;
  for (uint8_t b : fr) {
    char h[3];
    std::snprintf(h, sizeof h, "%02x", b);
    hex += h;
  }
  CHECK(hex == kGoldenRow);
  if (hex != kGoldenRow)
    std::printf("  got %s\n", hex.c_str());
  DecodedRow d;
  CHECK(decode_row(fr.data(), fr.size(), d) && d.stream == 1 && d.path == 1 && d.gapped && d.offset && d.gen == 7 && d.seq == 258);
  CHECK(d.step == 3 && d.pass == 2 && !d.step_row);
  CHECK(d.bins == 4 && d.t == 1.5 && d.t_utc == 1700000000.25 && d.f0 == 5180e6 && d.df == 4000);
  // (clamped at the top; not ==: arm64 fuses the decoder's multiply-add, a last bit apart)
  CHECK(std::abs(d.avg[1] + 100.f) <= kDbStep / 2 + 1e-3f && std::abs(d.max[3] - (kDbMin + 255 * kDbStep)) < 1e-3f);
  const auto f9 = encode_row(r, {1.5, 0, 9}); // a stream past A and B, not sweeping
  CHECK(decode_row(f9.data(), f9.size(), d) && d.stream == 9 && d.step == -1 && d.pass == 0);
}

// StepHold: a sweep step's rows (its first kSettle_s left out) -> one held row per antenna when the run
// ends, avg the mean and max the max; encoded with the step-row bit, its step and pass.
static void test_step_hold() {
  StepHold h;
  std::vector<std::pair<Row, StepHold::Step>> out;
  const StepHold::Emit emit = [&](const Row &r, const StepHold::Step &s) { out.emplace_back(r, s); };
  const StepHold::Step s3{7, 3, 2, 10.0, 1.7e9}, s4{8, 4, 2, 10.3, 1.7e9 + 0.3};
  const auto row = [](int path, float a, float m) {
    Row r;
    r.path = path;
    r.avg = {a, a};
    r.max = {m, m - 1};
    return r;
  };
  const double t3 = s3.t_utc;
  h.add(row(0, 0.f, 50.f), s3, t3 + 0.01, emit); // settling: left out
  h.add(row(1, 0.f, 50.f), s3, t3 + 0.07, emit);
  h.add(row(0, -60.f, -40.f), s3, t3 + StepHold::kSettle_s, emit);
  h.add(row(0, -50.f, -45.f), s3, t3 + 0.2, emit);
  CHECK(out.empty());
  h.add(row(0, -90.f, -90.f), s4, s4.t_utc + 0.01, emit); // the next run ends step 3
  CHECK(out.size() == 1);
  if (out.size() == 1) {
    const auto &[r, st] = out[0];
    CHECK(st.step == 3 && st.pass == 2 && st.t == 10.0 && st.t_utc == 1.7e9 && r.path == 0);
    CHECK(r.avg[0] == -55.f && r.max[0] == -40.f && r.max[1] == -41.f);
  }
  out.clear();
  h.flush(emit); // step 4 kept no rows past its settle: nothing
  h.flush(emit);
  CHECK(out.empty());
  h.add(row(0, -70.f, -70.f), s4, s4.t_utc + 0.1, emit); // the buffers kept from step 3 hold step 4's rows
  h.flush(emit);
  CHECK(out.size() == 1 && out[0].first.avg[0] == -70.f && out[0].first.max[0] == -70.f && out[0].second.step == 4);
  const auto fr = encode_row(row(0, -55.f, -40.f), {10.0, 1.7e9, 0, 3, 2, true});
  DecodedRow d;
  CHECK(decode_row(fr.data(), fr.size(), d) && d.step_row && d.step == 3 && d.pass == 2 && !d.gapped);
}

// The recorder (the core library's, with the studio's names), without hardware: a SigMF file of N
// samples and its metadata, a second file in the same second gets its own name, and pk48 keeps the words.
static void test_recorder() {
  char tmpl[] = "/tmp/wsdr-test-XXXXXX";
  const char *dir = mkdtemp(tmpl);
  CHECK(dir != nullptr);
  if (!dir)
    return;
  std::vector<uint64_t> words(8192); // 8812BU LA words: path A I/Q [11:0]/[23:12], B [35:24]/[47:36]
  for (size_t i = 0; i < words.size(); i++)
    words[i] = (i * 37) % 4096 | uint64_t((i * 11) % 4096) << 12 | uint64_t((i * 5) % 4096) << 24 | uint64_t(i % 4096) << 36;
  const auto *bank = reinterpret_cast<const uint8_t *>(words.data());
  wsdr::RecOpts o;
  o.format = wsdr::RecFormat::sigmf;
  o.paths = 2;
  o.fs = 40e6;
  o.centre_hz = 5180e6;
  o.gain = "30.0 dB (fixed)";
  o.hw = "RTL8812BU (test)";
  o.recorder = "wsdr-studio";
  std::string data, meta, pk;
  {
    wsdr::Recorder rec;
    data = start_recording(rec, dir, o);
    CHECK(data.size() > 11 && data.substr(data.size() - 11) == ".sigmf-data");
    meta = data.substr(0, data.size() - 11) + ".sigmf-meta";
    for (int k = 0; k < 20; k++)
      CHECK(rec.push(bank, 8 * words.size()));
    CHECK(rec.stop());
    CHECK(!rec.failed() && rec.dropped() == 0);
    const wsdr::RecInfo ri = rec.info();
    CHECK(!ri.active && ri.samples == 20 * 8192 && ri.bytes == 4 * 20 * 8192 && ri.error.empty());
    // a second recording started in the same second: another name, never the same file
    const std::string again = start_recording(rec, dir, o);
    CHECK(again != data && std::filesystem::exists(again));
    rec.stop();
    o.format = wsdr::RecFormat::pk48;
    pk = start_recording(rec, dir, o);
    for (int k = 0; k < 4; k++)
      CHECK(rec.push(bank, 8 * words.size()));
    CHECK(rec.stop() && rec.info().samples == 4 * 8192);
  }
  std::error_code ec;
  CHECK(std::filesystem::file_size(data, ec) == 4 * 20 * 8192);
  std::ifstream in(meta);
  nlohmann::json m;
  CHECK((in >> m, !in.fail()));
  CHECK(m["global"]["core:datatype"] == "ci16_le" && m["global"]["core:sample_rate"] == 40e6);
  CHECK(m["global"]["wsdr:samples"] == 20 * 8192 && !m["global"].contains("wsdr:error") && !m["global"].contains("wsdr:extra"));
  CHECK(m["captures"][0]["core:frequency"] == 5180e6);
  { // the first sample, path A, 12-bit << 4
    std::ifstream d(data, std::ios::binary);
    int16_t iq[2] = {};
    d.read(reinterpret_cast<char *>(iq), sizeof iq);
    CHECK(iq[0] == 0 && iq[1] == 0);
    d.seekg(4 * 3);
    d.read(reinterpret_cast<char *>(iq), sizeof iq);
    CHECK(iq[0] == 111 * 16 && iq[1] == 33 * 16);
  }
  { // pk48: the words back, bank by bank
    std::ifstream f(pk, std::ios::binary);
    std::string b((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
    const auto *p = reinterpret_cast<const uint8_t *>(b.data());
    uint16_t layout = 9;
    const uint32_t n = wsdr::pk48::read_file_header(p, b.size(), &layout);
    CHECK(n == 8192 && layout == 0 && b.size() < 4 * 8 * 8192);
    std::vector<uint64_t> back(n);
    size_t off = wsdr::pk48::kFileHeader, banks = 0;
    while (off < b.size()) {
      const size_t m2 = wsdr::pk48::decode(p + off, b.size() - off, n, reinterpret_cast<uint8_t *>(back.data()), layout);
      if (!m2 || back != words)
        break;
      off += m2, banks++;
    }
    CHECK(banks == 4 && off == b.size());
  }
  std::filesystem::remove_all(dir, ec);
}

static int bench() {
  // 40 MS/s for 2 s of signal: 9766 banks, FFT 8192, 25 rows/s.
  Spectrum sp;
  DspConfig c;
  c.fft = 8192;
  c.rows_per_s = 25;
  sp.configure(c);
  wsdr::BankMeta m;
  m.gen = 1;
  m.fs = 40e6;
  m.centre_hz = 5190e6;
  m.shift_hz = 1.5e6;
  auto b = tone_bank(3e6, 40e6, 800, 0, true);
  const int banks = 9766;
  int rows = 0;
  const auto t0 = std::chrono::steady_clock::now();
  for (int k = 0; k < banks; k++) {
    m.seq = k;
    sp.process(b.data(), b.size(), m, [&](const Row &) { rows++; });
  }
  const double el = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  const double sig = banks * 8192 / 40e6;
  std::printf("{\"bench\":\"dsp\",\"fs\":40e6,\"fft\":8192,\"signal_s\":%.3f,\"cpu_s\":%.3f,\"load\":%.3f,\"ffts\":%llu,"
              "\"rows\":%d}\n", sig, el, el / sig, static_cast<unsigned long long>(sp.ffts()), rows);
  return el / sig < 0.5 ? 0 : 1;
}

// A run with path A only (the MT7922 from 80 MS/s up): path A is shown, once, whatever paths are asked for
static void test_one_path_run() {
  for (int paths : {1, 2, 3}) {
    Spectrum sp;
    DspConfig c;
    c.fft = 8192;
    c.paths = paths;
    sp.configure(c);
    wsdr::BankMeta m;
    m.gen = 1;
    m.fs = 80e6;
    m.centre_hz = 5190e6;
    std::vector<Row> rows;
    const auto b = tone_bank(5e6, 80e6, 512, 0, true);
    for (int k = 0; k < 800; k++)
      sp.process(b.data(), b.size(), m, [&](const Row &r) { rows.push_back(r); });
    CHECK(rows.size() >= 2 && rows.size() <= 3); // 82 ms at 25 rows/s
    for (const Row &r : rows)
      CHECK(r.path == 0 && *std::max_element(r.avg.begin(), r.avg.end()) > -60);
  }
}

// Gapped runs: the FFT is capped at one bank, a tone still lands in its bin, and rows follow the clock
// (not the sample count, which is only a fraction of fs).
static void test_gapped() {
  Spectrum sp;
  double now = 0;
  sp.clock = [&] { return now; };
  DspConfig c;
  c.fft = 16384;
  c.rows_per_s = 10;
  sp.configure(c);
  wsdr::BankMeta m;
  m.gen = 1;
  m.fs = 40e6;
  m.centre_hz = 5190e6;
  m.gapped = true;
  std::vector<Row> rows;
  for (int k = 0; k < 600; k++) { // 555 banks/s, as measured at 40 MS/s: ~1.08 s
    now = k / 555.0;
    // each bank its own capture: the phase restarts (a gap), the tone is the same
    auto b = tone_bank(5e6, 40e6, 512, 0, true);
    sp.process(b.data(), b.size(), m, [&](const Row &r) { rows.push_back(r); });
  }
  CHECK(sp.fft_size() == kGappedMaxFft);
  if (!rows.empty()) { // the gapped flag travels with the row
    DecodedRow d;
    const auto fr = encode_row(rows[0], {});
    CHECK(rows[0].gapped && decode_row(fr.data(), fr.size(), d) && d.gapped && d.path == 0);
  }
  CHECK(rows.size() >= 9 && rows.size() <= 11); // 10 rows/s by the clock
  if (rows.empty())
    return;
  const Row &r = rows.back();
  int best = 0;
  for (int i = 1; i < static_cast<int>(r.avg.size()); i++)
    if (r.avg[i] > r.avg[best])
      best = i;
  CHECK(std::abs(r.f0 + best * r.df - (5190e6 + 5e6)) <= r.df);
  // back to a continuous run: the configured size again
  m.gen = 2;
  m.gapped = false;
  auto b = tone_bank(5e6, 40e6, 512, 0, true);
  sp.process(b.data(), b.size(), m, [](const Row &) {});
  CHECK(sp.fft_size() == 16384);
}

// Offset tuning: a crop window emits only its bins, with the right f0, and flags the rows.
static void test_crop() {
  Spectrum sp;
  DspConfig c;
  c.fft = 8192;
  c.rows_per_s = 50;
  sp.configure(c);
  sp.set_crop(5795e6, 5815e6); // channel 161 viewed from a radio centred at 5815 MHz (40 MS/s)
  wsdr::BankMeta m;
  m.gen = 1;
  m.fs = 40e6;
  m.centre_hz = 5815e6;
  std::vector<Row> rows;
  for (int k = 0; k < 200; k++) {
    auto b = tone_bank(-12e6, 40e6, 512, static_cast<uint64_t>(k) * 8192, true); // 5803 MHz
    sp.process(b.data(), b.size(), m, [&](const Row &r) { rows.push_back(r); });
  }
  CHECK(!rows.empty());
  if (rows.empty())
    return;
  const Row &r = rows.back();
  CHECK(r.offset && r.avg.size() >= 2040 && r.avg.size() <= 2050); // 20 of 40 MHz at 4096 bins
  CHECK(r.f0 >= 5795e6 - r.df && r.f0 <= 5795e6 + r.df);
  int best = 0;
  for (int i = 1; i < static_cast<int>(r.avg.size()); i++)
    if (r.avg[i] > r.avg[best])
      best = i;
  CHECK(std::abs(r.f0 + best * r.df - 5803e6) <= r.df);
  DecodedRow d;
  const auto fr = encode_row(r, {});
  CHECK(decode_row(fr.data(), fr.size(), d) && d.offset && !d.gapped && d.path == 0);
}

// An 802.11a PPDU header (STF, LTF, L-SIG, then `extra` symbols) synthesised directly at 40 MS/s on
// the 20 MHz channel `off_hz` from the centre (+-10 MHz: the 312.5 kHz subcarriers land on bins of a
// 128-point IFFT). ht: the two symbols after L-SIG are QBPSK (HT-SIG), else BPSK.
// The pilot polarity sequence p_0..p_126 (802.11 17.3.5.10)
static const int kPolT[127] = {1, 1, 1, 1, -1, -1, -1, 1, -1, -1, -1, -1, 1, 1, -1, 1, -1, -1, 1, 1, -1, 1, 1, -1, 1, 1, 1, 1, 1, 1, -1, 1, 1, 1, -1, 1, 1, -1, -1, 1, 1, 1, -1, 1, -1, -1, -1, 1, -1, 1, -1, -1, 1, -1, -1, 1, 1, 1, 1, 1, -1, -1, 1, 1, -1, -1, 1, -1, 1, -1, 1, 1, -1, -1, -1, 1, 1, -1, -1, -1, -1, 1, -1, -1, 1, -1, 1, 1, 1, 1, -1, 1, -1, 1, -1, 1, -1, -1, -1, -1, -1, 1, -1, 1, 1, -1, 1, -1, 1, 1, 1, -1, -1, 1, -1, -1, -1, 1, 1, 1, -1, -1, -1, -1, -1, -1, -1};

// The MAC frame's FCS (CRC-32) appended
static void add_fcs(std::vector<uint8_t> &m) {
  uint32_t c = 0xFFFFFFFFu;
  for (uint8_t b : m) {
    c ^= b;
    for (int k = 0; k < 8; k++)
      c = c & 1 ? 0xEDB88320u ^ (c >> 1) : c >> 1;
  }
  for (int k = 0; k < 4; k++)
    m.push_back(static_cast<uint8_t>(~c >> (8 * k)));
}

// 802.11's convolutional code, rate 1/2
static std::vector<int> conv_code(const std::vector<int> &bits) {
  std::vector<int> out;
  int reg = 0;
  for (int b : bits) {
    const int r = (b << 6) | reg;
    out.push_back(__builtin_parity(r & 0133));
    out.push_back(__builtin_parity(r & 0171));
    reg = r >> 1;
  }
  return out;
}

// `extra` data symbols follow L-SIG: random BPSK (the first two rotated to QBPSK when ht), or with
// qam_bits 2/4/6 random QPSK/16-QAM/64-QAM points at 802.11's scale (unit mean power), appended to
// *sent (48 a symbol, by subcarrier from -26 up) when given. psdu: these bytes at 6 Mb/s instead.
static std::vector<std::complex<float>> ofdm_frame(int rate_code, int length, double off_hz, bool ht, int extra, std::mt19937 &rng,
                                                   int qam_bits = 1, std::vector<std::complex<float>> *sent = nullptr,
                                                   const std::vector<uint8_t> *psdu = nullptr) {
  using C = std::complex<float>;
  const int shift = static_cast<int>(std::lround(off_hz / 312.5e3));
  auto sym = [&](const std::array<C, 64> &sc, int cp) { // sc by subcarrier -32..31 (index s + 32)
    std::array<C, 128> f{};
    for (int s = -32; s < 32; s++)
      f[(s + shift + 128) % 128] = sc[s + 32];
    std::vector<C> t(128);
    for (int n = 0; n < 128; n++) {
      C acc = 0;
      for (int k = 0; k < 128; k++)
        acc += f[k] * std::polar(1.f, static_cast<float>(2 * M_PI * k * n / 128));
      t[n] = acc / 128.f;
    }
    std::vector<C> out(t.end() - cp, t.end());
    out.insert(out.end(), t.begin(), t.end());
    return out;
  };
  std::vector<C> x;
  // STF: 12 subcarriers, 0.8 us period (32 samples here), 8 us
  std::array<C, 64> stf{};
  const int stf_sc[12] = {-24, -20, -16, -12, -8, -4, 4, 8, 12, 16, 20, 24};
  const float stf_v[12] = {1, -1, 1, -1, -1, 1, -1, -1, 1, 1, 1, 1};
  for (int i = 0; i < 12; i++)
    stf[stf_sc[i] + 32] = C(stf_v[i], stf_v[i]) * std::sqrt(13.f / 6.f);
  auto st = sym(stf, 0);
  for (int r = 0; r < 2; r++)
    x.insert(x.end(), st.begin(), st.end()); // 256
  x.insert(x.end(), st.begin(), st.begin() + 64); // 320 = 8 us
  const int ltf[53] = {1, 1, -1, -1, 1, 1, -1, 1, -1, 1, 1, 1, 1, 1, 1, -1, -1, 1, 1, -1, 1, -1, 1, 1, 1, 1, 0,
                       1, -1, -1, 1, 1, -1, 1, -1, 1, -1, -1, -1, -1, -1, 1, 1, -1, -1, 1, -1, 1, -1, 1, 1, 1, 1};
  std::array<C, 64> lf{};
  for (int i = 0; i < 53; i++)
    lf[i - 26 + 32] = static_cast<float>(ltf[i]);
  auto lt = sym(lf, 0);
  x.insert(x.end(), lt.end() - 64, lt.end()); // GI2
  x.insert(x.end(), lt.begin(), lt.end());
  x.insert(x.end(), lt.begin(), lt.end());
  // L-SIG bits, convolutional code, interleaver, BPSK
  std::vector<int> bits(24);
  for (int i = 0; i < 4; i++)
    bits[i] = (rate_code >> (3 - i)) & 1;
  for (int i = 0; i < 12; i++)
    bits[5 + i] = (length >> i) & 1;
  int par = 0;
  for (int i = 0; i < 17; i++)
    par ^= bits[i];
  bits[17] = par;
  std::vector<int> dsc;
  for (int s = -26; s <= 26; s++)
    if (s != 0 && s != -21 && s != -7 && s != 7 && s != 21)
      dsc.push_back(s);
  const int top = qam_bits == 2 ? 1 : qam_bits == 4 ? 3 : 7;
  const float kmod = 1.f / std::sqrt(qam_bits == 2 ? 2.f : qam_bits == 4 ? 10.f : 42.f);
  std::uniform_int_distribution<int> level(0, top);
  auto data_sym = [&](const int *cb, int p, C rot, bool qam = false) {
    std::array<C, 64> sc{};
    for (int k = 0; k < 48; k++)
      sc[dsc[3 * (k % 16) + k / 16] + 32] =
          qam ? C(static_cast<float>(2 * level(rng) - top), static_cast<float>(2 * level(rng) - top)) * kmod
              : rot * static_cast<float>(2 * cb[k] - 1);
    if (qam && sent)
      for (int s : dsc)
        sent->push_back(sc[s + 32]);
    const int ps[4] = {-21, -7, 7, 21}, pv[4] = {1, 1, 1, -1};
    for (int i = 0; i < 4; i++)
      sc[ps[i] + 32] = static_cast<float>(pv[i] * p);
    return sym(sc, 32);
  };
  auto sg = data_sym(conv_code(bits).data(), kPolT[0], 1);
  x.insert(x.end(), sg.begin(), sg.end());
  std::uniform_int_distribution<int> bit(0, 1);
  std::vector<int> payload; // psdu's coded bits
  if (psdu) {
    const size_t tail = 16 + 8 * psdu->size();
    extra = static_cast<int>((tail + 6 + 23) / 24);
    std::vector<int> b(24 * static_cast<size_t>(extra)); // SERVICE, the bytes, tail, padding
    for (size_t i = 16; i < tail; i++)
      b[i] = ((*psdu)[(i - 16) / 8] >> (i % 8)) & 1;
    int s = 0x5d;
    for (int &v : b) { // scrambled, but for the tail
      const int fb = ((s >> 6) ^ (s >> 3)) & 1;
      s = ((s << 1) | fb) & 0x7f;
      v ^= fb;
    }
    std::fill_n(b.begin() + static_cast<long>(tail), 6, 0);
    payload = conv_code(b);
  }
  for (int e = 0; e < extra; e++) {
    int cb[48];
    for (int k = 0; k < 48; k++)
      cb[k] = psdu ? payload[48 * static_cast<size_t>(e) + k] : bit(rng);
    const int p = kPolT[(e + 1) % 127];
    auto d = data_sym(cb, p, ht && e < 2 ? C(0, 1) : C(1, 0), qam_bits > 1 && !ht);
    x.insert(x.end(), d.begin(), d.end());
  }
  return x;
}

static void test_wifi_frames() {
  std::mt19937 rng(7);
  std::normal_distribution<float> g(0, 1);
  const double fs = 40e6, centre = 5190e6;
  wifi::Decoder dec;
  dec.reset(fs, centre);
  std::vector<std::complex<float>> x;
  auto noise = [&](size_t n, float sd) {
    for (size_t i = 0; i < n; i++)
      x.emplace_back(sd * g(rng), sd * g(rng));
  };
  // three frames: 24 Mb/s legacy on 5200 (+10 MHz), an HT one on 5180 (-10), 6 Mb/s legacy on 5200
  struct Want { int code, rate, len; double off; bool ht; size_t at; };
  std::vector<Want> want = {{0b1001, 24, 100, 10e6, false, 0}, {0b1101, 6, 1500, -10e6, true, 0}, {0b1101, 6, 14, 10e6, false, 0}};
  noise(30000, 0.05f);
  for (auto &w : want) {
    if (&w == &want[1]) { // a long burst at the frame's power just before (an A-MPDU): the noise floor must not rise to it
      for (size_t i = 0; i < 120000; i++) // 3 ms
        x.emplace_back(0.7f * g(rng), 0.7f * g(rng));
      noise(800, 0.05f); // 20 us
    }
    w.at = x.size();
    auto f = ofdm_frame(w.code, w.len, w.off, w.ht, 6, rng);
    const double cfo = 60e3; // like two adapters' crystals apart
    for (size_t i = 0; i < f.size(); i++)
      x.push_back(f[i] * std::polar(1.f, static_cast<float>(2 * M_PI * cfo * static_cast<double>(i) / fs)) * 8.9f + // ~17 dB SNR
                  std::complex<float>(0.05f * g(rng), 0.05f * g(rng)));
    noise(20000, 0.05f);
  }
  std::vector<wifi::Frame> got;
  for (size_t i = 0; i < x.size(); i += 8192) {
    const size_t n = std::min<size_t>(8192, x.size() - i);
    dec.feed(&x[i], n, static_cast<double>(i + n) / fs, got);
  }
  CHECK(got.size() == want.size());
  if (got.size() != want.size())
    for (const auto &f : got)
      std::printf("  got t %.6f c %.0f %c rate %d len %d snr %.1f\n", f.t, f.centre_hz / 1e6, f.fmt, f.rate_mbps, f.length, f.snr_db);
  for (size_t i = 0; i < std::min(got.size(), want.size()); i++) {
    const auto &f = got[i];
    const auto &w = want[i];
    CHECK(f.rate_mbps == w.rate && f.length == w.len);
    CHECK(std::abs(f.centre_hz - (centre + w.off)) < 1);
    CHECK(f.fmt == (w.ht ? 'H' : 'L'));
    CHECK(std::abs(f.t - static_cast<double>(w.at) / fs) < 3e-6); // where its preamble starts
    CHECK(f.snr_db > 15);
    if (w.len == 14)
      CHECK(std::abs(f.dur_us - (20 + 4 * 6)) < 1e-9); // an ACK at 6 Mb/s: 44 us
  }
}

// A 6 GHz access point's beacon (6 Mb/s, no DS parameter or HT operation element: its channel is in the HE
// operation element): on channel 5, then the same on 1 + 5 at once (a duplicate) with the element's optional parts.
static void test_wifi_6ghz() {
  std::mt19937 rng(11);
  std::normal_distribution<float> g(0, 1);
  const double fs = 40e6, centre = 5965e6;
  struct Case { std::vector<uint8_t> he; int channel, bw; double centre; };
  const Case cases[] = {
      {{36, 0, 0, 2, 7, 0xfc, 0xff, 5, 1, 3, 0, 6}, 195, 20, 5975e6},
      {{36, 0, 0xc0, 2, 7, 0xfc, 0xff, 1, 42, 0, 3, 1, 1, 3, 0, 6}, 191, 40, 5965e6},
  };
  for (const auto &cs : cases) {
    std::vector<uint8_t> m = {0x80, 0, 0, 0, 255, 255, 255, 255, 255, 255, 2, 0x11, 0x22, 0x33, 0x44, 0x55, 2, 0x11, 0x22, 0x33, 0x44, 0x55, 0x10, 0};
    m.insert(m.end(), 12, 0); // timestamp, interval, capabilities
    m.insert(m.end(), {0, 4, 's', 'i', 'x', 'e', 255, static_cast<uint8_t>(cs.he.size())});
    m.insert(m.end(), cs.he.begin(), cs.he.end());
    add_fcs(m);
    const auto on = [&](double off) { return ofdm_frame(0b1101, static_cast<int>(m.size()), off, false, 0, rng, 1, nullptr, &m); };
    auto f = on(10e6);
    if (cs.bw == 40) {
      const auto low = on(-10e6);
      for (size_t i = 0; i < f.size(); i++)
        f[i] += low[i];
    }
    std::vector<std::complex<float>> x(30000 + f.size() + 20000);
    for (auto &v : x)
      v = {0.05f * g(rng), 0.05f * g(rng)};
    for (size_t i = 0; i < f.size(); i++)
      x[30000 + i] += f[i] * 8.9f;
    wifi::Decoder dec;
    dec.reset(fs, centre);
    std::vector<wifi::Frame> got;
    for (size_t i = 0; i < x.size(); i += 8192) {
      const size_t n = std::min<size_t>(8192, x.size() - i);
      dec.feed(&x[i], n, static_cast<double>(i + n) / fs, got);
    }
    CHECK(got.size() == 1 && got[0].mac && got[0].beacon && got[0].ssid == "sixe");
    if (got.size() != 1)
      continue;
    CHECK(got[0].channel == cs.channel && got[0].bw_mhz == cs.bw && std::abs(got[0].centre_hz - cs.centre) < 1);
  }
}

// An HT (802.11n) or VHT (802.11ac) frame at 40 MS/s, off_hz from the centre: a legacy preamble and
// L-SIG whose length covers it, the two SIG symbols (HT-SIG: QBPSK, QBPSK; VHT-SIG-A: BPSK, QBPSK) with
// their CRC, the STF, the HT/VHT-LTF, VHT-SIG-B, then nsym data symbols of random points on the 52
// data subcarriers (one stream), with the HT pilots; the points sent go to *sent. width and nss go in
// the SIG as given; bad_crc flips a SIG bit after the CRC.
struct HtSpec { bool vht; int mcs; bool sgi; int nsym; int width = 20; int nss = 1; bool bad_crc = false; bool stbc = false; bool ldpc = false; };
static std::vector<std::complex<float>> ht_frame(const HtSpec &h, double off_hz, std::mt19937 &rng, std::vector<std::complex<float>> *sent) {
  using C = std::complex<float>;
  const int shift = static_cast<int>(std::lround(off_hz / 312.5e3));
  auto sym = [&](const std::array<C, 64> &sc, int cp) { // sc by subcarrier -32..31 (index s + 32), 128-point at 40 MS/s
    std::array<C, 128> f{};
    for (int s = -32; s < 32; s++)
      f[(s + shift + 128) % 128] = sc[s + 32];
    std::vector<C> t(128);
    for (int n = 0; n < 128; n++) {
      C acc = 0;
      for (int k = 0; k < 128; k++)
        acc += f[k] * std::polar(1.f, static_cast<float>(2 * M_PI * k * n / 128));
      t[n] = acc / 128.f;
    }
    std::vector<C> out(t.end() - cp, t.end());
    out.insert(out.end(), t.begin(), t.end());
    return out;
  };
  // the airtime after the legacy preamble (us), and an L-SIG length (6 Mb/s) that covers it
  const double us = 8 + 4 + 4 + (h.vht ? 4 : 0) + h.nsym * (h.sgi ? 3.6 : 4.0);
  int L = 1;
  while (4 * std::ceil((16 + 8.0 * L + 6) / 24) < us)
    L++;
  std::vector<C> x = ofdm_frame(0b1101, L, off_hz, false, 0, rng);
  // the SIG bits (LSB first per field)
  uint8_t b[48] = {};
  auto put = [&](int at, int len, int v) {
    for (int i = 0; i < len; i++)
      b[at + i] = static_cast<uint8_t>((v >> i) & 1);
  };
  if (h.vht) {
    put(0, 2, h.width == 20 ? 0 : h.width == 40 ? 1 : h.width == 80 ? 2 : 3);
    b[2] = 1;
    b[3] = h.stbc;
    put(10, 3, h.nss * (h.stbc ? 2 : 1) - 1); // space-time streams
    b[23] = 1;
    b[24] = h.sgi;
    b[26] = h.ldpc;
    put(28, 4, h.mcs);
    b[33] = 1;
  } else {
    put(0, 7, h.mcs + 8 * (h.nss - 1));
    b[7] = h.width == 40;
    put(8, 16, 1000);
    b[24 + 1] = 1; // not sounding
    b[24 + 2] = 1; // reserved
    b[24 + 7] = h.sgi;
    put(28, 2, h.stbc ? 1 : 0);
    b[30] = h.ldpc;
  }
  unsigned c = 0xff;
  for (int i = 0; i < 34; i++) {
    const unsigned fb = ((c >> 7) & 1) ^ b[i];
    c = (c << 1) & 0xff;
    if (fb)
      c ^= 0x07;
  }
  c = ~c & 0xff;
  for (int i = 0; i < 8; i++)
    b[34 + i] = static_cast<uint8_t>((c >> (7 - i)) & 1);
  if (h.bad_crc)
    b[5] ^= 1;
  const std::vector<int> coded = conv_code(std::vector<int>(b, b + 48));
  std::vector<int> dsc, d52;
  for (int s = -28; s <= 28; s++)
    if (s != 0 && s != -21 && s != -7 && s != 7 && s != 21) {
      d52.push_back(s);
      if (s >= -26 && s <= 26)
        dsc.push_back(s);
    }
  const int ps[4] = {-21, -7, 7, 21}, pv[4] = {1, 1, 1, -1}, psi[4] = {1, 1, 1, -1};
  for (int s = 0; s < 2; s++) { // the SIG symbols: legacy pilots, polarity p_1, p_2
    std::array<C, 64> sc{};
    const C rot = h.vht && s == 0 ? C(1, 0) : C(0, 1);
    for (int k = 0; k < 48; k++)
      sc[dsc[3 * (k % 16) + k / 16] + 32] = rot * static_cast<float>(2 * coded[48 * s + k] - 1);
    for (int i = 0; i < 4; i++)
      sc[ps[i] + 32] = static_cast<float>(pv[i] * kPolT[s + 1]);
    auto y = sym(sc, 32);
    x.insert(x.end(), y.begin(), y.end());
  }
  std::array<C, 64> stf{};
  const int stf_sc[12] = {-24, -20, -16, -12, -8, -4, 4, 8, 12, 16, 20, 24};
  const float stf_v[12] = {1, -1, 1, -1, -1, 1, -1, -1, 1, 1, 1, 1};
  for (int i = 0; i < 12; i++)
    stf[stf_sc[i] + 32] = C(stf_v[i], stf_v[i]) * std::sqrt(13.f / 6.f);
  auto st = sym(stf, 32);
  x.insert(x.end(), st.begin(), st.end());
  const int ltf[53] = {1, 1, -1, -1, 1, 1, -1, 1, -1, 1, 1, 1, 1, 1, 1, -1, -1, 1, 1, -1, 1, -1, 1, 1, 1, 1, 0,
                       1, -1, -1, 1, 1, -1, 1, -1, 1, -1, -1, -1, -1, -1, 1, 1, -1, -1, 1, -1, 1, -1, 1, 1, 1, 1};
  std::array<C, 64> lf{};
  for (int i = 0; i < 53; i++)
    lf[i - 26 + 32] = static_cast<float>(ltf[i]);
  lf[-28 + 32] = lf[-27 + 32] = 1;
  lf[27 + 32] = lf[28 + 32] = -1;
  auto lt = sym(lf, 32);
  x.insert(x.end(), lt.begin(), lt.end());
  std::uniform_int_distribution<int> bit(0, 1);
  if (h.vht) { // VHT-SIG-B: some BPSK (the decoder skips it)
    std::array<C, 64> sc{};
    for (int s : d52)
      sc[s + 32] = static_cast<float>(2 * bit(rng) - 1);
    for (int i = 0; i < 4; i++)
      sc[ps[i] + 32] = static_cast<float>(psi[i] * kPolT[3]);
    auto y = sym(sc, 32);
    x.insert(x.end(), y.begin(), y.end());
  }
  const int bits = h.vht ? (int[]){1, 2, 2, 4, 4, 6, 6, 6, 8, 8}[h.mcs] : (int[]){1, 2, 2, 4, 4, 6, 6, 6}[h.mcs % 8];
  const int top = bits == 1 ? 1 : bits == 2 ? 1 : bits == 4 ? 3 : bits == 6 ? 7 : 15;
  const float k = bits == 1 ? 1.f : 1.f / std::sqrt(bits == 2 ? 2.f : bits == 4 ? 10.f : bits == 6 ? 42.f : 170.f);
  std::uniform_int_distribution<int> level(0, top);
  for (int n = 0; n < h.nsym; n++) {
    std::array<C, 64> sc{};
    for (int s : d52) {
      const C v = bits == 1 ? C(static_cast<float>(2 * bit(rng) - 1), 0)
                            : C(static_cast<float>(2 * level(rng) - top), static_cast<float>(2 * level(rng) - top)) * k;
      sc[s + 32] = v;
      if (sent)
        sent->push_back(v);
    }
    for (int i = 0; i < 4; i++)
      sc[ps[i] + 32] = static_cast<float>(psi[(n + i) % 4] * kPolT[(n + (h.vht ? 4 : 3)) % 127]);
    auto y = sym(sc, h.sgi ? 16 : 32);
    x.insert(x.end(), y.begin(), y.end());
  }
  return x;
}

// The equalised points behind each frame (Decoder::keep_points): L-SIG on BPSK, HT-SIG on QBPSK, a
// 54 Mb/s payload on 64-QAM at unit power, EVM near the SNR, and the carrier offset.
static void test_wifi_points() {
  std::mt19937 rng(11);
  std::normal_distribution<float> g(0, 1);
  const double fs = 40e6, centre = 5190e6, cfo = 60e3;
  wifi::Decoder dec;
  dec.reset(fs, centre);
  dec.keep_points(true);
  std::vector<std::complex<float>> x;
  auto noise = [&](size_t n) {
    for (size_t i = 0; i < n; i++)
      x.emplace_back(0.05f * g(rng), 0.05f * g(rng));
  };
  // 54 Mb/s (code 0b0011), 300 bytes: 12 payload symbols; an HT frame; a 6 Mb/s ACK (6 symbols)
  struct Want { int code, len, bits, nsym; bool ht; };
  std::vector<std::complex<float>> sent; // the 54 Mb/s frame's payload points
  const std::vector<Want> want = {{0b0011, 300, 6, 12, false}, {0b1101, 1500, 0, 0, true}, {0b1101, 14, 1, 6, false}};
  noise(30000);
  for (const auto &w : want) {
    auto f = ofdm_frame(w.code, w.len, 10e6, w.ht, w.ht ? 6 : w.nsym, rng, w.bits > 1 ? w.bits : 1, &sent);
    for (size_t i = 0; i < f.size(); i++)
      x.push_back(f[i] * std::polar(1.f, static_cast<float>(2 * M_PI * cfo * static_cast<double>(i) / fs)) * 8.9f +
                  std::complex<float>(0.05f * g(rng), 0.05f * g(rng))); // ~17 dB SNR, as above
    noise(20000);
  }
  std::vector<wifi::Frame> got;
  for (size_t i = 0; i < x.size(); i += 8192) {
    const size_t n = std::min<size_t>(8192, x.size() - i);
    dec.feed(&x[i], n, static_cast<double>(i + n) / fs, got);
  }
  std::sort(got.begin(), got.end(), [](const wifi::Frame &a, const wifi::Frame &b) { return a.t < b.t; });
  CHECK(got.size() == want.size());
  for (size_t i = 0; i < std::min(got.size(), want.size()); i++) {
    const auto &f = got[i];
    const auto &w = want[i];
    const auto &P = f.pts;
    const float s = wifi::kPointScale;
    if (getenv("DUMP"))
      std::printf("  %c rate %d cfo %.0f Hz points %zu lsig %u sig2 %u bits %u evm L-SIG %.1f payload %.1f dB\n", f.fmt, f.rate_mbps,
                  f.cfo_hz, P.z.size(), P.n_lsig, P.n_sig2, P.bits, P.evm_lsig_db, P.evm_db);
    CHECK(std::abs(f.cfo_hz - cfo) < 2e3);
    CHECK(P.n_lsig == 48 && P.evm_lsig_db < -12);
    double re = 0, im = 0;
    for (size_t k = 0; k < 48 && k < P.z.size(); k++) { // L-SIG: BPSK on the real axis
      re += std::abs(P.z[k].real()) / s;
      im += std::abs(P.z[k].imag()) / s;
    }
    CHECK(re > 40 && im < 0.3 * re);
    if (w.ht) {
      CHECK(P.n_sig2 == 96 && P.bits == 0 && P.z.size() == 48 + 96);
      re = im = 0;
      for (size_t k = 48; k < P.z.size(); k++) { // HT-SIG: QBPSK, on the imaginary axis
        re += std::abs(P.z[k].real());
        im += std::abs(P.z[k].imag());
      }
      CHECK(im > 3 * re);
    } else {
      CHECK(P.n_sig2 == 0 && P.bits == w.bits);
      CHECK(P.z.size() == 48 + 48 * static_cast<size_t>(w.nsym));
      CHECK(P.evm_db < -16); // ~-19 at this SNR (a wrong K_MOD in the slicer reads ~-12)
      if (w.bits == 6) { // each point near the one sent: sign and scale (pilot polarity, K_MOD, equalisation)
        double e = 0;
        for (size_t k = 0; k < sent.size() && 48 + k < P.z.size(); k++)
          e += std::norm(std::complex<float>(P.z[48 + k].real(), P.z[48 + k].imag()) / s - sent[k]);
        CHECK(sent.size() == P.z.size() - 48 && e / static_cast<double>(sent.size()) < 0.05);
      }
      double pw = 0; // the payload at unit mean power: equalised, and on 802.11's scale
      for (size_t k = 48; k < P.z.size(); k++)
        pw += std::norm(std::complex<double>(P.z[k].real(), P.z[k].imag()) / static_cast<double>(s));
      pw /= static_cast<double>(P.z.size() - 48);
      CHECK(std::abs(10 * std::log10(pw)) < 0.5);
    }
  }
}

// HT / VHT payloads (constellation phase 2): a single-stream 20 MHz frame's data points, equalised on
// its own HT/VHT-LTF, against what was sent; frames the decoder cannot show say why.
static void test_ht_points() {
  std::mt19937 rng(23);
  std::normal_distribution<float> g(0, 1);
  const double fs = 40e6, centre = 5190e6, cfo = 60e3;
  wifi::Decoder dec;
  dec.reset(fs, centre);
  dec.keep_points(true);
  struct Want { HtSpec h; int skip; int bits; };
  const std::vector<Want> want = {
      {{false, 7, true, 12}, 0, 6},              // HT MCS 7, 64-QAM, short GI
      {{true, 8, false, 10}, 0, 8},              // VHT MCS 8, 256-QAM
      {{false, 1, false, 6}, 0, 2},              // HT MCS 1, QPSK
      {{false, 3, false, 6, 40}, 2, 0},          // says 40 MHz
      {{true, 4, false, 6, 20, 2}, 3, 0},        // two streams
      {{false, 3, false, 6, 20, 1, true}, 1, 0}, // SIG CRC broken
      {{true, 5, true, 8, 20, 1, false, false, true}, 0, 6},  // VHT MCS 5, short GI, LDPC
      {{false, 2, false, 6, 20, 1, false, true}, 3, 0},       // HT with STBC
      {{true, 2, false, 6, 20, 1, false, true}, 3, 0},        // VHT, one stream with STBC (2 space-time)
      {{true, 0, false, 0}, 5, 0},                            // VHT NDP: no data symbols
  };
  std::vector<std::vector<std::complex<float>>> sent(want.size());
  std::vector<std::complex<float>> x;
  auto noise = [&](size_t n) {
    for (size_t i = 0; i < n; i++)
      x.emplace_back(0.05f * g(rng), 0.05f * g(rng));
  };
  noise(30000);
  for (size_t w = 0; w < want.size(); w++) {
    auto f = ht_frame(want[w].h, 10e6, rng, &sent[w]);
    for (size_t i = 0; i < f.size(); i++)
      x.push_back(f[i] * std::polar(1.f, static_cast<float>(2 * M_PI * cfo * static_cast<double>(i) / fs)) * 17.8f + // ~23 dB SNR
                  std::complex<float>(0.05f * g(rng), 0.05f * g(rng)));
    noise(20000);
  }
  std::vector<wifi::Frame> got;
  for (size_t i = 0; i < x.size(); i += 8192) {
    const size_t n = std::min<size_t>(8192, x.size() - i);
    dec.feed(&x[i], n, static_cast<double>(i + n) / fs, got);
  }
  std::sort(got.begin(), got.end(), [](const wifi::Frame &a, const wifi::Frame &b) { return a.t < b.t; });
  CHECK(got.size() == want.size());
  for (size_t i = 0; i < std::min(got.size(), want.size()); i++) {
    const auto &f = got[i];
    const auto &w = want[i];
    const auto &P = f.pts;
    if (getenv("DUMP"))
      std::printf("  %c mcs %d nss %d width %d sgi %d skip %d bits %u points %zu evm %.1f dB\n", f.fmt, P.mcs, P.nss, P.width, P.sgi,
                  P.skip, P.bits, P.z.size(), P.evm_db);
    CHECK(f.fmt == (w.h.vht ? 'V' : 'H'));
    CHECK(P.skip == w.skip && P.bits == w.bits);
    if (w.skip == 1)
      continue;
    CHECK(P.mcs == (w.h.vht ? w.h.mcs : w.h.mcs + 8 * (w.h.nss - 1)) && P.width == w.h.width && P.nss == w.h.nss && P.sgi == w.h.sgi);
    CHECK(P.stbc == w.h.stbc && P.ldpc == w.h.ldpc);
    if (w.skip)
      continue;
    const size_t at = 48 + 96;
    CHECK(P.z.size() == at + sent[i].size());
    double e = 0; // each point near the one sent (sign, scale, pilots, the LTF's channel)
    for (size_t k = 0; k < sent[i].size() && at + k < P.z.size(); k++)
      e += std::norm(std::complex<float>(P.z[at + k].real(), P.z[at + k].imag()) / wifi::kPointScale - sent[i][k]);
    CHECK(e / static_cast<double>(sent[i].size()) < 0.02);
    CHECK(P.evm_db < -15);
  }
}

// An 802.11b beacon (long preamble; payload at 1 Mb/s DBPSK or 2 Mb/s DQPSK; Barker) synthesised at
// 40 MS/s 10 MHz below the centre: its clock `ppm` off, its carrier `cfo` Hz off, noise of `sigma`, a DC
// offset `dc`, and (if lead_us) another signal that starts lead_us before it and lasts past it: a
// strong tone 12 MHz above the centre, or (`inoise`) white noise 8 dB below the frame. With `ack`, an
// ACK (1 Mb/s, long preamble) follows a SIFS (10 us) after it. Returns the samples; `at` is where the
// frame starts, `nbytes` its MAC frame's length.
static std::vector<std::complex<float>> dsss_frame(int rate, size_t pad, double ppm, double cfo, double lead_us, size_t &at, size_t &nbytes,
                                                   const std::string &ssid, float sigma = 0.05f, float dc = 0, bool inoise = false,
                                                   bool ack = false, const std::vector<uint8_t> &custom = {}, double dip_us = 0) {
  std::mt19937 rng(11);
  std::normal_distribution<float> g(0, 1);
  // a beacon from 02:11:22:33:44:55 for ssid, or (custom) that MAC frame, without its FCS
  std::vector<uint8_t> mac = {0x80, 0, 0, 0, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 2, 0x11, 0x22, 0x33, 0x44, 0x55,
                              2, 0x11, 0x22, 0x33, 0x44, 0x55, 0, 0};
  for (int i = 0; i < 12; i++)
    mac.push_back(0); // timestamp, interval, capabilities
  mac.push_back(0);
  mac.push_back(static_cast<uint8_t>(ssid.size()));
  mac.insert(mac.end(), ssid.begin(), ssid.end());
  mac.insert(mac.end(), {3, 1, 1});
  if (!custom.empty())
    mac = custom;
  while (pad > 0) { // vendor elements to make it longer
    const size_t l = std::min<size_t>(pad, 200);
    mac.push_back(221);
    mac.push_back(static_cast<uint8_t>(l));
    for (size_t i = 0; i < l; i++)
      mac.push_back(static_cast<uint8_t>(i * 7));
    pad -= l;
  }
  add_fcs(mac);
  nbytes = mac.size();
  // the PHY: phases, one per symbol (1 us)
  const auto ppdu = [](const std::vector<uint8_t> &mac, int rate) {
  std::vector<uint8_t> bits(128, 1); // SYNC
  for (int j = 0; j < 16; j++)
    bits.push_back((0xF3A0 >> j) & 1);
  const unsigned length_us = static_cast<unsigned>(mac.size() * 8 / static_cast<size_t>(rate));
  std::vector<uint8_t> hdr;
  for (int j = 0; j < 8; j++)
    hdr.push_back(((rate == 1 ? 0x0A : 0x14) >> j) & 1);
  for (int j = 0; j < 8; j++)
    hdr.push_back(0);
  for (int j = 0; j < 16; j++)
    hdr.push_back((length_us >> j) & 1);
  unsigned reg = 0xFFFF;
  for (uint8_t b : hdr) {
    const unsigned fb = ((reg >> 15) & 1) ^ b;
    reg = (reg << 1) & 0xFFFF;
    if (fb)
      reg ^= 0x1021;
  }
  reg ^= 0xFFFF;
  for (int j = 15; j >= 0; j--)
    hdr.push_back((reg >> j) & 1);
  bits.insert(bits.end(), hdr.begin(), hdr.end());
  const size_t nhead = bits.size();
  for (uint8_t b : mac)
    for (int j = 0; j < 8; j++)
      bits.push_back((b >> j) & 1);
  // scramble (self-synchronising, seed 1101100)
  std::vector<uint8_t> sc(bits.size());
  unsigned st = 0b1101100;
  for (size_t i = 0; i < bits.size(); i++) {
    const unsigned o = bits[i] ^ ((st >> 3) & 1) ^ ((st >> 6) & 1);
    sc[i] = static_cast<uint8_t>(o);
    st = ((st << 1) | o) & 0x7f;
  }
  // phases: one symbol per bit (header), or per two bits at 2 Mb/s (Gray: 00 0, 01 pi/2, 11 pi, 10 3pi/2)
  std::vector<double> phase;
  double ph = 0;
  for (size_t i = 0; i < nhead; i++) {
    if (sc[i])
      ph += M_PI;
    phase.push_back(ph);
  }
  for (size_t i = nhead; i < sc.size(); i += static_cast<size_t>(rate)) {
    if (rate == 1)
      ph += sc[i] ? M_PI : 0;
    else
      ph += sc[i] ? (sc[i + 1] ? M_PI : 1.5 * M_PI) : (sc[i + 1] ? 0.5 * M_PI : 0);
    phase.push_back(ph);
  }
  return phase;
  };
  static const int barker[11] = {1, -1, 1, 1, -1, 1, 1, 1, -1, -1, -1};
  const double fs = 40e6, off = -10e6;
  std::vector<std::complex<float>> x;
  const std::complex<float> dco(dc, -0.7f * dc);
  auto noise = [&] { return std::complex<float>(sigma * g(rng), sigma * g(rng)) + dco; };
  auto other = [&](size_t i) {
    return inoise ? std::complex<float>(0.14f * g(rng), 0.14f * g(rng)) : std::polar(0.5f, static_cast<float>(2 * M_PI * 12e6 * static_cast<double>(i) / fs));
  };
  const size_t lead = static_cast<size_t>(lead_us * 40);
  bool on = false; // the other signal, once started, lasts to the end
  for (size_t i = 0; i < 20000; i++) {
    on = on || 20000 - i <= lead;
    x.push_back(noise() + (on ? other(i) : std::complex<float>(0)));
  }
  at = x.size();
  const auto put = [&](const std::vector<double> &phase) {
    const size_t a0 = x.size();
    const double frame_s = static_cast<double>(phase.size()) * 1e-6 / (1 + ppm * 1e-6);
    for (size_t n = 0; static_cast<double>(n) / fs < frame_s; n++) {
      const double t = static_cast<double>(n) / fs, u = t * 1e6 * (1 + ppm * 1e-6); // in the sender's microseconds
      const size_t k = std::min(phase.size() - 1, static_cast<size_t>(u));
      const int chip = barker[std::min(10, static_cast<int>((u - static_cast<double>(k)) * 11))];
      const double tt = static_cast<double>(a0 - at + n) / fs;
      x.push_back(static_cast<float>(chip) * 0.5f * std::polar(1.f, static_cast<float>(phase[k] + 2 * M_PI * (off + cfo) * tt)) + noise() +
                  (on ? other(x.size()) : std::complex<float>(0)));
    }
  };
  put(ppdu(mac, rate));
  // a 12 us burst of noise as strong as the frame, dip_us into it: the detector's coherence drops for
  // it while the power holds (seen on air near a header's end), the bits despread fine through it
  if (dip_us > 0)
    for (size_t i = at + static_cast<size_t>(dip_us * 40), k = 0; k < 480 && i < x.size(); i++, k++)
      x[i] += std::complex<float>(0.35f * g(rng), 0.35f * g(rng));
  if (ack) { // a SIFS, then an ACK to 02:11:22:33:44:55
    for (int i = 0; i < 400; i++)
      x.push_back(noise() + (on ? other(x.size()) : std::complex<float>(0)));
    std::vector<uint8_t> a = {0xd4, 0, 0, 0, 2, 0x11, 0x22, 0x33, 0x44, 0x55};
    add_fcs(a);
    put(ppdu(a, 1));
  }
  for (int i = 0; i < 40000; i++)
    x.push_back(noise() + (on ? other(x.size()) : std::complex<float>(0)));
  return x;
}

static void test_dsss_beacon() {
  struct Case { int rate; size_t pad; double ppm, cfo, lead; float sigma, dc; bool inoise, ack; double dip = 0; };
  const Case cases[] = {
      {1, 0, 0, 50e3, 0, 0.05f, 0, false, false},      // plain
      {1, 450, 20, 50e3, 0, 0.05f, 0, false, false},   // a 500-byte frame, clocks 20 ppm apart (timing tracked)
      {2, 300, -20, 100e3, 0, 0.05f, 0, false, false}, // 2 Mb/s DQPSK with a 100 kHz offset (removed)
      {1, 0, 0, 50e3, 300, 0.05f, 0, false, false},    // a tone on the air from 300 us before it
      {1, 0, 0, 50e3, 300, 0.05f, 0, true, false},     // noise 8 dB below it, from 300 us before it
      {1, 0, 0, 50e3, 0, 0.2f, 0, false, false},       // weak (~4 dB over the noise in 40 MHz)
      {1, 0, 0, 50e3, 0, 0.3f, 0, false, false},       // weaker (~0.5 dB in 40 MHz, ~3.5 dB in its 20 MHz: seen on air)
      {1, 250, 10, 50e3, 0, 0.3f, 0, false, false},    // the same, 300 bytes
      {1, 0, 0, 50e3, 0, 0.05f, 0.05f, false, false},  // the adapter's DC offset
      {1, 0, 0, 50e3, 0, 0.05f, 0, false, true},       // its ACK a SIFS later (two frames)
      {1, 0, 0, 50e3, 300, 0.05f, 0, false, true},     // both under a tone that holds the detector on
      {1, 0, 0, 50e3, 0, 0.05f, 0, false, false, 178}, // the detector's coherence dips at the header's end (the power holds)
      {1, 0, 0, 50e3, 0, 0.05f, 0, false, true, 178},  // the same, then its ACK a SIFS later (still two frames)
  };
  for (const auto &cs : cases) {
    size_t at = 0, nbytes = 0;
    const auto x = dsss_frame(cs.rate, cs.pad, cs.ppm, cs.cfo, cs.lead, at, nbytes, "test-ssid", cs.sigma, cs.dc, cs.inoise, cs.ack, {}, cs.dip);
    const double fs = 40e6;
    wifi::Decoder dec;
    dec.reset(fs, 2422e6);
    std::vector<wifi::Frame> got;
    for (size_t i = 0; i < x.size(); i += 8192) {
      const size_t n = std::min<size_t>(8192, x.size() - i);
      dec.feed(&x[i], n, static_cast<double>(i + n) / fs, got);
    }
    int b = 0, whole = 0, acks = 0;
    for (const auto &f : got) {
      if (f.fmt != 'B')
        continue;
      if (cs.ack && f.length == 14) { // the ACK: no sender, from the 2nd frame's place
        acks += f.mac && f.type == 1 && f.subtype == 13 && !f.has_ta;
        continue;
      }
      b++;
      whole += f.mac;
      CHECK(f.rate_mbps == cs.rate && f.length == static_cast<int>(nbytes));
      CHECK(std::abs(f.centre_hz - 2412e6) < 1);
      CHECK(f.mac && f.beacon && f.ssid == "test-ssid" && f.channel == 1);
      CHECK(std::abs(f.t - static_cast<double>(at) / fs) < 3e-6);
      CHECK(f.snr_db > (cs.sigma > 0.25f ? 2 : cs.sigma > 0.1f ? 5 : 10));
    }
    CHECK(b == 1);
    CHECK(acks == (cs.ack ? 1 : 0));
    if (b != 1 || whole != 1 || acks != (cs.ack ? 1 : 0))
      std::printf("  (802.11b case: %d Mb/s, %zu bytes, %g ppm, %g Hz, lead %g us%s, sigma %g, dc %g, ack %d, dip %g: %d frames, %d whole, %d acks)\n",
                  cs.rate, nbytes, cs.ppm, cs.cfo, cs.lead, cs.inoise ? " (noise)" : "", cs.sigma, cs.dc, cs.ack, cs.dip, b, whole, acks);
  }
}

// Signals other than Wi-Fi, at 40 MS/s around 2422 MHz (2452 for the oven): Bluetooth's hops,
// a device fixed on one frequency, a microwave oven, and Wi-Fi switching with the same rhythm (not an
// oven).
static void test_signals() {
  std::mt19937 rng(5);
  std::normal_distribution<float> g(0, 1);
  std::uniform_int_distribution<int> bit(0, 1);
  const double fs = 40e6;
  auto run = [&](double centre, const std::vector<std::complex<float>> &x) {
    sig::Finder f;
    f.reset(fs, centre);
    std::vector<sig::Burst> out;
    for (size_t i = 0; i < x.size(); i += 8192) {
      const size_t n = std::min<size_t>(8192, x.size() - i);
      f.feed(&x[i], n, static_cast<double>(i + n) / fs, out);
    }
    return out;
  };
  auto noise = [&](std::vector<std::complex<float>> &x, size_t n) {
    for (size_t i = 0; i < n; i++)
      x.emplace_back(0.05f * g(rng), 0.05f * g(rng));
  };
  // GFSK-like bursts (1 Mb/s, +-250 kHz), 366 us (one slot), every 1250 us, on `chans` (MHz) in turn
  auto bursts = [&](const std::vector<double> &chans, double centre) {
    std::vector<std::complex<float>> x;
    noise(x, 800000); // 20 ms (the finder reports nothing for its first ~13 ms)
    double ph = 0;
    for (double c : chans) {
      const size_t n0 = x.size();
      int b = 0;
      for (size_t i = 0; i < 14640; i++) { // 366 us
        if (i % 40 == 0)
          b = bit(rng);
        ph = std::remainder(ph + 2 * M_PI * ((c * 1e6 - centre) + (b ? 250e3 : -250e3)) / fs, 2 * M_PI);
        x.push_back(std::polar(0.3f, static_cast<float>(ph)) + std::complex<float>(0.05f * g(rng), 0.05f * g(rng)));
      }
      noise(x, 50000 - (x.size() - n0)); // to 1250 us
    }
    noise(x, 40000);
    return x;
  };
  {
    std::vector<double> hop;
    for (int k = 0; k < 24; k++)
      hop.push_back(2404 + (k * 13) % 35); // 2404..2438
    const auto got = run(2422e6, bursts(hop, 2422e6));
    int t = 0, near = 0;
    for (const auto &b : got) {
      t += b.kind == 'T';
      near += std::abs(b.dur_us - 366) < 25 && b.bw_mhz <= 2.5;
    }
    CHECK(got.size() == hop.size());
    CHECK(t >= 20 && near >= 20); // (the first few are only "narrowband": not yet seen hopping)
  }
  {
    const auto got = run(2422e6, bursts(std::vector<double>(24, 2433), 2422e6));
    int n = 0;
    for (const auto &b : got)
      n += b.kind == 'N' && std::abs(b.mhz - 2433) < 0.5;
    CHECK(n == 24 && got.size() == 24);
  }
  // an oven: a carrier wobbling +-3 MHz around 2455 MHz, on 10 ms of every 20 ms, for 1 s
  {
    std::vector<std::complex<float>> x;
    double ph = 0;
    for (size_t i = 0; i < 40000000; i++) {
      const double t = static_cast<double>(i) / fs;
      const bool on = std::fmod(t, 0.02) < 0.01;
      ph = std::remainder(ph + 2 * M_PI * (3e6 + 3e6 * std::sin(2 * M_PI * 700 * t)) / fs, 2 * M_PI);
      x.push_back((on ? std::polar(0.5f, static_cast<float>(ph)) : std::complex<float>(0)) +
                  std::complex<float>(0.05f * g(rng), 0.05f * g(rng)));
    }
    const auto got = run(2452e6, x);
    int m = 0, other = 0;
    for (const auto &b : got) {
      if (b.kind == 'M') {
        m++;
        CHECK(b.mhz > 2451 && b.mhz < 2459);
      } else {
        other++;
      }
    }
    CHECK(m >= 4 && other == 0); // (5 windows; the first has the warm-up in it)
    if (m < 4 || other)
      std::printf("  (oven: %d windows tagged, %d other bursts)\n", m, other);
  }
  // a carrier switched on and off at 67.5 kHz (a 1080p60 display's line rate) at 5773.1 MHz, centre
  // 5770: a steady carrier with that comb, at 40 and at 20 MS/s; a steady line at 5760 MHz (n x 40
  // MHz: the adapter's own crystal) is not reported. A strong clean carrier with phase noise at
  // 5778.3 MHz is, without a comb (its noisy skirt is not one).
  {
    sig::Finder f40, f20;
    f40.reset(fs, 5770e6);
    f20.reset(20e6, 5770e6);
    std::vector<sig::Burst> o40, o20;
    std::vector<std::complex<float>> x(8192), h(4096);
    double ph = 0, ph2 = 0, ph3 = 0;
    for (size_t i = 0; i < 40000000; i += x.size()) {
      for (size_t j = 0; j < x.size(); j++) {
        ph = std::remainder(ph + 2 * M_PI * 3.1e6 / fs, 2 * M_PI);
        ph2 = std::remainder(ph2 + 2 * M_PI * -10e6 / fs, 2 * M_PI);
        ph3 = std::remainder(ph3 + 2 * M_PI * 8.3e6 / fs + 0.01 * g(rng), 2 * M_PI);
        const bool on = std::fmod(static_cast<double>(i + j) / fs * 67.5e3, 1.0) < 0.3;
        x[j] = (on ? std::polar(0.05f, static_cast<float>(ph)) : std::complex<float>(0)) + std::polar(0.03f, static_cast<float>(ph2)) +
               std::polar(2.5f, static_cast<float>(ph3)) + std::complex<float>(0.05f * g(rng), 0.05f * g(rng));
      }
      for (size_t j = 0; j < h.size(); j++)
        h[j] = x[2 * j];
      f40.feed(x.data(), x.size(), static_cast<double>(i + x.size()) / fs, o40);
      f20.feed(h.data(), h.size(), static_cast<double>(i + x.size()) / fs, o20);
    }
    for (const auto *o : {&o40, &o20}) {
      int c = 0, clean = 0, wrong = 0;
      for (const auto &b : *o) {
        if (b.kind != 'C') {
          wrong += b.kind == 'A'; // (a carrier switched at a display's line rate is no analog video)
          continue;
        }
        if (std::abs(b.mhz - 5773.1) < 0.01 && std::abs(b.comb_khz - 67.5) < 1)
          c++;
        else if (std::abs(b.mhz - 5778.3) < 0.01 && b.comb_khz == 0)
          clean++;
        else
          wrong++;
      }
      CHECK(c >= 2 && clean >= 2 && wrong == 0); // (1 s: about three windows past the 3-of-4 rule)
      if (c < 2 || clean < 2 || wrong)
        std::printf("  (carriers at %s MS/s: %d right, %d clean, %d wrong)\n", o == &o40 ? "40" : "20", c, clean, wrong);
    }
  }
  // Wi-Fi frames (6 Mb/s, ~1.5 ms each) back to back for 10 ms of every 20: loud and switching like
  // an oven, but 20 MHz wide: no oven, no narrow bursts
  {
    std::vector<std::complex<float>> x;
    while (x.size() < 30000000) {
      const size_t n0 = x.size();
      while (x.size() - n0 < 400000) {
        const auto fr = ofdm_frame(0b1101, 1100, -10e6, false, 0, rng);
        for (const auto &v : fr)
          x.push_back(v * 8.9f + std::complex<float>(0.05f * g(rng), 0.05f * g(rng)));
        noise(x, 640); // 16 us
      }
      noise(x, 800000 - (x.size() - n0));
    }
    const auto got = run(2422e6, x);
    CHECK(got.empty());
    if (!got.empty())
      std::printf("  (Wi-Fi: %zu bursts, first '%c' %.1f MHz %.0f us)\n", got.size(), got[0].kind, got[0].mhz, got[0].dur_us);
  }
}

// Composite video (PAL 625/50 or NTSC 525/59.94), as a camera's output: a continuous line grid, the
// vertical interval (equalising, broad and equalising half-line pulses; the second field's starts
// mid-line, interlaced), the colour burst, a picture (a bright sky over textured ground, moving; with
// `bar` a white vertical bar 5 us wide, as a pole would make), video filtered to ~5 MHz, a 6.5 MHz sound
// subcarrier; in volts (sync -0.3, blanking 0, white 0.7). Optionally pre-emphasised (a one-pole shelf:
// `pre_lo` below `pre_fc`, `pre_hi` well above). FM as a transmitter sends it: `dev_pp` Hz from sync tip
// to white, sync at the low end (sgn 1) or the high end (-1), the long-term mean frequency at `off_hz`
// from the centre, amplitude `amp`; complex noise at `cnr_db` in 20 MHz (relative to amplitude 1).
struct FmVideo {
  bool ntsc;
  double fs, off_hz, dev_pp;
  float sgn;
  float sigma;
  bool bar = false;
  double pre_lo = 1, pre_hi = 1, pre_fc = 1e6, lp = 0;
  float amp = 1;
  std::vector<float> noise; // (Gaussian, drawn once: the samples are many)
  std::complex<double> snd{1, 0}, step; // the sound subcarrier's phasor
  double L, mean = 0, ph = 0;
  uint64_t i = 0;
  std::vector<float> box; // the video filter's last samples
  size_t bi = 0;
  float bsum = 0;
  FmVideo(bool ntsc_, double fs_, double off, double dev, float s, double cnr_db, bool bar_ = false)
      : ntsc(ntsc_), fs(fs_), off_hz(off), dev_pp(dev), sgn(s), sigma(static_cast<float>(std::sqrt(std::pow(10, -cnr_db / 10) * fs_ / 40e6))),
        bar(bar_), step(std::polar(1.0, 2 * M_PI * 6.5e6 / fs_)), L(ntsc_ ? 1 / 15734.264 : 64e-6), box(static_cast<size_t>(std::lround(fs_ / 5e6)), 0.f) {
    std::mt19937 rng(11);
    std::normal_distribution<float> g(0, 1);
    noise.resize(1 << 20);
    for (auto &v : noise)
      v = sigma * g(rng);
    for (int k = 0; k < (ntsc ? 525 : 625) * 64; k++) // (its mean over a frame: the transmitter's PLL holds that)
      mean += level(k * L / 64);
    mean /= (ntsc ? 525 : 625) * 64;
  }
  double level(double t) const {
    const int lines = ntsc ? 525 : 625, vbi = ntsc ? 18 : 15, first = ntsc ? 21 : 23;
    const double h = L / 2, eq = ntsc ? 2.3e-6 : 2.35e-6;
    const auto hh = static_cast<long>(std::floor(t / h));
    const double th = t - static_cast<double>(hh) * h;
    const long k = hh % (2 * lines), f2 = k >= lines, fk = k - f2 * lines; // the field's own half-line
    if (fk < vbi / 3 || (fk >= 2 * vbi / 3 && fk < vbi))
      return th < eq ? -0.3 : 0;
    if (fk < 2 * vbi / 3)
      return th < h - 4.7e-6 ? -0.3 : 0; // broad pulses, serrated
    const auto ln = static_cast<long>(std::floor(t / L));
    const double tau = t - static_cast<double>(ln) * L;
    const long fl = (ln % lines) - (f2 ? lines / 2 : 0); // the field's own line
    const double a0 = ntsc ? 9.4e-6 : 10.5e-6, a1 = L - (ntsc ? 1.5e-6 : 1.65e-6);
    if (tau < 4.7e-6)
      return -0.3;
    if (tau < a0) // the back porch, with the burst
      return tau > 5.6e-6 && tau < 7.9e-6 ? 0.15 * std::sin(2 * M_PI * (ntsc ? 3.579545e6 : 4.43361875e6) * t) : 0;
    if (tau >= a1 || fl < first || fl >= lines / 2 - 2)
      return 0;
    const double y = static_cast<double>(fl - first) / (lines / 2 - 2 - first), x = (tau - a0) / (a1 - a0);
    const double frame = std::floor(t / (lines * L));
    double lum = y < 0.45 ? 0.95 - 0.4 * y : 0.3 + 0.25 * std::sin(40 * x + 9 * y + 0.3 * frame) * std::sin(23 * y);
    if (bar && tau >= a0 + 0.45 * (a1 - a0) && tau < a0 + 0.45 * (a1 - a0) + 5e-6)
      lum = 1;
    const double black = ntsc ? 0.054 : 0;
    return black + (0.7 - black) * std::clamp(lum, 0.0, 1.0);
  }
  void fill(std::complex<float> *x, size_t n) {
    const double a = 1 - std::exp(-2 * M_PI * pre_fc / fs);
    for (size_t j = 0; j < n; j++, i++) {
      const double t = static_cast<double>(i) / fs;
      const auto lv = static_cast<float>(level(t));
      bsum += lv - box[bi];
      box[bi] = lv;
      bi = (bi + 1) % box.size();
      snd *= step;
      const double v0 = bsum / static_cast<double>(box.size());
      lp += a * (v0 - lp);
      const double v = pre_lo * (lp - mean) + pre_hi * (v0 - lp) + 0.07 * snd.imag();
      ph = std::remainder(ph + 2 * M_PI * (off_hz + sgn * dev_pp * v) / fs, 2 * M_PI);
      const size_t k = (2 * i * 7919) & (noise.size() - 1); // (a stride through the table, not its period)
      x[j] = std::polar(amp, static_cast<float>(ph)) + std::complex<float>(noise[k], noise[(k + 1) & (noise.size() - 1)]);
    }
  }
};

// Wi-Fi traffic on one channel (6 Mb/s frames of 44-160 us, 20-60 us apart: ~70% of the time on the
// air), at amplitude `amp` while on, added in place (24 frames made once, sent in a random order)
struct WifiTraffic {
  double off_hz;
  float amp;
  std::mt19937 rng{21};
  std::vector<std::vector<std::complex<float>>> pool;
  const std::vector<std::complex<float>> *cur = nullptr;
  size_t at = 0, len = 0;
  void add(std::complex<float> *x, size_t n) {
    if (pool.empty())
      for (int k = 0; k < 24; k++) {
        auto fr = ofdm_frame(0b1101, 100, off_hz, false, 6 + static_cast<int>(rng() % 30), rng);
        double p = 0;
        for (const auto &v : fr)
          p += std::norm(v);
        for (auto &v : fr)
          v *= static_cast<float>(amp / std::sqrt(p / static_cast<double>(fr.size())));
        pool.push_back(std::move(fr));
      }
    for (size_t j = 0; j < n; j++, at++) {
      if (at >= len) {
        cur = &pool[rng() % pool.size()];
        len = cur->size() + 800 + rng() % 1600;
        at = 0;
      }
      if (at < cur->size())
        x[j] += (*cur)[at];
    }
  }
};

// Analog video, FM, through the finder (and with wifi_too the Wi-Fi decoder) for `secs`: 0.25 s holds
// the warm-up's look, then one window's. `fill` makes the samples.
struct VideoRun {
  std::vector<sig::Burst> out;
  size_t frames = 0;
};
static VideoRun video_run(double fs, double centre, double secs, const std::function<void(std::complex<float> *, size_t)> &fill,
                          bool wifi_too = false) {
  VideoRun r;
  sig::Finder f;
  f.reset(fs, centre);
  wifi::Decoder dec;
  dec.reset(fs, centre);
  std::vector<std::complex<float>> x(8192);
  std::vector<wifi::Frame> frames;
  for (uint64_t done = 0; done < static_cast<uint64_t>(secs * fs); done += x.size()) {
    fill(x.data(), x.size());
    f.feed(x.data(), x.size(), static_cast<double>(done + x.size()) / fs, r.out);
    if (wifi_too)
      dec.feed(x.data(), x.size(), static_cast<double>(done + x.size()) / fs, frames);
  }
  r.frames = frames.size();
  return r;
}

// Analog video, FM: found at every look with its line rate, its frequency within 1.5 MHz and its
// deviation within 15%; nothing else reported in it (its carrier rests at the sync and blanking levels,
// its sound subcarrier makes lines: no narrow bursts or steady carriers of their own), and no Wi-Fi
// frames in it. PAL and NTSC, either sync polarity, at 40 and 20 MS/s; with a white bar in the picture
// (a chain of pulses at the other end: the deviation shows the right end was taken); over the adapter's
// DC; beside busy Wi-Fi as strong and 6 dB stronger on the next channel (at 5.8 GHz they share UNII-3);
// two transmitters 20 MHz apart; pre-emphasised (found; its deviation reads the low frequencies'); its
// power drooped through sync (an AC-coupled transmitter).
// Not video: a carrier keyed on and off at 15.625 kHz with sync's duty over a weaker steady one (its
// demodulated frequency looks like sync on a black picture: its power does not), nor noise.
static void test_video() {
  struct Want {
    double mhz, line, dev; // dev 0: not checked
  };
  // (frames: the Wi-Fi frames decoded at least, or -1: no frames)
  const auto check = [](const char *what, const VideoRun &r, const std::vector<Want> &want, size_t looks, long frames = -1) {
    std::vector<size_t> ok(want.size());
    size_t other = 0;
    for (const auto &b : r.out) {
      bool hit = false;
      for (size_t i = 0; i < want.size() && !hit; i++)
        if (b.kind == 'A' && std::abs(b.line_khz - want[i].line) < 0.02 && std::abs(b.mhz - want[i].mhz) < 1.5 &&
            (want[i].dev == 0 || std::abs(b.bw_mhz - want[i].dev) < 0.15 * want[i].dev)) {
          ok[i]++;
          hit = true;
        }
      other += !hit;
    }
    const bool good = std::all_of(ok.begin(), ok.end(), [&](size_t k) { return k == looks; }) && other == 0 &&
                      (frames < 0 ? r.frames == 0 : r.frames >= static_cast<size_t>(frames));
    CHECK(good);
    if (!good || std::getenv("TEST_VERBOSE")) {
      std::printf("  (video %s: %zu marks, %zu other, %zu Wi-Fi frames)\n", what, r.out.size(), other, r.frames);
      for (const auto &b : r.out)
        std::printf("    %c %.2f MHz bw %.2f line %.3f kHz t %.4f\n", b.kind, b.mhz, b.bw_mhz, b.line_khz, b.t);
    }
  };
  const double PAL = 15.625, NTSC = 15.734;
  struct Case {
    const char *what;
    bool ntsc;
    double fs, off, dev;
    float sgn;
    double cnr;
    bool bar;
    float dc;
    bool wifi; // (the Wi-Fi decoder too: it finds no frames in it)
  };
  for (const Case c : {Case{"PAL 40", false, 40e6, 6e6, 8e6, 1, 15, false, 0, true}, Case{"NTSC 40", true, 40e6, -2e6, 6e6, -1, 12, false, 0, false},
                       Case{"NTSC 20", true, 20e6, 1e6, 8e6, 1, 15, false, 0, true}, Case{"PAL 20", false, 20e6, 0, 10e6, -1, 12, false, 0, false},
                       Case{"PAL 40 sync high, a white bar", false, 40e6, 3e6, 8e6, -1, 15, true, 0, false},
                       Case{"PAL 40 sync low, a white bar", false, 40e6, 3e6, 8e6, 1, 15, true, 0, false},
                       Case{"NTSC 40 over DC 0.6", true, 40e6, 2e6, 8e6, 1, 15, false, 0.6f, false},
                       Case{"NTSC 40 over DC 1.0", true, 40e6, 2e6, 8e6, 1, 15, false, 1.0f, false}}) {
    FmVideo gen(c.ntsc, c.fs, c.off, c.dev, c.sgn, c.cnr, c.bar);
    const auto r = video_run(c.fs, 5800e6, 0.25, [&](std::complex<float> *x, size_t n) {
      gen.fill(x, n);
      for (size_t j = 0; j < n; j++)
        x[j] += c.dc;
    }, c.wifi);
    check(c.what, r, {{5800 + c.off / 1e6, c.ntsc ? NTSC : PAL, c.dev / 1e6}}, 2);
  }
  { // pre-emphasised: -11 dB under 0.3 MHz, +3 dB well over it (a one-pole shelf, as CCIR 405's)
    FmVideo gen(true, 40e6, 4e6, 8e6, 1, 15);
    gen.pre_lo = 0.28;
    gen.pre_hi = 1.41;
    gen.pre_fc = 0.3e6;
    check("NTSC 40 pre-emphasised", video_run(40e6, 5800e6, 0.25, [&](std::complex<float> *x, size_t n) { gen.fill(x, n); }),
          {{5804, NTSC, 0}}, 2);
  }
  // beside Wi-Fi: tuned to 5795 MHz (channels 157 + 161), PAL on R5 (5806 MHz), busy Wi-Fi on channel
  // 157 (5785 MHz) as strong, and 6 dB stronger (then its frames are decoded too; as strong, the video's
  // sidebands at the channel's edge cost the Wi-Fi decoder most of them)
  for (const float w : {1.f, 2.f}) {
    FmVideo gen(false, 40e6, 11e6, 8e6, 1, 15);
    WifiTraffic wifi{-10e6, w};
    check(w > 1 ? "beside Wi-Fi 6 dB stronger" : "beside Wi-Fi as strong", video_run(40e6, 5795e6, 0.25, [&](std::complex<float> *x, size_t n) {
            gen.fill(x, n);
            wifi.add(x, n);
          }, true),
          {{5806, PAL, 8}}, 2, w > 1 ? 300 : 0);
  }
  { // two transmitters: PAL at 5810 MHz, NTSC 6 dB weaker at 5790 (tuned to 5800)
    FmVideo a(false, 40e6, 10e6, 8e6, 1, 15), b(true, 40e6, -10e6, 8e6, -1, 200);
    b.amp = 0.5f;
    std::vector<std::complex<float>> t(8192);
    check("two transmitters", video_run(40e6, 5800e6, 0.25, [&](std::complex<float> *x, size_t n) {
            a.fill(x, n);
            b.fill(t.data(), n);
            for (size_t j = 0; j < n; j++)
              x[j] += t[j];
          }),
          {{5810, PAL, 8}, {5790, NTSC, 8}}, 2);
  }
  { // sync at 0.42 of the power (amplitude 0.65), as a transmitter whose TX baseband is AC-coupled
    // shows it with its sync tip on the carrier (wifi-sdr's wsdr_vtx, measured: 0.34-0.49)
    FmVideo gen(true, 40e6, 1e6, 2e6, 1, 25);
    uint64_t i = 0;
    check("NTSC 40, sync drooped", video_run(40e6, 5800e6, 0.25, [&](std::complex<float> *x, size_t n) {
            gen.fill(x, n);
            for (size_t j = 0; j < n; j++, i++)
              if (gen.level(static_cast<double>(i) / 40e6) < -0.2)
                x[j] *= 0.65f;
          }),
          {{5801, NTSC, 2}}, 2);
  }
  // not video: a carrier keyed at 15.625 kHz, on 4.7 us of each 64 (sync's duty), over a weaker steady
  // one; then noise alone
  {
    std::mt19937 rng(3);
    std::normal_distribution<float> g(0, 1);
    double ph = 0, ph2 = 0;
    uint64_t i = 0;
    check("keyed carrier", video_run(40e6, 5800e6, 0.25, [&](std::complex<float> *x, size_t n) {
            for (size_t j = 0; j < n; j++, i++) {
              ph = std::remainder(ph + 2 * M_PI * 5e6 / 40e6, 2 * M_PI);
              ph2 = std::remainder(ph2 + 2 * M_PI * 1e6 / 40e6, 2 * M_PI);
              const bool on = std::fmod(static_cast<double>(i) / 40e6, 64e-6) < 4.7e-6;
              x[j] = (on ? std::polar(1.f, static_cast<float>(ph)) : std::complex<float>(0)) + std::polar(0.3f, static_cast<float>(ph2)) +
                     std::complex<float>(0.02f * g(rng), 0.02f * g(rng));
            }
          }),
          {}, 0);
    check("noise", video_run(40e6, 5800e6, 0.25, [&](std::complex<float> *x, size_t n) {
            for (size_t j = 0; j < n; j++)
              x[j] = {0.05f * g(rng), 0.05f * g(rng)};
          }),
          {}, 0);
  }
}

// Analog video followed over time (20 MS/s, tuned to 5800 MHz): noise for 0.25 s; then PAL on 5801
// MHz (sync high, a white bar in the picture) for 1.2 s; then gone, and narrow bursts (366 us every 5 ms)
// at 5801 MHz, inside its band, for 2.3 s. It is found soon after it comes on (its first parts, narrow
// bursts close together, bring a look forward), with few narrow marks before; every look takes the
// right end (the deviation shows it) and the averaged frequency settles (within 1 MHz; each mark within
// 2.5 MHz: a look on the vertical interval reads ~2 MHz off); its band is held 2 s after the last look
// found it (no narrow marks), then let go (the bursts are marked).
static void test_video_follow() {
  const double fs = 20e6;
  sig::Finder f;
  f.reset(fs, 5800e6);
  FmVideo gen(false, fs, 1e6, 8e6, -1, 15, true);
  std::mt19937 rng(7);
  std::uniform_int_distribution<int> bit(0, 1);
  const std::vector<float> &nz = gen.noise; // (its noise table, at its CNR)
  std::vector<std::complex<float>> x(8192);
  std::vector<sig::Burst> out;
  double ph = 0;
  int b = 0;
  for (uint64_t i = 0; i < static_cast<uint64_t>(3.75 * fs); i += x.size()) {
    const double t0 = static_cast<double>(i) / fs;
    if (t0 >= 0.25 && t0 < 1.45) {
      gen.fill(x.data(), x.size());
    } else {
      for (size_t j = 0; j < x.size(); j++) {
        const uint64_t k = i + j;
        x[j] = {nz[(2 * k * 7919) & (nz.size() - 1)], nz[(2 * k * 7919 + 1) & (nz.size() - 1)]};
        if (t0 >= 1.45 && (k % 100000) < 7320) { // 366 us of every 5 ms, GFSK-like at +1 MHz
          if (k % 20 == 0)
            b = bit(rng);
          ph = std::remainder(ph + 2 * M_PI * (1e6 + (b ? 250e3 : -250e3)) / fs, 2 * M_PI);
          x[j] += std::polar(0.3f, static_cast<float>(ph));
        }
      }
    }
    f.feed(x.data(), x.size(), static_cast<double>(i + x.size()) / fs, out);
  }
  double first = 1e9;
  int marks = 0, right = 0, before = 0, held = 0, after = 0;
  double last_mhz = 0;
  for (const auto &m : out)
    if (m.kind == 'A') {
      first = std::min(first, m.t);
      marks++;
      right += std::abs(m.line_khz - 15.625) < 0.02 && std::abs(m.bw_mhz - 8) < 1.2 && std::abs(m.mhz - 5801) < 2.5;
      last_mhz = m.mhz;
    }
  for (const auto &m : out) {
    if (m.kind == 'A')
      continue;
    before += m.t < first;
    held += m.t > 1.5 && m.t < 3.3;
    after += m.t > 3.5;
  }
  const bool good = first < 0.32 && before <= 10 && marks >= 7 && right == marks && std::abs(last_mhz - 5801) < 1.0 && held == 0 && after >= 10;
  CHECK(good);
  if (!good || std::getenv("TEST_VERBOSE"))
  {
    std::printf("  (video followed: first at %.3f s, %d narrow before; %d marks, %d right, last %.2f MHz; %d narrow while held, %d after)\n",
                first, before, marks, right, last_mhz, held, after);
    for (const auto &m : out)
      if (m.kind == 'A')
        std::printf("    A %.2f MHz bw %.2f line %.3f kHz t %.4f us %.0f\n", m.mhz, m.bw_mhz, m.line_khz, m.t, m.dur_us);
  }
}

// A tap that is behind (a decoder slower than the stream): a stop is acted on within a few chunks'
// decoding, not after the backlog; its off status goes out about at once; the backlog is bounded.
static void test_tap_backlog() {
  struct Slow : TapDecoder {
    std::atomic<int> *fed;
    void feed(const std::complex<float> *, size_t, const std::complex<float> *, double) override {
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
      (*fed)++;
    }
    nlohmann::json stats() const override { return {{"state", "locked"}}; }
  };
  std::atomic<int> fed{0};
  TapKind k;
  k.name = "slow";
  k.rate_ok = [](double) { return true; };
  k.make = [&](double, double, const nlohmann::json &, const BinarySink &) -> std::unique_ptr<TapDecoder> {
    auto d = std::make_unique<Slow>();
    d->fed = &fed;
    return d;
  };
  std::mutex m;
  std::vector<nlohmann::json> ev;
  Tap t(k, 0, [](std::vector<uint8_t> &&) {}, [&](const nlohmann::json &e) {
    std::lock_guard<std::mutex> l(m);
    ev.push_back(e);
  });
  const Samples x = std::make_shared<const std::vector<std::complex<float>>>(64);
  wsdr::BankMeta meta;
  meta.fs = 40e6;
  meta.centre_hz = 5800e6;
  const uint32_t id = t.watch(5800e6);
  for (int i = 0; i < 600; i++) // ~1.2 s of decoding queued (the 512 cap drops the rest)
    t.push(x, meta);
  std::this_thread::sleep_for(std::chrono::milliseconds(60));
  t.stop(id);
  const auto t0 = std::chrono::steady_clock::now();
  bool off = false;
  while (!off && std::chrono::steady_clock::now() - t0 < std::chrono::seconds(2)) {
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
    std::lock_guard<std::mutex> l(m);
    off = !ev.empty() && ev.back()["on"] == false;
  }
  const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
  const int n = fed;
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  CHECK(off && ms < 150);     // (one take of kMaxTake chunks at most: ~64 ms here; the backlog was ~1 s)
  CHECK(fed == n && n < 120); // nothing decoded after the stop, and most of the backlog never was
  if (std::getenv("TEST_VERBOSE"))
    std::printf("  (tap backlog: off after %.0f ms, %d of 512 chunks decoded)\n", ms, n);
}

// The sample pool (samples.h): a buffer comes back to the pool when its last holder lets go, and the
// next get() reuses it (the same vector, so the same storage: checked while nothing else is freed);
// buffers beyond `keep` are freed; a buffer may outlive its pool.
static void test_sample_pool() {
  Samples kept;
  {
    SamplePool pool(1);
    auto a = pool.get(100);
    const void *pa = a->data();
    Samples s1 = a, s2 = a; // (the Wi-Fi finder and a tap)
    a.reset();
    s1.reset();
    auto other = pool.get(10); // still held: a new buffer
    CHECK(other->data() != pa);
    s2.reset(); // the last one: back to the pool (the only slot)
    auto b = pool.get(50); // (no larger than before: reused in place)
    CHECK(b->data() == pa && b->size() == 50);
    other.reset(); // back to the pool now that the slot is free
    auto c = pool.get(5), d = pool.get(5);
    CHECK(c->capacity() >= 10); // (other's, reused)
    const void *pc = c->data();
    c.reset();
    d.reset(); // keep 1: only c's is kept
    CHECK(pool.get(5)->data() == pc);
    kept = std::move(b);
  }
  CHECK(kept->size() == 50); // the pool is gone; its buffer is fine
  kept.reset();
}

// Taps (tap.h), with a kind of its own: nothing before watch(); path A's samples reach a decoder made
// with the signal's offset from the run's centre; a new run (gen) makes a new decoder, a new watch too;
// a gapped bank or a rate the kind does not take reads "span", a signal outside the span "outside";
// params are checked; watch(0) stops it (one status event, on false).
static void test_tap() {
  struct Made {
    double fs, shift;
    std::string mode;
  };
  std::mutex m;
  std::vector<Made> made;
  std::atomic<uint64_t> fed{0};
  std::atomic<int> first_i{0};
  std::atomic<const void *> seen{nullptr}, seen_b{nullptr}; // the samples the decoder was fed: the pushed ones, not a copy
  std::atomic<uint64_t> gone{0};                            // the samples it was told are lost
  struct Dec : TapDecoder {
    std::atomic<uint64_t> *fed;
    std::atomic<int> *first_i;
    std::atomic<const void *> *seen;
    std::atomic<const void *> *seen_b;
    std::atomic<uint64_t> *gone;
    BinarySink out;
    bool first = true;
    void lost(uint64_t n) override { *gone += n; }
    void feed(const std::complex<float> *x, size_t n, const std::complex<float> *b, double) override {
      *seen_b = b;
      *seen = x;
      if (first)
        *first_i = static_cast<int>(std::lround(x[0].real()));
      first = false;
      *fed += n;
      out(std::vector<uint8_t>(16, 0)); // a frame per feed: the Tap writes its view slot (6) and watch (8)
    }
    nlohmann::json stats() const override { return {{"state", "locked"}, {"own", 7}}; }
  };
  TapKind k;
  k.name = "test";
  k.rate_ok = [](double fs) { return std::abs(fs - 40e6) < 1; };
  k.margin_hz = 1e6;
  k.make = [&](double fs, double shift, const nlohmann::json &p, const BinarySink &out) -> std::unique_ptr<TapDecoder> {
    std::lock_guard<std::mutex> l(m);
    made.push_back({fs, shift, p.value("mode", "")});
    auto d = std::make_unique<Dec>();
    d->out = out;
    d->fed = &fed;
    d->first_i = &first_i;
    d->seen = &seen;
    d->seen_b = &seen_b;
    d->gone = &gone;
    return d;
  };
  k.check = [](const nlohmann::json &p) {
    if (p.contains("mode") && p["mode"] != "fm" && p["mode"] != "am")
      throw std::invalid_argument("mode must be fm or am");
  };
  std::vector<nlohmann::json> ev;
  std::atomic<uint32_t> frame_watch{0};
  std::atomic<int> frame_slot{-1};
  Tap t(k, 1, [&](std::vector<uint8_t> &&f) {
    frame_slot = f[6];
    frame_watch = get_le<uint32_t>(f.data(), 8);
  }, [&](const nlohmann::json &e) {
    std::lock_guard<std::mutex> l(m);
    ev.push_back(e);
  });
  const auto raw = tone_bank(1e6, 40e6, 1000, 0, false);
  std::vector<std::complex<float>> bank(8192);
  Spectrum::unpack(raw.data(), bank.size(), 0, false, bank.data());
  const Samples sbank = std::make_shared<const std::vector<std::complex<float>>>(bank);
  wsdr::BankMeta meta;
  meta.fs = 40e6;
  meta.centre_hz = 5800e6;
  meta.gen = 1;
  const auto wait = [&](const std::function<bool()> &f) {
    for (int i = 0; i < 300 && !f(); i++)
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    return f();
  };
  const auto n_made = [&] {
    std::lock_guard<std::mutex> l(m);
    return made.size();
  };
  const auto last_ev = [&] {
    std::lock_guard<std::mutex> l(m);
    return ev.empty() ? nlohmann::json() : ev.back();
  };
  t.push(sbank, meta); // off: nothing
  std::this_thread::sleep_for(std::chrono::milliseconds(50));
  CHECK(n_made() == 0 && fed == 0);
  bool threw = false;
  try {
    t.watch(5803e6, {{"mode", "usb"}});
  } catch (const std::invalid_argument &) {
    threw = true;
  }
  CHECK(threw && !t.on());
  const uint32_t id1 = t.watch(5803e6, {{"mode", "am"}});
  CHECK(t.on());
  for (int i = 0; i < 3; i++)
    t.push(sbank, meta);
  CHECK(wait([&] { return fed == 3 * 8192; }));
  CHECK(n_made() == 1 && std::abs(made[0].shift - 3e6) < 1 && made[0].fs == 40e6 && made[0].mode == "am");
  CHECK(first_i == 1000); // path A's first sample: the tone at phase 0
  CHECK(seen == sbank->data()); // (shared with the tap's thread: no copy)
  CHECK(frame_watch == id1 && frame_slot == 1); // (frames carry their watch and view)
  CHECK(wait([&] { return last_ev().value("state", "") == "locked"; }));
  const nlohmann::json e = last_ev();
  CHECK(e["kind"] == "test" && e["on"] == true && e["own"] == 7 && std::abs(e["freq"].get<double>() - 5803e6) < 1 &&
        e["params"]["mode"] == "am" && e["watch"] == id1);
  // a new watch while on: a new id, its status at once (not at the next half second), a new decoder
  const uint32_t id2 = t.watch(5804e6, {{"mode", "fm"}});
  CHECK(id2 == id1 + 1);
  CHECK(wait([&] { return last_ev().value("watch", 0u) == id2; }));
  t.push(sbank, meta);
  CHECK(wait([&] { return n_made() == 2; }));
  CHECK(std::abs(made[1].shift - 4e6) < 1 && made[1].mode == "fm");
  CHECK(wait([&] { return frame_watch == id2; }));
  // banks lost on the way are told; path B goes along, from a run that has it
  const Samples second = std::make_shared<const std::vector<std::complex<float>>>(bank);
  const uint64_t before = fed;
  meta.seq = 4; // (the last was 0)
  t.push(sbank, meta, second);
  CHECK(wait([&] { return fed > before; }) && gone == 3 * 8192 && seen_b == second->data());
  meta.gen = 2; // a retune: a new decoder
  t.push(sbank, meta);
  CHECK(wait([&] { return n_made() == 3; }));
  meta.centre_hz = 5824e6; // the signal (5804 MHz) 20 MHz below the centre: outside (20 MHz less the 1 MHz margin)
  meta.gen = 3;
  t.push(sbank, meta);
  CHECK(wait([&] { return last_ev().value("state", "") == "outside"; }));
  meta.gapped = true;
  t.push(sbank, meta);
  CHECK(wait([&] { return last_ev().value("state", "") == "span"; }));
  CHECK(n_made() == 4); // (the gapped bank never reached a decoder)
  CHECK(t.stop(id1) == id2 && t.on()); // a stop of a replaced watch: nothing (the current one goes on)
  const auto t_stop = std::chrono::steady_clock::now();
  CHECK(t.stop(id2) == id2); // a stop: the id of the watch it ends, which its off status carries
  CHECK(wait([&] { return last_ev().value("on", true) == false; }));
  CHECK(last_ev()["watch"] == id2);
  CHECK(std::chrono::steady_clock::now() - t_stop < std::chrono::milliseconds(60)); // (at once, not at the next tick)
  CHECK(t.status()["on"] == false && !t.status().contains("state"));
  CHECK(Tap(k, 0, [](std::vector<uint8_t> &&) {}, [](const nlohmann::json &) {}).status()["watch"] == 0); // (before any watch)
  const size_t evs = ev.size();
  std::this_thread::sleep_for(std::chrono::milliseconds(700));
  CHECK(ev.size() == evs); // off: no more status
  // a decoder that throws: the tap goes off with an error status; the thread (and the backend) go on
  TapKind bad = k;
  bad.name = "bad";
  bad.make = [](double, double, const nlohmann::json &, const BinarySink &) -> std::unique_ptr<TapDecoder> {
    throw std::runtime_error("no room");
  };
  std::vector<nlohmann::json> bev;
  Tap b(bad, 0, [](std::vector<uint8_t> &&) {}, [&](const nlohmann::json &e) {
    std::lock_guard<std::mutex> l(m);
    bev.push_back(e);
  });
  const auto bev_last = [&] {
    std::lock_guard<std::mutex> l(m);
    return bev.empty() ? nlohmann::json::object() : bev.back();
  };
  const uint32_t bid = b.watch(5803e6);
  meta.gapped = false;
  b.push(sbank, meta);
  CHECK(wait([&] { return bev_last().value("state", "") == "error"; }));
  CHECK(!b.on() && bev_last()["on"] == false && bev_last()["error"] == "no room" && bev_last()["watch"] == bid);
  b.push(sbank, meta); // off: ignored
  CHECK(b.stop(bid) == bid); // stopping the failed watch: its error is over (a reload must not show it)
  CHECK(wait([&] { return bev_last().value("state", "") != "error"; }));
  CHECK(bev_last()["on"] == false && bev_last()["watch"] == bid && b.status().value("state", "") != "error");
  // a watch started and stopped before the tap's thread looks: it still gets its (off) status
  const uint32_t quick = b.watch(5803e6);
  b.stop(quick);
  CHECK(quick == bid + 1);
  CHECK(wait([&] { return bev_last()["watch"] == quick && bev_last()["on"] == false; }));
}

// The field merge (src/kp/field_merge.h) on made-up fields: two adapters' rows averaged by 1 / (N/S)^2; the merged
// fields go out in time order, each once both have given theirs, also when one adapter's decoder runs more than a
// field behind; a field that comes after its moment went out is left out; one that stops giving fields is not waited
// for (at once when it says it has no field, or has gone; else after 0.1 s); a field of another size, or without
// capture times, is left out.
static void test_field_merge() {
  const int w = 4, h = 2;
  std::vector<uint8_t> a(w * h * 4, 100), b(w * h * 4, 200), small(2 * h * 4, 50);
  const auto frame = [&](const std::vector<uint8_t> &px, int width, double t) { return kp::Frame{px.data(), width, h, 0, h, kp::LineTimes{t, t + 0.015}}; };
  std::vector<std::pair<double, std::vector<uint8_t>>> got;
  kp::FieldMerge m(2, [&](const kp::Frame &f) { got.emplace_back(f.times.t_first, std::vector<uint8_t>(f.data, f.data + static_cast<size_t>(f.width) * f.height * 4)); });
  const float even[2] = {1, 1}, cleaner[2] = {1, 0.5f}, worse[2] = {1, 2};
  const auto row = [&](int r) { return got.back().second[r * w * 4]; };
  // The start: adapter 0's first field goes out alone (no other adapter known yet); adapter 1's of that moment is late
  m.field(0, frame(a, w, 0.98), even);
  CHECK(got.size() == 1);
  m.field(1, frame(b, w, 0.9801), even);
  CHECK(got.size() == 1);
  m.field(0, frame(a, w, 1.0), even);
  CHECK(got.size() == 1); // (waits for adapter 1's)
  m.field(1, frame(b, w, 1.0001), cleaner);
  CHECK(got.size() == 2 && row(0) == 150 && row(1) == 180); // (row 1: 1/0.25 against 1: 4:1 for adapter 1)
  m.field(0, frame(a, w, 1.02), cleaner);
  m.field(1, frame(b, w, 1.0201), worse); // row 1: 1/0.25 against 1/4: 16:1 for adapter 0
  CHECK(got.size() == 3 && row(0) == 150 && row(1) == 106); // (100 * 16/17 + 200 / 17 = 105.9)
  // Adapter 1 a field and more behind: still merged, in order
  for (double t : {1.04, 1.06, 1.08})
    m.field(0, frame(a, w, t), even);
  CHECK(got.size() == 3);
  for (double t : {1.0401, 1.0601})
    m.field(1, frame(b, w, t), even);
  CHECK(got.size() == 5 && got[3].first == 1.04 && got[4].first == 1.06 && row(0) == 150);
  m.field(1, frame(b, w, 1.0801), even);
  CHECK(got.size() == 6 && row(0) == 150);
  // Adapter 1's decoder loses the signal and says so: adapter 0's field goes out alone at once
  m.field(0, frame(a, w, 1.10), even);
  CHECK(got.size() == 6);
  m.none(1, 1.1001);
  CHECK(got.size() == 7 && row(0) == 100);
  // It goes: not waited for
  m.leave(1);
  m.field(0, frame(a, w, 1.12), even);
  CHECK(got.size() == 8 && row(0) == 100);
  // ... and back: waited for again; one that stops without a word, once its last field is 0.1 s old
  m.field(1, frame(b, w, 1.1401), even);
  for (int k = 0; k < 7; k++)
    m.field(0, frame(a, w, 1.14 + 0.02 * k), even);
  CHECK(got.size() == 15 && got[8].second[0] == 150 && row(0) == 100); // (1.14 merged; 1.16 to 1.26 once it is 0.1 s quiet)
  const size_t n = got.size();
  m.field(0, frame(a, w, 1.30), even);
  m.field(1, frame(small, 2, 1.3001), even); // (back, another size: left out of 1.30's, which adapter 0's set)
  m.field(0, frame(a, w, 1.32), even);
  CHECK(got.size() == n + 1 && row(0) == 100);
  for (size_t i = 1; i < got.size(); i++)
    CHECK(got[i].first > got[i - 1].first);
  m.field(0, frame(a, w, 0), even); // no capture times: not merged
  CHECK(got.size() == n + 1);
  CHECK(m.shares().size() == 2);
  // Each merged row's noise (rows()): two alike, half each one's; a decoder weighed down (weight: a grey one) keeps its
  // own q where the other's row is not known, and a row known by neither is not known
  kp::FieldMerge r(2, [](const kp::Frame &) {});
  r.field(0, frame(a, w, 1.98), even); // (the first goes out alone: then both are known)
  r.field(1, frame(b, w, 1.9801), even);
  const float none[2] = {kp::LineQuality::kNone, kp::LineQuality::kNone}, one[2] = {0.04f, kp::LineQuality::kNone};
  r.field(0, frame(a, w, 2.0), cleaner);
  r.field(1, frame(b, w, 2.0001), cleaner);
  CHECK(std::abs(r.rows()[0] - 0.5f) < 1e-4f && std::abs(r.rows()[1] - 0.25f) < 1e-4f);
  r.field(0, frame(a, w, 2.02), one, 0.01f);
  r.field(1, frame(b, w, 2.0201), none);
  CHECK(std::abs(r.rows()[0] - 0.04f) < 1e-3f && r.rows()[1] == kp::LineQuality::kNone);
}

// The field merge in strips (FieldMerge::strip): two adapters' strips, cut at their own lines and come in turn, give
// the same picture and rows' noise as their whole fields merged; merged rows go out as soon as both have given them,
// in order down the picture; an adapter more than kStripLag behind is not waited for (its rows of that moment left
// out), and is again once it has caught up; one that has no field (none()), even with later times than the others'
// rows, or whose picture is of another size, is not waited for; a lagging adapter's field older than a moment part
// gone out is left out.
static void test_field_merge_strips() {
  const int w = 2, h = 8;
  const double line = 1e-3, period = h * line; // (made up: a row every ms, the fields one after the other)
  const auto pixels = [&](int s, int k) { // (adapter s's field of moment k: its rows differ by row and adapter)
    std::vector<uint8_t> px(w * h * 4);
    for (int r = 0; r < h; r++)
      std::fill_n(px.begin() + r * w * 4, w * 4, static_cast<uint8_t>(40 + 20 * s + 7 * r + 3 * k));
    return px;
  };
  const auto noise = [&](int s, int k) {
    std::vector<float> q(h);
    for (int r = 0; r < h; r++)
      q[r] = 0.05f + 0.03f * static_cast<float>((r + s * 3 + k) % 5);
    return q;
  };
  const auto strip = [&](const std::vector<uint8_t> &px, double t, int y0, int y1, int height = 8) { // (8: h)
    return kp::Frame{px.data(), w, height, y0, y1, kp::LineTimes{t + line * y0, t + line * (y1 - 1)}};
  };
  std::vector<uint8_t> pic(w * h * 4, 0); // (the picture as the sink's frames leave it)
  std::vector<std::pair<int, int>> parts;
  kp::FieldMerge m(2, [&](const kp::Frame &f) {
    f.copy_rows(pic.data(), f.y0, f.y1);
    parts.emplace_back(f.y0, f.y1);
  });
  const auto feed = [&](int k, double t) { // (adapter 0 cuts at 3 and 6, adapter 1 at 5; in turn)
    const auto a = pixels(0, k), b = pixels(1, k);
    m.strip(0, strip(a, t, 0, 3), noise(0, k));
    m.strip(1, strip(b, t + 1e-5, 0, 5), noise(1, k));
    m.strip(0, strip(a, t, 3, 6), noise(0, k));
    m.strip(1, strip(b, t + 1e-5, 5, 8), noise(1, k));
    m.strip(0, strip(a, t, 6, 8), noise(0, k));
  };
  m.none(1, 1.0 + 0.05); // (adapter 1 searching before any strip: its time now is not a row; adapter 0 not lagging)
  feed(0, 1.0); // (the start: adapter 1 not known yet when adapter 0's first rows go out)
  CHECK(parts.front() == std::make_pair(0, 3));
  for (int k = 1; k < 4; k++) {
    const double t = 1.0 + period * k;
    parts.clear();
    feed(k, t);
    CHECK((parts == std::vector<std::pair<int, int>>{{0, 3}, {3, 5}, {5, 6}, {6, 8}}));
    // ... the same as the whole fields merged
    std::vector<uint8_t> want;
    kp::FieldMerge ref(2, [&](const kp::Frame &f) { want.assign(f.data, f.data + w * h * 4); });
    const auto a = pixels(0, k), b = pixels(1, k);
    for (double u : {t - period, t}) { // (the first: both adapters known from then on)
      ref.field(0, kp::Frame{a.data(), w, h, 0, h, kp::LineTimes{u, u + line * (h - 1)}}, noise(0, k));
      ref.field(1, kp::Frame{b.data(), w, h, 0, h, kp::LineTimes{u + 1e-5, u + 1e-5 + line * (h - 1)}}, noise(1, k));
    }
    CHECK(pic == want);
    for (int r = 0; r < h; r++)
      CHECK(std::abs(m.rows()[r] - ref.rows()[r]) < 1e-6f);
  }
  CHECK(std::abs(m.shares()[0] + m.shares()[1] - 1) < 1e-4f && m.shares()[0] > 0.1f && m.shares()[1] > 0.1f);
  // Adapter 1 stalls after its first strip of moment 4: waited for until adapter 0 is kStripLag past its newest row
  double t = 1.0 + period * 4;
  auto a = pixels(0, 4), b = pixels(1, 4);
  m.strip(1, strip(b, t + 1e-5, 0, 1), noise(1, 4));
  m.strip(0, strip(a, t, 0, 1), noise(0, 4));
  m.strip(0, strip(a, t, 1, 3), noise(0, 4)); // (row 2 at t + 2 ms: adapter 1 2 ms behind)
  CHECK(parts.back() == std::make_pair(0, 1));
  m.strip(0, strip(a, t, 3, 8), noise(0, 4)); // (row 7 at t + 7 ms: 7 ms behind, not waited for)
  CHECK(parts.back() == std::make_pair(1, 8) && pic[7 * w * 4] == a[7 * w * 4]);
  m.strip(1, strip(b, t + 1e-5, 1, 8), noise(1, 4)); // (its rows of a moment gone out: left out)
  CHECK(parts.back() == std::make_pair(1, 8));
  // ... caught up: waited for again
  t += period, a = pixels(0, 5), b = pixels(1, 5);
  m.strip(1, strip(b, t + 1e-5, 0, 4), noise(1, 5));
  CHECK(parts.back() == std::make_pair(1, 8));
  m.strip(0, strip(a, t, 0, 4), noise(0, 5));
  CHECK(parts.back() == std::make_pair(0, 4) && pic[0] != a[0] && pic[0] != b[0]);
  // Adapter 1 has no field after all (its decoder lost the signal, or it went to ExpressLRS): not waited for, and
  // its none()'s later times do not make adapter 0 lag (a decoder a few ms late is still waited for)
  m.none(1, t + 0.05);
  m.strip(0, strip(a, t, 4, 8), noise(0, 5));
  CHECK(parts.back() == std::make_pair(4, 8) && pic[5 * w * 4] == a[5 * w * 4]);
  t += period, a = pixels(0, 6);
  m.strip(0, strip(a, t, 0, 3), noise(0, 6));
  m.none(1, t + 0.1);
  CHECK(parts.back() == std::make_pair(0, 3));
  m.strip(0, strip(a, t, 3, 8), noise(0, 6));
  CHECK(parts.back() == std::make_pair(3, 8));
  // A picture of another size (another standard): not waited for
  t += period, a = pixels(0, 7);
  m.strip(0, strip(a, t, 0, 3), noise(0, 7));
  m.strip(1, strip(pixels(1, 7), t + 1e-5, 0, 2, h - 2), noise(1, 7));
  m.strip(0, strip(a, t, 3, 8), noise(0, 7));
  CHECK(parts.back() == std::make_pair(3, 8));
  // A field of adapter 1's (far behind) of a moment adapter 0 skipped, older than the one with rows out: left out,
  // not put before it
  t += 2 * period, a = pixels(0, 8);
  m.strip(0, strip(a, t, 0, 2), noise(0, 8));
  CHECK(parts.back() == std::make_pair(0, 2));
  m.strip(1, strip(pixels(1, 7), t - period, 0, 8), noise(1, 7));
  CHECK(parts.back() == std::make_pair(0, 2));
  m.strip(0, strip(a, t, 2, 8), noise(0, 8));
  CHECK(parts.back() == std::make_pair(2, 8));
  for (size_t i = 1; i < parts.size(); i++)
    CHECK(parts[i].first == parts[i - 1].second % h);
}

// The line quality (src/kp/line_quality.h): a constant-envelope carrier with noise at N/S 0.1 reads 0.1, and a
// burst of noise 2 ms long reads high on the rows drawn from it alone (rows placed by the field's LineTimes); after
// a hole, the lines before it are still known and those over it are not.
static void test_line_quality() {
  const double fs = 40e6;
  kp::LineQuality q(fs);
  std::mt19937 rng(3);
  std::normal_distribution<float> g(0, std::sqrt(0.1f / 2));
  std::vector<std::complex<float>> x(8192);
  const double t0 = 100;
  double t = t0, ph = 0;
  const double burst = t0 + 0.01; // (2 ms of it, noise 10 times stronger)
  for (int k = 0; k < 100; k++) {
    for (size_t i = 0; i < x.size(); i++) {
      const double ti = t + static_cast<double>(i) / fs;
      const float n = ti >= burst && ti < burst + 2e-3 ? 3.2f : 1.f;
      x[i] = std::polar(1.f, static_cast<float>(ph)) + n * std::complex<float>(g(rng), g(rng)) + std::complex<float>(0.3f, -0.2f); // (and a DC)
      ph += 0.7;
    }
    t += 8192 / fs;
    q.feed(x.data(), x.size(), t);
  }
  const float r = q.at(t - 0.005, t);
  CHECK(r > 0.08f && r < 0.12f && q.at(burst + 0.5e-3, burst + 1.5e-3) > 0.5f);
  { // at 20 MS/s a clean carrier reads kCut (its envelope ripples there), a noisy one what it is
    std::mt19937 rc(5);
    std::vector<std::complex<float>> xc(8192);
    for (const double f : {20e6})
      for (const float nl : {0.01f, 0.1f}) {
        kp::LineQuality c(f);
        std::normal_distribution<float> gn(0, std::sqrt(nl / 2));
        double tc = t0, pc = 0;
        for (int k = 0; k < 20; k++) {
          for (auto &v : xc)
            v = std::polar(1.f, static_cast<float>(pc += 0.7)) + std::complex<float>(gn(rc), gn(rc));
          c.feed(xc.data(), xc.size(), tc += 8192 / f);
        }
        const float v = c.at(tc - 0.002, tc), want = std::max(nl, kp::LineQuality::kCut);
        CHECK(v > 0.8f * want && v < 1.2f * want);
      }
  }
  CHECK(q.at(t + 1, t + 2) == kp::LineQuality::kNone);
  // A field drawn from t0 + 2 ms to t0 + 20 ms, 576 rows: the burst's rows are those drawn 8 ms in, plus the delay
  std::vector<uint8_t> px(720 * 576 * 4);
  std::vector<float> rows(576, -1);
  const double f0 = t0 + 0.002, f1 = t0 + 0.020, per = (f1 - f0) / 575;
  q.rows(kp::Frame{px.data(), 720, 576, 0, 576, kp::LineTimes{f0, f1}}, rows);
  int high = 0, wrong = 0;
  for (int k = 0; k < 576; k++) {
    const double tk = f0 + k * per - kp::LineQuality::kLag; // (its line's samples end here)
    const bool in = tk > burst + kp::LineQuality::kLine && tk < burst + 2e-3, out = tk < burst - 1e-4 || tk > burst + 2e-3 + kp::LineQuality::kLine + 1e-4;
    high += in && rows[k] > 0.5f;
    wrong += (in && rows[k] <= 0.5f) || (out && (rows[k] < 0.08f || rows[k] > 0.12f));
  }
  CHECK(high > 50 && wrong == 0);
  // A bank stamped 20 us early (the stamps jitter): the history stays
  const float r1 = q.at(t - 0.006, t - 0.005);
  t += 8192 / fs - 20e-6;
  q.feed(x.data(), x.size(), t);
  CHECK(r1 > 0.08f && r1 < 0.12f && q.at(t - 0.006 - 8192 / fs + 20e-6, t - 0.005 - 8192 / fs + 20e-6) == r1);
  // A hole of 4 banks
  q.lost();
  for (auto &v : x)
    v = std::polar(1.f, static_cast<float>(ph += 0.7)) + std::complex<float>(g(rng), g(rng));
  const double before = t;
  t += 5 * 8192 / fs;
  q.feed(x.data(), x.size(), t);
  CHECK(std::fabs(q.at(before - 0.005, before) - r) < 1e-4f); // (before it: still known)
  CHECK(q.at(before + 1e-4, before + 1e-4 + kp::LineQuality::kLine) == kp::LineQuality::kNone); // (over it: not)
  if (std::getenv("TEST_VERBOSE") || wrong)
    std::printf("  (line quality: N/S %.3f for 0.1, %d rows high over the burst, %d wrong)\n", r, high, wrong);
}

// Two adapters on one transmitter, each with its own noise, merged (video tap params "merge", "lead"): the lead
// sends the merged picture and the other nothing; its noise is well under one adapter's alone, and each says its
// share. A much weaker second adapter gets a small share and does not make the picture worse.
static void test_video_merge() {
  // A picture's noise: the steps from the field of the same parity before, over the still picture, as a sigma
  const auto noise = [](const std::vector<std::vector<uint8_t>> &fr) {
    double s = 0, n = 0;
    std::vector<DecodedVideo> v(fr.size());
    for (size_t i = 0; i < fr.size(); i++)
      if (!decode_video(fr[i].data(), fr[i].size(), v[i]))
        return -1.0;
    for (size_t i = 6; i < v.size(); i++)
      for (int r = 20; r < v[i].height - 20; r++)
        for (int x = 100; x < 620; x++) {
          s += std::abs(int(v[i].y[r * v[i].width + x]) - int(v[i - 2].y[r * v[i].width + x]));
          n++;
        }
    return n ? s / n * 1.2533 / std::sqrt(2.0) : -1.0;
  };
  for (const double weak_db : {0.0, 12.0}) {
    FmVideo gen(false, 40e6, 4e6, 8e6, 1, 80);
    std::vector<std::vector<uint8_t>> one, lead, other, clean;
    const std::string key = "test " + std::to_string(weak_db);
    auto d0 = video_tap().make(40e6, 4e6, nlohmann::json::object(), [&](std::vector<uint8_t> &&f) { clean.push_back(std::move(f)); });
    auto d1 = video_tap().make(40e6, 4e6, nlohmann::json::object(), [&](std::vector<uint8_t> &&f) { one.push_back(std::move(f)); });
    auto dl = video_tap().make(40e6, 4e6, {{"merge", key}, {"lead", true}}, [&](std::vector<uint8_t> &&f) { lead.push_back(std::move(f)); });
    auto d2 = video_tap().make(40e6, 4e6, {{"merge", key}}, [&](std::vector<uint8_t> &&f) { other.push_back(std::move(f)); });
    std::mt19937 rng(5);
    const float sa = 1000.f * std::sqrt(std::pow(10.f, -10.f / 10) / 2), sb = sa * std::pow(10.f, static_cast<float>(weak_db) / 20);
    std::normal_distribution<float> g(0, 1);
    std::vector<std::complex<float>> x(8192), a(8192), b(8192);
    double t = 1.8e9; // (capture times as the banks carry them: the system clock)
    nlohmann::json sl, s2;
    for (int k = 0; k < static_cast<int>(0.6 * 40e6 / 8192); k++) {
      gen.fill(x.data(), x.size());
      for (size_t i = 0; i < x.size(); i++) {
        a[i] = 1000.f * x[i] + sa * std::complex<float>(g(rng), g(rng));
        b[i] = 1000.f * x[i] + sb * std::complex<float>(g(rng), g(rng));
      }
      for (auto &v : x)
        v *= 1000.f;
      d0->feed(x.data(), x.size(), nullptr, t);
      d1->feed(a.data(), a.size(), nullptr, t);
      dl->feed(a.data(), a.size(), nullptr, t);
      d2->feed(b.data(), b.size(), nullptr, t);
      t += 8192 / 40e6;
    }
    sl = dl->stats();
    s2 = d2->stats();
    // (the test picture's own steps, the same in every decoder's: noise power above them)
    const double f = noise(clean), n1 = noise(one), nm = noise(lead), p1 = n1 * n1 - f * f, pm = nm * nm - f * f;
    CHECK(other.empty());
    CHECK(lead.size() + 2 >= one.size() && lead.size() <= one.size() + 2);
    const bool has = sl.contains("merge") && s2.contains("merge");
    CHECK(has);
    const double share_l = has ? sl["merge"]["share"].get<double>() : -1, share_2 = has ? s2["merge"]["share"].get<double>() : -1;
    if (weak_db == 0) {
      CHECK(f > 0 && pm > 0 && pm < 0.65 * p1); // (two alike: the noise's power halved)
      CHECK(share_l > 0.35 && share_l < 0.65 && share_2 > 0.35 && share_2 < 0.65 && sl["merge"]["of"] == 2);
    } else {
      CHECK(f > 0 && pm < 1.05 * p1);
      CHECK(share_2 >= 0 && share_2 < 0.2);
    }
    // each row's quality: the merged picture's, of two alike, about 3 dB over one adapter's (q: quarter dB)
    const auto qmed = [](const std::vector<std::vector<uint8_t>> &fr) {
      std::vector<int> v;
      DecodedVideo d;
      for (size_t i = 6; i < fr.size(); i++)
        if (decode_video(fr[i].data(), fr[i].size(), d))
          for (int r = 20; r < d.height - 20; r++)
            v.push_back(d.q[r]);
      if (v.empty())
        return -1.0;
      std::nth_element(v.begin(), v.begin() + v.size() / 2, v.end());
      return v[v.size() / 2] / 4.0;
    };
    const double q1 = qmed(one), qm = qmed(lead);
    CHECK(q1 > 5 && (weak_db == 0 ? qm > q1 + 2 && qm < q1 + 4 : qm > q1 - 0.5 && qm < q1 + 1));
    if (std::getenv("TEST_VERBOSE") || !(q1 > 5))
      std::printf("  (video merge, second adapter %+.0f dB noise: rows' quality one %.1f dB, merged %.1f dB)\n", weak_db, q1, qm);
    if (std::getenv("TEST_VERBOSE") || !(pm < (weak_db == 0 ? 0.65 : 1.05) * p1))
      std::printf("  (video merge, second adapter %+.0f dB noise: %zu / %zu fields, noise clean %.2f one %.2f merged %.2f: power"
                  " above clean %.0f %%, shares %.2f %.2f)\n", weak_db, lead.size(), one.size(), f, n1, nm, 100 * pm / p1, share_l, share_2);
  }
}

// The lead of a merge loses the signal (its antenna gone) while the other keeps it: the merged picture goes on at the
// field rate, from the other alone, without waiting for the lead (a stall of 0.1 s before: kAlive in field_merge.cpp)
static void test_video_merge_lead_lost() {
  FmVideo gen(false, 40e6, 4e6, 8e6, 1, 80); // (PAL)
  std::vector<int> at; // the block each merged picture came out at
  int k = 0;
  auto dl = video_tap().make(40e6, 4e6, {{"merge", "lead lost"}, {"lead", true}}, [&](std::vector<uint8_t> &&) { at.push_back(k); });
  auto d2 = video_tap().make(40e6, 4e6, {{"merge", "lead lost"}}, [](std::vector<uint8_t> &&) {});
  std::mt19937 rng(7);
  std::normal_distribution<float> g(0, 1);
  std::vector<std::complex<float>> x(8192), a(8192);
  double t = 1.8e9;
  const int blocks = static_cast<int>(1.4 * 40e6 / 8192), gone = static_cast<int>(0.4 * 40e6 / 8192);
  for (; k < blocks; k++) {
    gen.fill(x.data(), x.size());
    for (size_t i = 0; i < x.size(); i++) {
      x[i] *= 1000.f;
      a[i] = (k < gone ? x[i] : 0.f) + 30.f * std::complex<float>(g(rng), g(rng));
    }
    dl->feed(a.data(), a.size(), nullptr, t);
    d2->feed(x.data(), x.size(), nullptr, t);
    t += 8192 / 40e6;
  }
  // the longest wait between merged pictures from the signal's loss on, in fields (PAL: 20 ms, 98 blocks)
  int most = 0, after = 0;
  for (size_t i = 1; i < at.size(); i++)
    if (at[i] > gone)
      most = std::max(most, at[i] - std::max(at[i - 1], gone)), after++;
  const double fields = most * 8192 / 40e6 / 0.02;
  CHECK(after > 40 && fields < 2);
  if (std::getenv("TEST_VERBOSE") || !(after > 40 && fields < 2))
    std::printf("  (lead lost: %d merged pictures after, longest wait %.1f fields)\n", after, fields);
}

// The video tap: analog video (FmVideo) to pictures. NTSC at 40 MS/s and PAL at 20 MS/s: locked, its
// standard told, fields at their rate in order, each a field (720 x 242 / 288) with the picture's bright
// sky above its darker ground, not held; a weak signal held; encode_video's chroma: a red picture has U
// below and V above 128.
static void test_video_tap() {
  { // the comb param: true / false only; off and on both lock, with different pictures (the notch against the comb)
    bool threw = false;
    try {
      video_tap().check({{"comb", "yes"}});
    } catch (const std::invalid_argument &) {
      threw = true;
    }
    CHECK(threw);
    video_tap().check({{"comb", false}});
    std::vector<uint8_t> pic[2];
    for (int on = 0; on < 2; on++) {
      FmVideo gen(false, 20e6, -3e6, 8e6, 1, 25);
      auto dec = video_tap().make(20e6, -3e6, {{"comb", on == 1}}, [&](std::vector<uint8_t> &&f) { pic[on] = std::move(f); });
      std::vector<std::complex<float>> x(8192);
      for (uint64_t done = 0; done < static_cast<uint64_t>(0.25 * 20e6); done += x.size()) {
        gen.fill(x.data(), x.size());
        for (auto &v : x)
          v *= 1000.f;
        dec->feed(x.data(), x.size());
      }
      CHECK(dec->stats()["state"] == "locked");
    }
    CHECK(!pic[0].empty() && pic[0].size() == pic[1].size() && pic[0] != pic[1]);
  }
  struct Case {
    bool ntsc;
    double fs, off;
  };
  for (const Case c : {Case{true, 40e6, 4e6}, Case{false, 20e6, -3e6}}) {
    FmVideo gen(c.ntsc, c.fs, c.off, 8e6, 1, 25);
    std::vector<std::vector<uint8_t>> got;
    const TapKind k = video_tap();
    CHECK(k.rate_ok(c.fs) && !k.rate_ok(10e6));
    auto dec = k.make(c.fs, c.off, nlohmann::json::object(), [&](std::vector<uint8_t> &&f) { got.push_back(std::move(f)); });
    std::vector<std::complex<float>> x(8192);
    for (uint64_t done = 0; done < static_cast<uint64_t>(0.3 * c.fs); done += x.size()) {
      gen.fill(x.data(), x.size());
      for (auto &v : x)
        v *= 1000.f; // (LSB-scale, as the unpacked banks)
      dec->feed(x.data(), x.size());
    }
    const nlohmann::json s = dec->stats();
    const bool ok = s["state"] == "locked" && s["std"] == (c.ntsc ? "NTSC" : "PAL") && s["lock"].get<double>() > 0.9 &&
                    s["held"] == false && s["coasted"].is_number();
    CHECK(ok);
    // ~0.3 s of fields, less the acquisition
    CHECK(got.size() >= (c.ntsc ? 9u : 7u) && got.size() <= (c.ntsc ? 19u : 16u));
    if (!ok || got.empty() || std::getenv("TEST_VERBOSE"))
      std::printf("  (video tap %s: %s, %zu fields)\n", c.ntsc ? "NTSC" : "PAL", s.dump().c_str(), got.size());
    if (got.empty())
      continue;
    DecodedVideo v;
    CHECK(decode_video(got.back().data(), got.back().size(), v));
    CHECK(v.slot == 0 && v.watch == 0 && v.width == 720 && v.height == (c.ntsc ? 242 : 288) && v.pal == !c.ntsc && v.lock > 0.9);
    DecodedVideo v0;
    CHECK(decode_video(got.front().data(), got.front().size(), v0) && v.seq == v0.seq + got.size() - 1 && v.t >= v0.t);
    double top = 0, bottom = 0;
    for (int r = 0; r < v.height; r++)
      for (int x = 100; x < 620; x++)
        if (r < v.height / 4)
          top += v.y[r * v.width + x];
        else if (r > v.height / 2)
          bottom += v.y[r * v.width + x];
    top /= (v.height / 4) * 520.0;
    bottom /= (v.height - v.height / 2 - 1) * 520.0;
    CHECK(top > bottom + 40);
    if (std::getenv("TEST_VERBOSE"))
      std::printf("  (video tap: top Y %.0f, bottom Y %.0f)\n", top, bottom);
  }
  // A weak signal (NTSC at 3 dB CNR): the decoder holds the line grid by the fold of the lines, still locked
  // and giving fields at their rate, and the status says it is held.
  {
    FmVideo gen(true, 40e6, 4e6, 8e6, 1, 3);
    size_t n = 0;
    auto dec = video_tap().make(40e6, 4e6, nlohmann::json::object(), [&](std::vector<uint8_t> &&) { n++; });
    std::vector<std::complex<float>> x(8192);
    for (uint64_t done = 0; done < static_cast<uint64_t>(1.5 * 40e6); done += x.size()) {
      gen.fill(x.data(), x.size());
      for (auto &v : x)
        v *= 1000.f;
      dec->feed(x.data(), x.size());
    }
    const nlohmann::json s = dec->stats();
    CHECK(s["state"] == "locked" && s["held"] == true && n >= 70);
    if (s["held"] != true || std::getenv("TEST_VERBOSE"))
      std::printf("  (video tap, weak: %s, %zu fields)\n", s.dump().c_str(), n);
  }
  // Two antennas, each gone for half of the time in turn (B turned and 2 samples early), and later every 20th bank
  // lost. Joined, and told of the lost banks, the picture stays locked all along and the status says how each antenna
  // receives; untold, or from antenna A alone, it loses its lines.
  {
    FmVideo gen(false, 40e6, 4e6, 8e6, 1, 25);
    size_t n = 0;
    const auto make = [&](size_t *fields) {
      return video_tap().make(40e6, 4e6, nlohmann::json::object(), [fields](std::vector<uint8_t> &&) { (*fields)++; });
    };
    size_t other = 0;
    const std::unique_ptr<TapDecoder> dec[3] = {make(&n), make(&other), make(&other)}; // told, untold, A alone (told)
    std::vector<std::complex<float>> x(8192 + 2), a(8192), b(8192);
    gen.fill(x.data(), 2);
    const std::complex<float> turn = std::polar(1.f, 2.f);
    const float to40 = 40 / gen.sigma;
    size_t at = 0;
    const auto noise = [&] { return to40 * gen.noise[at++ & (gen.noise.size() - 1)]; };
    double lock[3] = {}, best_a = -100, best_b = -100; // (the antennas' best looks: each is gone half of the time)
    int looks = 0;
    const int banks = static_cast<int>(0.8 * 40e6 / 8192);
    for (int k = 0; k < banks; k++) {
      gen.fill(x.data() + 2, 8192);
      const float ga = k % 200 < 100 ? 1000.f : 5.f, gb = k % 200 < 100 ? 5.f : 1000.f; // (20 ms each)
      for (int i = 0; i < 8192; i++) {
        a[i] = ga * x[i] + std::complex<float>(noise(), noise());
        b[i] = gb * turn * x[i + 2] + std::complex<float>(noise(), noise());
      }
      x[0] = x[8192];
      x[1] = x[8193];
      if (k > banks / 2 && k % 20 == 0) {
        dec[0]->lost(8192);
        dec[2]->lost(8192);
        continue;
      }
      for (int d = 0; d < 3; d++)
        dec[d]->feed(a.data(), 8192, d < 2 ? b.data() : nullptr);
      if (k > banks / 2 && k % 50 == 1) {
        for (int d = 0; d < 3; d++) {
          const nlohmann::json s = dec[d]->stats();
          lock[d] += s["lock"].get<double>();
          if (d == 0) {
            best_a = std::max(best_a, s["antennas"]["a"].get<double>());
            best_b = std::max(best_b, s["antennas"]["b"].get<double>());
          }
        }
        looks++;
      }
    }
    const nlohmann::json s = dec[0]->stats();
    if (std::getenv("TEST_VERBOSE"))
      std::printf("  (video tap, two antennas: lock %.2f, untold %.2f, A alone %.2f, %zu fields, %s)\n", lock[0] / looks,
                  lock[1] / looks, lock[2] / looks, n, s.dump().c_str());
    CHECK(s["state"] == "locked" && lock[0] > 0.85 * looks && n >= 34);
    CHECK(lock[1] < lock[0] - 0.05 * looks && lock[2] < 0.75 * looks);
    CHECK(best_a > 10 && best_b > 10 && !dec[2]->stats().contains("antennas"));
  }
  std::vector<uint8_t> red(720 * 576 * 4);
  for (size_t i = 0; i < red.size(); i += 4)
    red[i] = 220, red[i + 1] = 20, red[i + 2] = 20;
  const auto b = encode_video(kp::Frame{red.data(), 720, 480, 0, 480}, 5, 1.5, 0.9f, true);
  DecodedVideo v;
  CHECK(decode_video(b.data(), b.size(), v) && v.width == 720 && v.height == 240 && v.colour && !v.pal && v.seq == 5);
  CHECK(v.u[100] < 100 && v.v[100] > 200 && std::abs(v.y[1000] - 0.299 * 220 - 0.587 * 20 - 0.114 * 20) < 1.5);
  const auto g = encode_video(kp::Frame{red.data(), 720, 576, 0, 576}, 6, 1.5, 0.9f, false);
  CHECK(decode_video(g.data(), g.size(), v) && v.pal && !v.colour && v.u[100] == 128 && v.v[100] == 128);
  CHECK(!decode_video(g.data(), g.size() - 1, v));
  // each field row's quality from its frame row's noise over carrier (field row 0 is frame row 2 again): 1 / 100 is
  // 20 dB, 80 quarter dB; not known 0
  std::vector<float> q(576, 0.01f);
  q[10] = kp::LineQuality::kNone, q[2] = 1e-9f;
  const auto h = encode_video(kp::Frame{red.data(), 720, 576, 0, 576}, 7, 1.5, 0.9f, true, q);
  CHECK(decode_video(h.data(), h.size(), v) && v.q[3] == 80 && v.q[5] == 0 && v.q[0] == 255 && v.q[1] == 255 && v.q[287] == 80);
  CHECK(decode_video(b.data(), b.size(), v) && v.q[0] == 0); // (none given)
}

// A BLE advertisement (ADV_IND from a random address c0:ff:ee:12:34:56 with the name "test-ble"),
// GFSK (BT 0.5, +-250 kHz) on channel 38 (2426 MHz) 40 kHz off, at 40 MS/s around 2422 MHz: decoded.
static void test_ble() {
  std::mt19937 rng(9);
  std::normal_distribution<float> g(0, 1);
  const std::string name = "test-ble";
  std::vector<uint8_t> pdu = {0x40, 0, 0x56, 0x34, 0x12, 0xee, 0xff, 0xc0, 2, 0x01, 0x06, static_cast<uint8_t>(name.size() + 1), 0x09};
  pdu.insert(pdu.end(), name.begin(), name.end());
  pdu[1] = static_cast<uint8_t>(pdu.size() - 2);
  std::vector<uint8_t> bits;
  for (uint8_t b : pdu)
    for (int j = 0; j < 8; j++)
      bits.push_back((b >> j) & 1);
  unsigned reg = 0x555555; // CRC-24, sent MSB first
  for (uint8_t b : bits) {
    const unsigned fb = ((reg >> 23) & 1) ^ b;
    reg = (reg << 1) & 0xFFFFFF;
    if (fb)
      reg ^= 0x00065B;
  }
  for (int i = 23; i >= 0; i--)
    bits.push_back((reg >> i) & 1);
  for (unsigned i = 0, w = (38 & 0x3F) | 0x40; i < bits.size(); i++) { // whitening
    bits[i] ^= w & 1;
    w = (w >> 1) ^ ((w & 1) ? 0x44 : 0);
  }
  std::vector<uint8_t> air = {1, 0, 1, 0, 1, 0, 1, 0}; // preamble, then the access address (LSB first)
  for (int i = 0; i < 32; i++)
    air.push_back((0x8E89BED6u >> i) & 1);
  air.insert(air.end(), bits.begin(), bits.end());
  // GFSK: NRZ at 40 samples a bit through a Gaussian (BT 0.5), the phase integrated
  const double fs = 40e6;
  std::vector<double> nrz(air.size() * 40), gs;
  for (size_t i = 0; i < nrz.size(); i++)
    nrz[i] = air[i / 40] ? 1 : -1;
  const double sigma = std::sqrt(std::log(2.0)) / (2 * M_PI * 0.5) * 40;
  for (int k = -80; k <= 80; k++)
    gs.push_back(std::exp(-0.5 * k * k / (sigma * sigma)));
  double gsum = 0;
  for (double v : gs)
    gsum += v;
  std::vector<std::complex<float>> x;
  for (int i = 0; i < 800000; i++) // 20 ms (the finder's warm-up)
    x.emplace_back(0.05f * g(rng), 0.05f * g(rng));
  double ph = 0;
  for (size_t i = 0; i < nrz.size(); i++) {
    double f = 0;
    for (size_t k = 0; k < gs.size(); k++) {
      const long j = static_cast<long>(i) + static_cast<long>(k) - 80;
      f += gs[k] * (j < 0 ? -1 : j >= static_cast<long>(nrz.size()) ? 1 : nrz[static_cast<size_t>(j)]);
    }
    ph = std::remainder(ph + 2 * M_PI * (4e6 + 40e3 + 250e3 * f / gsum) / fs, 2 * M_PI);
    x.push_back(std::polar(0.3f, static_cast<float>(ph)) + std::complex<float>(0.05f * g(rng), 0.05f * g(rng)));
  }
  for (int i = 0; i < 80000; i++)
    x.emplace_back(0.05f * g(rng), 0.05f * g(rng));
  sig::Finder f;
  f.reset(fs, 2422e6);
  std::vector<sig::Burst> out;
  for (size_t i = 0; i < x.size(); i += 8192) {
    const size_t n = std::min<size_t>(8192, x.size() - i);
    f.feed(&x[i], n, static_cast<double>(i + n) / fs, out);
  }
  int e = 0;
  for (const auto &b : out)
    if (b.kind == 'E') {
      e++;
      CHECK(b.addr == "c0:ff:ee:12:34:56" && b.random && b.name == name && std::abs(b.mhz - 2426) < 0.1);
    }
  CHECK(e == 1 && out.size() == 1);
  if (e != 1 || out.size() != 1)
    std::printf("  (BLE: %zu reported, %d decoded)\n", out.size(), e);
  // 10 ms of a carrier on that channel (longer than the samples kept): no packet, no crash
  std::vector<std::complex<float>> y;
  for (int i = 0; i < 800000; i++)
    y.emplace_back(0.05f * g(rng), 0.05f * g(rng));
  for (int i = 0; i < 400000; i++)
    y.push_back(std::polar(0.3f, static_cast<float>(std::remainder(2 * M_PI * 4e6 * i / fs, 2 * M_PI))) + std::complex<float>(0.05f * g(rng), 0.05f * g(rng)));
  for (int i = 0; i < 80000; i++)
    y.emplace_back(0.05f * g(rng), 0.05f * g(rng));
  f.reset(fs, 2422e6);
  out.clear();
  for (size_t i = 0; i < y.size(); i += 8192) {
    const size_t n = std::min<size_t>(8192, y.size() - i);
    f.feed(&y[i], n, static_cast<double>(i + n) / fs, out);
  }
  for (const auto &b : out)
    CHECK(b.kind != 'E');
}

// An ESP-NOW frame (without FCS) from 24:0a:c4:00:00:01 to `to`: elements of `bodies` (v2 chains them
// with "more data"), version `ver`; seq 0x123.
static std::vector<uint8_t> espnow_frame(const std::vector<std::vector<uint8_t>> &bodies, int ver = 1,
                                         std::array<uint8_t, 6> to = {0xff, 0xff, 0xff, 0xff, 0xff, 0xff}, uint8_t fc1 = 0) {
  std::vector<uint8_t> m = {0xd0, fc1, 0, 0};
  m.insert(m.end(), to.begin(), to.end());
  m.insert(m.end(), {0x24, 0x0a, 0xc4, 0, 0, 1, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x30, 0x12});
  m.insert(m.end(), {127, 0x18, 0xfe, 0x34, 0xde, 0xad, 0xbe, 0xef});
  for (size_t k = 0; k < bodies.size(); k++) {
    m.insert(m.end(), {221, static_cast<uint8_t>(5 + bodies[k].size()), 0x18, 0xfe, 0x34, 4,
                       static_cast<uint8_t>(ver | (k + 1 < bodies.size() ? 0x10 : 0))});
    m.insert(m.end(), bodies[k].begin(), bodies[k].end());
  }
  return m;
}

// Vendor protocols in management frames (vendor_frames.h): ESP-NOW v1 and v2, the frames it must not
// claim, and malformed ones (nothing read past the frame, nothing kept).
static void test_espnow_parse() {
  auto parse = [](std::vector<uint8_t> m) {
    for (int k = 0; k < 4; k++)
      m.push_back(0); // (an FCS: parse_vendor gets the frame without it)
    wifi::Frame f;
    f.type = (m[0] >> 2) & 3;
    f.subtype = m[0] >> 4;
    f.prot = m[1] & 0x40;
    wifi::parse_vendor(m.data(), m.size() - 4, f);
    return f;
  };
  const std::vector<uint8_t> hello = {'W', 'S', 'D', 'R', 1, 0, 0, 0};
  auto f = parse(espnow_frame({hello}));
  CHECK(f.vendor.name && std::string(f.vendor.name) == "espnow" && f.vendor.version == 1 && !f.vendor.encrypted && f.vendor.data == hello);
  f = parse(espnow_frame({{}})); // an empty payload
  CHECK(f.vendor.name && f.vendor.data.empty());
  // v2: 250 + 250 + 10 bytes in three elements
  std::vector<uint8_t> a(250, 1), b(250, 2), c(10, 3);
  f = parse(espnow_frame({a, b, c}, 2));
  CHECK(f.vendor.name && f.vendor.version == 2 && f.vendor.data.size() == 510 && f.vendor.data[250] == 2 && f.vendor.data[509] == 3);
  // v2, 7 full elements: kept to 6 of them, 1470 bytes at most
  f = parse(espnow_frame(std::vector<std::vector<uint8_t>>(7, std::vector<uint8_t>(250, 9)), 2));
  CHECK(f.vendor.name && f.vendor.data.size() == wifi::kVendorMax);
  // not ESP-NOW: another OUI, another type, another category, a beacon
  auto m = espnow_frame({hello});
  m[26] = 0x00;
  CHECK(!parse(m).vendor.name);
  m = espnow_frame({hello});
  m[37] = 5; // the element's type
  CHECK(!parse(m).vendor.name);
  m = espnow_frame({hello});
  m[24] = 4; // a public action frame
  CHECK(!parse(m).vendor.name);
  m = espnow_frame({hello});
  m[0] = 0x80;
  CHECK(!parse(m).vendor.name);
  m = espnow_frame({hello}, 1, {0xff, 0xff, 0xff, 0xff, 0xff, 0xff}, 0x80); // Order: an HT control field moves the body
  CHECK(!parse(m).vendor.name);
  // malformed: an element longer than the frame; cut inside the first element; too short for one
  m = espnow_frame({hello});
  m[33] = 200;
  CHECK(!parse(m).vendor.name);
  m = espnow_frame({hello});
  m.resize(36);
  CHECK(!parse(m).vendor.name);
  m = espnow_frame({hello});
  m[33] = 4;
  CHECK(!parse(m).vendor.name);
  // v2 whose second element is broken: the first is kept
  m = espnow_frame({a, c}, 2);
  m[32 + 2 + 255 + 1] = 250; // the second's length, past the end
  f = parse(m);
  CHECK(f.vendor.name && f.vendor.data.size() == 250);
  // encrypted: to one station with addr3 broadcast is ESP-NOW's addressing; to a group address is not
  // (encrypted: the body as on air, a CCMP header with ExtIV set, ciphertext, an 8-byte MIC)
  const auto enc = [&](std::array<uint8_t, 6> to) {
    auto m = espnow_frame({hello}, 1, to, 0x40);
    m.insert(m.begin() + 24, {1, 0, 0, 0x20, 0, 0, 0, 0});
    m.insert(m.end(), 8, 0xaa);
    return m;
  };
  f = parse(enc({0x24, 0x0a, 0xc4, 0, 0, 2}));
  CHECK(f.vendor.name && f.vendor.encrypted && f.vendor.data.empty());
  m = enc({0x24, 0x0a, 0xc4, 0, 0, 2});
  m[27] = 0; // no ExtIV: not a CCMP header
  CHECK(!parse(m).vendor.name);
  m = enc({0x24, 0x0a, 0xc4, 0, 0, 2});
  m[26] = 1; // CCMP's reserved octet set: not CCMP
  CHECK(!parse(m).vendor.name);
  m = enc({0x24, 0x0a, 0xc4, 0, 0, 2});
  m.resize(24 + 8 + 15 + 8); // the smallest it can be (header, CCMP, ESP-NOW's smallest body, MIC)
  CHECK(parse(m).vendor.encrypted);
  m.pop_back(); // one short
  CHECK(!parse(m).vendor.name);
  CHECK(!parse(enc({0xff, 0xff, 0xff, 0xff, 0xff, 0xff})).vendor.name);
  m = enc({0x24, 0x0a, 0xc4, 0, 0, 2});
  m[16] = 0x24; // addr3 not broadcast
  CHECK(!parse(m).vendor.name);
}

// An ESP-NOW frame on the air at ESP-NOW's default PHY (1 Mb/s 802.11b, long preamble), unicast and
// ACKed a SIFS later: decoded whole, its header and payload read.
static void test_espnow_air() {
  std::vector<uint8_t> body = {'W', 'S', 'D', 'R', 7, 0, 0, 0, 0};
  for (int i = 0; i < 241; i++)
    body.push_back(static_cast<uint8_t>(i)); // 250 bytes
  const std::array<uint8_t, 6> to = {2, 0x11, 0x22, 0x33, 0x44, 0x55}; // (the ACK dsss_frame adds goes to it)
  const auto mac = espnow_frame({body}, 1, to, 0x08); // a retry
  size_t at = 0, nbytes = 0;
  const auto x = dsss_frame(1, 0, 15, 40e3, 0, at, nbytes, "", 0.05f, 0, false, true, mac);
  const double fs = 40e6;
  wifi::Decoder dec;
  dec.reset(fs, 2422e6);
  std::vector<wifi::Frame> got;
  for (size_t i = 0; i < x.size(); i += 8192) {
    const size_t n = std::min<size_t>(8192, x.size() - i);
    dec.feed(&x[i], n, static_cast<double>(i + n) / fs, got);
  }
  int esp = 0;
  for (const auto &f : got) {
    if (!f.vendor.name)
      continue;
    esp++;
    CHECK(f.fmt == 'B' && f.rate_mbps == 1 && f.mac && f.type == 0 && f.subtype == 13);
    CHECK(f.has_ta && f.ta == (std::array<uint8_t, 6>{0x24, 0x0a, 0xc4, 0, 0, 1}) && f.ra == to);
    CHECK(f.seq == 0x123 && f.retry && !f.prot);
    CHECK(std::string(f.vendor.name) == "espnow" && f.vendor.version == 1 && f.vendor.data == body);
  }
  CHECK(esp == 1);
}

// Network names: whatever bytes a beacon carries, the text is valid UTF-8 the JSON writer accepts.
static void test_ssid_text() {
  auto t = [](const std::string &b) { return wifi::ssid_text(reinterpret_cast<const uint8_t *>(b.data()), b.size()); };
  CHECK(t("homelab") == "homelab");
  CHECK(t("Kaffe\xc3\xa5") == "Kaffe\xc3\xa5");          // valid UTF-8 kept
  CHECK(t(std::string("\0\0\0", 3)).empty());             // hidden network
  CHECK(t("\xc0\x80") == "??");                            // overlong
  CHECK(t("\xed\xa0\x80") == "???");                      // surrogate
  CHECK(t("\xf4\x90\x80\x80") == "????");                // past U+10FFFF
  CHECK(t("a\xe2\x80\xae" "b") == "a???b");                  // right-to-left override
  CHECK(t("a\x01" "b") == "a?b");                              // control character
  CHECK(t(std::string("abc\0\0", 5)) == "abc");             // zero padding
  for (int i = 0; i < 2000; i++) { // random bytes: dump() must not throw
    std::string b;
    for (int k = 0; k < 32; k++)
      b += static_cast<char>((i * 131 + k * 197 + (i >> 3) * k) & 0xff);
    bool ok = true;
    try {
      (void)nlohmann::json(t(b)).dump();
    } catch (...) {
      ok = false;
    }
    CHECK(ok);
  }
}

// --video <file.sigmf-data> <MHz> [field.ppm]: the video tap's decoder over a recording (the transmitter at
// MHz); its status, and the last field as a picture.
// A ci16 recording (.sigmf-data, with its .sigmf-meta beside it): its rate and centre, and its samples
// in blocks of 8192, scaled as the unpacked banks (ci16 holds the LSBs << 4, as the recorder writes them).
struct Recording {
  std::string path;
  double fs = 0, fc = 0;
  explicit Recording(const std::string &p) : path(p) {
    const bool cs16 = p.size() > 5 && p.compare(p.size() - 5, 5, ".cs16") == 0; // wsdr_rxtest --rec: the same samples
    std::ifstream m(cs16 ? p.substr(0, p.size() - 5) + ".json" : p.substr(0, p.rfind(".sigmf-data")) + ".sigmf-meta");
    const std::string meta((std::istreambuf_iterator<char>(m)), std::istreambuf_iterator<char>());
    const auto num = [&](const char *key) {
      const auto k = meta.find(key);
      return k == std::string::npos ? 0.0 : std::atof(meta.c_str() + meta.find(':', k + std::strlen(key)) + 1);
    };
    fs = num(cs16 ? "\"sample_rate\"" : "\"core:sample_rate\"");
    fc = num(cs16 ? "\"centre_hz\"" : "\"core:frequency\"");
  }
  // fn(x, n, samples so far, this block's included); returns the number of samples
  template <class F> uint64_t each(F fn) const {
    std::ifstream f(path, std::ios::binary);
    std::vector<int16_t> raw(2 * 8192);
    std::vector<std::complex<float>> x(8192);
    uint64_t done = 0;
    while (f.read(reinterpret_cast<char *>(raw.data()), static_cast<std::streamsize>(raw.size() * 2))) {
      for (size_t i = 0; i < x.size(); i++)
        x[i] = {raw[2 * i] / 16.f, raw[2 * i + 1] / 16.f};
      done += x.size();
      fn(x.data(), x.size(), done);
    }
    return done;
  }
};

static int video_scan(const char *path, double mhz, const char *ppm) {
  const Recording rec(path);
  const double fs = rec.fs, fc = rec.fc;
  const TapKind k = video_tap();
  if (!k.rate_ok(fs)) {
    std::printf("%.0f MS/s: the video tap takes 20 or 40 MS/s\n", fs / 1e6);
    return 1;
  }
  std::vector<uint8_t> last;
  uint64_t fields = 0;
  auto dec = k.make(fs, mhz * 1e6 - fc, nlohmann::json::object(), [&](std::vector<uint8_t> &&f) {
    fields++;
    last = std::move(f);
  });
  const auto t0 = std::chrono::steady_clock::now();
  const uint64_t done = rec.each([&](const std::complex<float> *x, size_t n, uint64_t) { dec->feed(x, n); });
  const double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  std::printf("%.2f s of %.0f MS/s at %.1f MHz, video at %.1f MHz: %llu fields, decoded in %.2f s (%.1fx real time)\n%s\n",
              static_cast<double>(done) / fs, fs / 1e6, fc / 1e6, mhz, static_cast<unsigned long long>(fields), secs,
              static_cast<double>(done) / fs / secs, dec->stats().dump().c_str());
  DecodedVideo v;
  if (ppm && !last.empty() && decode_video(last.data(), last.size(), v)) {
    std::ofstream o(ppm, std::ios::binary);
    o << "P6 " << v.width << " " << v.height << " 255\n";
    for (int r = 0; r < v.height; r++)
      for (int c = 0; c < v.width; c++) {
        const float Y = v.y[r * v.width + c], U = v.u[(r / 2) * (v.width / 2) + c / 2] - 128.f,
                    V = v.v[(r / 2) * (v.width / 2) + c / 2] - 128.f;
        const auto q = [](float a) { return static_cast<char>(std::clamp(std::lround(a), 0L, 255L)); };
        const char px[3] = {q(Y + 1.402f * V), q(Y - 0.344136f * U - 0.714136f * V), q(Y + 1.772f * U)};
        o.write(px, 3);
      }
  }
  return fields ? 0 : 1;
}

// --wifi <file.sigmf-data>: the frame finder over a recording (ci16, rate and centre from its meta).
static int wifi_scan(const char *path) {
  const Recording rec(path);
  const double fs = rec.fs, fc = rec.fc;
  wifi::Decoder dec;
  dec.reset(fs, fc);
  std::vector<wifi::Frame> got;
  sig::Finder sf;
  sf.reset(fs, fc);
  std::vector<sig::Burst> other;
  double secs = 0, ssecs = 0;
  const uint64_t done = rec.each([&](const std::complex<float> *x, size_t n, uint64_t so_far) {
    const auto t0 = std::chrono::steady_clock::now();
    dec.feed(x, n, static_cast<double>(so_far) / fs, got);
    const auto t1 = std::chrono::steady_clock::now();
    sf.feed(x, n, static_cast<double>(so_far) / fs, other);
    secs += std::chrono::duration<double>(t1 - t0).count();
    ssecs += std::chrono::duration<double>(std::chrono::steady_clock::now() - t1).count();
  });
  std::map<std::string, int> kinds;
  for (const auto &o : other) {
    char k[64];
    std::snprintf(k, sizeof k, "%c %.0f MHz %s%s%s", o.kind, o.mhz, o.addr.c_str(), o.random ? " (random)" : "", o.name.empty() ? "" : (" " + o.name).c_str());
    if (o.kind == 'C')
      std::snprintf(k, sizeof k, "C %.3f MHz comb %.1f kHz", o.mhz, o.comb_khz);
    if (o.kind == 'A') // (in 1 MHz and 0.01 kHz steps: one transmitter, one key)
      std::snprintf(k, sizeof k, "A %.0f MHz line %.2f kHz dev %.0f MHz", o.mhz, o.line_khz, o.bw_mhz);
    kinds[k]++;
  }
  std::printf("other signals (found in %.2f s): %zu\n", ssecs, other.size());
  for (const auto &[k, n] : kinds)
    std::printf("  %-14s %d\n", k.c_str(), n);
  std::map<std::string, int> by;
  for (const auto &fr : got) {
    char k[64];
    std::snprintf(k, sizeof k, "%.0f MHz %d MHz %c %2d Mb/s", fr.centre_hz / 1e6, fr.bw_mhz, fr.fmt, fr.rate_mbps);
    by[k]++;
  }
  std::printf("%.2f s of %.0f MS/s at %.1f MHz: %zu frames (decoded in %.2f s, %.1fx real time)\n", static_cast<double>(done) / fs,
              fs / 1e6, fc / 1e6, got.size(), secs, static_cast<double>(done) / fs / secs);
  for (const auto &[k, n] : by)
    std::printf("  %-28s %d\n", k.c_str(), n);
  int six = 0, mac = 0;
  std::map<std::string, int> nets, senders;
  auto hex = [](const std::array<uint8_t, 6> &a) {
    char b[18];
    std::snprintf(b, sizeof b, "%02x:%02x:%02x:%02x:%02x:%02x", a[0], a[1], a[2], a[3], a[4], a[5]);
    return std::string(b);
  };
  int b = 0, bmac = 0;
  for (const auto &fr : got) {
    if (fr.fmt == 'B') {
      b++;
      bmac += fr.mac;
    } else if (fr.rate_mbps == 6 && fr.fmt == 'L') {
      six++;
      mac += fr.mac;
    }
    if (!fr.mac)
      continue;
    if (fr.beacon)
      nets["\"" + fr.ssid + "\" " + hex(fr.bssid) + " ch " + std::to_string(fr.channel)]++;
    if (fr.has_ta)
      senders[hex(fr.ta)]++;
  }
  std::printf("6 Mb/s legacy frames: %d, decoded whole (CRC good): %d; 802.11b frames: %d, whole: %d\n", six, mac, b, bmac);
  for (const auto &[k, n] : nets)
    std::printf("  network %s  x%d\n", k.c_str(), n);
  for (const auto &[k, n] : senders)
    if (n >= 3)
      std::printf("  sender %s  x%d\n", k.c_str(), n);
  // ESP-NOW, by sender and destination; the bench firmware's payloads ("WSDR", u32 counter, ...)
  // say which were sent, so the counters show what was missed
  struct Esp { int n = 0, retry = 0, enc = 0, v = 0; size_t len = 0; std::set<uint32_t> ctr; };
  std::map<std::string, Esp> esp;
  for (const auto &fr : got) {
    if (!fr.vendor.name || std::string(fr.vendor.name) != "espnow")
      continue;
    Esp &e = esp[hex(fr.ta) + " -> " + hex(fr.ra)];
    e.n++;
    e.retry += fr.retry;
    e.enc += fr.vendor.encrypted;
    e.v = fr.vendor.version;
    e.len = std::max(e.len, fr.vendor.data.size());
    const auto &d = fr.vendor.data;
    if (d.size() >= 8 && std::equal(d.begin(), d.begin() + 4, "WSDR")) {
      e.ctr.insert(d[4] | d[5] << 8 | d[6] << 16 | static_cast<uint32_t>(d[7]) << 24);
      if (std::getenv("ESPNOW_TIMES")) // (each numbered frame's start and SNR, to find a missed one's place)
        std::printf("  espnow %u at %.6f s, SNR %.1f dB\n", d[4] | d[5] << 8 | d[6] << 16 | static_cast<uint32_t>(d[7]) << 24, fr.t, fr.snr_db);
    }
  }
  for (const auto &[k, e] : esp) {
    std::printf("  ESP-NOW %s: %d frames (v%d, up to %zu bytes, %d retries, %d encrypted)", k.c_str(), e.n, e.v, e.len, e.retry, e.enc);
    if (!e.ctr.empty()) {
      const uint64_t lo = *e.ctr.begin(), hi = *e.ctr.rbegin(), span = hi - lo + 1; // (64-bit: 0..UINT32_MAX does not wrap)
      std::printf("; counters %llu..%llu: %zu of %llu (%.1f %%)", static_cast<unsigned long long>(lo), static_cast<unsigned long long>(hi), e.ctr.size(),
                  static_cast<unsigned long long>(span), 100.0 * static_cast<double>(e.ctr.size()) / static_cast<double>(span));
      int shown = 0;
      for (uint64_t c = lo; c <= hi && shown < 20; c++)
        if (!e.ctr.count(static_cast<uint32_t>(c)))
          std::printf("%s%llu", shown++ ? " " : "; missing: ", static_cast<unsigned long long>(c));
    }
    std::printf("\n");
  }
  return 0;
}

// The LAN handshake's crypto (lan_auth.h): FIPS 180-4 and RFC 4231 vectors, and the proofs' binding.
static void test_lan_auth() {
  CHECK(sha256_hex("abc") == "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");
  CHECK(sha256_hex("") == "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855");
  CHECK(sha256_hex(std::string(1000000, 'a')) == "cdc76e5c9914fb9281a1c7e284d73e67f1809a48a497200e046d39ccc7112cd0");
  CHECK(hmac_sha256_hex(std::string(20, '\x0b'), "Hi There") ==
        "b0344c61d8db38535ca8afceaf0bf12b881dc200c9833da726e9376c2e32cff7"); // RFC 4231 case 1
  CHECK(hmac_sha256_hex("Jefe", "what do ya want for nothing?") ==
        "5bdcc146bf60754e6a042426089575c75a003f089d2739839dec58b964ec3843"); // case 2
  CHECK(hmac_sha256_hex(std::string(131, '\xaa'), "Test Using Larger Than Block-Size Key - Hash Key First") ==
        "60e431591ee0b67f0d8a26aacbf5b77f8e0bc6213728c5140546040f0ee37f54"); // case 6 (key > block)
  const std::string k = "0123456789abcdef0123456789abcdef";
  const std::string L = "10.0.0.2:40000>10.0.0.1:8090";
  const std::string p = node_proof(k, "hn", "nn", "node1", L);
  CHECK(p != node_proof(k, "hn", "nn", "node2", L));       // bound to the node's id
  CHECK(p != node_proof(k, "hn2", "nn", "node1", L));      // and to the hub's fresh nonce (no replay)
  CHECK(p != node_proof(k, "hn", "nn", "node1", "10.0.0.3:40000>10.0.0.1:8090")); // and to the connection (no relay)
  CHECK(p != hub_proof(k, "nn", "hn", "node1", L));        // a node's proof is not a hub's
  CHECK(p != node_proof(k + "x", "hn", "nn", "node1", L)); // and needs the secret
  CHECK(is_nonce(random_hex(16)) && !is_nonce("") && !is_nonce("abc") && !is_nonce(std::string(32, 'g')));
  CHECK(same_secret("abc", "abc") && !same_secret("abc", "abd") && !same_secret("", ""));
  CHECK(random_hex(16).size() == 32 && random_hex(16) != random_hex(16));

  // pairing: both sides derive the same code and secret from what they saw; a man in the middle (each
  // side's exchange with another key) gets other ones; the commit binds the node's key
  const PairKey n = pair_key(), h = pair_key(), m = pair_key();
  CHECK(is_key(n.pub) && is_key(n.priv) && n.pub != h.pub);
  const std::string c = pair_commit(n.pub), T = pair_transcript("node1", "hub1", c, n.pub, h.pub);
  PairSecret at_node, at_hub, mitm;
  CHECK(pair_derive(n.priv, h.pub, T, at_node) && pair_derive(h.priv, n.pub, T, at_hub));
  CHECK(at_node.code == at_hub.code && at_node.secret == at_hub.secret && at_node.code.size() == 6 && at_node.secret.size() == 64);
  CHECK(pair_derive(n.priv, m.pub, pair_transcript("node1", "hub1", c, n.pub, m.pub), mitm) && mitm.secret != at_hub.secret);
  CHECK(pair_proof(at_node, "hub") == pair_proof(at_hub, "hub") && pair_proof(at_hub, "hub") != pair_proof(at_hub, "node"));
  CHECK(pair_commit(m.pub) != c);
  CHECK(!pair_derive(n.priv, std::string(64, '0'), T, mitm)); // (the all-zero point: no shared secret)
  CHECK(!pair_derive(n.priv, "zz", T, mitm));

  // the keyring and a node's secret: 0600 files, read back
  namespace fs = std::filesystem;
  const auto dir = fs::temp_directory_path() / ("wsdr-keyring-" + random_hex(4));
  ::setenv("XDG_CONFIG_HOME", dir.c_str(), 1);
  std::string err, sec;
  CHECK(load_keyring(err).empty() && err.empty());
  CHECK(save_keyring({{"node1", "pi", at_hub.secret, 1700000000}}, err));
  const auto kr = load_keyring(err);
  CHECK(kr.size() == 1 && kr[0].id == "node1" && kr[0].name == "pi" && kr[0].secret == at_hub.secret && kr[0].paired == 1700000000);
  CHECK((fs::status(keyring_file()).permissions() & fs::perms::group_all) == fs::perms::none);
  CHECK(!load_secret(default_node_secret_file(), sec, err) && save_secret(default_node_secret_file(), at_node.secret, err) &&
        load_secret(default_node_secret_file(), sec, err) && sec == at_node.secret);
  ::unsetenv("XDG_CONFIG_HOME");
  fs::remove_all(dir);
}

// A node's rows and marks, stamped on its own monotonic clock, come out on this host's, still as far apart.
static void test_retag() {
  Row r;
  r.avg = r.max = std::vector<float>(8, -50.f);
  const double here = now_s(), there = here + 12345; // (the node has been up for longer)
  auto f = encode_row(r, {there, wsdr::utc_now(), 0});
  const double ahead = retag_row(f, 17);
  const double t = get_le<double>(f.data(), 16);
  CHECK(get_le<uint16_t>(f.data(), 56) == 17 && std::abs(t - here) < 0.1 && std::abs(ahead - (there - t)) < 1e-6);
  nlohmann::json e = {{"type", "wifi"}, {"frames", nlohmann::json::array({{there + 0.5, 5180.0, 20, "L"}})},
                      {"other", nlohmann::json::array({{there + 0.25, 5806.0, 6, "A"}})}}; // (as the engine sends them)
  retag_marks(e, ahead);
  CHECK(std::abs(e["frames"][0][0].get<double>() - t - 0.5) < 1e-6 && std::abs(e["other"][0][0].get<double>() - t - 0.25) < 1e-6);
  CHECK(e["other"][0][1] == 5806.0);
  auto g = encode_row(r, {there, 0, 0}); // (no capture time: left as it is)
  CHECK(retag_row(g, 17) == 0 && get_le<double>(g.data(), 16) == there);
}

// A node's clock against the hub's (protocol.h): it is `ahead`, and its answers take `there` and `back` (s).
static void test_node_clock() {
  NodeClock c;
  double ahead = 0.3;
  const auto ask = [&](double there, double back) { c.answer(there + back, 5000 + ahead + there, 5000 + there + back); };
  const auto is = [&](double want) { return std::abs(c.ahead - want) < 1e-6; };
  ask(0.020, 0.001); // (one way held up by rows: off by half the difference)
  CHECK(is(0.3095));
  ask(0.0002, 0.0001); // a faster one counts, and a slower one after it does not
  ask(0.001, 0.030);
  CHECK(is(0.30005));
  for (int k = 0; k < 20; k++) // ... until the fast one is old
    ask(0.001, 0.003);
  CHECK(is(0.299));
  ahead = 0.31; // a step: at once, also with a slower answer
  ask(0.003, 0.003);
  CHECK(is(0.31));
}

// The multi-station planner (planner.h).
static void test_planner() {
  // one 40 MHz adapter over channels 36-80 (5170-5410 MHz): what the web UI's sweepPlan gives (checked)
  const std::vector<std::pair<double, double>> u12{{5170e6, 5410e6}};
  const auto one = plan(u12, {{0, 40e6, true, true}});
  CHECK(one.size() == 1 && one[0].rate_sel == 1);
  CHECK(one.size() == 1 && one[0].centres == std::vector<double>({5185e6, 5220e6, 5255e6, 5290e6, 5325e6, 5360e6, 5395e6}));
  // a 40 MHz and two 5 MHz adapters (a USB 2 one): adjacent shares over the whole range, never more steps
  // than the 40 MHz one alone; a 5 MHz share at rate_sel 4 keeps its centres within it
  const auto mix = plan(u12, {{18, 5e6, true, true}, {0, 40e6, true, true}, {19, 5e6, true, true}});
  CHECK(!mix.empty() && mix[0].stream == 0 && mix[0].lo == 5170e6 && mix.back().hi == 5410e6); // (the wider one takes the low end)
  for (size_t i = 0; i < mix.size(); i++) {
    CHECK(mix[i].centres.size() <= one[0].centres.size());
    if (i > 0)
      CHECK(mix[i].lo == mix[i - 1].hi);
    if (mix[i].fs == 5e6) {
      CHECK(mix[i].rate_sel == 4);
      for (double c : mix[i].centres)
        CHECK(c >= mix[i].lo - 2.5e6 && c <= mix[i].hi + 2.5e6);
    }
  }
  CHECK(mix.size() == 3 && mix[2].fs == 5e6 && mix[1].fs == 5e6); // (two narrow ones do save a step here)
  // 2.4 GHz: an adapter without it (8812EU) gets nothing; none able: empty
  const std::vector<std::pair<double, double>> g24{{2401e6, 2483e6}};
  const auto p24 = plan(g24, {{0, 40e6, false, true}, {1, 20e6, true, true}});
  CHECK(p24.size() == 1 && p24[0].stream == 1);
  CHECK(plan(g24, {{0, 40e6, false, true}}).empty() && plan(u12, {}).empty());
  // several stretches (all of 5 GHz) over three adapters: every stretch is covered by someone
  const std::vector<std::pair<double, double>> g5{{5170e6, 5730e6}, {5735e6, 5895e6}};
  const auto three = plan(g5, {{0, 40e6, true, true}, {16, 40e6, true, true}, {17, 20e6, true, true}});
  CHECK(three.size() == 3);
  double covered = 0;
  for (const auto &x : three)
    for (double c : x.centres)
      covered = std::max(covered, c + x.fs / 2);
  CHECK(covered >= 5895e6 - 1e6);
  // a share narrower than the span: one step (six 20 MHz adapters over 2.4 GHz: shares of 15-18 MHz
  // around a grid centre, they all stare; five would need two steps)
  std::vector<PlanAdapter> six;
  for (int i = 0; i < 6; i++)
    six.push_back({i, 20e6, true, true});
  const auto p6 = plan(g24, six);
  CHECK(p6.size() == 6);
  for (const auto &x : p6)
    CHECK(x.hi - x.lo < 20e6 && x.centres.size() == 1);
  // two 40 MHz adapters over channels 36-64 and 100-144: 6 steps each, half of one adapter's 12
  const std::vector<std::pair<double, double>> gap{{5170e6, 5330e6}, {5490e6, 5730e6}};
  CHECK(plan(gap, {{0, 40e6, true, true}}).at(0).centres.size() == 12);
  const auto pair = plan(gap, {{0, 40e6, true, true}, {18, 40e6, true, true}});
  CHECK(pair.size() == 2 && pair[0].centres.size() == 6 && pair[1].centres.size() == 6);
  CHECK(pair.size() == 2 && pair[0].hi == pair[1].lo && pair[1].hi == 5730e6);
  // more adapters than the range needs: the rest get nothing
  const auto spare = plan({{5171e6, 5209e6}}, {{0, 40e6, true, true}, {1, 40e6, true, true}}); // (centre 5190)
  CHECK(spare.size() == 1 && spare[0].centres.size() == 1);
  // the 5 GHz tuning limits: a 40 MHz span cannot centre below 5090 MHz, so a 20 MHz adapter takes what it
  // cannot hear; every MHz is heard (the review's case: the 20 MHz one sat idle and 5000-5070 went unheard).
  // Neither hears past 6174 MHz (they tune to 6155 and 6165)
  for (const auto &rng : {std::vector<std::pair<double, double>>{{5000e6, 5100e6}}, std::vector<std::pair<double, double>>{{5900e6, 6174e6}}}) {
    const auto edge = plan(rng, {{0, 40e6, true, true}, {1, 20e6, true, true}});
    double at = rng[0].first;
    for (const auto &x : edge) {
      const double flat = x.fs / 2 - (x.fs >= 20e6 ? 1e6 : 0);
      CHECK(x.lo == at && x.centres.front() - flat <= x.lo && x.centres.back() + flat >= x.hi);
      at = x.hi;
    }
    CHECK(at == rng[0].second);
  }
  // an adapter on its own channels: all of them, as a share of the same stretches steps if they are wider
  // than its span (ch 36-80 alone:
  // the 40 MHz adapter's 7 steps above), one centre on a single channel (it stares), nothing on a band it
  // does not receive; two of the same span on the same channels take the same steps (A - B compares)
  const auto own1 = own_share(u12, {3, 40e6, true, true});
  CHECK(own1 && own1->stream == 3 && own1->centres == one[0].centres && own1->lo == 5170e6 && own1->hi == 5410e6);
  // own channels that fit in its span: one step, a stare (ch 36 + 40 on 40 MHz; ch 36 on 20 MHz)
  const auto stare40 = own_share({{5170e6, 5210e6}}, {4, 40e6, false, true});
  CHECK(stare40 && stare40->centres == std::vector<double>{5190e6});
  const auto one20 = own_share({{5170e6, 5190e6}}, {4, 20e6, false, true});
  CHECK(one20 && one20->centres == std::vector<double>{5180e6});
  const auto ch149 = own_share({{5735e6, 5755e6}}, {4, 40e6, false, true});
  CHECK(ch149 && ch149->centres.size() == 1 && ch149->rate_sel == 1);
  CHECK(!own_share(g24, {5, 40e6, false, true}) && !own_share({}, {5, 40e6, true, true}));
  const auto ownGap = own_share(gap, {6, 40e6, true, true});
  CHECK(ownGap && ownGap->centres.size() == 12 && own_share(gap, {7, 40e6, true, true})->centres == ownGap->centres);
  // a gapped span (a slow link: the Cardputer Zero's 8812CU, 40 MHz gapped) takes a share like any other,
  // flagged; own channels on one too
  const auto withGapped = plan(u12, {{0, 40e6, true, true}, {16, 40e6, true, true, true}});
  CHECK(withGapped.size() == 2 && withGapped[0].gapped != withGapped[1].gapped);
  for (const auto &x : withGapped)
    CHECK(x.gapped == (x.stream == 16));
  CHECK(own_share(u12, {16, 40e6, true, true, true})->gapped);
  // which span an adapter takes part on: continuous from 5 MHz (an 8812CU on a desktop: 5 MS/s, not 40
  // gapped), else gapped (the Cardputer Zero: 2.5 continuous), at most 40 MHz; neither: none
  PlanAdapter sp;
  adapter_span(sp, 80e6, 0);
  CHECK(sp.fs == 40e6 && !sp.gapped);
  adapter_span(sp, 5e6, 40e6);
  CHECK(sp.fs == 5e6 && !sp.gapped);
  adapter_span(sp, 2.5e6, 40e6);
  CHECK(sp.fs == 40e6 && sp.gapped);
  adapter_span(sp, 2.5e6, 0);
  CHECK(sp.fs == 2.5e6 && !sp.gapped && plan(u12, {sp}).empty());
  // 6 GHz: only an adapter that has it (the MT7922), within 5925-6440 MHz, every MHz heard
  const std::vector<std::pair<double, double>> g6{{5945e6, 6425e6}};
  const PlanAdapter mt{2, 40e6, true, true, false, true, true};
  CHECK(band_of(5895e6) == Band::g5 && band_of(5945e6) == Band::g6 && band_of(2401e6) == Band::g24);
  CHECK(plan(g6, {{0, 40e6, true, true}}).empty());
  // an adapter without 6 GHz takes what it tunes there (up to 6175 MHz), one without 5 GHz nothing
  const auto low6 = plan({{6100e6, 6170e6}}, {{0, 40e6, true, true}});
  CHECK(low6.size() == 1 && low6[0].lo == 6100e6 && low6[0].hi == 6170e6 && low6[0].centres.back() <= 6155e6);
  CHECK(plan({{6100e6, 6200e6}}, {{0, 40e6, true, true}}).empty() && plan({{6100e6, 6170e6}}, {{0, 40e6, true, false}}).empty());
  for (double fs : {5e6, 10e6, 20e6, 40e6}) // (the steps it is given are ones it tunes: a sweep with another is refused whole)
    for (double hi = 6150e6; hi <= 6174e6; hi += 1e6)
      for (const auto &x : plan({{5945e6, hi}}, {{0, fs, true, true}}))
        CHECK(x.centres.back() <= (fs < 40e6 ? 6165e6 : 6155e6));
  // and the two share what both hear
  CHECK(plan({{5945e6, 6174e6}}, {{0, 40e6, true, true}, mt}).size() == 2);
  // beside an 8812BU, what the MT7922 cannot hear goes to that one: below 5130 MHz; across 5925 MHz it takes the whole
  const auto low5 = plan({{5000e6, 5100e6}}, {{0, 40e6, true, true}, mt});
  CHECK(low5.size() == 1 && low5[0].stream == 0 && low5[0].hi == 5100e6);
  const auto from5 = plan({{5000e6, 5200e6}}, {{0, 40e6, true, true}, mt}); // (the 8812BU hears from 5070 MHz)
  CHECK(!from5.empty() && from5[0].stream == 0 && from5[0].lo == 5070e6 && from5.back().hi == 5200e6);
  for (size_t i = 1; i < from5.size(); i++)
    CHECK(from5[i].lo == from5[i - 1].hi);
  const auto cross = plan({{5900e6, 6200e6}}, {{0, 40e6, true, true}, mt});
  CHECK(cross.size() == 1 && cross[0].stream == 2 && cross[0].lo == 5900e6 && cross[0].hi == 6200e6);
  // an MT7922's steps stay within what it tunes, in the stretch's own band, at any span
  for (double fs : {5e6, 10e6, 20e6, 40e6})
    for (const auto &[b0, b1, t0, t1] : {std::array{5150e6, 5895e6, 5150e6, 5945e6}, std::array{5925e6, 6460e6, 5925e6, 6440e6}})
      for (double lo = b0; lo < b1; lo += 7e6)
        for (double hi = lo + 1e6; hi <= b1; hi += 3e6)
          for (double c : centres_for(lo, hi, fs, true))
            CHECK(c >= t0 && c <= t1);
  const auto six1 = plan(g6, {{0, 40e6, true, true}, mt});
  CHECK(six1.size() == 1 && six1[0].stream == 2 && six1[0].centres.size() == 14);
  CHECK(six1[0].centres.front() - 19e6 <= 5945e6 && six1[0].centres.back() + 19e6 >= 6425e6 && six1[0].centres.back() <= 6440e6);
  for (size_t i = 1; i < six1[0].centres.size(); i++)
    CHECK(six1[0].centres[i] - six1[0].centres[i - 1] <= 38e6);
  // at 5 GHz it centres up to 5945 MHz: alone it hears the band to its top, and beside an 8812BU that one takes the top
  const auto mt5 = plan(g5, {mt});
  CHECK(mt5.size() == 1 && mt5[0].centres.back() == 5880e6 && mt5[0].hi == 5895e6); // (hi: what it hears)
  const auto two5 = plan(g5, {{3, 40e6, true, true}, mt});
  CHECK(two5.size() == 2 && two5[0].stream == 2 && two5[1].stream == 3 && two5[1].hi == 5895e6 && two5[1].centres.back() + 19e6 >= 5895e6);
  CHECK(two5.size() == 2 && two5[0].centres.back() <= 5945e6 && two5[0].centres.back() + 19e6 >= two5[0].hi);
  // (whichever came first: the 8812BU on the lower stream left the MT7922 idle)
  const auto two5b = plan(g5, {{1, 40e6, true, true}, mt});
  CHECK(two5b.size() == 2 && two5b[0].centres == two5[0].centres && two5b[1].centres == two5[1].centres && two5b[0].stream == 2);
  // ch 36 and 177: a step on each, 177's on its own centre
  const auto far = own_share({{5170e6, 5190e6}, {5875e6, 5895e6}}, mt);
  CHECK(far && far->centres == (std::vector<double>{5180e6, 5885e6}));
  // ch 177 alone (5875-5895 MHz): a stare on it
  CHECK(own_share({{5875e6, 5895e6}}, mt)->centres == std::vector<double>{5885e6});
  CHECK(own_share({{5945e6, 5965e6}}, mt)->centres == std::vector<double>{5955e6}); // 6 GHz ch 1: a stare
  // an MT7921: the MT7922's limits at 5 GHz, nothing above (the 8812BU hears up to 6174 MHz), and it shares with one
  const PlanAdapter m21{4, 40e6, true, true, false, false, true};
  CHECK(plan(g6, {m21}).empty());
  CHECK(plan({{5945e6, 6170e6}}, {m21}).empty());
  CHECK(plan({{6100e6, 6170e6}}, {{0, 40e6, true, true}, m21}).size() == 1);
  // its own channels at the top of 5 GHz (ch 173, 169 + 173, 173 + 177): a stare on their middle
  for (const auto &[lo, hi, c] : {std::array{5855e6, 5875e6, 5865e6}, std::array{5835e6, 5875e6, 5855e6}, std::array{5855e6, 5895e6, 5875e6}})
    for (const auto &a : {mt, m21}) {
      const auto o = own_share({{lo, hi}}, a);
      CHECK(o && o->centres == std::vector<double>{c});
    }
  const auto m5 = plan(g5, {m21});
  CHECK(m5.size() == 1 && m5[0].centres == mt5[0].centres && m5[0].hi == mt5[0].hi);
  const auto both = plan(g5, {{3, 40e6, true, true}, m21});
  CHECK(both.size() == 2 && both[0].stream == 4 && both[0].centres == two5[0].centres && both[1].stream == 3 && both[1].centres == two5[1].centres);
  CHECK(plan({{2401e6, 2483e6}}, {{3, 40e6, true, true}, m21}).size() == 2);
  // only 40 MHz adapters there: as well as the radio tunes, not nothing
  CHECK(!plan({{5000e6, 5100e6}}, {{0, 40e6, true, true}}).empty());
  // under 5 MHz: not planned (its steps would be wider than its span)
  CHECK(plan(u12, {{0, 2.5e6, true, true}}).empty());
  // a stretch end off the whole-Hz grid across 2^32 Hz never loops (the review's hang)
  for (int j = 0; j < 200; j++)
    CHECK(!plan({{2.3e9 + j * std::ldexp(1.0, -21), 6.2e9}}, {{0, 40e6, true, true}, {1, 5e6, true, true}}).empty());
  // every stretch is covered edge to edge by the steps' flat parts (span less 1 MHz a side from 20 MS/s),
  // without holes between them (a one-step share once lost its edge MHz to the 5 MHz grid)
  for (double fs : {5e6, 10e6, 20e6, 40e6}) {
    const double m = fs >= 20e6 ? 1e6 : 0;
    for (double lo = 5170e6; lo < 5200e6; lo += 1e6)
      for (double w = 1e6; w <= 120e6; w += 1e6) {
        const auto c = centres_for(lo, lo + w, fs);
        bool ok = !c.empty() && c.front() - fs / 2 + m <= lo && c.back() + fs / 2 - m >= lo + w;
        for (size_t i = 1; i < c.size(); i++)
          ok = ok && c[i] > c[i - 1] && c[i] - c[i - 1] <= fs - 2 * m;
        if (!ok)
          std::fprintf(stderr, "centres_for(%.0f, %.0f, %.0f) leaves a hole\n", lo / 1e6, (lo + w) / 1e6, fs / 1e6);
        CHECK(ok);
      }
  }
  // the 5 GHz tuning limit: a 40 MHz centre stays within 5090-6155 MHz
  for (double c : centres_for(5080e6, 5200e6, 40e6))
    CHECK(c >= 5090e6);
}

// ExpressLRS (elrs.h): bytes <-> symbols, the CRC and its seed, and a made burst in noise back to its bytes
static std::vector<std::complex<float>> elrs_burst(const studio::elrs::Mode &m, const std::vector<int> &pay, double fs, double f_hz,
                                                   float noise, uint32_t seed, double lead = 0.4e-3) {
  using namespace studio::elrs;
  struct Sym {
    int value;
    bool down;
    double len;
  };
  std::vector<Sym> seq;
  for (int i = 0; i < m.preamble; i++)
    seq.push_back({0, false, 1});
  seq.push_back({8, false, 1}), seq.push_back({16, false, 1});
  seq.push_back({0, true, 1}), seq.push_back({0, true, 1}), seq.push_back({0, true, 0.25});
  for (int i = 0; i < m.fine_syms; i++)
    seq.push_back({1, false, 1});
  for (int v : pay)
    seq.push_back({v, false, 1});
  const double T = m.symbol_s();
  const int n = 1 << m.sf;
  double total = lead + 0.3e-3;
  for (const Sym &s : seq)
    total += s.len * T;
  std::vector<std::complex<float>> x(size_t(total * fs));
  std::mt19937 rng(seed);
  std::normal_distribution<float> g(0, noise);
  double ph = 0, t0 = lead;
  size_t k = 0;
  for (size_t i = 0; i < x.size(); i++) {
    const double t = double(i) / fs;
    while (k < seq.size() && t >= t0 + seq[k].len * T)
      t0 += seq[k].len * T, k++;
    std::complex<float> v(g(rng), g(rng));
    if (t >= lead && k < seq.size()) {
      const double u = std::fmod(seq[k].value + (t - t0) * kBw, double(n));
      const double f = (seq[k].down ? kBw / 2 - u * kBw / n : -kBw / 2 + u * kBw / n) + f_hz;
      ph += 2 * M_PI * f / fs;
      v += std::complex<float>(float(std::cos(ph)), float(std::sin(ph)));
    }
    x[i] = v;
  }
  return x;
}

static void test_elrs() {
  using namespace studio::elrs;
  const auto uid = uid_of_phrase("test phrase");
  const uint8_t want[6] = {0x85, 0x4b, 0xb5, 0xa2, 0x68, 0xd7};
  CHECK(std::memcmp(uid.data(), want, 6) == 0);
  const uint16_t seed = uint16_t(((uid[4] << 8 | uid[5]) ^ 3) & 0x3FFF); // OTA version 3
  CHECK(mode_for(150) == nullptr);
  for (int rate : {50, 250}) {
    const Mode *m = mode_for(rate);
    CHECK(m != nullptr);
    CHECK(std::abs(m->burst_s() - (rate == 50 ? 10.79e-3 : 3.328e-3)) < 0.02e-3);
    // sticks 532, 517, 1011, 513 and a switch byte, as a stick packet
    uint8_t b[kBytes] = {uint8_t(kSticks), 0, 0, 0, 0, 0, 0x45, 0};
    const int ch[4] = {532, 517, 1011, 513};
    uint64_t w = 0;
    for (int c = 0; c < 4; c++)
      w |= uint64_t(ch[c]) << (10 * c);
    for (int i = 0; i < 5; i++)
      b[1 + i] = uint8_t(w >> (8 * i));
    set_crc(b, seed);
    CHECK(seed_of(b) == seed);
    int ver = -1;
    CHECK(seed_matches(seed_of(b), "test phrase", &ver) && ver == 3);
    CHECK(!seed_matches(seed_of(b), "another phrase"));
    int got[4];
    sticks_of(b, got);
    CHECK(got[0] == 532 && got[1] == 517 && got[2] == 1011 && got[3] == 513);
    std::vector<int> syms;
    symbols_from_bytes(b, *m, syms);
    CHECK(int(syms.size()) == m->payload_syms);
    uint8_t back[kBytes];
    int fixed = -1;
    CHECK(bytes_from_symbols(syms.data(), *m, back, &fixed) && fixed == 0 && std::memcmp(b, back, kBytes) == 0);
    auto bad = syms;
    const int n = 1 << m->sf, at = m->short_syms + 1; // a whole symbol
    bad[at] = (syms[at] + 1) % n; // one step off: one bit, corrected
    CHECK(bytes_from_symbols(bad.data(), *m, back, &fixed) && fixed == 1 && std::memcmp(b, back, kBytes) == 0);
    for (int i = 0; i < 6; i++) // six symbols far off: not this packet any more
      bad[at + i] = (syms[at + i] + 3 + 5 * i) % n;
    CHECK(!bytes_from_symbols(bad.data(), *m, back) || std::memcmp(b, back, kBytes) != 0);
    // a burst 7.4 MHz off the centre, its carrier 55 kHz off the channel, in noise 3 dB over it (in 40 MHz)
    Demod dm(*m, 40e6);
    auto x = elrs_burst(*m, syms, 40e6, 7.4e6 + 55e3, 1.0f, 7u + static_cast<uint32_t>(rate));
    std::vector<int> rx;
    Demod::Info info;
    CHECK(dm.run(x.data(), x.size(), 7.4e6, rx, &info));
    CHECK(rx == syms);
    CHECK(bytes_from_symbols(rx.data(), *m, back) && std::memcmp(b, back, kBytes) == 0);
    CHECK(std::abs(info.cfo_hz - 55e3) < 4e3); // a quarter of a bin: 0.8 kHz at SF8, 3.2 kHz at SF6
    CHECK(std::abs(info.first_sample - 0.4e-3 * 40e6) < 60); // where the preamble begins: 1.5 us
    // wherever the burst begins against the buffer (a symbol in 64 steps), and with the carrier 140 kHz either way
    int good = 0;
    for (int k = 0; k < 64; k++) {
      x = elrs_burst(*m, syms, 40e6, -11.6e6 + (k % 2 ? 140e3 : -140e3), 1.0f, 100u + static_cast<uint32_t>(k),
                     0.3e-3 + k / 64.0 * m->symbol_s());
      good += dm.run(x.data(), x.size(), -11.6e6, rx) && rx == syms;
    }
    CHECK(good == 64);
    // not the next channels: a strong burst 1 MHz and 2 MHz away, and none where nothing is
    for (double away : {1e6, -1e6, 2e6, -2e6, 10.8e6}) {
      x = elrs_burst(*m, syms, 40e6, 3.4e6 + away, 0.1f, 55);
      CHECK(!dm.run(x.data(), x.size(), 3.4e6, rx));
    }
    // a strong 20 MHz wide pulse over two payload symbols: what a Wi-Fi frame on top does
    x = elrs_burst(*m, syms, 40e6, 7.4e6, 0.3f, 77);
    {
      std::mt19937 rng(5);
      std::normal_distribution<float> g(0, 3.0f); // 20 dB over the burst
      const size_t from = static_cast<size_t>((0.4e-3 + (m->preamble + 4.25 + m->fine_syms + 9) * m->symbol_s()) * 40e6);
      for (size_t i = from; i < from + static_cast<size_t>(2 * m->symbol_s() * 40e6); i++)
        x[i] += std::complex<float>(g(rng), g(rng));
    }
    const bool hit = dm.run(x.data(), x.size(), 7.4e6, rx) && bytes_from_symbols(rx.data(), *m, back);
    CHECK(!hit || std::memcmp(b, back, kBytes) == 0 || seed_of(back) != seed); // the bytes, or not this link's
  }
}

// The scanner (elrs.h): two made links hopping in one span, a 250 Hz one and a 50 Hz one, in noise and
// under a wideband burst
static void elrs_packet(uint8_t b[studio::elrs::kBytes], int type, const int ch[4], uint8_t sw, uint16_t seed) {
  using namespace studio::elrs;
  std::memset(b, 0, kBytes);
  b[0] = static_cast<uint8_t>(type);
  uint64_t w = 0;
  for (int c = 0; c < 4; c++)
    w |= static_cast<uint64_t>(ch[c]) << (10 * c);
  for (int i = 0; i < 5; i++)
    b[1 + i] = static_cast<uint8_t>(w >> (8 * i));
  b[6] = sw;
  set_crc(b, seed);
}

// The narrow spans: a link that stays on one channel, each packet found at once, whole and at its time, wherever it begins
static void test_elrs_narrow(double fs, int channels) {
  using namespace studio::elrs;
  const int ch[4] = {532, 517, 12, 513};
  uint8_t b[kBytes];
  elrs_packet(b, kSticks, ch, 0x85, 0x1234);
  std::vector<std::complex<float>> noise(8192);
  std::mt19937 rng(3);
  std::normal_distribution<float> g(0, 0.1f);
  for (auto &v : noise)
    v = {g(rng), g(rng)};
  for (int rate : {50, 250}) {
    const Mode &m = *mode_for(rate);
    std::vector<int> syms;
    symbols_from_bytes(b, m, syms);
    Scanner sc;
    sc.reset(fs, 2442e6);
    CHECK(sc.channels() == channels);
    std::vector<studio::elrs::Packet> got;
    double t = 0;
    const auto nothing = [&](double secs) {
      for (const double end = t + secs; t < end;)
        t += static_cast<double>(noise.size()) / fs, sc.feed(noise.data(), noise.size(), t, 0, got);
    };
    for (size_t k = 0; k < 34; k++) {
      if (k == 17) // (a 50 Hz link can be on other channels this long)
        nothing(5);
      const double lead = m.burst_s() / 2 + static_cast<double>(k) / 32 * m.symbol_s(), at = t + lead;
      const auto x = elrs_burst(m, syms, fs, -0.6e6 + (k % 2 ? 100e3 : -100e3), 0.1f, 100u + static_cast<uint32_t>(k), lead);
      t += static_cast<double>(x.size()) / fs;
      sc.feed(x.data(), x.size(), t, 0, got);
      CHECK(got.size() == (k < 2 ? 0 : k - 1)); // (a link from its third packet)
      if (!got.empty())
        CHECK(got.back().mhz == 2441.4 && std::abs(got.back().t - at) < 2e-6 && std::memcmp(got.back().bytes, b, kBytes) == 0);
    }
    if (channels < 3) { // a burst on neither channel (2443.4 MHz, folded in): not one that was missed
      const auto x = elrs_burst(m, syms, fs, -1.1e6, 0.1f, 55, m.burst_s() / 2);
      t += static_cast<double>(x.size()) / fs;
      sc.feed(x.data(), x.size(), t, 0, got);
      nothing(0.1);
      CHECK(got.size() == 32 && sc.missed(rate) == 2); // (the link's first two)
    }
  }
}

// A strong burst, its samples given from every place within a symbol on
static void test_elrs_starts() {
  using namespace studio::elrs;
  const int ch[4] = {532, 517, 12, 513};
  uint8_t b[kBytes], r[kBytes];
  elrs_packet(b, kSticks, ch, 0x85, 0x1234);
  const Mode &m = *mode_for(250);
  std::vector<int> syms, back;
  symbols_from_bytes(b, m, syms);
  const double fs = 40e6;
  const auto x = elrs_burst(m, syms, fs, 0, 0.01f, 9, 0.15e-3);
  Demod d(m, fs);
  int bad = 0;
  for (size_t k = 0; k < static_cast<size_t>(m.symbol_s() * fs); k++)
    bad += !(d.run(x.data() + k, x.size() - k, 0, back, nullptr) && bytes_from_symbols(back.data(), m, r) && !std::memcmp(r, b, kBytes));
  CHECK(bad == 0);
}

static void test_elrs_scanner(double fs, double centre, int channels) {
  using namespace studio::elrs;
  const double secs = 0.45;
  std::vector<std::complex<float>> x(static_cast<size_t>(secs * fs));
  {
    std::mt19937 rng(3);
    const float per = static_cast<float>(std::sqrt(fs / 40e6)); // (the same noise in a channel at any rate)
    std::normal_distribution<float> g(0, 0.2f * per); // a burst of amplitude 1: 28 dB over the noise in its channel
    for (auto &v : x)
      v = {g(rng), g(rng)};
    // a burst over the whole span, 10 dB over a link's bursts, for 3 ms (a Wi-Fi frame: what is under it is lost)
    std::normal_distribution<float> wide(0, 2.2f * per);
    for (size_t i = static_cast<size_t>(0.2 * fs); i < static_cast<size_t>(0.203 * fs); i++)
      x[i] += std::complex<float>(wide(rng), wide(rng));
  }
  struct Sent {
    double t, mhz;
    int rate, type, ch3;
  };
  std::vector<Sent> sent;
  const int sticks[4] = {532, 517, 12, 513};
  const uint16_t seedA = 0x1234, seedB = 0x0abc;
  std::mt19937 hop(11);
  const auto link = [&](int rate, uint16_t seed, double t0, float amp) {
    const Mode &m = *mode_for(rate);
    double mhz = 0;
    for (int k = 0; t0 + k / static_cast<double>(rate) + m.burst_s() + 1e-3 < secs; k++) {
      if (k % m.hop_every == 0)
        mhz = 2400.4 + static_cast<int>(hop() % 80); // (at 40 MHz about half of them outside this span)
      const double t = t0 + k / static_cast<double>(rate), off = mhz * 1e6 - centre;
      if (std::abs(off) > fs / 2 - 1e6)
        continue;
      const int type = k % 4 == 3 ? kTelemetry : kSticks;
      int ch[4] = {sticks[0], sticks[1], 12 + k, sticks[3]}; // (the throttle counts the packets)
      uint8_t b[kBytes];
      elrs_packet(b, type, ch, static_cast<uint8_t>(0x80 | (k % 7) << 3 | 5), seed);
      std::vector<int> syms;
      symbols_from_bytes(b, m, syms);
      const auto y = elrs_burst(m, syms, fs, off + 40e3, 0, 1, 0);
      const size_t at = static_cast<size_t>(t * fs);
      const float a = type == kTelemetry ? amp * 0.5f : amp; // the receiver is further away
      for (size_t i = 0; i < y.size() && at + i < x.size(); i++)
        x[at + i] += a * y[i];
      sent.push_back({t, mhz, rate, type, ch[2]});
    }
  };
  link(250, seedA, 0.0101, 1.0f);
  link(50, seedB, 0.0123, 0.7f);
  Scanner sc;
  sc.reset(fs, centre);
  CHECK(sc.channels() == channels);
  std::vector<studio::elrs::Packet> got;
  for (size_t i = 0; i < x.size(); i += 8192) {
    const size_t n = std::min<size_t>(8192, x.size() - i);
    sc.feed(x.data() + i, n, static_cast<double>(i + n) / fs, 1000 + static_cast<double>(i + n) / fs, got);
  }
  int nA = 0, nB = 0, sentA = 0, sentB = 0, wrong = 0;
  for (const Sent &s : sent)
    (s.rate == 250 ? sentA : sentB)++;
  for (const studio::elrs::Packet &p : got) {
    const Sent *s = nullptr;
    for (const Sent &q : sent)
      if (std::abs(q.t - p.t) < 60e-6 && std::abs(q.mhz - p.mhz) < 0.01)
        s = &q;
    int ch[4];
    sticks_of(p.bytes, ch);
    const bool ok = s && p.rate_hz == s->rate && p.seed == (s->rate == 250 ? seedA : seedB) && packet_type(p.bytes) == s->type &&
                    ch[2] == s->ch3 && std::abs(p.t_utc - 1000 - p.t) < 1e-9 && std::abs(p.dur_us - mode_for(s->rate)->burst_s() * 1e6) < 80;
    if (!ok)
      wrong++;
    else
      (s->rate == 250 ? nA : nB)++;
    if (ok && s->type == kSticks)
      CHECK(p.db > 24 && p.db < 32);
  }
  CHECK(wrong == 0);
  // all of them but each link's first two (a link from its third packet), what the wide burst and the other
  // link's bursts on the same or the next channel cover, and what starts before the floors have settled
  CHECK(sentA > 40 && nA >= sentA - 8);
  CHECK(sentB > 8 && nB >= sentB - (channels > 40 ? 4 : 3));
  CHECK(sc.missed(250) >= 2 && sc.missed(250) <= 10 && sc.missed(50) >= 2 && sc.missed(50) <= 5 && sc.missed(150) == 0);
  // a hole in the samples: the links stay known, the next packet counts at once
  {
    const uint64_t before = sc.missed(250);
    sc.gap();
    std::vector<studio::elrs::Packet> more;
    const size_t from = static_cast<size_t>(0.25 * fs) + 5;
    for (size_t i = from; i < from + static_cast<size_t>(0.1 * fs); i += 8192)
      sc.feed(x.data() + i, 8192, static_cast<double>(i + 8192) / fs, 0, more);
    int a = 0;
    for (const auto &p : more)
      a += p.seed == seedA;
    int in = 0;
    for (const Sent &q : sent)
      in += q.rate == 250 && q.t > 0.251 && q.t < 0.345;
    CHECK(in >= 6 && a >= in - 1 && sc.missed(250) <= before + 2);
  }
  Scanner two;
  two.reset(40e6, 2422e6);
  const int lower = two.channels();
  two.reset(40e6, 2462e6);
  CHECK(lower == 40 && two.channels() == 38); // 2402.4 .. 2441.4 and 2442.4 .. 2479.4: 78 of the 80
  // 20 MS/s, and a span with no channel of the band in it
  sc.reset(20e6, 2440e6);
  CHECK(sc.channels() == 20);
  sc.reset(40e6, 5190e6);
  CHECK(sc.channels() == 0);
}

// test_core --elrs FILE: the ExpressLRS links in a recording
static int elrs_scan(const char *path) {
  using namespace studio::elrs;
  const Recording rec(path);
  Scanner sc;
  sc.reset(rec.fs, rec.fc);
  std::vector<studio::elrs::Packet> got;
  double secs = 0;
  const uint64_t done = rec.each([&](const std::complex<float> *x, size_t n, uint64_t so_far) {
    const auto t0 = std::chrono::steady_clock::now();
    sc.feed(x, n, static_cast<double>(so_far) / rec.fs, static_cast<double>(so_far) / rec.fs, got);
    secs += std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  });
  std::printf("%.2f s of %.0f MS/s at %.1f MHz (%d channels): %zu packets, %llu bursts missed (scanned in %.2f s, %.1fx real time)\n",
              static_cast<double>(done) / rec.fs, rec.fs / 1e6, rec.fc / 1e6, sc.channels(), got.size(),
              static_cast<unsigned long long>(sc.missed(50) + sc.missed(250)), secs, static_cast<double>(done) / rec.fs / secs);
  std::map<std::string, int> by;
  std::map<int, std::vector<float>> level;
  for (const studio::elrs::Packet &p : got) {
    char k[64];
    static const char *const types[] = {"sticks", "data", "sync", "telemetry"};
    std::snprintf(k, sizeof k, "link %04x  %3d Hz  %s", p.seed, p.rate_hz, types[packet_type(p.bytes)]);
    by[k]++;
    level[packet_type(p.bytes) == kTelemetry].push_back(p.db);
  }
  for (const auto &[k, n] : by)
    std::printf("  %-34s %d\n", k.c_str(), n);
  for (auto &[rx, v] : level) {
    std::sort(v.begin(), v.end());
    std::printf("  %s: median %.1f dB over the floor\n", rx ? "receiver" : "transmitter", v[v.size() / 2]);
  }
  for (auto p = got.rbegin(); p != got.rend(); ++p)
    if (packet_type(p->bytes) == kSticks) {
      int ch[4];
      sticks_of(p->bytes, ch);
      std::printf("  last sticks %d %d %d %d, switch byte %02x\n", ch[0], ch[1], ch[2], ch[3], p->bytes[6]);
      break;
    }
  return 0;
}

static void test_tx_signal() {
  TxSignal tone; // 0.1 MHz at 5 MS/s: 7.2 degrees a sample, on through a read's end and its own
  std::vector<int16_t> a(2 * 37), b(2 * 37);
  CHECK(tone.read(a) && tone.read(b));
  a.insert(a.end(), b.begin(), b.end());
  for (size_t i = 0; i + 3 < a.size(); i += 2) {
    const std::complex<double> x(a[i], a[i + 1]), y(a[i + 2], a[i + 3]);
    CHECK(std::abs(std::abs(x) - kTxPeak) < 2 && std::abs(std::arg(y / x) - 2 * M_PI / 50) < 1e-3);
  }
  const auto dir = std::filesystem::temp_directory_path() / ("wsdr-tx-" + std::to_string(getpid()));
  std::filesystem::create_directories(dir);
  const auto put = [&](const std::string &name, const std::string &global, const std::vector<int16_t> &iq) {
    std::ofstream(dir / (name + ".sigmf-meta")) << "{\"global\":" << global << ",\"captures\":[],\"annotations\":[]}";
    std::ofstream(dir / (name + ".sigmf-data"), std::ios::binary).write(reinterpret_cast<const char *>(iq.data()), static_cast<std::streamsize>(iq.size() * 2));
  };
  const auto global = [](const std::string &type, const std::string &rate) { return "{\"core:datatype\":\"" + type + "\",\"core:sample_rate\":" + rate + "}"; };
  const std::vector<int16_t> iq = {100, 0, 0, -200, 300, 400}; // strongest: 500
  put("good", global("ci16_le", "5000000"), iq);
  put("zeros", global("ci16_le", "2500000"), {0, 0, 0, 0});
  put("fast", global("ci16_le", "40000000"), iq);
  put("slow", global("ci16_le", "100000"), iq);
  put("floats", global("cf32_le", "5000000"), iq);
  put("text", global("ci16_le", "\"5000000\""), iq);
  put("broken", "[", iq);
  put("empty", global("ci16_le", "5000000"), {});
  const auto files = tx_files(dir.string());
  CHECK(files.size() == 2 && files[0].name == "zeros" && files[1].name == "good");
  CHECK(files[1].rate == 5e6 && std::abs(files[1].seconds - 3 / 5e6) < 1e-12);
  CHECK(tx_files((dir / "none").string()).empty());
  TxSignal f(dir.string(), "good", 10); // repeats, scaled to the peak
  std::vector<int16_t> c(2 * 4);
  CHECK(f.read(c) && f.rate() == 5e6);
  CHECK(c[0] == 1638 && c[1] == 0 && c[3] == -3277 && c[4] == 4915 && c[5] == 6554 && c[6] == 1638);
  CHECK(f.read(c) && c[1] == -3277); // (goes on where it was)
  for (const char *n : {"zeros", "fast", "../good", "none"}) {
    bool threw = false;
    try {
      TxSignal x(dir.string(), n, 1);
    } catch (const std::runtime_error &) {
      threw = true;
    }
    CHECK(threw);
  }
  put("good", global("ci16_le", "5000000"), {100, 0, 0, -200, 300, 400, 4000, 0}); // it grew, stronger: not above the peak
  CHECK(f.read(c) && *std::max_element(c.begin(), c.end()) == kTxPeak);
  std::filesystem::resize_file(dir / "good.sigmf-data", 0); // emptied while it is sent: an end, not a loop
  std::vector<int16_t> d(2 * 100000);
  CHECK(!f.read(d));
  std::filesystem::remove_all(dir);
}

// The steps. Each runs in a process of its own, as many at a time as there are CPUs: one after the other they took
// over 10 minutes under qemu (scripts/build-node.sh arm64).
static const struct {
  const char *name;
  void (*run)();
} kSteps[] = {
    {"channels", test_channels},
    {"elrs", test_elrs},
    {"elrs_starts", test_elrs_starts},
    {"elrs_narrow 2.5e6, 2", [] { test_elrs_narrow(2.5e6, 2); }}, // an 8812BU on a slow USB 2 host
    {"elrs_narrow 5e6, 4", [] { test_elrs_narrow(5e6, 4); }},
    {"elrs_narrow 10e6, 10", [] { test_elrs_narrow(10e6, 10); }},
    {"elrs_scanner 40e6, 2440e6, 40", [] { test_elrs_scanner(40e6, 2440e6, 40); }}, // 2420.4 .. 2459.4
    {"elrs_scanner 80e6, 2442e6, 78", [] { test_elrs_scanner(80e6, 2442e6, 78); }}, // 2402.4 .. 2479.4: an MT7922
    {"spectrum_tone true", [] { test_spectrum_tone(true); }},
    {"spectrum_tone false", [] { test_spectrum_tone(false); }},
    {"offgrid", test_offgrid},
    {"level_vs_fft", test_level_vs_fft},
    {"reduce_and_frame", test_reduce_and_frame},
    {"row_golden", test_row_golden},
    {"step_hold", test_step_hold},
    {"lan_auth", test_lan_auth},
    {"retag", test_retag},
    {"node_clock", test_node_clock},
    {"planner", test_planner},
    {"recorder", test_recorder},
    {"gapped", test_gapped},
    {"light", test_light},
    {"light_beacon", test_light_beacon},
    {"light_runs", test_light_runs},
    {"one_path_run", test_one_path_run},
    {"crop", test_crop},
    {"wifi_frames", test_wifi_frames},
    {"wifi_6ghz", test_wifi_6ghz},
    {"wifi_points", test_wifi_points},
    {"ht_points", test_ht_points},
    {"ssid_text", test_ssid_text},
    {"espnow_parse", test_espnow_parse},
    {"espnow_air", test_espnow_air},
    {"dsss_beacon", test_dsss_beacon},
    {"signals", test_signals},
    {"video", test_video},
    {"video_follow", test_video_follow},
    {"sample_pool", test_sample_pool},
    {"tap", test_tap},
    {"tap_backlog", test_tap_backlog},
    {"video_tap", test_video_tap},
    {"field_merge", test_field_merge},
    {"field_merge_strips", test_field_merge_strips},
    {"line_quality", test_line_quality},
    {"video_merge", test_video_merge},
    {"video_merge_lead_lost", test_video_merge_lead_lost},
    {"ble", test_ble},
    {"tx_signal", test_tx_signal},
};

static int run_steps() {
  const unsigned cpus = std::max(1u, std::thread::hardware_concurrency());
  std::map<pid_t, const char *> running;
  int failed = 0;
  const auto wait_one = [&] {
    int st = 0;
    const pid_t pid = wait(&st);
    if (!WIFEXITED(st) || WEXITSTATUS(st)) { // (a crash counts too)
      std::printf("FAILED: %s\n", running[pid]);
      failed++;
    }
    running.erase(pid);
  };
  for (const auto &s : kSteps) {
    if (running.size() >= cpus)
      wait_one();
    std::fflush(stdout);
    const pid_t pid = fork(); // (no thread runs yet)
    if (pid < 0) {
      std::perror("fork");
      return 1;
    }
    if (!pid) {
      s.run();
      std::exit(g_fail ? 1 : 0);
    }
    running[pid] = s.name;
  }
  while (!running.empty())
    wait_one();
  return failed;
}

int main(int argc, char **argv) {
  if (argc > 3 && std::string(argv[1]) == "--video")
    return video_scan(argv[2], std::atof(argv[3]), argc > 4 ? argv[4] : nullptr);
  if (argc > 2 && std::string(argv[1]) == "--wifi")
    return wifi_scan(argv[2]);
  if (argc > 2 && std::string(argv[1]) == "--elrs")
    return elrs_scan(argv[2]);
  if (argc > 1 && std::string(argv[1]) == "--bench")
    return bench();
  const int failed = run_steps();
  std::printf(failed ? "%d of the steps FAILED\n" : "all tests passed\n", failed);
  return failed ? 1 : 0;
}
