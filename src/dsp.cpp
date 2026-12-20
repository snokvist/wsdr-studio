// SPDX-License-Identifier: GPL-2.0-only
#include "dsp.h"

#include <atomic>
#include "stream_cu.h" // la_i/la_q, path_b_i/path_b_q

#include <fftw3.h>

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>

#include <fcntl.h>
#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>

extern char **environ;

namespace studio {

std::mutex &fftw_plan_mutex() {
  static std::mutex m;
  return m;
}

constexpr int kFftMin = 1024, kFftMax = 16384; // the FFT sizes configure() allows (powers of 2)
static std::atomic<bool> s_warm{false}; // warm_plans() is done: a Path planned before it replans once

struct Spectrum::Path {
  int index = 0;
  wsdr::DcBlock dc;
  fftwf_complex *in = nullptr, *out = nullptr;
  fftwf_plan plan = nullptr;
  int fill = 0;                   // samples in `in`
  int skip = 0, turn = 0;         // DspConfig::light: samples to leave out before the next FFT; its place in the round
  std::vector<float> sum, max;    // linear power per DISPLAY bin (fftshifted, <= kMaxBins)
  std::vector<float> one;         // this FFT's power per display bin
  int count = 0;                  // FFTs in the current row
  double row_samples = 0;         // samples consumed in the current row
  double row_t0 = 0;              // gapped runs: when the current row started (clock)

  int n = 0;                      // FFT size
  bool warm = false;              // planned after warm_plans(): from its wisdom when it has this size

  Path(int idx, int n_) : index(idx), n(n_) {
    std::lock_guard<std::mutex> l(fftw_plan_mutex());
    in = fftwf_alloc_complex(n);
    out = fftwf_alloc_complex(n);
    replan();
    const int bins = std::min(n, kMaxBins);
    sum.assign(bins, 0.f);
    max.assign(bins, 0.f);
    one.assign(bins, 0.f);
  }
  // a measured plan (about half the time of an estimated one) when its wisdom is there (see
  // warm_plans; on the DSP thread a measurement itself would stall the stream), else an estimate
  void replan() { // (the plan mutex held)
    if (plan)
      fftwf_destroy_plan(plan);
    warm = s_warm.load(std::memory_order_acquire);
    plan = fftwf_plan_dft_1d(n, in, out, FFTW_FORWARD, FFTW_MEASURE | FFTW_WISDOM_ONLY);
    if (!plan)
      plan = fftwf_plan_dft_1d(n, in, out, FFTW_FORWARD, FFTW_ESTIMATE);
  }
  ~Path() {
    std::lock_guard<std::mutex> l(fftw_plan_mutex());
    fftwf_destroy_plan(plan);
    fftwf_free(in);
    fftwf_free(out);
  }
};

Spectrum::Spectrum() { rebuild(); }
Spectrum::~Spectrum() = default;

static void measure_size(int n) {
  fftwf_complex *in = fftwf_alloc_complex(n), *out = fftwf_alloc_complex(n);
  if (fftwf_plan p = fftwf_plan_dft_1d(n, in, out, FFTW_FORWARD, FFTW_MEASURE))
    fftwf_destroy_plan(p); // (its wisdom stays with the process)
  fftwf_free(in);
  fftwf_free(out);
}

std::string Spectrum::measure_plans() {
  for (int n = kFftMin; n <= kFftMax; n <<= 1)
    measure_size(n);
  char *w = fftwf_export_wisdom_to_string();
  std::string r = w ? w : "";
  std::free(w);
  return r;
}

// The measuring holds FFTW's planner, one per process, for a second or so per size on a desktop and
// 10-25 s on the Cardputer Zero's Cortex-A53. A DSP thread that needs a plan meanwhile (a new path, the
// signal finder) would wait, and its rows with it; so a child process (this program, --measure-fft)
// measures, and this one only imports its wisdom.
// Where this host's measured plans are kept (empty: nowhere): they hold for this CPU model, so the file
// is named after it. Another FFTW's wisdom does not import: measured again. (Not fftwf_version in the
// name: a binary built against another FFTW reads it with a warning.)
static std::string wisdom_file() {
  if (Spectrum::wisdom_dir.empty())
    return {};
  std::ifstream ci("/proc/cpuinfo");
  std::string line, cpu;
  while (std::getline(ci, line)) // (the first core's model: x86 "model name", Arm "CPU implementer/part")
    if ((line.rfind("model name", 0) == 0 || line.rfind("CPU implementer", 0) == 0 || line.rfind("CPU part", 0) == 0) &&
        cpu.find(line) == std::string::npos)
      cpu += line + "\n";
  char h[17];
  std::snprintf(h, sizeof h, "%016zx", std::hash<std::string>{}(cpu));
  return Spectrum::wisdom_dir + "/fftw-wisdom-v1-" + h; // (v: the sizes and flags measure_plans measures)
}

// wisdom that imports and holds a measured plan for every size configure() allows
static bool import_wisdom(const std::string &w) {
  std::lock_guard<std::mutex> l(fftw_plan_mutex());
  if (w.empty() || !fftwf_import_wisdom_from_string(w.c_str()))
    return false;
  for (int n = kFftMin; n <= kFftMax; n <<= 1) {
    fftwf_complex *in = fftwf_alloc_complex(n), *out = fftwf_alloc_complex(n);
    const fftwf_plan p = fftwf_plan_dft_1d(n, in, out, FFTW_FORWARD, FFTW_MEASURE | FFTW_WISDOM_ONLY);
    if (p)
      fftwf_destroy_plan(p);
    fftwf_free(in);
    fftwf_free(out);
    if (!p)
      return false;
  }
  return true;
}

void Spectrum::warm_plans() {
  const std::string cache = wisdom_file();
  {
    std::ifstream f(cache);
    std::stringstream ss;
    ss << f.rdbuf();
    if (import_wisdom(ss.str())) { // (measured on an earlier start: a slow host measures once, not each time)
      s_warm.store(true, std::memory_order_release);
      return;
    }
  }
  if (!measure_in_child) { // (a program that is not wsdr-studiod: here, a size at a time)
    for (int n = kFftMin; n <= kFftMax; n <<= 1) {
      std::lock_guard<std::mutex> l(fftw_plan_mutex());
      measure_size(n);
    }
    s_warm.store(true, std::memory_order_release);
    return;
  }
  std::string w;
  int fd[2];
  if (pipe2(fd, O_CLOEXEC) == 0) {
    posix_spawn_file_actions_t fa;
    posix_spawn_file_actions_init(&fa);
    posix_spawn_file_actions_adddup2(&fa, fd[1], 1); // (the child's stdout: dup2 drops close-on-exec)
    char a0[] = "wsdr-studiod", a1[] = "--measure-fft";
    char *argv[] = {a0, a1, nullptr};
    pid_t pid;
    const int rc = posix_spawn(&pid, "/proc/self/exe", &fa, nullptr, argv, environ);
    posix_spawn_file_actions_destroy(&fa);
    close(fd[1]);
    if (rc == 0) {
      char b[4096];
      for (ssize_t n; (n = read(fd[0], b, sizeof b)) != 0;)
        if (n > 0)
          w.append(b, static_cast<size_t>(n));
        else if (errno != EINTR)
          break;
      int st = 0;
      while (waitpid(pid, &st, 0) < 0 && errno == EINTR) {
      }
      if (!WIFEXITED(st) || WEXITSTATUS(st) != 0)
        w.clear();
    }
    close(fd[0]);
  }
  if (!import_wisdom(w)) {
    std::fprintf(stderr, "wsdr-studiod: no measured FFT plans: estimated ones (about twice the CPU)\n");
  } else if (!cache.empty()) { // kept for the next start (written whole, then renamed: never half a file)
    std::error_code ec;
    std::filesystem::create_directories(std::filesystem::path(cache).parent_path(), ec);
    const std::string tmp = cache + ".tmp";
    std::ofstream f(tmp);
    f << w;
    f.close();
    if (f.good())
      std::filesystem::rename(tmp, cache, ec);
    else
      std::filesystem::remove(tmp, ec);
  }
  s_warm.store(true, std::memory_order_release);
}

void Spectrum::configure(const DspConfig &c) {
  DspConfig n = c;
  int f = kFftMin;
  while (f < n.fft && f < kFftMax)
    f <<= 1;
  n.fft = f;
  n.rows_per_s = std::clamp(n.rows_per_s, 1.0, 30.0);
  if (!(n.paths & 3))
    n.paths = 1;
  const bool same = n.fft == _req_fft && n.paths == _c.paths && !_paths.empty();
  _c = n;
  _req_fft = n.fft;
  if (_gapped)
    _c.fft = std::min(_c.fft, kGappedMaxFft);
  if (!same) // (a change of the row rate, DC block or the Wi-Fi finder keeps the plans and the rows)
    rebuild();
  else if (_fs > 0) // (a faster row rate: the samples already in the row count for one row, not many)
    for (auto &p : _paths)
      p->row_samples = std::min(p->row_samples, _fs / _c.rows_per_s);
}

void Spectrum::rebuild() {
  const int n = _c.fft;
  _win.resize(n);
  double s = 0;
  for (int i = 0; i < n; i++) {
    _win[i] = static_cast<float>(0.5 - 0.5 * std::cos(2 * M_PI * i / n));
    s += _win[i];
  }
  // Full-scale complex sine (amplitude 2048 LSB) -> |X| = 2048 * sum(w) -> 0 dBFS.
  _norm = static_cast<float>(1.0 / (2048.0 * 2048.0 * s * s));
  _paths.clear();
  for (int p = 0; p < 2; p++)
    if (_c.paths & (1 << p))
      _paths.push_back(std::make_unique<Path>(p, n));
  _gen = ~0u; // re-init on the next bank
}

void Spectrum::reset(const wsdr::BankMeta &m) {
  _gapped = m.gapped;
  const int want = _gapped ? std::min(_req_fft, kGappedMaxFft) : _req_fft;
  if (want != _c.fft) {
    _c.fft = want;
    rebuild();
  }
  const double now = clock();
  _gen = m.gen;
  _fs = m.fs;
  _freq = m.centre_hz; // hardware band; see the header
  // (the DC block keeps its state across a gapped run's gaps: the DC offset drifts far more slowly)
  for (auto &p : _paths) {
    p->dc = wsdr::DcBlock();
    p->fill = p->skip = p->turn = 0;
    p->count = 0;
    p->row_samples = 0;
    p->row_t0 = now;
    std::fill(p->sum.begin(), p->sum.end(), 0.f);
    std::fill(p->max.begin(), p->max.end(), 0.f);
  }
}

void Spectrum::unpack(const uint8_t *bank, size_t samples, int path, bool cu, wsdr::cf *out) {
  for (size_t i = 0; i < samples; i++) {
    uint64_t w;
    std::memcpy(&w, bank + 8 * i, 8);
    if (path == 0)
      out[i] = wsdr::cf(static_cast<float>(wsdr::la_i(w)), static_cast<float>(wsdr::la_q(w)));
    else
      out[i] = wsdr::cf(static_cast<float>(wsdr::path_b_i(w, cu)), static_cast<float>(wsdr::path_b_q(w, cu)));
  }
}

void Spectrum::process(const uint8_t *bank, size_t bytes, const wsdr::BankMeta &meta,
                       const std::function<void(const Row &)> &emit) {
  if (meta.gen != _gen)
    reset(meta);
  const size_t ns = bytes / 8;
  _tmp.resize(ns);
  const int n = _c.fft;
  const double row_len = _fs / _c.rows_per_s;
  const int every = _c.light && !_gapped ? std::max(1, static_cast<int>(std::lround(_fs / kLightFs))) : 1;
  for (auto &pp : _paths) {
    Path &p = *pp;
    // a run with path A only (the MT7922 from 80 MS/s up): path A also when path B alone is asked for
    const int from = meta.paths < 2 ? 0 : p.index;
    if (from != p.index && _paths.size() > 1)
      continue;
    if (p.skip > 0) { // (they count for the row's time)
      p.skip -= static_cast<int>(ns);
      p.row_samples += static_cast<double>(ns);
      continue;
    }
    if (!p.warm && s_warm.load(std::memory_order_acquire)) { // (the first paths are built before the
      std::lock_guard<std::mutex> l(fftw_plan_mutex());         //  warm-up is done)
      p.replan();
    }
    unpack(bank, ns, from, meta.cu, _tmp.data());
    if (_c.dc_remove)
      p.dc.process(_tmp.data(), ns);
    size_t i = 0;
    while (i < ns) {
      const size_t take = std::min<size_t>(ns - i, static_cast<size_t>(n - p.fill));
      for (size_t k = 0; k < take; k++) {
        const float w = _win[p.fill + k];
        p.in[p.fill + k][0] = _tmp[i + k].real() * w;
        p.in[p.fill + k][1] = _tmp[i + k].imag() * w;
      }
      p.fill += static_cast<int>(take);
      i += take;
      p.row_samples += static_cast<double>(take);
      if (p.fill < n)
        continue;
      p.fill = 0;
      fftwf_execute(p.plan);
      _ffts++;
      // Power per display bin for this FFT (fftshift; above kMaxBins, `dec` FFT bins summed), then the
      // row's average (sum) and peak (max) both from those same values: one unit for both traces.
      const int bins = std::min(n, kMaxBins);
      const int dec = n / bins;
      float *one = p.one.data(), *sum = p.sum.data(), *mx = p.max.data();
      std::fill(p.one.begin(), p.one.end(), 0.f);
      // (n and dec are powers of two: a mask and a shift, not a modulo and a divide per sample)
      const int mask = n - 1, half = n / 2, sh = __builtin_ctz(static_cast<unsigned>(dec));
      for (int k = 0; k < n; k++) {
        const float re = p.out[k][0], im = p.out[k][1];
        one[((k + half) & mask) >> sh] += re * re + im * im;
      }
      for (int b = 0; b < bins; b++) {
        sum[b] += one[b];
        if (one[b] > mx[b])
          mx[b] = one[b];
      }
      p.count++;
      if (_gapped ? clock() - p.row_t0 < 1.0 / _c.rows_per_s : p.row_samples < row_len)
        continue;
      // Emit: dB once per display bin.
      Row r;
      r.path = from;
      r.seq = _seq++;
      r.gen = static_cast<uint8_t>(_gen & 0xff);
      r.gapped = _gapped;
      r.df = _fs / n * dec;
      r.f0 = _freq - _fs / 2 + (_fs / n) * (dec - 1) / 2.0;
      int b0 = 0, b1 = bins; // [b0, b1): the whole band, or the crop window
      if (_crop_hi > _crop_lo) {
        b0 = std::clamp(static_cast<int>(std::ceil((_crop_lo - r.f0) / r.df - 1e-6)), 0, bins);
        b1 = std::clamp(static_cast<int>(std::floor((_crop_hi - r.f0) / r.df + 1e-6)) + 1, b0, bins);
        if (b1 - b0 < 2) { // the window is not in this band: send the band (never an empty row)
          b0 = 0;
          b1 = bins;
        } else {
          r.f0 += b0 * r.df;
          r.offset = true;
        }
      }
      r.avg.resize(b1 - b0);
      r.max.resize(b1 - b0);
      const float inv = _norm / static_cast<float>(p.count);
      for (int b = b0; b < b1; b++) {
        r.avg[b - b0] = 10.f * std::log10(sum[b] * inv + 1e-20f);
        r.max[b - b0] = 10.f * std::log10(mx[b] * _norm + 1e-20f);
      }
      emit(r);
      std::fill(p.sum.begin(), p.sum.end(), 0.f);
      std::fill(p.max.begin(), p.max.end(), 0.f);
      p.count = 0;
      p.row_samples = _gapped ? 0 : p.row_samples - row_len; // (the remainder counts: rows then average rows_per_s)
      if (_gapped)
        p.row_t0 = clock();
    }
    // One bank (or FFT, if longer) of every `every`, a place later each round: a fixed place stays in step with
    // Wi-Fi beacons (102.4 ms is a whole number of rounds), which would then be missed for seconds on end.
    if (p.fill == 0) {
      p.turn = (p.turn + 1) % every;
      p.skip = p.turn ? every * std::max(n, static_cast<int>(ns)) : 0;
    }
  }
}

} // namespace studio
