// SPDX-License-Identifier: GPL-2.0-only
#include "tx.h"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <stdexcept>

#include <nlohmann/json.hpp>

#include "receiver.h"

namespace studio {

std::vector<double> tx_frequencies(const wsdr::RxCaps &caps) {
  if (!caps.tx || caps.pid != wsdr::kPidMt7922) // (an MT7921 can too, in the library: not tried here)
    return {};
  return {2422e6, 2437e6, 2452e6, 5745e6, 5765e6, 5785e6, wsdr::Receiver::kTxHz, 5825e6};
}

namespace fs = std::filesystem;

std::vector<TxFile> tx_files(const std::string &dir) {
  std::vector<TxFile> v;
  std::error_code ec;
  for (fs::directory_iterator it(dir, ec), end; !ec && it != end; it.increment(ec)) {
    const fs::path meta = it->path();
    std::error_code e;
    if (meta.extension() != ".sigmf-meta")
      continue;
    const auto bytes = fs::file_size(fs::path(meta).replace_extension(".sigmf-data"), e);
    if (e || bytes < 4)
      continue;
    double rate = 0;
    try {
      std::ifstream f(meta);
      const auto g = nlohmann::json::parse(f).at("global");
      if (g.at("core:datatype") != "ci16_le" || g.value("core:num_channels", 1) != 1)
        continue;
      rate = g.at("core:sample_rate").get<double>();
    } catch (const std::exception &) { // (not a SigMF file we can read)
      continue;
    }
    if (rate >= kTxMinFileRate && rate <= kTxMaxFileRate)
      v.push_back({meta.stem().string(), rate, static_cast<double>(bytes / 4) / rate});
  }
  std::sort(v.begin(), v.end(), [](const TxFile &a, const TxFile &b) { return a.name > b.name; });
  return v;
}

TxSignal::TxSignal() {
  for (int k = 0; k < 50; k++)
    for (const double x : {std::cos(2 * M_PI * k / 50), std::sin(2 * M_PI * k / 50)})
      _tone.push_back(static_cast<int16_t>(std::lround(kTxPeak * x)));
}

TxSignal::TxSignal(const std::string &dir, const std::string &name, double seconds) {
  const auto files = tx_files(dir);
  const auto f = std::find_if(files.begin(), files.end(), [&](const TxFile &x) { return x.name == name; });
  if (f == files.end()) // (so a name never leads out of dir)
    throw std::runtime_error("no such recording, or not one the card can send");
  _rate = f->rate;
  _file.open(fs::path(dir) / (name + ".sigmf-data"), std::ios::binary);
  double peak = 0;
  std::vector<int16_t> b(2 * 65536);
  for (double left = std::min(seconds, f->seconds) * _rate; left > 0; left -= 65536) {
    if (!read(b))
      throw std::runtime_error("the recording can't be read");
    for (size_t i = 0; i < b.size(); i += 2)
      peak = std::max(peak, 1.0 * b[i] * b[i] + 1.0 * b[i + 1] * b[i + 1]); // (squared)
  }
  if (peak == 0)
    throw std::runtime_error("the recording holds only zeros");
  _scale = kTxPeak / std::sqrt(peak);
  _file.clear();
  _file.seekg(0);
}

bool TxSignal::read(std::vector<int16_t> &iq) {
  if (!_tone.empty()) {
    for (int16_t &x : iq) {
      x = _tone[_pos];
      _pos = (_pos + 1) % _tone.size();
    }
    return true;
  }
  bool again = false; // started again at its end, nothing read since
  for (size_t have = 0; have < iq.size();) {
    _file.read(reinterpret_cast<char *>(iq.data() + have), static_cast<std::streamsize>((iq.size() - have) * 2));
    const size_t got = static_cast<size_t>(_file.gcount()) / 4 * 2; // (whole I,Q pairs)
    have += got;
    if (have == iq.size())
      break;
    if (_file.bad() || (again && got == 0)) // (the file was emptied meanwhile)
      return false;
    _file.clear();
    _file.seekg(0);
    again = true;
  }
  if (_scale != 1) // (1 while the constructor looks for the peak; a recording still being written may hold stronger ones later)
    for (int16_t &x : iq)
      x = static_cast<int16_t>(std::lround(std::clamp<double>(x * _scale, -kTxPeak, kTxPeak)));
  return true;
}

} // namespace studio
