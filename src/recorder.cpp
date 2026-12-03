// SPDX-License-Identifier: GPL-2.0-only
#include "recorder.h"

#include <cstdio>
#include <ctime>
#include <filesystem>
#include <system_error>

namespace studio {

std::string start_recording(wsdr::Recorder &rec, const std::string &dir, wsdr::RecOpts o) {
  std::filesystem::create_directories(dir);
  const std::time_t now = std::time(nullptr);
  std::tm tm{};
  gmtime_r(&now, &tm);
  char stamp[32], name[160];
  std::strftime(stamp, sizeof stamp, "%Y%m%d-%H%M%S", &tm);
  const bool b = o.format != wsdr::RecFormat::pk48 && o.path == wsdr::RecPath::b; // (pk48 holds every path)
  std::snprintf(name, sizeof name, "wsdr-%s-%.3fMHz-%gMsps%s", stamp, o.centre_hz / 1e6, o.fs / 1e6, b ? "-B" : "");
  o.exclusive = true;
  for (int n = 1;; n++) {
    o.prefix = (std::filesystem::path(dir) / name).string() + (n > 1 ? "-" + std::to_string(n) : "");
    try {
      return rec.start(o);
    } catch (const std::system_error &e) {
      if (e.code() != std::errc::file_exists || n >= 99)
        throw;
    }
  }
}

} // namespace studio
