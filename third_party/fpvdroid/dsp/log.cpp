#include "log.h"

#include <atomic>
#include <cstdio>

namespace kp {
namespace {
std::atomic<LogSink> g_sink{nullptr};
std::atomic<bool> g_debug{false};
}  // namespace

void set_log_sink(LogSink s) { g_sink = s; }
void set_log_debug(bool on) { g_debug = on; }

void logf(LogLevel l, const char *fmt, ...) {
  if (l == LogLevel::Debug && !g_debug) return;
  char buf[1024];
  va_list ap;
  va_start(ap, fmt);
  std::vsnprintf(buf, sizeof buf, fmt, ap);
  va_end(ap);
  static const char *tag[] = {"D", "I", "W", "E"};
  if (LogSink s = g_sink) s(l, buf);
  else std::fprintf(stderr, "[fpvdroid %s] %s\n", tag[static_cast<int>(l)], buf);
}
}  // namespace kp
