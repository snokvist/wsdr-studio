// fpvDROID: a stretch of the stream as FrontEnd::demod() takes it, in the adapter's counts (2048 at full scale): in
// 32-bit floats, or in 16-bit ones (half.h) where whoever fills it and the front end both count in those
// (FrontEnd::takes_halves()). It says itself which of the two it holds, so that nobody in between has to know.
#pragma once

#include <complex>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace kp {

using cf = std::complex<float>;

struct IqBlock {
  std::vector<cf> iq;          // in 32-bit floats: I and Q in turn; or, where `half` says so,
  std::vector<uint16_t> r, i;  // in 16-bit ones, as their bits: every I, every Q
  bool half = false;

  // For whoever fills it, first of all: n samples, of the one kind or the other. (What was there is not cleared, and
  // both keep their storage: the kinds may take turns from one bank to the next.)
  std::vector<cf> &as_floats(size_t n) {
    half = false;
    iq.resize(n);
    return iq;
  }
  void as_halves(size_t n) {
    half = true;
    r.resize(n);
    i.resize(n);
  }
  size_t size() const { return half ? r.size() : iq.size(); }
};

}  // namespace kp
