// fpvDROID front end: a stream's chunks, each with the samples before it in front, in one piece: for what reads back
// over a chunk's start.
#pragma once
#include <cstddef>
#include <cstring>
#include <vector>

namespace kp {

template <class T, int kFront>
class WithHistory {
public:
  WithHistory() = default;
  explicit WithHistory(int most) : _v(static_cast<size_t>(kFront + most)) {}  // most: a chunk, at most
  // The place for the next chunk, of n samples, with the end of the last one in front of it: at [-kFront, 0).
  T *next(int n) {
    std::memmove(_v.data(), _v.data() + _last, kFront * sizeof(T));
    _last = n;
    return _v.data() + kFront;
  }
  // The next chunk, copied there.
  T *take(const T *x, int n) {
    T *to = next(n);
    std::memcpy(to, x, static_cast<size_t>(n) * sizeof(T));
    return to;
  }
  // A stream that starts anew: where its first chunk will be, for whoever has what came before that to put it in front.
  T *anew() {
    _last = 0;
    return _v.data() + kFront;
  }

private:
  std::vector<T> _v;
  int _last = 0;  // the last chunk's samples
};

}  // namespace kp
