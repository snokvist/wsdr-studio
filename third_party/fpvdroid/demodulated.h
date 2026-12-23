// fpvDROID front end: a block of the discriminator's output on its way from FrontEnd::demod() to FrontEnd::decode()
// (video.h), on one thread or from one to another, with all that goes with it.
#pragma once
#include <cstddef>
#include <cstdint>
#include <vector>

namespace kp {

// How a block of the stream follows on from the one before it.
struct StreamCut {
  // Samples of discriminator output lost in between: banks the adapter dropped, blocks a thread had no time for. The
  // decoder runs its grid on over them, unless they are too many (FrontEnd::torn_by).
  uint64_t lost = 0;
  bool gap = false;  // a hole of no known length: the stream was started again
  // The block this one followed is lost as well: n samples of output, `before` being how it followed on itself.
  void lose(const StreamCut &before, size_t n) {
    lost += before.lost + n;
    gap |= before.gap;
  }
};

struct Demodulated {
  // Samples [from, to) of a block of output, or of the input demod() made it of (FrontEnd::reached).
  struct Stretch {
    size_t from = 0, to = 0;
  };
  static constexpr size_t kMark = 32;

  std::vector<float> d = {};  // the discriminator's output, MHz, at FrontEnd::fs_demod()
  // For every kMark of d, are they noise more than signal (1) or not (0): what the carrier follower knows of a dropout
  // or a burst of interference, which its output does not show (carrier_strength.h). Empty: not known. (It goes with
  // its block: kept in the front end for decode(), it was a later block's, and with the decoder 4 blocks behind 3.6
  // lines in a hundred more were not found.)
  std::vector<uint8_t> noisy = {};
  StreamCut cut = {};  // the stream before it
  // Stretches of d itself lost on the way, in turn: the holes of a bank the stream handed on short, as far as they
  // reach (FrontEnd::reached). The decoder runs on over them as over samples lost before a block, whatever they hold,
  // and over the start of the next block where one reaches past d's end. Empty ones are none.
  std::vector<Stretch> holes = {};
  double t_end = 0;  // when the adapter took the last sample (steady clock, s; 0: not known), for the frames' LineTimes
};

}  // namespace kp
