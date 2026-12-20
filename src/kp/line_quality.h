// fpvDROID-style decoder module (wsdr-studio's, written to go upstream: README.md): how clean each line of a picture was, read from the IQ the decoder was given, for merging
// the pictures of several adapters on one channel (field_merge.h).
//
// An FM carrier has a constant envelope and noise has not, so the 2nd and 4th moments of the samples tell the
// carrier's power S from the noise's N (M2M4, m2m4.h). Taken over the stretch of samples a line was made of, N / S
// says how clean that line came out: above the FM threshold the picture's noise grows with it, and around and
// below the threshold far faster (sparkles, then torn lines). A burst of interference raises it over the lines it
// hits; samples that never arrived (a bank the adapter dropped, FrontEnd::lost) make it unknown, which reads as
// very noisy.
//
// The moments are kept per block of about 6.4 us with the time each block's last sample was taken (the time given
// to FrontEnd::decode with each block, on the same clock), for the last 80 ms or so. A picture's rows are
// placed in time by its LineTimes: the decoder draws its lines at an even pace between t_first and t_last.
//
// Measured on a real recording with fading and noise added (two "adapters", each its own): rows weighted by
// 1 / (N / S)^2 gave +7 to +10 dB of PSNR over one adapter in fading and +2.7 dB in steady noise, against +1 dB
// less for choosing the cleaner adapter's line.
#pragma once
#include <complex>
#include <cstddef>
#include <span>
#include <vector>

#include "../../third_party/fpvdroid/video.h"  // (in fpvDROID: "video.h")

namespace kp {

class LineQuality {
public:
  // Unknown or no carrier at all: the noise over carrier given for such a line.
  static constexpr float kNone = 100;
  // fs: the IQ's sample rate. lag: how long after its samples were taken a line is drawn (s): the decoder's delay
  // (filters, and with the comb filter one or two lines more).
  explicit LineQuality(double fs, double lag = kLag);
  // The next IQ block, x[0, n), its last sample taken at t_end (steady clock, s). The same samples the decoder is
  // given, before or after any channel filter alike (it reads the envelope over the whole stream).
  void feed(const std::complex<float> *x, size_t n, double t_end);
  // Samples lost before the next block (FrontEnd::lost): the history is cut, so lines over them read kNone.
  void lost() { _have = false; }
  // The noise over carrier of the samples taken between t0 and t1 (s): kNone where none were fed.
  float at(double t0, double t1) const;
  // One value a row of the picture f (finished, or the rows [y0, y1) of a strip) into q[0, f.height): the noise
  // over carrier of the line each row was drawn from. Rows outside [y0, y1) are left as they are.
  void rows(const Frame &f, std::span<float> q) const;

  // About a line and a quarter of video: the measured delay with the comb filter off at 40 and 20 MS/s.
  static constexpr double kLag = 80e-6;
  // A line of video (NTSC 63.6 us, PAL 64): the stretch of samples a line is made of.
  static constexpr double kLine = 64e-6;

private:
  struct Block {
    double t;        // when its last sample was taken
    float m2, m4;    // the moments of its samples, the DC taken out
  };
  double _fs, _lag;
  size_t _len;                // samples a block
  std::vector<Block> _ring;   // the last blocks, oldest overwritten
  size_t _next = 0, _count = 0;
  std::complex<float> _dc{};  // the stream's DC, a slow mean
  bool _have = false;         // _dc has a value (and the history runs on without a hole)
  double _sum2 = 0, _sum4 = 0;  // the block under way ...
  size_t _in = 0;               // ... and its samples so far
};

}  // namespace kp
