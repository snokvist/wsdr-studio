// How sure the front end is of each picture cell it gives (FrontEnd::set_doubt), for blocks.h Hide.
#pragma once
#include <cstdint>
#include <vector>

namespace hdz {

// A picture cell as the front end gives it (FrontEnd::FrameFn): its four stream bits in the low half of its byte
// (kCellBits: the signs of I and Q, then whether each is on the outer level), and above them their doubts, stream bit
// i's four bits up (kDoubtShift): set when the bit's log-likelihood ratio t is under kDoubtT. For a sign bit t =
// 2 a |x| / s2, for a level bit a |(|x| - 1.5 a)| / s2, with x that bit's coordinate of the cell's equalized point, a
// the inner level (0.447) and s2 the noise power per coordinate. That is the symbol's own error to the nearest points
// (the mean square: the noise has heavy tails, which a fit to its core would miss), shared out over its carriers by the
// channel (`share`: channel.h share_out), times how much worse the cell's own carrier still runs than that, where it
// clearly does (over kCarrierWorse times it, as a running mean over every kCarrierEvery-th picture symbol,
// kCarrierRate of each where it carries a cell: about two and a half frames). Some carriers are worse all the time:
// those at the adapter's own centre, 1 or 2 MHz from the signal's on most channels, stay 6 to 9 dB noisier with its
// offset taken out, and most of a strong signal's wrong blocks are theirs.
// (kDoubtT: a doubted bit is wrong once in seven to ten. At 3 or 4 the bit that was wrong is too often not among the
// doubted ones; a finer figure for each bit found no more than 0.3 dB. docs/development.md, "Hiding blocks received
// badly".)
constexpr uint8_t kCellBits = 0x0f;
constexpr int kDoubtShift = 4;
// Every doubt at once: a cell that never came, or one that came but may not be in its place (a lost symbol's, and
// those SkipCount::settle could not place).
constexpr uint8_t kAllDoubts = kCellBits << kDoubtShift;
constexpr float kDoubtT = 6;
constexpr int kCarrierEvery = 9;  // (odd: every one of the 4 pilot phases' cells is counted)
constexpr float kCarrierRate = 1.0f / 64, kCarrierWorse = 1.5f;

// The doubts of n cells of a picture symbol by the symbol's noise, added over their stream bits (those of the carriers
// that run worse are CarrierNoise's to add). z: their equalized points (re, im pairs), from the lowest carrier up; c:
// their stream bits from the highest carrier down, as FrontEnd::take_cells lays them out (z's first cell's at
// c[n - 1]). u: a / 2 s2, from the symbol's error (a sign bit's t is 4 u |x|, a level bit's 2 u times its margin), over
// each carrier's share[i]. No branches: vectorises.
void add_doubts(const float *z, int n, float u, const float *share, uint8_t *c);

// Each carrier's own noise against its symbols', and the doubts of the cells of those that run worse.
class CarrierNoise {
 public:
  // After add_doubts, of a picture symbol's band (EqIn::NB carriers, -444 to 444): z, share, c: as add_doubts has
  // them, the whole band; cell: 1 for each carrier with a cell in the symbol's pilot phase (tables.h DATA_CELL);
  // inv_mean: 1 over the symbol's squared error a cell (u = 0.447 of it). Every kCarrierEvery-th symbol it measures,
  // the rest only add.
  void add_doubts(const float *z, const uint8_t *cell, float inv_mean, float u, const float *share, uint8_t *c);

 private:
  std::vector<float> err_;        // per carrier of the band: its error against its symbols' (none yet: empty)
  std::vector<uint16_t> worse_;   // the carriers that run worse than kCarrierWorse of it ...
  std::vector<float> worse_w_;    // ... and how much
  unsigned tick_ = 0;             // picture symbols since the first
};

}  // namespace hdz
