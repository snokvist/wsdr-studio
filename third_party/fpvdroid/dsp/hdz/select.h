// Diversity "Best": of the adapter's two antennas, one at a time through the one-antenna decoder.
//
// A change of antenna is not free here: the equalizer's channel is the old antenna's for 16 symbols around it
// and the frame it falls in is damaged (README.md "Best antenna"). So the antenna in use is kept while the
// front end reads it clean, however strong the other is; while it is weak, or nothing is locked, the stronger
// one is taken, with no minimum time on either (a fade is as short as a frame).
//
// "Stronger" is each antenna's power over its own noise floor (QuietFloor), not its power alone: the two paths need
// not have the same floor (README.md "Best antenna"), and on a weak signal the power is mostly noise, so on power
// alone the path with the higher floor was taken whatever its signal. Both floors are read at the same instants, so
// a change of the gain, the same on both, moves them alike and not the choice. With nothing on air the two come out
// alike, and the antenna in use is kept.
#pragma once
#include <algorithm>
#include <complex>
#include <cstddef>
#include <cstdint>

namespace hdz {

// One antenna's noise floor, read where the band is empty: kFft-point spectra (Hann; 625 kHz bins at 40 MS/s) of the
// kSpec pairs taken, each bin's power smoothed over the reads, and the mean of the kQuiet quietest bins of those more
// than kDcBins from 0 Hz (the adapter's offset and DC canceller) and kEdgeBins in from the stream's edges (a wide
// HDZero band leaves 13 of the 40 MHz empty, a narrow one 23). Each path its own quietest bins: bins chosen by the two
// together are chosen by the louder path's noise, and its floor reads low against the other's.
class QuietFloor {
 public:
  static constexpr int kSpec = 256, kFft = 64, kQuiet = 12, kDcBins = 1, kEdgeBins = 3;
  static constexpr float kSmooth = 1.f / 8;  // each bin's smoothing per read
  // pairs [at, at + n) of the next read (int16 I, Q); those past its kSpec are not needed
  void take(const int16_t *x, int at, int n);
  void read();  // the spectrum of the kSpec pairs taken, into the smoothed bins, and the floor from them
  // the mean power of a quiet bin, as a pair's power counts (the window's gain out); 0: none read yet, or a dead path
  double power() const { return floor_; }

 private:
  std::complex<float> in_[kSpec];
  float bins_[kFft] = {};  // 0 Hz at bin 0
  double floor_ = 0;
  bool read_ = false;  // bins_ hold a read
};

class AntennaSelect {
 public:
  static constexpr int BLOCK = 4096, STAT = BLOCK / 8;  // pairs per decision (0.1 ms); pairs of each block measured
  // weak: the reading under which the antenna may be left; how much more power over its floor the other must have,
  // dB; the power's smoothing per block (0.8 ms)
  static constexpr float kWeakDb = 20, kStepDb = 1.5f, kSmooth = 1.f / 8;
  // blocks per read of the floors (0.8 ms; smoothed over 6.4 ms), from the block's first QuietFloor::kSpec pairs.
  // Floors change slowly: read every block, they cost the PC 0.45 ns a pair (the selector's own work was 1.1)
  static constexpr int kFloorEvery = 8;
  static_assert(QuietFloor::kSpec <= BLOCK);
  // a, b: the same `pairs` instants of each antenna as the adapter sent them, int16 I, Q.
  // Leaves in `a` the receiving antenna's samples, its own offset taken out (A's is about (-9, +4) LSB and B's
  // (+4.5, +3) in the phone's recordings: a change of antenna would be a step the resampler's one running mean is
  // wrong about for milliseconds).
  // locked, reading_db: the front end's state now (Status::locked, Status::ant_snr_db[0]).
  // State carries across calls: any chunking gives the same output (for the same locked and reading_db).
  void process(int16_t *a, const int16_t *b, size_t pairs, bool locked, float reading_db);
  int active() const { return sel_; }  // 0 = A, 1 = B
  uint64_t switches() const { return switches_; }
  // How far antenna t's signal is over its own noise, as a ratio of powers: its power over its floor, less the noise in it.
  // 0: no signal, or not known.
  double signal(int t) const { return std::max(0., over(t) - 1); }
  // Each antenna's noise floor as read (QuietFloor::power), and its power over it, dB (0 before both are known): for
  // the tools and the tests.
  double noise_floor(int t) const { return floor_[t].power(); }
  double over_floor_db(int t) const;

 private:
  void block_done(bool locked, float reading_db);
  bool reading_floors() const { return block_n_ % kFloorEvery == 0; }  // the floors read the current block
  // antenna t's power over its floor; 0 with no floor (none read yet, or a dead path: all zeros, no signal)
  double over(int t) const { return floor_[t].power() > 0 ? pw_[t] / floor_[t].power() : 0; }

  int fill_ = 0;      // pairs of the current block done
  int sel_ = 0;
  uint64_t switches_ = 0;
  int blocks_ = 0;    // blocks summed, up to 64
  // per antenna. This block's first STAT pairs: sum of I, of Q, of I^2 + Q^2
  int64_t si_[2] = {}, sq_[2] = {}, sp_[2] = {};
  double mi_[2] = {}, mq_[2] = {};   // the offset: the mean of each block, a running mean of 64 (as the Resampler's)
  int di_[2] = {}, dq_[2] = {};      // the same, rounded, as it was when the current block began
  double pw_[2] = {};                // power with the offset out, smoothed
  uint64_t block_n_ = 0;  // blocks done (every kFloorEvery-th from the first is read by the floors)
  QuietFloor floor_[2];
};

}  // namespace hdz
