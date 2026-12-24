// The data link: what the VTX sends beside the picture (its status, the flight controller's OSD characters).
// Streaming port of spike/osd.py; the layers are in spike/README.md "The data link".
#pragma once
#include <complex>
#include <cstddef>
#include <cstdint>

namespace hdz {

struct Osd {
  static constexpr int COLS = 53, ROWS = 20;  // the largest screen
  uint32_t serial = 0;             // changes whenever the screen (cols, rows, cell) does
  int cols = 0, rows = 0;          // 0 x 0 until an OSD row arrives, then the goggles' 50 x 18 (a 30 x 16 grid is
                                   // laid out on it as they do) or 53 x 20
  uint16_t cell[ROWS][COLS] = {};  // character code, + 256 for the second font page; 0 = empty
  bool have_status = false;
  uint8_t status[15] = {};         // the status packet: video format, FC name (4), counter, 0x80 + temperature
                                   // level, font, 0, camera id, fc lock, ratio (0xaa = 4:3), firmware version (3)
  unsigned status_repeats = 0;     // status packets in a row whose video format byte was the same, since a reset
  uint64_t packets = 0, bad = 0;   // packets with both checksums right; headers that failed
};

class DataLink {
 public:
  DataLink();
  // Lock lost or found: forget the stream. The screen stays (a weak signal loses lock often, and every row is
  // sent again within a second, empty ones too); whoever shows it hides it while there is no signal.
  void reset();
  // carriers -9, -10, -11 of one symbol, equalized as the picture's cells are (points on the diagonals)
  void push(const std::complex<float> *c);
  const Osd &osd() const { return osd_; }
  // The state of the data link before this one, on the same VTX: its screen and counts go on in this one.
  void set_osd(const Osd &o) { osd_ = o, osd_.status_repeats = 0; }

 private:
  void cell(float su, float sv);
  void bit(uint8_t b);
  void block();
  void byte(uint8_t v);
  void packet(uint8_t type, const uint8_t *d, int n);

  // Viterbi (K = 7, outputs 133 and 171 octal per input bit), decided 64 cells back, a block's worth at a time
  static constexpr int HIST = 256, LAG = 64;
  alignas(16) float pm_[2][64];  // the states' metrics, before a cell and after it by turns: pm_[n_ & 1] are the latest
  uint32_t hist_[HIST][2];  // per cell: which states were reached from their upper predecessor (datalink.cpp, upper)
  uint64_t n_ = 0;       // cells taken in
  // blocks of 128 bits
  bool synced_ = false;
  uint8_t ring_[1024];   // the last 8 blocks' worth of bits, while looking for the sync words
  uint64_t nb_ = 0;
  uint8_t blk_[128];
  int fill_ = 0, place_ = 0, pol_ = 0, bad_sync_ = 0;
  // packets
  uint8_t buf_[128];
  int nbuf_ = 0;
  Osd osd_;
};

}  // namespace hdz
