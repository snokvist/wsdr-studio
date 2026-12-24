// Constants of the HDZero picture format, generated from spike/thumb.py and spike/ofdm.py (spike/gen_tables.py).
#pragma once
#include <array>
#include <cstdint>

namespace hdz {

struct Lw { int8_t L, w; };  // bits of the brightness / mean number and of each level-1 value
struct Ab { int8_t a, b; };  // field C: widths of group C's first two and last two magnitudes
struct VU { uint8_t v, u; }; // zigzag index -> (row, column) frequency

// Every code is in them. The spike left eight unread, 2.4 % of a real VTX's luma blocks: those of LUMA_TAB were
// drawn flat grey, those of CFIELD lost their coefficients from 8 on. Found against a goggles' DVR (2026-12-10,
// docs/development.md "HDZero block format"): the next group's sign bits are the DVR's at one length of the field only.
// LUMA_TAB 51 to 54 are {0, 4}, {1, 4}, {1, 5}, {1, 6}, after 49 and 50's {0, 2}, {0, 3}; CFIELD 4, 8, 10 and 12
// are {0, 3}, {0, 4}, {1, 4}, {2, 4}, each the pair after it turned round.
extern const std::array<Lw, 64> LUMA_TAB;
extern const std::array<Ab, 16> CFIELD;
// (here, not in tables.cpp: a constant the compiler sees, so that the inverse DCT's sums are written out over it,
// block_pixels.h idct. spike/gen_tables.py writes it into tables.cpp: from a tables.cpp made anew it is to be taken out.)
inline constexpr std::array<VU, 64> ZIGZAG = {{
    {0, 0}, {0, 1}, {1, 0}, {2, 0}, {1, 1}, {0, 2}, {0, 3}, {1, 2},
    {2, 1}, {3, 0}, {4, 0}, {3, 1}, {2, 2}, {1, 3}, {0, 4}, {0, 5},
    {1, 4}, {2, 3}, {3, 2}, {4, 1}, {5, 0}, {6, 0}, {5, 1}, {4, 2},
    {3, 3}, {2, 4}, {1, 5}, {0, 6}, {0, 7}, {1, 6}, {2, 5}, {3, 4},
    {4, 3}, {5, 2}, {6, 1}, {7, 0}, {7, 1}, {6, 2}, {5, 3}, {4, 4},
    {3, 5}, {2, 6}, {1, 7}, {2, 7}, {3, 6}, {4, 5}, {5, 4}, {6, 3},
    {7, 2}, {7, 3}, {6, 4}, {5, 5}, {4, 6}, {3, 7}, {4, 7}, {5, 6},
    {6, 5}, {7, 4}, {7, 5}, {6, 6}, {5, 7}, {6, 7}, {7, 6}, {7, 7},
}};

// OFDM (spike/ofdm.py).
constexpr int N = 1024, CP = 32, T = N + CP;  // (a frame's length is its mode's: mode.h)
// The band: carriers -kEdge to kEdge, counted from the transmitter's centre, which sits one carrier above ours. So
// carrier k is bin k + 1 of a symbol's FFT, those under it at the end, and entry k + 513 of the tables here (the FFT
// after ofdm.py's fftshift).
constexpr int kEdge = 444, kBand = 2 * kEdge + 1;
constexpr int fft_bin(int k) { return (k + 1) & (N - 1); }
constexpr int table_bin(int k) { return k + 513; }
extern const std::array<int16_t, 24> PILOTS;        // continual pilots, carrier numbers (their signs: channel.h)
extern const uint8_t XOR_PATTERN[4][N];             // 16QAM point 0..15 per pilot phase and bin (ofdm.K order)
extern const uint8_t DATA_CELL[4][N];               // 1 = picture cell (ofdm.DATA_CELLS), per pilot phase and bin
// 1: a picture cell in every pilot phase (the 745 carriers a symbol is judged by)
inline uint8_t always_a_cell(int j) { return DATA_CELL[0][j] & DATA_CELL[1][j] & DATA_CELL[2][j] & DATA_CELL[3][j]; }

// The data link (spike/osd.py): the 8 idle blocks as sent (16 bytes each, msb first; place 0 has the odd sync word),
// and where each data bit of a block's 15 bytes sits in its 120 payload bits (both msb first).
extern const uint8_t DL_IDLE[8][16];
extern const uint8_t DL_PERM[120];

constexpr int32_t DC_STEP = 128, CDC_STEP = 32;  // the means' steps (the other values': block_code.h)

}  // namespace hdz
