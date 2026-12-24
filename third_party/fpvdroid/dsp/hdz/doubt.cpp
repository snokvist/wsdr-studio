#include "doubt.h"

#include <algorithm>
#include <cmath>

#include "frontend.h"

namespace hdz {

namespace {

// How near a symbol's coordinates may be to 0, and to the line between the levels, for that bit's t to be under kDoubtT.
struct Under {
  explicit Under(float u) : sign(kDoubtT / (4 * u)), level(kDoubtT / (2 * u)) {}
  float sign, level;
};

// A cell's doubts, above its stream bits: x and y its point's coordinates.
inline uint8_t doubts(float x, float y, float sign, float level) {
  const float ax = std::abs(x), ay = std::abs(y);
  return uint8_t(((ax < sign) | (ay < sign) << 1 | (std::abs(ax - 0.67f) < level) << 2 |
                  (std::abs(ay - 0.67f) < level) << 3)
                 << kDoubtShift);
}

constexpr int NB = EqIn::NB;  // the band's carriers

// The running mean of each carrier's squared error to the nearest point over the symbol's mean (inv_mean: 1 over
// it), towards this picture symbol's where the carrier has a cell (cell: 0 / 1). No branches.
void measure(const float *z, const uint8_t *cell, float inv_mean, const float *share, float *rel) {
  for (int i = 0; i < NB; i++) {
    const float ar = std::abs(z[2 * i]), ai = std::abs(z[2 * i + 1]);
    const float er = ar - (ar > 0.67f ? 0.894f : 0.447f), ei = ai - (ai > 0.67f ? 0.894f : 0.447f);
    rel[i] += cell[i] ? kCarrierRate * ((er * er + ei * ei) * inv_mean / share[i] - rel[i]) : 0.0f;
  }
}

}  // namespace

void add_doubts(const float *__restrict z, int n, float u, const float *__restrict share, uint8_t *__restrict c) {
  const Under under(u);
  for (int i = 0; i < n; i++)
    c[n - 1 - i] |= doubts(z[2 * i], z[2 * i + 1], under.sign * share[i], under.level * share[i]);
}

// On a carrier that runs worse than its symbols s2 is that many times larger. Which carriers those are is looked at
// every kCarrierEvery-th picture symbol (measure); they are few (those at the adapter's centre, one in a fade), so their
// cells' doubts are worked out again one by one.
void CarrierNoise::add_doubts(const float *z, const uint8_t *cell, float inv_mean, float u, const float *share, uint8_t *c) {
  if (tick_++ % kCarrierEvery == 0) {
    if (err_.empty()) err_.assign(NB, 1.0f), worse_.reserve(NB), worse_w_.reserve(NB);  // every carrier as its symbols
    measure(z, cell, inv_mean, share, err_.data());
    worse_.clear(), worse_w_.clear();
    for (int i = 0; i < NB; i++)
      if (err_[i] > kCarrierWorse) worse_.push_back(uint16_t(i)), worse_w_.push_back(err_[i]);
  }
  const Under under(u);
  for (size_t n = 0; n < worse_.size(); n++) {
    const int i = worse_[n];
    const float w = worse_w_[n] * share[i];
    c[NB - 1 - i] |= doubts(z[2 * i], z[2 * i + 1], under.sign * w, under.level * w);
  }
}

}  // namespace hdz
