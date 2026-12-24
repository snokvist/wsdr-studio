// The cyclic prefix in the front end's ring of samples (FrontEnd): ofdm.cp_start, the place in the symbol period
// where the prefix starts and the carrier's offset within a carrier spacing, over a lock's 200 symbols (acquire) or
// the 8 before the window (track: prefix_move); and a try for a lock with no signal, which looks before it asks
// cp_start (acq_prefix; docs/development.md, "No signal").
#include "frontend.h"

#include <algorithm>
#include <cmath>
#include <complex>

namespace hdz {

namespace {

// cp_start's line: the prefix is the CP places that agree to half the samples' power (ofdm.py); and the line of a try
// for a lock that looks first (FrontEnd::acq_prefix), a fiftieth under it. The look's sums are cp_start's added in
// another order, which rounding alone tells apart: each place's sum is of up to 400 float products (two antennas), so
// each of the two is within 402 x 2^-24 of the products' magnitudes summed, and those, over the prefix's 32 places,
// come to at most the 200 symbols' power (Cauchy-Schwarz; the samples N on as strong), 33 times the line's scale: the
// two differ by 0.65 % of the line at the very most, the power's own rounding included (0.02 % with the power spread
// over the period, as noise's and a signal's is; MEASURED: 3e-7). So where cp_start finds the prefix, the look does.
constexpr double PREFIX_LINE = 0.5, LOOK_LINE = 0.49;

}  // namespace

// ofdm.cp_start's sums of `syms` symbols of samples from `at` on.
// (two antennas: one sum. Each antenna's products turn by the carrier offset alone, whatever its channel.)
FrontEnd::PrefixSums FrontEnd::prefix_sums(uint64_t at, int syms) const {
  PrefixSums s{.syms = syms, .at = at};
  for (int x = 0; x < ants_; x++)
    for (int k = 0; k < syms; k += SymbolMath::kPrefix) {  // (counted from `at` on, so acq_prefix's halves add the same)
      const uint64_t i = (at + uint64_t(k) * T) & (RING - 1);
      s.power += math_->prefix(&ring_[x].re[i], &ring_[x].im[i], std::min(syms - k, SymbolMath::kPrefix), s.re, s.im);
    }
  return s;
}

void FrontEnd::PrefixSums::add(const PrefixSums &next) {
  for (int n = 0; n < T; n++) re[n] += next.re[n], im[n] += next.im[n];
  power += next.power, syms += next.syms;
}

// The place in the period from which the CP places agree best (best_i, and their sum best_w). False when that is under
// `line` of the samples' power.
bool FrontEnd::PrefixSums::search(double line, int &best_i, std::complex<double> &best_w) const {
  const double p = power / (double(syms) * T);
  std::complex<double> f[T];
  for (int n = 0; n < T; n++) f[n] = {re[n], im[n]};
  std::complex<double> w = 0;
  best_w = 0, best_i = 0;
  for (int m = 0; m < CP; m++) w += f[m];
  for (int i = 0; i < T; i++) {
    if (std::abs(w) > std::abs(best_w)) best_w = w, best_i = i;
    w += f[(i + CP) % T] - f[i];
  }
  return std::abs(best_w) >= line * (CP * syms * p + 1e-30);
}

// ofdm.cp_start: where in a symbol period the cyclic prefix starts, from `syms` symbols of samples at `a` on (the
// prefix is the 32 places that agree). False when there is no such place. best_w's angle is the carrier's offset
// within a carrier spacing.
bool FrontEnd::cp_start(uint64_t a, int syms, int &best_i, std::complex<double> &best_w) const {
  return prefix_sums(a, syms).search(PREFIX_LINE, best_i, best_w);
}

// cp_start over acquire's 200 symbols at `a`. With no signal the tries come 100 symbols apart, so cp_start summed every
// sample twice, and that was nearly all the thread did (docs/development.md, "No signal"). So a try that finds no
// prefix keeps its second half's sums (kept_), and the next try, whose first half that is, sums its own second half
// alone and looks first: the two halves' sums added, and the search with LOOK_LINE. Only where that may find the prefix
// is cp_start asked, and it takes it as it always did: every lock is the one it was. After a prefix was found (a lock,
// or a signal too weak for the band's mask) the next try asks cp_start straight away.
bool FrontEnd::acq_prefix(uint64_t a, int &best_i, std::complex<double> &best_w) {
  const uint64_t second = a + uint64_t(ACQ_SYMS / 2) * T;
  if (kept_.at == a) {
    PrefixSums both = kept_;
    kept_ = prefix_sums(second, ACQ_SYMS / 2);
    both.add(kept_);
    int at;
    std::complex<double> w;
    if (!both.search(LOOK_LINE, at, w)) return false;
  }
  if (cp_start(a, ACQ_SYMS, best_i, best_w)) {
    kept_.at = PrefixSums::NONE;
    return true;
  }
  if (kept_.at != second) kept_ = prefix_sums(second, ACQ_SYMS / 2);
  return false;
}

// Where the cyclic prefix puts the symbols' start, by the 8 symbols before the one at sym_t_: `move` samples from the
// window's place (-T / 2 < move <= T / 2). False: they show no prefix (no signal).
// Symbols with placeholders among their samples (push_lost) are left out, and with fewer than 4 left there is no
// answer: placeholders are faint, so they take the samples' power down, which is what the prefix's sum is held
// against, and the few samples of the signal beside them then pass for a prefix wherever they fall. MEASURED
// (2026-12-17, rec-213551 through the app's watch with 23 loss runs a second): of 24 asks whose 8 symbols held
// placeholders 13 found a prefix, at up to 500 samples from the window's place, and the window was moved off symbols
// that had not moved.
bool FrontEnd::prefix_move(int &move) const {
  const uint64_t from = uint64_t(sym_t_) - 8 * T;
  std::complex<double> cw;
  int at;
  if (!lost_.among(double(from), double(from + 8 * T + N))) {  // (no placeholders among them: the 8 summed as one)
    if (!cp_start(from, 8, at, cw)) return false;
  } else {
    PrefixSums sums{.syms = 0, .at = from};
    for (int k = 0; k < 8; k++)
      if (const uint64_t a = from + uint64_t(k) * T; !lost_.among(double(a), double(a + T + N))) sums.add(prefix_sums(a, 1));
    if (sums.syms < 4 || !sums.search(PREFIX_LINE, at, cw)) return false;
  }
  move = at <= T / 2 ? at : at - T;
  return true;
}

}  // namespace hdz
