#include "skip_count.h"

#include <algorithm>
#include <cmath>
#include <cstring>

#include "doubt.h"
#include "symbol_kind.h"

namespace hdz {

namespace {
// movable(): a taken symbol goes when it lies this much like one without cells; one passed over comes back only
// when it lies less like one than this. alike(): two symbols lying within this of each other.
constexpr float DROP_HOW = 0.15f, TAKE_HOW = 0.3f, ALIKE = 0.2f;
}  // namespace

SkipCount::SkipCount() { unsure_.reserve(1024); }  // (more than a frame has symbols: 853 at most, mode.h)

void SkipCount::mode() {
  std::fill(std::begin(had_), std::end(had_), uint16_t(0));
  taught_ = 0, known_ = false;
}

bool SkipCount::has(int count) const {
  return count >= 0 && count < COUNTS && had_[count] >= std::max(TWICE, taught_ / SHARE);
}

void SkipCount::teach(int count) {
  had_[std::min(count, COUNTS - 1)]++;
  if (++taught_ == FULL) {
    taught_ = 0;
    for (uint16_t &n : had_) n /= 2, taught_ += n;
  }
  known_ = false;
  for (int c = 0; c < COUNTS && !known_; c++) known_ = has(c);
}

// The count the frame is to have: its own when that is one of the mode's and none of its symbols was lost. With lost
// symbols, any of which may have been one without cells, the commonest of the mode's counts it can have with some of
// them taken out. Else the nearest of the mode's counts, the commoner of two as near.
int SkipCount::aim() const {
  int lost = 0;
  for (const Entry &e : unsure_) lost += e.d.took == Took::Lost && e.d.len;
  int best = -1;
  for (int c = skips_; c <= skips_ + lost; c++)
    if (has(c) && (best < 0 || had_[c] > had_[best])) best = c;
  for (int d = 1; best < 0 && d < COUNTS; d++) {
    const bool lo = has(skips_ - d), hi = has(skips_ + d);
    if (lo || hi) best = lo && (!hi || had_[skips_ - d] >= had_[skips_ + d]) ? skips_ - d : skips_ + d;
  }
  return best < 0 ? skips_ : best;
}

// Whether settle() may move a doubtful symbol: take one that was taken out, or one passed over back. That the count
// is not one of the mode's is no reason by itself: the symbol must also look like the other kind. One without cells
// has its points on the axes (how 1.0; a picture symbol -0.9) and is 1.3 x as loud as its neighbours (a picture symbol
// 1.0). MEASURED (apoorv1in/fpvDROID, S25 Ultra, 2026-12-15, rec-072622 and rec-204034): by the count alone picture
// symbols in noise were taken out (how -0.19 .. -0.03), and symbols taken back that were loud ones, the frame noise
// from there down. And one taken back must lie more like a picture symbol than like one without cells (TAKE_HOW): in
// 540p90 the header's kind at the picture's first symbol (38) comes in some frames and not in others, and is barely
// louder than its neighbours (1.08 .. 1.12); taken back by its loudness alone, the frame's every cell went a symbol
// off (kp_hdz_tests two_starts_as_recorded at 8 dB). A lost symbol may go either way.
bool SkipCount::movable(const Doubtful &d) {
  if (!d.len) return false;
  if (d.took == Took::Lost) return true;
  const bool loud = d.loud > SymbolKinds::LOUDER;
  return taken(d) ? d.how > DROP_HOW || loud : !loud && d.how < TAKE_HOW;
}

bool SkipCount::alike(const Doubtful &a, const Doubtful &b) {
  return taken(a) == taken(b) && std::fabs(a.how - b.how) < ALIKE;
}

void SkipCount::doubtful(const Doubtful &d, const uint8_t *cells) {
  skips_ += !taken(d);
  unsure_.push_back({d, uint32_t(spare_.size()), false, 0, 0});
  if (!taken(d)) spare_.insert(spare_.end(), cells, cells + d.len);
  // firm(): a symbol that may move holds the cells from its own on. (Not from an earlier one that lies like it: the
  // cells before it may be given already: settle() doubts none of them.)
  if (movable(d)) hold_ = std::min<size_t>(hold_, d.at);
}

bool SkipCount::settle(uint8_t *cells, size_t &n_cells, size_t room, bool rhythm, bool header) {
  settled_ = true;
  // No symbol that may move: the count is the frame's own, as surely as any is, and it teaches it
  if (rhythm && header && std::none_of(unsure_.begin(), unsure_.end(), [](const Entry &e) { return movable(e.d); }))
    teach(skips_);
  if (unsure_.empty() || !known_) return true;
  const int aim = this->aim();
  if (aim == skips_) return true;

  // Which symbols to move: too few passed over, and a taken one goes (the one lying most like a symbol without
  // cells); too many, and one passed over comes back (the one lying least like one).
  const bool drop = skips_ < aim;
  bool whole = true;
  size_t size = n_cells;  // the cells there will be
  while (skips_ != aim) {
    Entry *best = nullptr;
    for (Entry &e : unsure_)
      if (!e.moved && taken(e.d) == drop && movable(e.d) &&
          (!best || (drop ? e.d.how > best->d.how : e.d.how < best->d.how)))
        best = &e;
    // Nothing doubtful that way, though the count is not one of the mode's: the picture's first piece is as likely
    // the one that was missed (its start found a symbol late, after a new lock), and then no cell is in its place. On
    // the frames' rhythm the frame began where it should: the cells stay as they are.
    if (!best) {
      if (rhythm) break;
      n_cells = 0;
      return false;
    }
    // Lost symbols' cells differ in number by their pilot phase, and which of them was the one without cells is not
    // known: the wrong one taken out leaves everything after it some cells off. The cells are in place up to the
    // first symbol that may move.
    if (drop && best->d.took == Took::Lost)
      for (const Entry &e : unsure_)
        if (!e.moved && e.d.took == Took::Lost && e.d.len != best->d.len) {
          n_cells = std::min(n_cells, hold_);
          return false;
        }
    if (!drop && size + best->d.len > room) {  // (no room for it: the frame is given as far as it goes)
      whole = false;
      break;
    }
    best->moved = true;
    // as likely another that lies like it: the first and the last of those
    best->lo = best->hi = uint32_t(best - unsure_.data());
    for (uint32_t i = 0; i < unsure_.size(); i++)
      if (!unsure_[i].moved && alike(unsure_[i].d, best->d)) best->lo = std::min(best->lo, i), best->hi = std::max(best->hi, i);
    size += drop ? 0 - size_t(best->d.len) : size_t(best->d.len);
    skips_ += drop ? 1 : -1;
  }
  if (size == n_cells) return whole;
  move(drop, cells, n_cells);
  // Where another symbol was as likely the one, the cells from the first of the two to the end of the last are in
  // doubt: with the other one moved instead, each of them would be another cell. But not those before the first
  // symbol that may move (firm()): in strips they may be on the screen already, as they came, and a frame given whole
  // has them the same, so that the two give the same pictures (blocks.h HideState).
  for (const Entry &e : unsure_) {
    if (!e.moved || e.lo == e.hi) continue;
    const Entry &last = unsure_[e.hi];
    const bool in_cells = taken(last.d) != last.moved;  // (taken and left, or passed over and taken back)
    const size_t to = std::min<size_t>(n_cells, last.d.at + (in_cells ? last.d.len : 0));
    for (size_t i = std::max<size_t>(unsure_[e.lo].d.at, hold_); i < to; i++) cells[i] |= kAllDoubts;
  }
  return whole;
}

// The symbols settle() marked, out of the frame's cells (drop) or back into them from spare_, in one pass over the
// cells: forwards when cells go, backwards when they come. Every symbol's `at` is where its cells are (or belong) after.
void SkipCount::move(bool drop, uint8_t *c, size_t &n) {
  if (drop) {
    size_t w = 0, r = 0;  // the cells before r are written up to w
    uint32_t gone = 0;
    for (Entry &e : unsure_) {
      const uint32_t at = e.d.at;
      e.d.at -= gone;
      if (!e.moved) continue;
      std::memmove(c + w, c + r, at - r);
      w += at - r, r = at + e.d.len, gone += e.d.len;
    }
    std::memmove(c + w, c + r, n - r);
    n -= gone;
  } else {
    uint32_t left = 0;  // cells still to come in before the place in hand
    for (const Entry &e : unsure_) left += e.moved ? e.d.len : 0;
    size_t r = n;  // the cells from r on are in their new places
    n += left;
    for (auto it = unsure_.rbegin(); it != unsure_.rend(); ++it) {
      Entry &e = *it;
      if (e.moved) {
        std::memmove(c + e.d.at + left, c + e.d.at, r - e.d.at);
        r = e.d.at, left -= e.d.len;
        std::memcpy(c + e.d.at + left, spare_.data() + e.spare, e.d.len);
      }
      e.d.at += left;
    }
  }
}

}  // namespace hdz
