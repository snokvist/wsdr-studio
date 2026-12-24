// How many of a frame's symbols bring no cells, and the doubtful symbol that count puts right (the rule is from
// apoorv1in/fpvDROID, GPL-2.0; how the counts are learned is fpvDROID's).
//
// Inside a frame's picture some symbols are of the header's kind and bring no cells (symbol_kind.h): the front end
// passes them over. One symbol judged the wrong way, a picture symbol passed over or one without cells taken, puts
// every cell after it a symbol off, and the picture is coloured noise from there down. A mode's frames pass over the
// same few numbers of symbols, so a frame whose count is none of them has a symbol misjudged, and the count says
// which way: before the frame is whole it is put right (settle), a taken symbol out or one passed over back in (its
// cells are kept aside for that).
//
// The count alone is no reason to move a symbol: the symbol must be doubtful (SymbolKinds::doubtful) and look like
// the other kind as well (movable). Where it cannot be told which symbol to move, the frame's cells are in place only
// up to the first that may move, and the frame is given up to there (settle: false).
//
// The counts a mode's frames have are learned as PictureStart learns where pictures begin (mode.h): from frames that
// can hardly have it wrong, and kept for as long as the mode stands, since a VTX does not change its format in
// flight. A frame teaches its count when none of its symbols may move (lost ones may), it began at its header, and on
// the frames' rhythm (so its first symbols are where the count takes them to be). A count is one of the mode's once
// two such frames had it, and a SHARE-th of those that taught.
// MEASURED, 2026-12-17, 3 s of each of the phone's five recordings (both antennas, and antenna A alone) and the
// synthetic transmitter's six modes: 1080p30 22 in every frame; 720p60 3, and 4 in a frame in eight; 540p90 crop 4,
// and 5 in 4 to 7 % (the synthetic one 3 in 30 %, 4 in the rest); synthetic 540p90 5 and 6, 540p60 5, 4 and 3,
// 960x720p60 40. The frames that teach are 72 to 100 % of the frames as recorded and 56 to 95 % with noise added to
// 14 dB, and 0 to 2.5 % of them have a count that noise made (no one such count more than 2.1 % of a run's, where
// the rarest true one has 3.7 %: SHARE lies between). Taught by the frames with no doubtful symbol alone, none of
// them wrong, a signal with a fade in every frame teaches nothing (the synthetic transmitter with kp_hdz_tests' fast
// fades: the frames that slip stayed main's, 9 at 16 dB in 720p60, where this has 4).
// Not from every frame: the fork's vote on the last 8 frames' counts as judged follows the misjudgements once they
// are the most. On rec-221735 (1080p30) with noise added it had 21 for 13 frames at 18 dB and 20 for 26 of 86 at
// 14 dB, and the repairs aimed there.
//
// A lost symbol (placeholders: FrontEnd::push_lost) says nothing of its kind. Its cells are taken, so that the cells
// after it keep their places, and it may be one of the symbols without cells: the frame is to have the commonest of
// its mode's counts that it can have with some of its lost symbols taken out (aim).
#pragma once
#include <cstddef>
#include <cstdint>
#include <vector>

namespace hdz {

class SkipCount {
 public:
  // What was done with a doubtful symbol's cells: taken into the frame's, passed over, or taken of a lost symbol
  enum class Took : uint8_t { Cells, None, Lost };
  struct Doubtful {
    int k;             // the frame's symbol
    Took took;
    float how;         // how much it looks like a symbol without cells (SymbolKinds::Shares::axes: a picture symbol
                       // -0.6, one without cells +1); a lost one: 0.5, as likely either
    float loud;        // its power against the symbols around it (SymbolKinds::loudness; < 0: not known)
    uint32_t at, len;  // its cells: where in the frame's they are (or, passed over, belong), and how many
  };
  static constexpr int COUNTS = 128;      // counts told apart (a frame with more passes for COUNTS - 1)
  static constexpr unsigned SHARE = 32;   // a count is the mode's when a 32nd of the frames that taught had it ...
  static constexpr unsigned TWICE = 2;    // ... and two at least
  static constexpr unsigned FULL = 4096;  // frames at which what was learned is halved (the shares stay)

  SkipCount();
  // The frames go by another mode from now on: what was learned of the old one's counts goes.
  void mode();
  // A frame begins: none of its symbols has come.
  void frame_begins() { unsure_.clear(), spare_.clear(), skips_ = 0, settled_ = false, hold_ = NONE; }
  // A count is known, so a frame can be settled: until then a lost symbol ends its frame (FrontEnd::lost_cells).
  bool known() const { return known_; }

  // Each symbol of the frame's picture, in order (from the mode's picture_from to the frame's last): one whose kind is
  // sure, by whether its cells were taken; or a doubtful one, with its cells as take_cells wrote them (those of one
  // passed over are kept, should settle() take it back).
  void sure(bool taken) { skips_ += !taken; }
  void doubtful(const Doubtful &d, const uint8_t *cells);
  // Of the frame's n_cells so far, those settle() will neither move nor doubt: the cells before the first symbol it
  // may move (strips are given that far: FrontEnd::frame_symbol).
  size_t firm(size_t n_cells) const { return settled_ || !known_ || hold_ > n_cells ? n_cells : hold_; }

  // The frame's last symbol is in (once a frame): it teaches its count, or its count is put right in `cells` (n_cells
  // of them, room for `room`). rhythm: the frame began on the frames' rhythm (FrontEnd::rhythm_); header: at its
  // header, not on schedule. False: the cells are in place only up to n_cells, which is cut to that (0: none is).
  bool settle(uint8_t *cells, size_t &n_cells, size_t room, bool rhythm, bool header);
  bool settled() const { return settled_; }

 private:
  struct Entry {
    Doubtful d;
    uint32_t spare;   // (passed over) where in spare_ its cells are
    bool moved;       // settle(): taken out, or taken back ...
    uint32_t lo, hi;  // ... and the first and last of the symbols as likely the one (unsure_'s; itself: no other)
  };
  static bool taken(const Doubtful &d) { return d.took != Took::None; }
  static bool movable(const Doubtful &d);
  // As likely the one settle() should move as `a` is: of the same side, lying like it.
  static bool alike(const Doubtful &a, const Doubtful &b);
  void teach(int count);
  bool has(int count) const;  // one of the counts the mode's frames have
  int aim() const;            // the count the frame in hand is to have (known())
  void move(bool drop, uint8_t *cells, size_t &n_cells);

  static constexpr size_t NONE = ~size_t(0);
  uint16_t had_[COUNTS] = {};   // the frames that taught each count
  unsigned taught_ = 0;         // ... all of them
  bool known_ = false;          // has() some count
  int skips_ = 0;               // the frame's symbols passed over so far
  bool settled_ = false;
  std::vector<Entry> unsure_;   // its doubtful symbols, in order
  std::vector<uint8_t> spare_;  // the cells of those passed over
  size_t hold_ = NONE;          // firm(): where the first of them that settle() may move has its cells
};

}  // namespace hdz
