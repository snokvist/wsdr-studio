// The VTX's video modes the decoder takes (fpvDROID's addition to kepyur's decoder, which knew 720p60 alone).
//
// A mode is what its frames look like on the air: how far apart the frames start (symbols of 1056 samples at
// 27 MS/s, or at 17 in the narrow band), where in a frame the picture begins, the picture's size and how many cells
// its blocks take. The carriers, pilots, header, cells and block coding are the same in all. The goggles name the
// mode from the first byte of the VTX's status packet (kStatusModes). The decoder tells three of its modes from the
// symbols after the frames' headers, which needs no data link (VtxMode: ModeReader, ModeVote); the others share their
// frames' timing with one of those and are told by the status byte alone (VtxMode::told), which also keeps back the
// frames of a mode the decoder does not take (undecoded_mode).
//
// The VTX's firmware (hd-zero/hdzero-vtx src/camera.c, hardware.c, msp_displayport.c, 2026-12) has eight formats,
// each a set of its encoder's registers: the input's active size (720p60 1280 x 720, scaled to 960 wide on the air;
// 960x720p60 960 x 720; every 540 format 720 x 536; 1080p30 1920 x 1080, 1440 wide on the air) and, in register 0x21,
// half a unit's cells: 0x1F = 62 (720p60, 540p90 crop, 540p60), 0x1B = 54 (1080p30), 0x1C = 56 (960x720p60),
// 0x21 = 66 (540p90), 0x25 = 74 (720p50). 540p90 and 540p90 crop differ in that register alone. The camera's aspect
// ratio is not a format: the status packet says it (its byte 15, Osd::status[11]: 0xAA 4:3, 0x55 16:9), and a 16:9
// camera sends 720p60 or 1080p30 in the same format as a 4:3 one, squeezed to the width the goggles stretch it back
// from (Mode::shown, picture_aspect).
//
// 540p90 crop was measured on recordings of a VTX set to it (2026-12-06, Pixel 8 Pro): frames 284 symbols apart,
// every 11th 285 (90.00 Hz); after the 13-symbol header come 39 more of the same kind, so the picture starts at the
// frame's symbol 55 (720p60: 17); inside the picture one symbol in 62 is of the header's kind too and carries no
// cells (the front end takes cells only from symbols with picture points); 720 x 536 (4:3, 45 units of 16 pixels
// in 67 rows of 8).
//
// 1080p30 likewise (rec-221735, the same day): frames 852 symbols apart, every 4th 853 (and now and then the 3rd: the
// VTX's frames keep the camera's time, 30.0005 Hz, which no fixed cycle of symbols matches); its header's kind runs to
// symbol 34 (some of 20 to 34 neither kind), so the picture starts at 35; inside it about 21 symbols of the header's
// kind, as many as the picture leaves spare, placed unevenly; 1440 x 1080 (4:3, 90 units in 135 rows) in smaller
// units: 54 cells, two brightness blocks of 19 and the colour's halves of 8 (720p60: 62, 22 and 9). Its headers and its
// pictures keep that time each by itself (MEASURED on the same recording, 2026-12-11, frame by frame from how the
// symbols' cells lie): through stretches of frames (8 cycles of four, then 10 without, 11 with, 10 without, 9 with, 6
// without, 6 with) the header of the frame that is long by the pictures' count comes a symbol late, 853 symbols after
// the header before it, the frame before's last cells in what is its symbol 3 by that count, and its picture where the
// pictures' cycle has it: at symbol 34 from that header's start (35 of 239 frames, each of the 34 whose next frame
// shows it the long one; on rec-214144, a weak signal, 10 of 79). So 1080p30's pictures are taken from 34, the earliest
// they begin, as 540p90's are from 38 (PictureStart), and a frame the front end begins on schedule can have its header
// end a symbol later (FrontEnd::start_frame).
//
// A frame's stream does not end with its own symbols (every mode; kepyur's decoder stopped at the last whole unit of
// them and left the last row's last units out). Its picture symbols carry 406 symbols' cells in 720p60 (19 to 425,
// less one of the header's kind that falls anywhere in it, two in a long frame) and end inside a unit; the rest of
// the stream comes in the next frame's symbols before its header: 720p60 symbol 2 (between the header's symbols 0-1
// and 3-18) brings that unit's last cells and the last row's last 10 units, 540p90 crop symbols 0 to 2 its last 28
// (the rest of those symbols holds no units). Measured on the app's recordings of a real VTX (2026-12-06): the units
// there parse, line up with where the frame before's picture symbols left off (not with the frame they open), and
// join that frame's picture above them. 1080p30 is laid out as 720p60 is: its picture symbols (796 of them) bring
// 655,304 to 655,311 of the stream's 656,100 cells, and the next frame's symbol 2 the rest, the last row's last 14
// units. So the front end keeps a frame open until its stream is whole: at the latest to the next frame's symbol
// TAIL_END, one later after a long frame.
//
// 960x720p60, 540p90 and 540p60 (the Nano 90's other settings) are kepyur's (bd401c4: fumimatsu's, measured on IQ of a
// Nano 90 with a Race V3): units of 56 cells (luma blocks 20, read as 88 bits as 720p60's 22 are; colour halves 8,
// read as 36), of 66 (23 and 10, all their 92 and 40 bits), and 540p60's of 62 in the narrow band: 17 MS/s, frames 268
// symbols apart. The picture sizes are the encoder's (kepyur's decoder gives 540 lines; the encoder takes 536), the
// frames' timing 720p60's and 540p90 crop's (the same pixel clocks), 540p60's about 2.6 frames to a long one (no fixed
// cycle: 3 is the nearest). Where 960x720p60's header ends was not measured, nor the end of its stream: its picture
// is taken from symbol 19 on (720p60's header ends at 18), the front end passing over the header's kind as it does
// inside every picture and learning where its pictures begin (PictureStart), and its frames end as the others do. Not
// run on a real VTX here.
//
// 540p90 was measured on three recordings of a Nano 90 set to it (kepyur watches of 2026-12-05, 1 s each at 40 MS/s,
// both antennas: a camera taped down, at a wall, in a wardrobe; replayed, not run live here): frames 284 symbols
// apart, every 11th 285, as 540p90 crop's; after the 13-symbol header the header's kind goes on to symbol 37 or 38, so
// the picture starts at 38 or 39 and nowhere else, by the frame's place in the cycle of 11: at 38 in the first four
// frames after a long one on two of the recordings, the first two on the third, at 39 in the rest. (Why is not known:
// a guess is that the picture is ready a fixed time after the camera's frame, which the VTX's frames of whole symbols
// meet a little later each frame until a long one takes it back; that the same camera gives four frames in one
// recording and two in another says the time is not fixed from one power-up to the next.) So its pictures are taken
// from 38, the earliest they begin. Inside the picture 4 symbols of the header's kind (5 in a frame begun at 38, and
// in a long one, whose last symbol carries cells), 37 to 66 apart, leave every frame 241 symbols of cells; the stream
// ends in the next frame's symbol 2, its symbols 0 and 1 of the header's kind, as 720p60's.
//
// 540p60 was measured on one recording of a Nano 90 set to it (a kepyur watch of 2026-12-05, pilot1-...-213904, 1 s
// at 40 MS/s, two antennas, replayed): frames 268 symbols apart and every third or fourth 269; its pictures begin at
// 39 in 57 of 59 frames and at 38 in two, each the frame after a long one, 29 frames apart. So they are taken from
// 38, as 540p90's. Its stream ends where the others' do, the next frame's symbols 0 to 2 being picture symbols that
// continue it, and there the VTX stops whether the stream is whole or not (MEASURED on that recording): a frame of 268
// symbols brings 226 symbols of cells (186,054 or 186,055 of the 186,930), one of 269, or one of 268 with a spare
// symbol fewer, 227 (186,876 to 186,879). So in two frames of three the last row's last 15 units (14 and the Cr of one)
// are not sent, and in the rest only the very last (53 of its 62 cells): no symbol before, among or after the frame's
// own holds them (the next frame's symbols 3, 37 and 38, its first picture symbols, the spare symbols, the frame's
// own 38: each decoded there gave random blocks, changing from frame to frame), while the 227-symbol frames' units
// 30 to 43 of that row join the picture above as every other row does. The front end leaves them padding.
#pragma once
#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <iterator>
#include <string_view>
#include <utility>

#include "band.h"
#include "datalink.h"

namespace hdz {

constexpr int TAIL_END = 2;  // the next frame's symbol that brings a frame's last cells

// A kind of unit (16 x 8 pixels): its cells, two luma blocks of `luma` (8 x 8 pixels each), then its colour's two
// halves (Cb, Cr) of `chroma`. A block's stream bits are 4 a cell; what its fields ask past them reads as zeros
// (block_code.h).
struct Unit {
  int luma, chroma;
  constexpr int cells() const { return 2 * (luma + chroma); }
  // Its four blocks as their cells lie, 0 and 1 the luma's two, 2 Cb, 3 Cr: the cells of block b, and where they begin.
  constexpr int block(int b) const { return b < 2 ? luma : chroma; }
  constexpr int block_at(int b) const { return b < 2 ? b * luma : 2 * luma + (b - 2) * chroma; }
  constexpr bool operator==(const Unit &) const = default;
};
// The kinds there are (the VTX's encoder register 0x21 is half a unit's cells): 62 cells (720p60, 540p90 crop,
// 540p60), 54 (1080p30), 56 (960x720p60) and 66 (540p90).
inline constexpr Unit kUnit62{22, 9}, kUnit54{19, 8}, kUnit56{20, 8}, kUnit66{23, 10};

// The shape the goggles show a mode's picture at (hdzero-goggle src/core/app_state.c, src/driver/screen-goggle.c,
// set_ratio): in 720p60 and 960x720p60 the camera's, as the VTX's status packet gives it (msp_displayport.c
// vtxCamRatioDetect: picture_aspect, below); in 1080p30 always 16:9 and in the 540 modes always 4:3, whatever it
// gives. The VTX's firmware agrees with them for the cameras it knows (camera.c): a RunCam Micro V2 or V3 sends
// 1080p30 only when set to 16:9, and the 540 modes come only from the Nano 90, which is 4:3; the phone's recordings
// say 0x55 in 1080p30 and 0xAA in 720p60 and 540p90 crop.
enum class Aspect : uint8_t { Camera, Standard, Wide };  // the camera's, 4:3, 16:9

struct Mode {
  const char *name;
  int frame;         // symbols from one frame's start to the next ...
  int long_every;    // ... and every long_every-th frame one more
  int picture_from;  // the frame's first picture symbol (the header is its symbols 3 to 15) ...
  bool measured;     // ... MEASURED on a real VTX's frames; if not, the first it may be (PictureStart learns the rest)
  int w, h;          // the picture, pixels
  int rows, units;   // its rows of 8 lines, and units of 16 pixels in a row
  Unit unit;         // a unit's blocks
  Band band;         // its OFDM's sample rate: 27 MS/s, or 17 in the narrow band (540p60)
  Aspect shown;      // the shape its picture is shown at

  constexpr size_t row_cells() const { return size_t(units) * unit.cells(); }  // cells of a picture row
  constexpr size_t stream() const { return size_t(rows) * row_cells(); }       // cells of a frame's picture
  constexpr int cycle() const { return long_every * frame + 1; }               // symbols in long_every frames
  // The symbols from the first that carries the picture's cells to the one that brings its last, the next frame's
  // symbol TAIL_END (as the screen's latency counts them: render/latency.h).
  constexpr int picture_symbols() const { return frame + TAIL_END - picture_from; }
  // Frames a second: msps / (N + CP) symbols a second.
  constexpr double fps() const { return msps(band) * 1e6 / 1056 * long_every / cycle(); }
  constexpr double symbol_s() const { return 1056 / (msps(band) * 1e6); }  // a symbol's time
};

inline constexpr Mode k720p60{"720p60", 426, 7, 17, true, 960, 720, 90, 60, kUnit62, Band::Wide, Aspect::Camera};
inline constexpr Mode k540p90crop{"540p90 crop", 284, 11, 55, true, 720, 536, 67, 45, kUnit62, Band::Wide,
                                  Aspect::Standard};
inline constexpr Mode k1080p30{"1080p30", 852, 4, 34, true, 1440, 1080, 135, 90, kUnit54, Band::Wide, Aspect::Wide};
inline constexpr Mode k960x720p60{"960x720p60", 426, 12, 19, false, 960, 720, 90, 60, kUnit56, Band::Wide,
                                  Aspect::Camera};
inline constexpr Mode k540p90{"540p90", 284, 11, 38, true, 720, 536, 67, 45, kUnit66, Band::Wide, Aspect::Standard};
inline constexpr Mode k540p60{"540p60", 268, 3, 38, true, 720, 536, 67, 45, kUnit62, Band::Narrow, Aspect::Standard};
inline constexpr const Mode *kModes[] = {&k720p60, &k540p90crop, &k1080p30, &k960x720p60, &k540p90, &k540p60};
// How many of the decoder's modes a front end of a band sees, and that one when it is one (the narrow band's 540p60:
// then nothing is to be told), else nullptr. (A count of values: GCC's sanitizer builds take no comparison of these
// objects' addresses as a constant.)
constexpr int modes_of(Band band) {
  int n = 0;
  for (const Mode *m : kModes) n += m->band == band;
  return n;
}
static_assert(modes_of(Band::Narrow) == 1 && k540p60.band == Band::Narrow, "540p60 alone is narrow");
inline const Mode *only_mode(Band band) {
  if (modes_of(band) != 1) return nullptr;
  for (const Mode *m : kModes)
    if (m->band == band) return m;
  return nullptr;
}

// What holds a picture of any mode: the most any of them has of each measure (`of`: a member of Mode, or a function
// of it).
template <class Of>
constexpr auto largest(Of of) {
  auto most = std::invoke(of, *kModes[0]);
  for (const Mode *m : kModes) most = std::max(most, std::invoke(of, *m));
  return most;
}
constexpr int MAX_W = largest(&Mode::w), MAX_H = largest(&Mode::h), MAX_ROWS = largest(&Mode::rows);
constexpr size_t MAX_STREAM = largest(&Mode::stream);

// A frame's mode from the symbols after its header, read one at a time (the frame's symbol s from 0: a picture symbol,
// or one of the header's kind, as symbol_kind.h tells them). A real 720p60 VTX's header goes on for 3 symbols after
// the 13 (symbols 16 to 18) and its picture begins at 19, whatever the signal (an overloaded one too); 1080p30's goes
// on to 34 and 540p90 crop's to 54. So: fewer than 5 of symbols 19 to 26 of the header's kind is 720p60, told at 26;
// else 4 or more picture symbols in 43 to 50 is 1080p30 (of the frames recorded: 7 or 8 every time) and fewer 540p90
// crop (0 nearly every time), told at 50.
class ModeReader {
 public:
  static constexpr int SHORT_FROM = 19, SHORT_TO = 26, LONG_FROM = 43, LONG_TO = 50;
  // The frame's mode once symbol s tells it (once a frame), else null.
  const Mode *symbol(int s, bool picture) {
    if (s >= SHORT_FROM && s <= SHORT_TO) header_like_ += !picture;
    if (s == SHORT_TO && header_like_ < 5) return &k720p60;
    if (s >= LONG_FROM && s <= LONG_TO) picture_ += picture;
    if (s == LONG_TO && header_like_ >= 5) return picture_ >= 4 ? &k1080p30 : &k540p90crop;
    return nullptr;
  }
  // Whether the symbols after its headers tell the mode m: one of the three above. The others share their frames'
  // timing with one of those and are told by the VTX's status byte alone (VtxMode::told).
  static bool tells(const Mode &m) { return &m == &k720p60 || &m == &k1080p30 || &m == &k540p90crop; }

 private:
  int header_like_ = 0, picture_ = 0;
};
static_assert(k540p90crop.picture_from > ModeReader::LONG_TO, "540p90 crop's header goes on past the symbols read");
static_assert(k1080p30.picture_from < ModeReader::LONG_FROM, "1080p30's picture has begun by the symbols read");
// The longest stretch at a frame's start that holds symbols of the header's kind (540p90 crop: 3 to 54). A fade can
// cut the run short and leave 13 more after it, which look like a header of their own: a header seen within this
// many symbols of a frame's start is that frame's, not a new one.
constexpr int HEADER_SPAN = k540p90crop.picture_from;
static_assert(std::all_of(std::begin(kModes), std::end(kModes),
                          [](const Mode *m) { return m->picture_from <= HEADER_SPAN; }),
              "the longest header is 540p90 crop's");

// The VTX's mode, settled from what its frames say, one frame at a time. No single frame is believed: a VTX changes
// mode on the ground, never in flight, and a 540p90 crop header reads as 720p60 when a fade cuts its run short (on
// rough recordings 1 in 14, now and then several in a row). The mode is 720p60 for a start, until MODE_FIRST frames
// in a row say it or another. After that another mode takes MODE_CHANGE more frames saying it than saying the settled
// one: about a second's frames (two at 1080p30). Each other mode is counted apart.
constexpr int MODE_FIRST = 3, MODE_CHANGE = 60;
class ModeVote {
 public:
  const Mode &mode() const { return *mode_; }
  // A frame said m. True when that made m the mode.
  bool told(const Mode &m) {
    if (&m == mode_) {
      for (int &o : other_) o = std::max(0, o - 1);
      if (!settled_ && ++agree_ >= MODE_FIRST) settled_ = true;
      return false;
    }
    agree_ = 0;
    int &o = other_[std::find(std::begin(kModes), std::end(kModes), &m) - kModes];
    if (++o < (settled_ ? MODE_CHANGE : MODE_FIRST)) return false;
    mode_ = &m, settled_ = true;
    for (int &x : other_) x = 0;
    return true;
  }
  // The frames stopped coming one after the other (a lock lost or found again): frames "in a row" start anew. The
  // mode and the frames against it stay: a VTX keeps its mode.
  void stream_broken() { agree_ = 0; }

 private:
  const Mode *mode_ = &k720p60;
  bool settled_ = false;  // mode_ was told by the frames, not taken for a start
  int agree_ = 0;         // frames in a row that said mode_ (until settled)
  // per mode (kModes' order), the frames that said it less those that said mode_ (never below 0)
  int other_[std::size(kModes)] = {};
};

// The VTX's mode as the front end follows it, frame by frame. A frame whose header was seen is read (ModeReader), and
// what it said is a vote on the mode (ModeVote) only once the next header shows that it ended where a frame of that
// mode ends. A frame begun at a false header (a fade cuts 540p90 crop's long run of the header's kind, and 13 more of
// it look like a header) reads its mode from the wrong symbols, as 1080p30 when the false header is late in the run,
// and the next header comes too soon: on the weakest 540p90 crop recording four such frames at the lock had settled
// the mode on 1080p30.
class VtxMode {
 public:
  // band: the front end's, whose modes it can see. A narrow front end's one mode is its mode from the start.
  explicit VtxMode(Band band = Band::Wide) : told_(only_mode(band)) {}
  const Mode &mode() const { return told_ ? *told_ : vote_.mode(); }
  // The VTX's status packet names m, one of the front end's modes (told_mode): from then on the frames go by m, and
  // their readings only veto a frame (one of a mode the symbols tell, read as another), and vote no more. It stays
  // through lost locks, as a VTX keeps its mode, until the status names another. True when that changed the mode (a
  // mode said again leaves the frame under way's reading standing).
  bool told(const Mode &m) {
    const bool other = &m != &mode();
    told_ = &m;
    if (other) said_ = nullptr;
    return other;
  }
  // A frame begins, `gap` symbols after the one before (0: it is the first since the stream broke): at a header seen
  // or, its header not seen, on schedule. True when that made what the frame before said the mode.
  bool frame_begins(bool header_seen, uint64_t gap) {
    const Mode *said = std::exchange(said_, nullptr);
    reader_ = {};
    if (!header_seen || !said || told_) return false;
    const uint64_t frame = uint64_t(said->frame);
    return (gap == frame || gap == frame + 1) && vote_.told(*said);
  }
  // That frame's symbol s (from 0), if its header was seen: a picture symbol, or one of the header's kind. False when
  // with it the frame says another mode than mode(): its header was misread, or the VTX's new mode is not settled
  // yet. Either way it is no picture of this mode.
  bool symbol(int s, bool picture) {
    const Mode *said = reader_.symbol(s, picture);
    if (!said) return true;
    // (a told mode the symbols cannot tell, they leave as it is)
    said_ = said, agreed_ = said == &mode() || (told_ && !ModeReader::tells(*told_));
    return agreed_;
  }
  // The frame under way has said its mode (by its symbol 26 or 50). One begun without its header is not read, and
  // never does.
  bool frame_said() const { return said_ != nullptr; }
  // ... and said mode() itself, a mode whose run of the header's kind goes on past the symbols its reading begins with
  // (540p90 crop, 1080p30): which a frame begun at a header-like run inside a picture never says, picture symbols
  // following the run (it reads as 720p60: so a 720p60 frame's word proves no header, nor does that of a mode the
  // symbols do not tell)
  bool frame_says_long_header() const { return said_ == &mode() && mode().picture_from > ModeReader::SHORT_TO; }
  // The last frame read said mode(). Only then may frames be started on schedule, their header not seen: a 1080p30
  // frame is three of 540p90 crop's and two of 720p60's, so its headers fit their schedules too, and frames started
  // on those would be its picture's middle.
  bool agreed() const { return agreed_; }
  // The frames stopped coming one after the other (a lock lost or found again): what the last one said waits for no
  // header any more. The mode and the frames against it stay: a VTX keeps its mode.
  void stream_broken() { vote_.stream_broken(), said_ = nullptr, agreed_ = false; }

 private:
  ModeVote vote_;
  const Mode *told_;            // the VTX's status byte's, or the narrow band's one mode; nullptr: the frames decide
  ModeReader reader_;           // of the frame under way
  const Mode *said_ = nullptr;  // what that frame said, once it has: a vote when the next one begins
  bool agreed_ = false;
};

// Where the frames' pictures begin, as the front end takes their cells, and whether the frame under way's has begun:
// at its first three picture symbols in a row (symbol_kind.h) from the mode's picture_from. A mode whose
// picture_from was measured (Mode::measured) has its pictures taken from there: the earliest symbol a real VTX's
// pictures were seen to begin at, or before it (720p60's from 17, two symbols before its pictures). That is a trade.
// A frame whose picture begins later than its mode's picture_from has the symbols between them open to noise, which
// can take one of them, of the header's kind, for picture and move all the frame's cells: 540p90's and 540p60's
// begin at 38 in some frames and at 39 in the others, so a frame that begins at 39 has its symbol 38 open (MEASURED
// on a 540p90 recording with noise added to 10 dB, five draws of it, on v0.1.1: 7 to 12 frames of 85 moved so,
// against 31 to 41 taken from symbol 19 and 14 to 27 from the median of the last frames' starts, as a start was
// learned then; and since a symbol's kind is told by how its cells lie, symbol_kind.h picture_cells, the frames that
// came as static: 14 to 21 of the 60 given, against half to all of them from 19 and 17 to 59 from that median; and
// since a symbol before the frame's picture has begun whose points lie on the axes is the header's, symbol_kind.h
// Place::Before: on a 1080p30 recording with noise added to 8 dB the header's last symbol was taken for picture in
// half the frames without it, in 1 of 100 with it; on the three 540p90 recordings and 540p60's, each eight times in
// a row with noise from the first sample, three draws, on main 7e85302: the same frames from 12 dB up and on two of
// them at every level, and at 10 and 8 dB on the other two 0 to 8 fewer of about 680 static, none more). Taken from
// a later symbol, every frame that begins earlier loses that symbol's cells and has the rest moved, noise or not:
// from 39, 540p90's frames that begin at 38 (two or four in its cycle of 11) came as static, 9 to 19 a second, and
// 540p60's two in 59; so the earliest start is the floor, even where it is rare. A VTX whose pictures begin earlier
// than its mode's picture_from would have those frames cut the same way.
//
// One whose picture_from was not measured (960x720p60) has its pictures taken from there (symbol 19) while the front
// end learns where they begin, and after that from the earliest symbol a share of its frames' pictures began at (one
// frame in SHARE, two at least), once ENOUGH frames have taught. A VTX does not change its format in flight, so what
// is learned is kept for as long as the mode stands, through fades and lost locks, and a frame teaches only when it
// began at its header and the signal is clean (SymbolKinds::quiet). In noise a picture seems to begin early or late
// (MEASURED on the 540p90 recording above: every frame's start told right clean and at 16 dB, one of 86 wrong at 14
// dB, one of 81 at 12, 15 of 63 at 10, at ten symbols from 19 to 37), and noise is when the floor is wanted, not when
// it can be found. The earliest start, the floor above, and not the commonest: learned as the median of the last 15
// frames' starts, 540p90's settled at the later of its two, and 15 frames do not tell a start few frames have from
// noise. An earlier start that shows later is taken as soon as it has its share; a later one only when the start it
// has is down to half a share: a frame cut is the worse mistake. The counts are halved when FULL frames have taught,
// which leaves the shares as they were.
// (The synthetic transmitter's 960x720p60 has 39 symbols of the header's kind from 19 on. Noise alone takes none of
// them for picture, at 8 and 10 dB, eight seeds; a dip over them does: kp_hdz_tests
// a_start_learned_and_kept_through_noise. kp_hdz_rules_tests holds the rule.)
//
// MEASURED on 540p90 and 540p60 as if they had not been measured (picture_from 19, learned), on main 1b94654: each of
// the four recordings eight times in a row with both antennas, 4 s clean, then 4 s with noise added, five draws. What
// is learned is the measured floor: in every draw of the three 540p90 recordings as many frames of the noisy 4 s came
// as static as from 38 (on the weakest, in the first draw, the same frames to the byte, clean and at 14, 12 and 10 dB).
// On the weakest of them none of 348 at 12 dB and 0 to 6 at 10 dB, where from 19 with nothing learned 0 to 3 and 28 to
// 49 did and from the median 123 and 123 to 127; on the other two 0 to 2 down to 10 dB, as from 38 and from 19, where
// the median left 48 to 50 and 105 of about 340. Clean, no frame is cut (as many come as static as from 38 and from 19:
// none, but 7 of Wall's 673), where the median cut 105 to 236 of 540p90's 680 and 16 of 540p60's 472. 540p60's start is
// learned in its first 4.3 s of a clean signal (256 frames), and at 14 to 10 dB its frames come whole from 19 as from
// 38, so these runs do not tell its floor. With the noise there from the first sample nothing is learned on the weakest
// recording at 12 dB and under, and its frames are those taken from 19: 5 to 14 of 674 static at 12 dB, where from 38
// has 0 to 1 and the median 233. So a watch begun in a weak signal has no floor until it has had some seconds of a
// clean one.
class PictureStart {
 public:
  explicit PictureStart(const Mode &m) { mode(m); }
  // The frames go by m from now on: what was learned of another mode goes.
  [[gnu::noinline]] void mode(const Mode &m) {
    first_ = from_ = m.picture_from;
    learn_ = !m.measured, n_ = 0;
    std::fill(std::begin(began_), std::end(began_), uint16_t(0));
  }
  // A frame begins, its picture has not: at its header, or on schedule (`header` false). Where the picture of one begun
  // on schedule begins is not learned from: it may be a symbol off (and its header, should it show a symbol later,
  // leaves it where it began: FrontEnd::start_frame).
  void frame_begins(bool header) { run_ = 0, header_ = header; }
  // The frame's symbol s (from the mode's picture_from on): a picture symbol or not. `quiet`: the signal is clean
  // (SymbolKinds::quiet); where the picture of a frame begun at its header begins is learned from then only.
  void symbol(int s, bool picture, bool quiet) {
    if (run_ >= 3) return;
    run_ = picture ? run_ + 1 : 0;
    if (run_ == 3 && header_ && quiet && learn_) began(s - 2);
  }
  bool begun() const { return run_ >= 3; }  // the frame's picture has begun
  int from() const { return from_; }        // the first symbol of a frame its cells are taken from

  static constexpr int SPAN = 64;          // symbols from picture_from on a start is counted at (later: as the last)
  static constexpr unsigned ENOUGH = 256;  // frames learned from before the pictures are taken from a later symbol
  static constexpr unsigned SHARE = 256;   // a start counts when a 256th of those frames began there (two at least)
  static constexpr unsigned FULL = 4096;   // frames at which the counts are halved (the shares stay)
  // The SPAN counts add up to the frames that have taught: once ENOUGH have, one of them has its share; and halved,
  // they still add up to more than ENOUGH, so the ENOUGH-th frame comes once a mode
  static_assert(SPAN <= SHARE && 2 * SPAN <= ENOUGH && FULL - SPAN > 2 * ENOUGH, "a start is found, first once a mode");

 private:
  // (once a frame, and mode() once a mode: kept out of the front end's per-symbol code, whose loops come out longer on
  // arm64 with them inlined)
  [[gnu::noinline]] void began(int at) {
    began_[std::min(at - first_, SPAN - 1)]++;
    if (++n_ == FULL) {
      n_ = 0;
      for (uint16_t &c : began_) c /= 2, n_ += c;
    }
    if (n_ < ENOUGH) return;
    const unsigned least = std::max(2u, n_ / SHARE);
    int i = 0;
    while (began_[i] < least) i++;
    // the first start learned, at the ENOUGH-th frame; after it an earlier one at once (a frame cut is static for
    // certain), a later one only once the start it has is down to half a share
    if (n_ == ENOUGH || first_ + i < from_ || began_[from_ - first_] < least / 2) from_ = first_ + i;
  }

  // (148 bytes, 4-aligned: FrontEnd's equalizer arrays come after this, and its per-carrier loops are as long on arm64
  // at these offsets as at those of the 48 bytes this was before; an 8-byte move once made two of them longer)
  uint16_t began_[SPAN] = {};    // how many frames' pictures began at each symbol from first_ on
  bool learn_ = false;           // from_ is learned (a mode whose picture_from was not measured)
  bool header_ = false;          // the frame under way began at its header (frame_begins): it may teach
  int first_ = 0, from_ = 0;     // the mode's picture_from, and where its pictures are taken from
  int run_ = 0;                  // the frame's picture symbols in a row from its picture_from, up to 3
  unsigned n_ = 0;               // frames that have taught (the counts' sum)
};
static_assert(sizeof(PictureStart) == 148 && alignof(PictureStart) == 4, "FrontEnd's arrays keep their places");

// The VTX's own word on its mode: the first byte of its status packet (the data link: Osd::status), as the goggles
// read it (hdzero-goggle src/core/msp_displayport.c, camTypeDetect; the names after its video_resolution_t). A mode
// the decoder takes is one of kModes by the same name. The others are named so that a watch can say which mode it
// cannot show: their frames are not those of kModes, but the symbols after the headers alone do not tell (before the
// decoder took 1080p30, its frames read as 540p90 crop), and the picture they decode to is noise.
struct StatusMode {
  uint8_t code;
  const char *name;
};
inline constexpr StatusMode kStatusModes[] = {  // (camTypeDetect's order)
    {0xAA, "720p60"},
    {0x99, "720p60"},  // (what the VTX's firmware sends now: seen on the air 2026-12-06)
    {0x66, "720p50"},
    {0xCC, "720p30"},
    {0xEE, "540p90"},
    {0x55, "960x720p60"},  // (not seen on the air here)
    {0x44, "540p90 crop"},
    {0x33, "540p60"},
    {0x77, "1080p30"},
    {0xBB, "1080p24"},
};
// Whether the decoder takes the mode the goggles call `name`: a mode added to kModes is taken from then on, with
// nothing to change here ...
constexpr bool decoder_takes(std::string_view name) {
  return std::any_of(std::begin(kModes), std::end(kModes), [name](const Mode *m) { return name == m->name; });
}
// ... as long as it goes by the goggles' name (under another it would count as not decoded, and have its frames kept
// back)
static_assert(std::all_of(std::begin(kModes), std::end(kModes), [](const Mode *m) {
  const auto named = [m](const StatusMode &s) { return std::string_view(s.name) == m->name; };
  return std::any_of(std::begin(kStatusModes), std::end(kStatusModes), named);
}), "every mode the decoder takes goes by the name the goggles give it");
// The mode a status packet's first byte names; nullptr: a byte the goggles do not know.
inline const StatusMode *status_mode(uint8_t code) {
  for (const StatusMode &m : kStatusModes)
    if (m.code == code) return &m;
  return nullptr;
}
// The mode the VTX says it is in, when that is one the decoder does not take: then the front end gives none of its
// frames, whatever they read as, and a watch names the mode instead. nullptr otherwise (no status packet yet, a mode
// the decoder takes, a byte the goggles do not know): the frames decide, as they do before the data link has a packet.
inline const StatusMode *undecoded_mode(const Osd &link) {
  if (!link.have_status) return nullptr;
  const StatusMode *m = status_mode(link.status[0]);
  return m && !decoder_takes(m->name) ? m : nullptr;
}
// The decoder's mode the VTX says it is in, once two status packets in a row have said it, if it is of a front end of
// the band (VtxMode::told); nullptr otherwise. The byte is how 960x720p60 and 540p90 are told from 720p60 and 540p90
// crop, whose frames' timing they share; until it comes the frames decide among the modes they tell.
inline const Mode *told_mode(const Osd &link, Band band) {
  if (!link.have_status || link.status_repeats < 2) return nullptr;
  const StatusMode *said = status_mode(link.status[0]);
  if (!said) return nullptr;
  for (const Mode *m : kModes)
    if (std::string_view(m->name) == said->name && m->band == band) return m;
  return nullptr;
}
// The shape the goggles would show a picture of the mode m at (Mode::shown), as the data link last had the VTX's
// status: "4:3" or "16:9"; nullptr while it is not known (in a mode shown at the camera's shape, before a status
// packet, or one whose ratio byte the goggles do not know: they keep the one they had).
inline const char *picture_aspect(const Mode &m, const Osd &link) {
  Aspect a = m.shown;
  if (a == Aspect::Camera && link.have_status) {  // the camera's: the packet's byte 15
    if (link.status[11] == 0xAA) a = Aspect::Standard;
    if (link.status[11] == 0x55) a = Aspect::Wide;
  }
  return a == Aspect::Standard ? "4:3" : a == Aspect::Wide ? "16:9" : nullptr;
}

}  // namespace hdz
