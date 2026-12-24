// fpvDROID: the two analog standards the decoder knows, and what it keeps of each line and field.
#pragma once

namespace kp {

// The decoder's video is the discriminator's output, so many samples a second whatever the adapter's stream has
// (FrontEnd), and it draws a line of it so many pixels wide: a sample and a half to a pixel, to the digit, which is the
// comb filter's grid (LineSeparator).
inline constexpr double kDecoderFs = 20e6, kSamplesPerPixel = 1.5;
inline constexpr int kPictureWidth = 720;

// The part of each field that the decoder draws, which is also the frame's size: the whole picture, with a sliver of
// blanking round it.
struct PictureWindow {
  double start_us;  // its left edge after the hsync's leading edge ...
  double width_us;  // ... and its width
  int first_line;   // its top line, counted from the line of the field's first broad pulse ...
  int lines;        // ... and how many lines it takes from each field, the field's rows: 0 .. lines - 1 ...
  int lit_from, lit_to;  // ... of which those outside [lit_from, lit_to) are black in the frame
  constexpr int frame_lines() const { return 2 * lines; }  // a frame's height: both fields' lines
};

struct VideoStd {
  double T_us;      // line period
  int field_lines;  // whole lines in an odd field; an even one has one more
  double fsc;       // colour subcarrier, Hz
  float white;      // blanking to white, in sync depths
  PictureWindow window;
  const char *name;
  constexpr double field_hz() const { return 1e6 / (T_us * (field_lines + 0.5)); }  // fields a second
};

// Across, the window is BT.601's line (720 samples at 13.5 MHz, from `lead` samples after the hsync: 122 for 525
// lines, 132 for 625) and a sliver either side. That line is what an FPV camera and its OSD fill. An OSD chip of
// the MAX7456 kind draws 30 characters of 12 pixels at 6.75 MHz, which is those 720 samples. The standards'
// narrower active line (NTSC 9.4-62.0 us, PAL 10.5-62.5 us, which this decoder used to keep) cut about a third
// off the outer characters on both sides.
// Measured on the recordings in logs/ (not in the repo):
//  - NTSC (strips/lit): the camera's picture 8.85-62.3 us, the OSD 9.0-62.3 us; BT.601's line is 9.04-62.37 us.
//  - PAL (pixel7a, pixel8: one quad's OSD on its chip's own grey, with no camera): the grey (the OSD's 30 columns)
//    9.65-62.85 us, the text 10.0-62.45 us; BT.601's line is 9.78-63.11 us.
// The sliver ahead keeps the camera's first pixels and begins after the colour burst. The one after ends ahead of
// the next hsync and of the low-pass's ringing before it: 54 us in all, as long as the picture's pixels are.
constexpr PictureWindow bt601_window(int lead, int first_line, int lines, int lit_from, int lit_to) {
  constexpr double kAheadUs = 0.44, kWidthUs = kPictureWidth * kSamplesPerPixel * 1e6 / kDecoderFs;
  return {lead / 13.5 - kAheadUs, kWidthUs, first_line, lines, lit_from, lit_to};
}

// Down: an NTSC camera's 240 picture lines are 18-257, 19-258 or 20-259 after the line of the first broad pulse, by the
// camera and by the field (16 recordings), and line 260 is the next vertical sync's equalizing pulses in both fields,
// so lines 18-259 are kept: 720 x 484, the whole picture shown at 4:3. A camera whose 4:3 picture fills 53.45 us and
// 240 lines keeps its shape to within 0.5 %; the standard's window stretched it 1.6 % wide.
// PAL keeps the standard's lines, 22-309 (line 310 is equalizing pulses in one of its two fields; the OSD's
// text ran on lines 26-251). Being wider and no taller, it shows a PAL camera's 4:3 picture (52-53.3 us wide)
// 1.4-3.9 % narrow. That is unmeasured, because the PAL recordings have no camera.
//
// White: NTSC sends it 100 IRE above blanking with a sync of 40, PAL 700 mV with a sync of 300.
//
// Of the lines, the ones that not every camera has in both fields are black: NTSC's 18, 19, 258 and 259, and PAL's 22
// (half a line in the one field, blank in the other). A line that is picture in one field and blanking in the next
// flickered along the picture's edge: it changed by 20 to 145 levels from picture to picture, and the lines beside it
// by 1 to 8.
inline constexpr VideoStd kNtsc{63.5556, 262, 315e6 / 88, 100.f / 40, bt601_window(122, 18, 242, 2, 240), "NTSC"};
inline constexpr VideoStd kPal{64.0, 312, 4.43361875e6, 700.f / 300, bt601_window(132, 22, 288, 1, 288), "PAL"};
static_assert(kNtsc.field_hz() > 59.9395 && kNtsc.field_hz() < 59.9405 && kPal.field_hz() == 50);

}  // namespace kp
