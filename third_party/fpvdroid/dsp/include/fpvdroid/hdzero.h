// fpvDROID's HDZero decoder for another project (CMake: fpvdroid::hdz).
//
//   hdz::Decoder decoder({.offset_hz = carrier_hz, .band = band});
//   decoder.push(iq, pairs, [](const uint8_t *rgbx, const hdz::Mode &mode) { ... });   // int16 I and Q in turn
//
// The rate is 40 MS/s, and the ADC's full scale the int16's: the adapter's 12-bit values << 4, as a .cs16 has them. The
// band is told from the samples first (hdz::band_shown): a decoder locks to its own alone. Samples lost on the way are
// to be said (Decoder::lost), so that the frame under way keeps its place. DecoderOptions:
//   .dc_corner_hz = hdz::kDcCornerHz   an RTL8812BU's samples: its DC filter is undone. Another receiver's: left out.
//   .antennas = 2                      the second antenna's samples, of the same instants, are push's iq_b. (Or the better
//                                      antenna alone at a time: hdz::AntennaSelect ahead of a decoder for one.)
//   .hide = true                       blocks received badly are hidden (blocks.h Hide), as in the app.
// The flight controller's OSD is not in the pictures: Decoder::osd() has its characters, and kp::OsdPainter draws them with
// the goggles' font.
#pragma once

#include "../../hdz/band.h"
#include "../../hdz/hdz.h"
#include "../../hdz/osd_draw.h"
#include "../../hdz/select.h"
