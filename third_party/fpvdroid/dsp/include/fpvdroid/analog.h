// fpvDROID's analog FPV video decoder, NTSC and PAL, for another project (CMake: fpvdroid::dsp).
//
//   kp::FrontEnd decoder(40e6, carrier_hz, [](const kp::Frame &f) { ... }, {.full_scale = 1}, {.comb = true});
//   decoder.feed(samples, n);   // std::complex<float>, any number at a time
//
// Samples lost on the way are to be said, so that the picture keeps its place: demod() and decode() in place of feed(),
// with StreamCut::lost.
// The rate is 40 or 20 MS/s: a stream of another is resampled to 20 first, and a decoder asked for one throws
// std::invalid_argument. (5 MS/s is taken too, but for what an RTL8812BU sends over USB 2, which is folded: unfold.h.)
// DecoderOpts::full_scale: how large the samples are, the adapter's 12-bit counts unless told otherwise. PictureOpts: the
// app's picture switches, here all off until switched on. The app starts with all of them on; `strips` is for a screen
// that takes a picture in parts.
// carrier_hz: where the carrier is from the stream's centre. Psd and find_humps show what there is (at 40 MS/s they allow
// for the slope of an RTL8812BU's filter), and check_video, with the same DecoderOpts, whether one of them is video.
// Two antennas: a Combiner ahead of the decoder makes one stream of both. It wants the adapter's counts, 2048 at full
// scale: the least noise it reckons with is that of their steps.
#pragma once

#include "../../combine.h"
#include "../../log.h"  // set_log_sink: where the decoder writes its log, stderr unless told otherwise
#include "../../spectrum.h"
#include "../../video.h"
