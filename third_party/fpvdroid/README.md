# fpvDROID's analog video decoder (vendored)

Every file here except this README is copied unchanged from `native/dsp/`, and `combine*` and `antenna_weights.*` from
`native/radio/`, of
[fpvDROID](https://github.com/Auburn/fpvDROID) by Auburn, the Android analog FPV receiver built on wifi-sdr,
at commit `8568372c7311fa0935578f98e5257322d6a0be9c` (after v1.2.0, 2026-12-23), without its `hdz/` (the HDZero
decoder). fpvDROID is GPL-2.0 (its README), as wsdr-studio is. It is a fork of
[kepyur](https://github.com/gilankpam/kepyur), which this folder came from before; kepyur is no longer
developed, and the decoder's work is in fpvDROID.

It turns IQ from an analog FPV video transmitter (FM composite video) into pictures: a DC block and mixer
to the carrier, a halfband to 20 MS/s, a channel filter while the sync is noisy, the FM discriminator, sync
(line and field) that follows the signal's levels, holds the line grid through a weak signal and coasts
through a dropout, and the colour decoder (NTSC and PAL; black and white when the colour burst is too weak).
Pictures are 720 x 484 (NTSC) or 720 x 576 (PAL). `combine.*` joins an adapter's two antennas before it.

wsdr-studio uses it through `src/video.cpp` (`kp::FrontEnd`, `kp::Combiner`); CMakeLists.txt builds every `.cpp` here. To update, empty this folder but for this
README, copy in a newer fpvDROID's `native/dsp/*.cpp` and `*.h` (not `hdz/`) and `native/radio/combine*` and
`antenna_weights.*`, and change the commit above;
keep them unchanged here so that is all an update takes.
