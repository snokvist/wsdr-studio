# kepyur's analog video decoder (vendored)

Every file here except this README is copied unchanged from `native/dsp/` of
[kepyur](https://github.com/gilankpam/kepyur) by Gilang (gilankpam), the Android analog FPV receiver
built on wifi-sdr, at commit `43406cd0b550ceedfdcd2fff69f796376791c98a` (main after v0.0.2,
2026-12-11), without its `hdz/` (the HDZero decoder). kepyur is GPL-2.0 (its LICENSE), as wsdr-studio is. Since kepyur's PR #7 the
decoder is fpvDROID's (github.com/Auburn/fpvDROID, GPL-2.0, a fork of kepyur) with kepyur's speedups.

It turns IQ from an analog FPV video transmitter (FM composite video) into pictures: a DC block and mixer
to the carrier, a halfband to 20 MS/s, a channel filter while the sync is noisy, the FM discriminator, sync
(line and field) that follows the signal's levels, holds the line grid through a weak signal and coasts
through a dropout, and the colour decoder (NTSC and PAL; black and white when the colour burst is too weak).
Pictures are 720 x 484 (NTSC) or 720 x 576 (PAL). Measured in kepyur: a real R4 NTSC recording with noise
added down to 4 dB CNR gives 176 of 175 frames (50 before the fpvDROID decoder).

wsdr-studio uses it through `src/video.cpp` (`kp::FrontEnd`); CMakeLists.txt builds the list in kepyur's
`sources.cmake`. To update, replace these files with a newer kepyur's `native/dsp/*` (not `hdz/`) and change
the commit above; keep them unchanged here so that is all an update takes.
