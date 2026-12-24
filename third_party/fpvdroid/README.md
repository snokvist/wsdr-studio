# fpvDROID's analog video decoder (vendored)

`dsp/` is the folder `native/dsp/` of [fpvDROID](https://github.com/Auburn/fpvDROID) by Auburn, the Android analog
FPV receiver built on wifi-sdr, whole and unchanged, and `LICENSE` its licence (GPL-2.0, as wsdr-studio's), at commit
`5d6176089d3b4eb1a6c653d5c0021991215b4347` (after v1.2.2, 2026-12-24). It is a CMake project of its own that says how to
use it (`dsp/CMakeLists.txt`, `dsp/include/fpvdroid/analog.h`). Studio links the analog decoder, `fpvdroid::dsp`; the
HDZero one in `dsp/hdz/` comes along and is not built. fpvDROID is a fork of
[kepyur](https://github.com/gilankpam/kepyur), which this folder came from before; kepyur is no longer developed.

It turns IQ from an analog FPV video transmitter (FM composite video) into pictures: a DC block and mixer
to the carrier, a halfband to 20 MS/s, a channel filter while the sync is noisy, the FM discriminator, sync
(line and field) that follows the signal's levels, holds the line grid through a weak signal and coasts
through a dropout, and the colour decoder (NTSC and PAL; black and white when the colour burst is too weak).
Pictures are 720 x 484 (NTSC) or 720 x 576 (PAL). `kp::Combiner` joins an adapter's two antennas before it.

To update, in a clone of fpvDROID (a release's tag, where there is one), and then the commit above:

```sh
rm -r $STUDIO/third_party/fpvdroid/dsp && git archive --prefix=dsp/ REV:native/dsp | tar x -C $STUDIO/third_party/fpvdroid
git show REV:LICENSE > $STUDIO/third_party/fpvdroid/LICENSE
```
