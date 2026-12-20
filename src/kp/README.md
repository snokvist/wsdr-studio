# Decoder modules written for fpvDROID

These files are wsdr-studio's, written to fpvDROID's conventions (namespace `kp`, its comment style, GPL-2.0)
so that they can be offered to [fpvDROID](https://github.com/Auburn/fpvDROID) as they are. They use nothing of
Studio's: only fpvDROID's decoder headers (`third_party/fpvdroid`), which they include by path here because
`src/video.h` would shadow fpvDROID's `video.h`. To move them upstream, copy them into `native/dsp/` and change
those two include lines back to `"video.h"` and `"m2m4.h"`.

- `line_quality.*`: how clean each row of a picture came out, from the IQ the decoder was given (M2M4 over the
  line's samples, placed by the field's `LineTimes`).
- `field_merge.*`: one picture from several adapters' decoders on the same channel, row by row: the weighted
  mean of their rows by that quality, or the cleanest row (`select`).

CMakeLists.txt builds them with fpvDROID's decoder, with its flags (`-ffast-math`: the quality's inner loop is
vectorised by it). `docs/ANALOG-MERGE.md` has the measurements behind them.
