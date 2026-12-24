> fpvDROID: this directory is kepyur's `native/dsp/hdz/` (github.com/gilankpam/kepyur, GPL-2.0, at commit 8eeb161),
> with three changes. Besides 720p60 it decodes the VTX's 540p90 crop and 1080p30 (`mode.h`: the symbols after the
> frames' headers say the VTX's mode, and the frame schedule, the picture's start, size and unit of cells go by it;
> `FrontEnd::FrameFn`, `decode_frame` and `Decoder::FrameFn` take or give the mode). And a frame's picture is whole: its stream goes on into the next
> frame's symbols before its header (720p60 and 1080p30 symbol 2, 540p90 crop 0 to 2: `mode.h` `TAIL_END`), where kepyur's
> stopped at the last whole unit of the frame's own symbols (89 rows and 50 units) and left the last row's last 10
> units grey; each frame comes 3 symbols (0.12 ms) later. And the block decoder (`block_code.h`, `block_pixels.h`) gives a block's bits
> the values the goggles give them, found against a goggles' H.264 DVR of the same frames (docs/development.md
> "HDZero block format"): a group's step goes by how many of the block's bits come before it (2048 or 4096 for the
> luma's 8 to 15, 768 to 3072 for 16 to 23, 768 for 24 to 31; 160, 80 and 40 for the colour), where kepyur's has 4096
> and 320 throughout; a size of 0 keeps its sign's side; bits past the block's end read 0; and the eight codes
> kepyur's tables left unread are in them. And it evaluates the colour at each pixel's place across its 16 pixels
> instead of every value twice. So the pictures differ from kepyur's (its checks against thumb.py's
> pictures would not hold); the picture streams are the same but for the last units. Its notes below are kepyur's,
> of 720p60; `hdz_replay` is `native/tools/hdz_replay.cpp` here. In fpvDROID the radio around the decoder is
> `native/radio/hdz_watch.cpp`, the synthetic transmitter that the tests and `kp_gen --hdz` use is
> `native/tools/hdz_tx.h`, and the checks on kepyur-hd's recordings (`tests/check_*.py`) are not here: those
> recordings are not public.
>
> Inside a frame, whether a symbol brings picture cells is told first by how its cells lie
> (`SymbolKinds::picture_cells`): the "QPSK-like" symbols of the header's kind are four points on the axes, where
> every 16QAM point is 18 to 45 degrees off them. The share of inner points alone lost them in fades and noise, and
> each miss moved the rest of its frame's cells by a symbol. The measurements are in fpvDROID's
> `docs/development.md`, HDZero, "Stream slips". And a symbol's kind, which the frames' headers are found by and their
> mode read, is told the same way first (`SymbolKinds::picture`), the share's line deciding only where the lie does
> not: by the line alone headers were lost in fades and where the header's kind's share sat on it ("A symbol's kind"
> there).
>
> After samples go missing the window can be left off the symbols where the continual pilots do not show it (they
> sit on carriers that are multiples of 4, so a window 256 or 512 samples from a symbol's finds them turned by whole
> turns). The equalizer then gets cells that lie as neither kind of symbol, says so, and `FrontEnd::track` asks the
> cyclic prefix where the symbols start, as it does when the pilots are incoherent; kepyur's found such a lock only
> by its half second without a picture. Measured in the same file, "Missing samples". When the prefix puts them
> elsewhere, the window is moved there (`FrontEnd::move_window`: the carrier and the clock kept) where kepyur's locks
> again over 200 symbols, which the next missing samples often fell among ("Moving the window after missing
> samples"). A frame that says its mode by the run of the header's kind after its header (540p90 crop, 1080p30)
> keeps the headers seen in its picture out, as its own (`FrontEnd::own_span`), where after a lock or a move, before
> two headers whole frames apart showed the frames' rhythm, a header-like run in its picture began a frame of its own;
> and a header late against the rhythm by no more than its mode's run of the header's kind is that frame's own, seen
> late, and begins nothing, where two such had been taken for moved frames ("The frames' place after a break").
>
> The channel comes from the scattered pilots as they were sent (`channel.h`). A VTX sends each of them always with the
> same sign, by one rule, and at 4/3 of the cells' size; kepyur's took the signs for unknown, averaged the pilots
> squared over 32 symbols, unwrapped the roots along the band, told each half's 180 degrees by the continual pilots, and
> took the scale from a running mean of the cells' power. Here they are averaged as they are, over the 16 symbols around
> the four that share their gains, and a smooth channel is fitted through them; its phase and size are the cells'. Only
> symbols that were received count: one with less signal than noise is a lost one, like a placeholder's. Measured in
> the same file, "The scattered pilots". (What is said of the estimate, its window and its scale below is kepyur's.)
>
> The adapter's DC canceller leaves a notch at the samples' 0 Hz (the carriers 64–80 that kepyur's `frontend` check
> counts apart, below), which turns a comb carrier within a carrier or so of it by up to 90 degrees against its
> neighbours. `channel_from` (`channel.cpp`) takes that comb carrier from its neighbours, and the resampler undoes the
> filter itself in the samples (`kDcCornerHz`). Measured in the same file, "The adapter's DC" and "The adapter's DC
> filter, undone".
>
> The adapter's own offset (its LO leak, at the samples' 0 Hz) comes off in every `Resampler`, of whatever it is
> given. kepyur's took it off only when asked (`remove_dc()`, "Two antennas" below), which it was with two antennas
> combined: one antenna and the scan's HDZero try kept it, on the data carriers of six of the eight R channels and in
> the empty centre of the other two, and on an empty channel the front end locked onto it 560 times a second. Best's
> selector still takes each antenna's own out first (`select.h`). Measured in the same file, "The adapter's offset".
>
> The resampler works eight groups of 40 inputs out side by side (`resample.cpp`, `eight.h`), and it, the FFT and the
> rest of the front end's work on the samples (`symbol.cpp`) count in 16-bit floats on a phone whose cores have ARMv8.2's
> FP16 and in 32-bit ones elsewhere; the samples between them are 16-bit floats everywhere. The filter is the one
> described below; what is said below of these loops and their speed is of the form before. `docs/development.md`, HDZero,
> "The resampler, eight groups side by side" and "The samples and the FFT in 16-bit floats".
>
> So does the block decoder's inverse DCT, and a picture row is kept in 16-bit whole numbers until it becomes pixels, on
> any machine: no level more than 1 off the 32-bit floats before. The same file, "The block decoder's arithmetic". The
> block decoder is in four files now: a block's bits (`block_code.h`), its pixels (`block_pixels.h`), what repairs it
> (`block_repair.h`) and the frame (`blocks.cpp`).
>
> Blocks received badly can be hidden. With `FrontEnd::set_doubt` each cell's byte carries, above its four stream
> bits, which of them are in doubt (`doubt.h`: by the symbol's noise and the cell's own carrier's), and `decode_rows` with
> a `Hide` (`blocks.h`, `block_repair.h`) shows a block that has such bits and breaks off from the blocks around it
> another way where that fits better: read again with one doubted bit turned, or as it was last shown, from the cells the
> `Hide` keeps of it, for at most four frames in a row. Without them both, the decoder is as it was. The measurements are
> in fpvDROID's `docs/development.md`, HDZero, "Hiding blocks received badly".

# kepyur-hd native decoder

> These are kepyur-hd's notes as they stood when it was merged into kepyur (2026-11-30); the measurements hold,
> the paths and names are that project's. Here: `dsp/` is `native/dsp/hdz/`, its radio is
> `native/radio/watch_hdz.cpp` (the shared half in `radio.cpp`), `hdz_live` / `hdz_sim` are
> `kp_live --kind hdz` / `kp_sim`, `HDZ_SIM_*` are `KP_SIM_*`, the build directory is `build/desktop`
> (`scripts/build-desktop.sh`), the tests `ctest -L kp` there, and `spike/` stayed in the kepyur-hd directory
> (`-DKEPYUR_HDZ_SPIKE=`).

C++20 library that turns 40 MS/s IQ samples of an HDZero VTX into 960 × 720 RGBX frames, and the desktop
tool `hdz_replay` that runs it over `.cs16` recordings. A port of the Python spike (`spike/thumb.py`,
`spike/ofdm.py`), checked against it. Design: `docs/superpowers/specs/2026-11-20-native-decoder-design.md`.

```
samples ─▶ front end (dsp/frontend) ─▶ picture stream, 1 byte per cell ─▶ block decoder (dsp/blocks) ─▶ RGBX
```

`dsp/` has no hardware and no file access (droppable into kepyur's `native/` tree); `radio/` is kepyur's radio
(adapter + threads) around it, `jni/` the Android app's native side (app: `android/`, design
`docs/superpowers/specs/2026-11-20-android-app-design.md`); `tools/` holds the desktop programs; `tests/` the checks.

## Build and test

```
nix-shell --run 'cmake -S native -B native/build -DCMAKE_BUILD_TYPE=Release && cmake --build native/build -j'
nix-shell --run 'ctest --test-dir native/build -L hdz --output-on-failure'
```

The checks read reference files from `spike/out/ref/`, written by the Python:

```
nix-shell --run 'cd spike && python3 export_ref.py r1-g12 colours gratings-22 edges-05 levels-10'
```

`spike/gen_tables.py` writes `dsp/tables.cpp` (checked in) from the Python's tables and `spike/xor_pattern.npy`.
`ZIGZAG` is kept out of it: it is a constant in `tables.h` (the inverse DCT's sums are written out over it), to be
taken out of a `tables.cpp` made anew.

`ffmpeg` / `ffplay` from the user profile need `LD_LIBRARY_PATH` unset on this PC.

`-L hdz`: wifi-sdr and devourer (submodules under `third_party/`, at kepyur's commits) register tests of their own
that are not built here.

## hdz_replay

```
hdz_replay REC.cs16 [--b REC-b.cs16] [--offset HZ] [--start S] [--seconds S] [--chunk PAIRS] [--osd] [--frames | --bits OUT]
hdz_replay --from-bits CELLS_FILE [--frame N]
hdz_replay --coef-from-bits CELLS_FILE FRAME OUT_PREFIX
```

| flag | |
|---|---|
| `--offset HZ` | where the carrier sits in the recording (default −1.98e6, R1 tuned 5660 MHz) |
| `--b REC-b.cs16` | the second antenna's recording (the adapter's path B, as `wsdr_probe --dma 4 --path ab` writes it): both are decoded together, see "Two antennas" |
| `--start S`, `--seconds S` | part of the recording to decode (also with `--bench`) |
| `--avg N` | scattered-pilot cycles (4 symbols each) the channel estimate averages, centred (default 8) |
| `--chunk PAIRS` | IQ pairs per `push` (default 65536) |
| `--frames` | RGBX frames to stdout, the text to stderr; while no frame comes (lock lost, VTX off) the last good one is repeated every 1/60 s of input, so a clip keeps real time |
| `--osd` | after the status line, the data link: `link packets P bad B status <15 bytes> osd C x R`, then the OSD screen as text (`#`: a symbol of the goggles' font) |
| `--bits OUT` | the front end alone: each frame's picture stream (334 180 bytes) to OUT |
| `--from-bits` | the block decoder alone, on such a dump (or `spike/out/ref/NAME.cells`) |
| `--coef-from-bits` | the block parse alone: DCT coefficients of one frame |

It prints `frames F locked L carrier C Hz clock P ppm evm E dB dropped D speed X x real time` (speed = wall
time of `push` only, against pairs / 40e6).

```
hdz_replay spike/rec/r1-g12.cs16 --frames | ffplay -f rawvideo -pixel_format rgb0 -video_size 960x720 -framerate 60 -i -
```

Live, from the RTL8812BU: `native/tools/live.sh [centre-channel=132] [gain-db=12]`. The recorder
(`../vtx-spike/build-wsdr/wsdr_probe`) writes into a named pipe, `hdz_replay` reads it and `ffplay` shows the frames;
nothing goes to disk. Through a pipe, the decoder takes 6.8 s for 8 s of locked signal (17 % headroom). When it stops,
the script prints the recorder's last line; `stale` > 0 there means samples were lost because the decoder fell behind.

## Checks (ctest) and their current numbers

| test | what | now |
|---|---|---|
| `unit` | sizes; `Decoder` not copyable or movable (its callback points at itself); block parse on 100 000 random inputs and all ones, `decode_frame` on random / empty / short streams (under ASan + UBSan); resampler tones and chunking; the rotation table against sin / cos; FFT; no allocation in `Decoder::push`; the resampler apart (`push_resampled`) and the front end's two halves apart (`push_sync` + `equalize`) give the same picture streams, frame counts and evm as `push` | pass |
| `blocks_coef` | coefficients of frame 0 equal the Python's, byte for byte, five recordings | identical |
| `blocks_rgb` | pictures of frames 0–2 within ±1 per channel of `thumb.rgb` | max diff 1, ≤ 0.003 % of pixels differ |
| `frontend` | picture stream against the Python's, frames both find, carriers 64–80 (the adapter's notch) counted apart; held to the numbers below (mean within 0.05 points, every frame within 0.5 points of the worst, every clean reference frame found, no more frames than the length allows) | see below |
| `datalink` | the data link on recordings (`--osd`): `r1-g12` (no flight controller) gives status packets only, none bad; `osd-kepyur-g33-4s` (the VTX on a drone, 28 dB weaker, picture EVM −13 dB) gives Betaflight's 30 × 16 grid with the craft name, on the goggles' 50 × 18 screen. `unit` has it on a made-up stream (packets → blocks → code → noisy cells, either polarity) | 13 packets, 0 bad; 655 packets, 41 bad (`spike/osd.py`, with whole-chunk channel estimates: 734, 0) |
| `frontend_partial` | `r1-g12` cut inside frames at both ends: every frame equals one of the whole-file run | 29 frames, worst 99.997 % |
| `e2e` | `--frames` equals `--from-bits` of the same run's `--bits` | identical, 119 frames |
| `chunks` | `push` in chunks of 1, 4097, 65536 pairs | identical frames |
| `noise` | `off-r1` (VTX off): no lock, no frame, exit 0 | pass |
| `offset` | `r1-g12` with `--offset 1.0e6` (3 MHz wrong) | no lock, no frame |
| `timeline` | `cut30` from 7 s for 13 s (VTX off 8.25–17.65 s): `--frames` gives 60 frames a second through the outage | 779 of 780 |
| `pipe` | `r1-g12` read from a pipe, as `live.sh` feeds it: the same frames as from the file | same |
| `stress` | made-up long recordings (`spike/make_stress.py` → `spike/out/stress/`): every frame equals one of the `r1-g12` run | see below |
| `overload` | the front end falling behind (`hdz_overload`: `loop` resampled in banks, from 2 s to 4 s only random runs of them, as the radio's full queue passes on): a picture within 1 s of the drops ending, six seeds. Before the no-picture watchdog (locked 0.5 s without a picture → unlock) seed 4 stayed locked at evm −8 dB with no picture, as the phone did for 20 s | 0.03 s, every seed |
| `radio_unit` | the radio's rules (`radio/rules.cpp`): scan list merge, what is watched after a scan (a scan that finds nothing keeps the channel being watched), stream restarts → `usb_unstable`, EVM → bars | pass |
| `sim` | `hdz_sim` (the radio against a recording played as a tunable adapter, real time): `r1-g12` scan lists R1 only and watches it, locked, ≥ 50 fps, nothing dropped; `off-r1` scan lists nothing and idles; a watch gives whole 960 × 720 frames; a stream that jams 3 s in (`HDZ_SIM_JAM_S`) is reopened once and locks again; `osd-kepyur-g33-4s` watched gives the FC's name and the 50 × 18 screen in the status | R1, 56–58 fps |

`frontend`, cells equal outside the notch (`--avg 8`); the bar is 99.9 % or the Python's agreement with itself
where that is lower (`tests/python_self.py`: the same frames decoded from chunks shifted by 0.13 s):

| recording | tool vs Python | Python vs itself | inside 64–80 | status line |
|---|---|---|---|---|
| r1-g12 | 99.982 % | 99.994 % | 90.7 % | carrier −1 942 601 Hz, clock −10.2 ppm, evm −21.2 dB (Python: −1 942 668, −10.2, −21.4) |
| gratings-22 | 99.708 % | 99.558 % | 84.4 % | evm −21.2 dB (Python −20.2) |
| edges-05 | 99.970 % | | 84.5 % | |
| levels-10 | 99.974 % | | 83.2 % | |
| colours | 98.19 % (70 clean reference frames) | 96.64 % | 67.9 % | evm −19.0 dB (Python −17.6) |

On the weak recordings the Python's own decisions are the limit: the native decoder agrees with it better
than it agrees with itself. 21 of `colours`' 91 reference frames are left out: the Python misread a symbol's
pilot phase there (its 4-symbol cycle breaks), which shifts the rest of the frame by one cell. The native front
end follows the cycle instead (a flywheel; per-symbol readings only vote).

Averaging length against agreement (cells equal outside the notch); it is not what limits the weak recordings:

| `--avg` (cycles) | 2 | 8 | 32 | 128 |
|---|---|---|---|---|
| gratings-22 | 99.678 % | 99.708 % | 99.711 % | 99.713 % |
| colours (all matched frames) | 98.276 % | 98.742 % | 98.904 % | 98.945 % |

`stress` (about 90 s), against the tool's `r1-g12` run (119 frames, clock −10.2 ppm, carrier −1 942 601 Hz):

| recording | frames | worst match | status at the end |
|---|---|---|---|
| loop (`r1-g12` × 5, a timing / phase jump at each seam) | 595 (need 480) | 99.994 % | 1 frame dropped per seam (the one cut by it); lock back before the next frame |
| ppm+20 | 119 | 99.987 % | clock +9.8 ppm |
| ppm−20 | 119 | 99.985 % | clock −30.2 ppm |
| ramp (`r1-g12` × 2, carrier 0 → +40 kHz) | 238 (need 198) | 99.996 % | carrier −1 902 621 Hz (+40.0 kHz), 1 dropped at the seam |

## Long runs on hardware (2026-11-20)

`spike/rec/cut30.cs16`: 30 s at R1, gain 12, VTX on, switched off at 8.25 s and on again at 17.65 s (9.4 s off).
`hdz_replay spike/rec/cut30.cs16`: **1232 frames, dropped 1, locked at the end**. Before the cut 492 of 495
frame periods (about 3 to lock on at the start of the file); lock lost at the cut, the one frame it went through
dropped; no lock and no frame over the 9.4 s of noise; after power-on 740 of 741 (29 in the first 0.5 s: back
within a frame), the same as a fresh run from 17.65 s. Carrier −1 945 029 Hz just after power-on, −1 944 672 Hz at
the end; clock −9.8 ppm; evm −20.7 dB.

`spike/rec/cold30.cs16`: 40 s at R1, gain 12, VTX off at the start and switched on cold at 27.55 s (no interruption: the VTX
stayed on to the end). `hdz_replay spike/rec/cold30.cs16`: no lock and no
frame over the 27.5 s of noise; from power-on **747 frames in 12.45 s (all of them, 60 / s), dropped 0**, the
first picture whole; lock within a frame of power-on. Carrier −1 945 380 Hz one second after power-on, drifting
to −1 944 831 Hz seven seconds later as the VTX warms; clock −9.7 ppm; evm −20 to −21 dB; 2.1 × real time
over the whole file (noise is cheaper than signal). Still to capture: a power interruption while locked.

## Speed

`hdz_replay REC.cs16 --bench` loads the recording into memory, decodes it three times (fresh `Decoder`, chunks of
65536 pairs) and prints the best speed and the time per stage. Single thread, release build, this PC; on
`r1-g12` (2.0 s, 119 frames):

| round | change | speed | resample | sync + FFT | equalize + demap | block decode | colour |
|---|---|---|---|---|---|---|---|
| baseline | | 0.5 × | 1.29 s | 1.07 s | 1.20 s | 0.41 s | 0.17 s |
| 1 | `-ffast-math` on `dsp/` (as kepyur's; complex multiplies inline, float sums vectorise) | 0.7 × | 0.67 | 0.87 | 0.76 | 0.40 | 0.20 |
| 2 | resampler: mixes 8 samples at a time (re-synced at absolute multiples of 4096), filters from a linear float buffer | 0.8 × | 0.35 | 0.86 | | | |
| 3 | rotators instead of a sin / cos per bin (window ramp, pilot correction, channel) | 0.9 × | 0.35 | 0.71 | 0.50 | 0.40 | 0.19 |
| 4 | radix-4 Stockham FFT, table twiddles | 1.0 × | 0.36 | 0.53 | | | |
| 5 | one 8-lane rotator helper for the oscillator, the ramp and the pilot correction | 1.0 × | 0.35 | 0.45 | 0.50 | | |
| 6 | equalize: branch-free decisions, `norm < 0.64` for `abs < 0.8`, reciprocal | 1.2 × | 0.35 | 0.45 | 0.32 | | |
| 7 | IDCT as a sum of basis images over the nonzero coefficients (≈ 12 luma, 5 chroma of 64); colour stored as one 32-bit word | 1.2 × | | | | 0.38 | 0.08 |
| 8 | bit fields cut from packed words: no gain, reverted | 1.2 × | | | | 0.38 | |
| 9 | rotator lanes as split re / im arrays: slower (0.55 s), reverted | 1.2 × | | 0.55 | | | |
| 10 | resampler 40 taps per phase (Kaiser 55 dB; 81 dB at 15 MHz) instead of 48 | **1.3 ×** | 0.32 | 0.45 | 0.33 | 0.38 | 0.09 |
| 11 | equalizer: no trig (rotations as half-angle square roots instead of `atan2` / sin / cos), the band in one flat loop, the 16QAM decisions branch-free; same numbers up to rounding (golden cells 100.0000 %) | 1.3 × | | | **0.255** | | |
| 12 | FFT on split real / imaginary arrays, plain loops (the first pass's four outputs interleave, the others run along the stride); the carrier, then the window's ramp and the pilot correction together, as two multiplies by a table of rotations over the band (were a copy and four rotator passes over all 1024 bins) | 1.7 × | | 0.16 | | | |
| 13 | pilot fit in float on angles, polynomial `atan2` / sin / cos (no libm, no 24 rotations); the pilot-phase median by counting ranks instead of sorting; rotation tables as 8 chains side by side | 1.7 × | | **0.108** | | | |
| 14 | equalizer: everything per comb carrier as loops over all 112 (channel, steps, the gains four carriers of every gap at a time), the 180° as the sign of the scale (no flip pass), decisions straight to stream bits, the cells by an index list; band only | 1.9 × | | | **0.145** | | |
| 15 | resampler: the mixer multiplies by an oscillator table rebuilt every 4096 inputs (the 8 stepping rotators stayed scalar in the ARM build) | 2.0 × | 0.29 | | | | |
| 16 | colour from three straight arrays (chroma stored at the luma's width; `x >> 1` kept the loop scalar on ARM); the IDCT scans only the coefficients a block can carry (32 luma, 16 chroma) | **2.0 ×** | | | | 0.355 | 0.054 |

| 17 | colour: the pixel store by `__builtin_memcpy` (Android builds define `_FORTIFY_SOURCE=2`, whose checked `memcpy` kept the loop scalar there; nothing changes in this PC's GCC build) | 2.0 × | | | | | 0.054 |
| 18 | block parse: a block's bits in one 128-bit word, gathered eight cells at a time; each group cut out as one 64-bit piece and read without branches | | | | | | |
| 19 | IDCT along the lines, then down, over the whole corner a block can carry (no test for zero coefficients; lines i and 7 − i from the even and odd sums), four floats at a time by the compilers' vector type (`dsp/vec.h`), straight into the row's arrays | | | | | 0.169 | |
| 20 | resampler 32 taps per phase (cutoff 13.15 MHz), the taps four at a time (`vec.h`) | **2.6 ×** | 0.236 | 0.106 | 0.174 | 0.169 | 0.054 |

Rounds 1–11 stopped at **1.3 × real time** on one core of this PC with plain SSE2 code (no `-march`). Tried and
not kept: a sparse IDCT that cuts the loops to the nonzero rows and columns (slower: the cut loops stop
vectorising), a 32-tap resampler with the 40-tap one's cutoff (misses 45 dB at 15 MHz; round 20 moves the cutoff).

Rounds 12–16 (2026-11-20) are for the phone throttled and for a Quest 3 (one core about 0.4 of the X925): the
front end without the resampler went from 0.69 s to **0.25 s** for 2 s of signal on this PC (2.7 ×), the whole
decoder to 2.0 × real time. No hand-written SIMD: every hot loop is a plain float loop over straight arrays, and
the NDK's Clang reports each as vectorised (`-Rpass=loop-vectorize`; the per-symbol ones left scalar are the
24-pilot gather, the 28-per-quarter comb gather and the cell index list). The output is the same up to rounding:
against round 11, picture cells of `r1-g12`, `gratings-22`, `edges-05`, `levels-10` 100.0000 % equal, `colours`
99.9999 %; the arm64 build run under `qemu-aarch64` gives the PC's cells for `r1-g12`. Where the rest is: block
decode 0.355 s (parse about half, IDCT half), resampler 0.29 s (the 40-tap dot products), equalize 0.145 s, FFT
0.046 s. Not tried then: parsing the block stream straight from the cells instead of through 88-byte bit arrays;
decoding picture rows on two threads (both done in rounds 17–20).

Rounds 17–20 (2026-11-22) are for the decode thread, the fullest one on a Quest 3S (82–88 % at 1.65 GHz), and
were measured on this PC only. What a device runs is the NDK's Clang with the Android toolchain's flags, so beside
the GCC build above there is an x86-64 build by that compiler with those flags, run here
(`-DCMAKE_TOOLCHAIN_FILE=$ANDROID_NDK_ROOT/build/cmake/android.toolchain.cmake -DANDROID_ABI=x86_64
-DANDROID_PLATFORM=29 -DANDROID_STL=c++_static -DHDZ_RADIO=OFF -DCMAKE_EXE_LINKER_FLAGS=-static`); `r1-g12`, one core:

| NDK Clang, x86-64 | speed | resample | sync + FFT | equalize + demap | block decode | colour |
|---|---|---|---|---|---|---|
| round 16 | 2.1 × | 0.264 s | 0.118 | 0.148 | 0.276 | 0.115 |
| round 20 | **2.8 ×** | 0.244 | 0.117 | 0.150 | **0.141** | **0.032** |

- Colour was 3 × slower in every Android build than the vectorisation remarks said: `-D_FORTIFY_SOURCE=2` (always
  on in the NDK's CMake toolchain) replaces `std::memcpy` by a checked one, and the loop stays scalar. Check
  remarks with the toolchain's flags (`native/build-arm64/CMakeFiles/hdz_dsp.dir/flags.make`), not with `-O3` alone.
  With them, arm64: the same loops vectorise as before in `fft`, `frontend`, `datalink`, and now the colour loop.
- The block decoder mispredicted 7.5 branches a block (`perf stat`: 58 M over 357 frames), a quarter of its time:
  the bit-by-bit field loops, the groups that are there or not, the test for zero coefficients. Now 7 M.
  The decoder alone on `r1-g12`'s picture streams, Clang as above: 3.23 → **1.47 ms a frame** (blocks 2.26 → 1.18,
  colour 0.97 → 0.29); GCC 3.37 → 1.89.
- `vec.h` (GCC / Clang vector type, no intrinsics) is used in two places only, where plain loops of a short fixed
  length came out scalar in one compiler or the other: the IDCT (Clang left the pass down the block scalar) and
  the resampler's taps (Clang unrolls a loop of 32 and then does not vectorise it: 2 × slower than 40 taps).
- Resampler: what aliases onto the band starts at 27 − 11.75 = 15.25 MHz, not at 15 MHz; with the cutoff at
  13.15 MHz 32 taps are 55 dB down from there (`unit`: −61.6 dB at ±15.25 MHz, −0.20 dB at ±11.5 MHz; −0.5 dB at
  the outermost carrier, taken out by the equalizer with the channel). EVM and frames as before on `r1-g12`,
  `colours`; the weak `phone-124122` gives 66 frames, 5 dropped, evm −7.0 dB (40 taps: 65, 4, −6.9 dB). 28 and 24 taps reach 55 dB
  too, with −1.4 and −2.6 dB at the edge and 0.231 and 0.198 s: not taken.
- Output: frames within ±1 of round 16's on the five recordings (≥ 99.9996 % of bytes equal), from the same
  picture streams; picture streams 99.994–99.996 % equal (`colours` 99.68 %, the 32 taps), and their agreement
  with the Python as before (`frontend`: `colours` 98.184 %, was 98.179 %; the others unchanged).
- The radio (below) now decodes each frame on two threads. `hdz_sim` on this PC, `r1-g12` in real time, round 16
  → now: decode thread 23 % → **8 %** of a core per frame, DSP thread about 22 % → 19 %, the others as before.
- A profiler here: `nix-shell -p perf binutils --run 'perf record ...'` (not in `shell.nix`).
- Not measured: any of this on the phone or the Quest. Not done: the colour at half width through the IDCT and
  the colour loop (the chroma IDCT is twice the luma's now), 28 or 24 resampler taps.

Round 21 (2026-11-22) is for the re-lock. On a Quest 3S in flight the front end dropped blocks in bursts
(1478 in 55 s, 973 in 30 s at a 2.05 GHz cap) while its load was 50–74 %: the radio's `stall:` log lines showed
single blocks of 2–3 ms of CPU where one normally takes 0.1 ms. That is `FrontEnd::acquire`, which did its 200
symbols of prefix correlation sample by sample in double and its 64 search symbols through 65 536 `std::polar`;
in a fade the lock is lost and retaken every 8 ms or so, the front end falls behind, drops blocks, and the gaps
unlock it again.

- `acquire`: the correlation as float sums over the ring's straight runs (`corr_add`, vectorised by GCC and the
  NDK's Clang), the search symbols through `fft_symbol` (the tracker's ramp table and split FFT). On this PC a
  failed attempt 1.05 → 0.3 ms, a good one with the 200 waiting symbols' tracking 1.45 → 0.75 ms.
- `hdz_queue REC.cs16 [OFFSET_HZ [SCALE]]` replays the radio's front-end queue on a recording (blocks arrive in
  real time, 256 wait, the oldest is dropped; timings × SCALE). `phone-124122` (a fade, 66 frames when decoded
  offline), before → now: × 8: 8136 blocks dropped, 7 frames → **0 dropped, 66 frames**, deepest queue 67 of 256;
  × 10: 3241 dropped, 29 frames → 0, 66, queue 94; × 12: 11383, 7 → 0, 66, queue 170.
- Output: picture streams of `r1-g12`, `gratings-22`, `levels-10` identical; `colours`, `edges-05`, `loop`,
  `phone-124122` differ in 1–10 bytes of 10–200 million.
- Not measured: on the Quest itself (it was offline on adb). Not done: `track` still unlocks after 8 symbols
  (0.3 ms) without pilot coherence; holding the timing through a short fade would avoid the re-lock altogether.

Round 22 (2026-11-22) is for flight. With round 21 flown the front end kept up, but the picture was not smooth:
52 fps on average, 3 frames a second counted dropped and as many missing uncounted. Three 4 s captures taken by
the app in that flight (`logs/20261122-1954-quest3s-flight-captures`, R2, offset 0) show why, offline:

- `rec-195339`, normal (gain 10 dB): 239 of 240 frames. Nothing to fix.
- `rec-195444`, rough (gain 22–34 dB, 47 fps live): 195 frames, 18 unlocks. The in-band power moves by 19 dB
  within 100 ms but stays 17 dB over the noise, and nothing else transmits in the 40 MHz: the channel changes
  faster than the continual pilots' reference (64 symbols) follows, `track` saw 8 symbols without coherence
  and unlocked. Each unlock cost the frame, 200 symbols of re-lock and the next frame.
- `rec-195404`, near (gain 0 dB, level 430–870, 14 fps live): 72 frames, no unlock, the data link whole. The
  receiver compresses (peaks stop at about 1250 of 2047 from 300 rms up) and the frame headers are not seen.

What changed:

- `track` holds through symbols without pilot coherence (loops frozen, symbols still to the equalizer) and asks
  the cyclic prefix after 8 of them, and every 64 while it has no answer, where the symbols start
  (`cp_start`, 8 symbols): in place within 8 samples = the channel changed, the next symbol's pilots become the
  reference; elsewhere = samples went missing, unlock at once as before; no prefix for 512 symbols (20 ms) =
  unlock.
- `equalize_symbol` knows the frame schedule (426 symbols, every 7th frame 427: learned from the gaps between
  headers seen) and starts a frame on schedule when its header does not show, 30 frames in a row at most. Such
  a frame is delivered unless more than half its picture symbols are noise (constellation error over −18 dB;
  an input too strong gives whole frames of it).
- Frames, data-link packets with both checksums right (before → now): rough 195, 620 → **222**, 684; near
  72, 688 → 89, 687; normal 239, 797 unchanged. The frames gained carry bands of wrong blocks where the fade was.
  `phone-124122` (evm −7 dB) 66 → 60. Picture streams of the bench recordings and of `loop` (seams) as in
  round 21 (0–9 bytes apart), `ctest -L hdz` passes; `hdz_queue` × 12 on the rough capture: one block over
  1 ms (the first lock), deepest queue 104 of 256.
- Not done: the near case wants less gain than IGI 0x50 gives (untried above 0x50), or the frames shown with
  their compression. Not measured: any of this on the Quest.

## Radio: hdz_live and hdz_sim

```
hdz_live [--scan | --watch MHZ] [--antennas 1|2] [--frames] [--gain DB|auto] [--record SECONDS PREFIX] [-v]
HDZ_SIM_FILE=spike/rec/r1-g12.cs16 [HDZ_SIM_CENTRE=5660e6] hdz_sim ...     # the same, against a recording
hdz_live --scan --frames | ffplay -f rawvideo -pixel_format rgb0 -video_size 960x720 -framerate 60 -fflags nobuffer -i -
```

The app's radio on the desktop (the adapter on this PC): scan R1–R8 (tune each carrier, 30 ms of samples, a fresh
front end: listed if it locks), then watch. Status JSON on stderr once a second. Always 40 MS/s; the gain follows the
signal during a watch unless `--gain DB` fixes it (below).
Watching runs on five threads: the DSP thread unpacks banks (int16 = LA × 16, as `.cs16`) and resamples, the
front-end thread (kept on the fastest core when one core is faster than all the others, as the phone's X925; left
to the scheduler when several are alike, as on a Quest; `Radio::set_pin`, in the app `--ei pin 1|0|-1`) finds and corrects each symbol
(`FrontEnd::push_sync`), the equalizer thread makes each frame's picture stream from the symbols
(`FrontEnd::equalize`), the decode thread and a helper turn it into RGBX (each takes the next ten picture rows not
yet taken, `decode_rows`; `decode_load` is the decode thread's time per frame). The USB stream thread runs at nice −19,
the others at −10. Each queue drops its oldest entry when full
(`fe_dropped`, `eq_dropped`, `decode_dropped`), never waits; after a dropped batch of symbols the equalizer gives
up the frame in progress and waits for the next frame start.

`--antennas 2` (`Radio::set_antennas`, from the next watch on; default 1, in the Android app 2 since 2026-11-24,
`--ei antennas 1` there for one): both of the adapter's antennas, combined
per carrier (Two antennas, below). The DSP thread unpacks both antennas from each bank, resamples A and passes the
block with B's bank to a sixth thread (B's delay and resampler), which queues it for the front end. That queue
(16 blocks) is the one the DSP thread waits on when it is full instead of dropping: both resamplers must see the
same banks. (First built as a helper the DSP thread waited for on every bank: on the Quest that wait filled the
DSP thread, 48 450 banks dropped in 2 minutes.) The gain follows the stronger antenna. Status: `antennas` (what
the watch runs: an adapter with one path runs 1 and the log says so), `resample_b` (the sixth thread's load),
`level_a`, `level_b` (`level` is the larger). `--record` also writes `PREFIX-b.cs16`, as the adapter sent it, for
`hdz_replay PREFIX.cs16 --b PREFIX-b.cs16`. The scan still listens on antenna A alone. `hdz_sim` plays a
recording's `-b.cs16` twin as the second antenna; through it `ab-r2-bench-g30` (R2,
`HDZ_SIM_CENTRE=5695e6 hdz_sim --watch 5695 --antennas 2`) gives 60 fps where one antenna gives none (ctest `sim`).

`spike/rec/radio-r1.cs16` (2026-11-20, VTX on R1 at about 3 m, recorded by `hdz_live --watch 5658 --record 2`, i.e.
through kepyur's wifi-sdr branch, not `wsdr_probe`): `hdz_replay --offset -2e6` gives 119 frames, dropped 0, evm
−20.4 dB (`r1-g12`: 119, −21.2 dB). Live, `hdz_live --scan`: R1 found (the only one), then 3179 frames in 53 s at 60 fps, nothing dropped, evm −21.0 to −21.5 dB.

### Gain (2026-11-20, T4U on the PC, R1, VTX at about 3 m)

During a watch the gain follows the level of the samples (`rules.h` `GainControl`; status `gain_db`, `gain_auto`,
`level`): every 100 ms the rms (12-bit ADC units) is compared with 85–260; outside it the gain moves towards 150
in whole dB, at most 6 up or 18 down, and the next 100 ms are skipped. Every watch starts at 12 dB and a scan stays
there. A change does not restart the stream (wifi-sdr FINDINGS "Gain changes while streaming"). `--gain DB` (the
app: `--ef gain DB`) fixes the gain, `auto` (the app: 999) follows again, below 0 is the chip's own AGC.

Why, VTX off, noise against gain: 1.9 / 1.6 / 2.5 / 2.4 / 3.8 / 6.1 / 12.0 / 21 / 41 rms at 0 / 6 / 12 / 18 / 24 /
30 / 36 / 42 / 47 dB. From 30 dB up it follows the gain (the receiver's own noise); at 12 dB that would be 0.8, so
about 2.4 is the ADC's and a weak signal at 12 dB sits up to 10 dB deeper in noise than it has to.

VTX on, one 0.5 s recording per gain (the level drifted between them):

| gain dB | rms | kurtosis of I | peak | frames | evm dB |
|---|---|---|---|---|---|
| 0 | 21 | 3.11 | 76 | 29 | −15.6 |
| 5.7 | 51 | 3.34 | 214 | 29 | −19.5 |
| 12.3 | 64 | 4.12 | 291 | 29 | −20.4 |
| 18.1 | 191 | 3.02 | 657 | 29 | −20.7 |
| 23.8 | 411 | 3.07 | 1105 | 29 | −20.8 |
| 29.4 | 810 | 2.09 | 1235 | 0 | −14.7 |
| 35.1 | 1111 | 1.49 | 1407 | 0 | −11.6 |
| 49.4 | 1248 | 1.31 | 1492 | 0 | −10.2 |

The receiver limits at a peak near 1250–1500, below the ADC's 2047 (so nothing reports clipping), and an overloaded
receiver shows an rms of 800–1250: the level alone tells, and it never reads above the true one.

Live (`hdz_live --watch 5658`, 40 s, the VTX switched off and on): 12 dB, level 118–186, 60 fps, evm −20.8 to
−21.7 dB while it was on; off, the gain went 12 → 49.4 dB in seven changes (1.4 s; noise there reads 59–99); on
again, 49 → 36 → 21 → 13 dB in three changes (0.6 s), then 60 fps at 13.4 dB, level 118–162. 0 stream restarts.
Not tried: a moving signal, the phone.

Range, the VTX carried away and set down, fixed 12 dB against automatic in turns (`hdz_live --watch 5658 --gain
12|auto`, 10 s each, three pairs, the first 2 s of each left out):

| spot | gain | level | fps | evm dB |
|---|---|---|---|---|
| nearer | 12 | 51–120 | 60 / 60 / 60 | −19.7 / −19.7 / −20.7 |
| nearer | auto: 18 | 96–181 | 60 / 60 / 60 | −20.7 / −20.8 / −21.1 |
| between | 12 | 7–10 | 0 / 0 / 0 | −9.0 / −7.9 / −9.2 |
| between | auto: 36 | 94–137 | 47 / 45 / 41 | −16.5 / −13.3 / −14.0 |
| farther | 12 | 5–11 | 0 / 0 / 0 | −6.0 / −7.2 / −6.4 |
| farther | auto: 40–42 | 95–199 | 17 / 20 / 38 | −11.1 / −11.4 / −13.2 |

At the farther spot the signal is about 5 rms at 12 dB, on the ADC's noise of 2.5: no picture. With the gain at 41 dB
it is the receiver's own noise that limits (21 rms under a level of about 150) and a broken picture comes through.
One gain per run, no hunting, 0 stream restarts.

## Phone bench (vivo X200 Pro, 2026-11-20)

`scripts/phone.sh bench` builds `hdz_replay` for arm64 (NDK), pushes it and `r1-g12` to the phone and runs `--bench`
pinned (`taskset`) to the fastest core and to one of the next fastest. Dimensity 9400: cpu7 X925 3.63 GHz, cpu4–6 X4
3.3 GHz, cpu0–3 2.4 GHz. Both decode the same 119 frames as the PC (carrier −1 942 601 Hz, clock −10.2 ppm, evm −21.2 dB).

| core | resample | sync + FFT | equalize + demap | block decode | colour | whole | front end | front end without the resampler |
|---|---|---|---|---|---|---|---|---|
| cpu7 (X925) | 0.420 s | 0.643 | 0.670 | 0.380 | 0.190 | 0.9 × | 1.15 × | **1.52 ×** |
| cpu4 (X4) | 0.788 | 1.172 | 0.868 | 0.389 | 0.348 | 0.6 × | 0.71 × | 0.98 × |

After the equalizer work (speed round 11; phone cool, SoC 47 °C):

| core | resample | sync + FFT | equalize + demap | block decode | colour | whole | front end | front end without the resampler |
|---|---|---|---|---|---|---|---|---|
| cpu7 (X925) | 0.383 s | 0.566 | **0.349** | 0.337 | 0.167 | 1.1 × | 1.54 × | **2.19 ×** |
| cpu4 (X4) | 0.662 | 1.050 | 0.607 | 0.358 | 0.322 | 0.7 × | 0.86 × | 1.21 × |

**Target not met:** the equalizer step aimed at 2 × on the X925 (≤ 0.335 s) and reached 1.9 × (0.349 s); the per-gap
writes (about 0.064 s of 0.255 s on the PC, one gap at a time) are the part left, to vectorise across all 112 gaps
as the step roots already are. Equalize on the X925 1.9 × faster (0.670 → 0.349 s; the ARM build has 81 vector float ops and 44 vector compares in
it, from 19 and none). Throttled to 1.5 GHz (seen after 11 minutes of decoding) the front end needs about 2.4 × at
full clock; sync + FFT (0.566 s) is now its largest part.

After speed rounds 12–16 (same day; phone hot and charging, SoC 67 °C, so the big cores' clocks moved between runs
and only cpu0 gave repeatable numbers: an A720 held at 1.9 GHz, about what a Quest 3 core is). Round 11's binary
and the new one back to back, pinned, twice each (the pairs agree within 2 %):

| cpu0 (A720, 1.9 GHz) | resample | sync + FFT | equalize + demap | block decode | colour | front end without the resampler |
|---|---|---|---|---|---|---|
| round 11 | 0.97 s | 1.46 | 0.825 | 0.62 | 0.445 | 2.28 s, 0.88 × |
| round 16 | 0.77 | **0.425** | **0.392** | 0.64 | 0.368 | **0.82 s, 2.45 ×** |

On such a core each of the radio's three threads now fits: resampler 38 % busy, front end 41 %, block decode +
colour 50 % (before, the front end alone needed 114 %). On the X925 no run of the new binary held the full clock
(block decode, the same code, took 0.81 and 1.15 s against 0.376 s for the old binary's one full-clock run);
scaled by that, sync + FFT is about 0.15 s, equalize 0.165, resample 0.27, colour 0.11: the front end without the
resampler near 0.32 s (6 × real time, from 2.19 ×). That is an estimate: measure it cool with `scripts/phone.sh bench`.

No core runs the whole decoder in real time, so the app's radio splits it over three threads: the resampler (DSP
thread, 2.5 × on an X4), the rest of the front end (its own thread, pinned to the fastest core: 1.52 ×) and block
decode + colour (2.7 × on an X4). The front end on an X4 would not keep up; speed work on it (NEON) is the next
step if the phone does not give that thread the X925.

### 15 minutes on the phone (2026-11-20, R1, phone warm at the start)

Thermal status 1 → 3, cpu7 1.8 GHz within a minute, 1.5 GHz from about 5 minutes. For the first 5 minutes Android
moved the front-end thread off cpu7 about 3 times a second (880 re-pins); fps 21–55, the front-end queue dropped
~34 000 blocks. Then the moves stopped: 10 minutes of steady 59–60 fps at 1.5 GHz, front end ~82 % busy, nothing
dropped. Stream restarts about 2 a minute throughout. What limits the phone is where the front end runs more than
its speed.

## Quest 3S (2026-11-20, R1)

Six cores: cpu2–5 up to 2.36 GHz, cpu0–1 up to 2.05 GHz. About 45 s after the app starts (when the launch boost
ends) Horizon OS caps cpu2–5 at **1.65 GHz** for a 2D app (CPU level 3 in the compositor's `VrApi` log line;
thermal status 0, SoC 30 °C, so not heat). `adb shell setprop debug.oculus.cpuLevel 5` lifts the cap to 2.05 GHz
until the next reboot. At 1.65 GHz the front end, then one thread, needed a whole core, which is why the equalizer
now has its own thread. Thread loads from the app's status line (`logs/20261120-155400-quest3s/`):

| cpu2–5 clock | build | resample | front end | equalize | decode | picture |
|---|---|---|---|---|---|---|
| 2.36 GHz (first 45 s) | one front-end thread | 44 % | 61–67 % | | 57 % | 60 fps |
| 1.65 GHz | one front-end thread | 58–62 % | **92–100 %** | | 85 % | fps 0–60, ~45 000 blocks dropped in 2.5 min |
| 2.05 GHz (level 5) | one front-end thread | 47–49 % | 71–76 % | | 65 % | 60 fps |
| 2.36 GHz (first 45 s) | equalizer apart | 44 % | 37–42 % | 24–26 % | 57–60 % | 60 fps |
| 1.65 GHz | equalizer apart | 60–62 % | **62–65 %** | 35–36 % | 82–88 % | 60 fps, nothing dropped (35 s: see below) |

Block decode + colour at 82–88 % is now the fullest thread at 1.65 GHz. `scripts/phone.sh bench` there (the clock
during the run was not recorded): cpu2 resample 0.771 s, sync + FFT 0.475, equalize 0.488, block decode 0.794,
colour 0.393; cpu0 0.952 / 0.600 / 0.605 / 0.978 / 0.475.

**Open: the stream stops.** Four times in 25 minutes (after 3 min, 5 min, 55 s and 47 s of watching, with either
build and at either clock) the receiver gave up after restarts that got no first packet (`no packet within timeout
(bank 0 part 0)`, the chip's program running, 0 banks shipped). The one time the first fault was logged, the
adapter's packets had stopped mid-stream (`bank 211443 part 3`) and four restarts in a row failed. The app shows a
frozen picture until it is restarted; starting it again has worked every time. Once before these the adapter left
the bus (`bulk-IN status 5`). Not understood.

The same fault is in wifi-sdr's notes as the C2H wedge (`third_party/wifi-sdr/FINDINGS.md`: the 0x294 send bit
stays set, only a fresh bring-up recovers, and it depends on the USB 3 host controller): `r294 01016068` in the
fault text is bank 0's first send request, still pending. On this PC (xHCI `1022:15b7`, T4U `2357:0115`; the Quest
had a `2357:0138` adapter) `hdz_live --watch 5658` ran 15 minutes right after: 4 414 517 banks, 0 faults, 0
restarts, 54 220 frames, one second under 55 fps (`logs/20261120-164500-pc-15min/`). The owner saw the `0115`
adapter jam on the Quest too, and used the same USB-C dongle on both: the trigger is the Quest's USB 3 port.

**Recovery (not yet run on the Quest):** the radio reopens the adapter (`Radio::reopen`, a fresh bring-up with the
same frequency and gain) as soon as a restart fails, i.e. a second stream fault with no bank since the first, or
when the receiver gives up; status `reopens`. Three reopens in a row without a bank and it stops as before. From
the Quest's logs that should be about 0.6 s to notice plus 1.6 s of bring-up without a picture per jam. `hdz_sim`
with `HDZ_SIM_JAM_S=3` plays a jam (ctest `sim`).

**The jam, 2026-11-30 (Quest 3S, immersive build, R2 on two antennas, `2357:0138`, no hub; still open).** The
recovery works: 28 jams that day, 28 reopens (1.6–1.9 s each; about 2.5 s without a new frame with the 0.2 s to
notice and the failed restart). Jams come at random, with no pattern in how long the stream had run (0.7 s to
213 s). For two of them a diagnostic build added the stream's last moments to the fault text (not kept in the
tree: the last gain transfer's distance in banks, the last 8 banks' ship / end times and the host's wait for
each, and the chip's state read at the first fault instead of only after the restart):

- The chip's program stands in its send loop on exactly the packet the host waits for (`seq` = the host's bank,
  `r294` = that chunk's request with bit 16 still set). Nothing was lost on the way: the send engine did not
  finish a packet it was given. `r288` and `r284` read 0 then; `r288` bit 7 shows only after the restart.
- No gain write near: the last one 0.64 s and 7.2 s before.
- Nothing leads up to it: the last 8 banks shipped in 167–177 µs (budget 184.8) and the host took each within
  0.0–0.8 ms.
- Not the CPU: with the cores no longer dipping (README, "On the Quest") the rate was the same.
- No kernel message at any jam (dwc3 / xhci-hcd in logcat); the adapter's sysfs attributes and debugfs are not
  readable from the adb shell.
- The rate follows the USB-C adapter in the path: 13 jams in 14.8 min of watching with one, 4 in 15.5 min with
  another (about a 2 % chance of that by luck).

Unproven reading: a USB 3 link error on a data packet, and the chip's USB 3 side not surviving the retry. It
would fit the rate (one in about 10¹¹ bits), the dependence on the port and the cable path, wifi-sdr's finding
that larger packets wedge sooner, and USB 2 never doing it. Two rarer faults that a plain restart recovers may
be the same error ending better: a bank 3–260 µs late (`deadline: bank N ended 188.4 us after due`), and once a
transfer 8 bytes longer than its packet (`framing: … len 16384`). Not done: a deliberately worse cable path on
the Quest (the rate should jump); the port's link error count on a PC while streaming through the same adapter
(`/sys/kernel/debug/usb/xhci/*/ports/port*/portli`, root); an endpoint reset (`libusb_clear_halt` on 0x84) at
a jam instead of the reopen.

## Data link: status and OSD (2026-11-22)

The VTX's status and the flight controller's OSD characters travel beside the picture, on carriers −9, −10, −11
(layers and how they were found: `spike/README.md` "The data link"; Python: `spike/osd.py`). `dsp/datalink` decodes
them as the symbols come: the front end's equalizer hands it the three cells of every symbol (by the channel of comb
carrier −12 alone: the next comb carrier, −4, is in the empty centre), then a Viterbi decoder (K = 7, 133 / 171,
decided 64 cells back), the 128-bit blocks by their sync words, the bit permutation and idle XOR
(`DL_PERM`, `DL_IDLE` in `dsp/tables.cpp`), the firmware's packets with their two checksums, and the screen
(`hdz::Osd`: character codes, + 256 for the second font page, and the status packet's 15 bytes). The screen is the
goggles' (github.com/hd-zero/hdzero-goggle `src/core/msp_displayport.c` `parser_osd`): always 50 × 18; of a 30 × 16
row each string starts at column c × 427 >> 8 (the VTX marks string starts) and runs on from there; "HD 30 × 16"
sits 10 columns in and a row down; 53 × 20 (the VTX firmware's only) is kept as it is.
A lost lock restarts the stream but keeps the screen.

The radio copies the watched front end's `Osd` after each batch of symbols (`Radio::osd`, status JSON `link`:
packets, bad, the FC's name, columns, rows). The app polls it 20 times a second (`Native.osd`) and draws it over
the video (`OsdView`) with the goggles' Betaflight font, `android/app/src/main/assets/osd/BTFL_000.bmp`, unchanged
from github.com/hd-zero/hdzero-goggle (`mkapp/app/resource/OSD/FC/`, MIT; 24 × 36 px glyphs, grey 7f7f7f =
transparent). It is laid out as in the goggles (`src/core/osd.c`): a 1280 × 720 screen as tall as the picture and
centred on it, the 50 × 18 grid of 24 × 36 px cells at (20, 40), so it overhangs a 4:3 picture on both sides; shrunk
as a whole where the window is narrower than 16:9 (the Quest's panel); hidden while there is no lock.

The VTX (firmware 1.7.0) stays on 30 × 16 unless Betaflight answers its canvas question with exactly 50 × 18 or
30 × 16 (`parse_get_osd_canvas`): with any other canvas it sends the first 30 columns and 16 rows of what the FC
draws, as 30 × 16. The owner's drone did that on 2026-11-22: a name placed mid-screen arrived at column 21 of 30.

Cost: equalize + demap 0.145 → 0.175 s for 2 s of signal on the PC (the Viterbi's 64 states, three cells a symbol).
On the Quest 3S (2026-11-22, `logs/*quest3s-osd`) the overlay drew the name, voltage and timer (30 × 16, before the
goggles' layout went in; that layout has not been seen on a device). Not tried: a 50 × 18 or 53 × 20 screen from a
real FC (the layouts are the firmware's and the goggles'); the Betaflight font only, whatever FC the status names.

## Two antennas (2026-11-24)

The RTL8812BU sends both of its antennas (path A, path B) in every sample word; one antenna is what everything
above uses. `FrontEnd(offset, 2)` / `hdz_replay --b` decode the two together:

- The two paths are taken as they come. (Until 2026-12-23 B was delayed by 6 samples, wifi-sdr FINDINGS' figure for one
  board: on 17 recordings of three rigs the paths are within 0.15 samples of each other.)
- kepyur's `Resampler::remove_dc()` took the offset out of each antenna in the mixer (the mean of each 4096 samples, a
  running mean of 64 of them): B's was ~21 LSB against A's 2.4, 12 dB over one carrier; on a channel tuned without
  a shift (R2) it fills the empty centre and antenna B alone never locks. (First built as a pass of its own over
  the samples, which cost a third of a resampler; in the mixer it was 6 % of one, `--bench` resample 0.486 → 0.518 s
  for the two.)
- Both antennas hear the same transmitter through the same receiver clock, so timing, carrier and pilot phase are
  common: one set of loops, driven by the sum of both antennas' prefix correlation and continual pilots (each pilot
  over its own antenna's reference). A second resampler, ring, FFT and channel window for B.
- The equalizer finds each antenna's channel from its own scattered pilots and adds the two per carrier with the weights
  that leave the least noise (`mrc.h`: worked out with the gains, once per pilot cycle): by |h|² / noise, and since
  2026-12-23 by how much of their noise is the same. The noise is each antenna's power on the empty centre carriers.

Recordings of 2026-11-24 (T4U on the PC, R2, gain 30, VTX 3 m away behind things; `spike/rec/ab-r2-*`), frames
decoded, `--offset 0`:

| | antenna A | antenna B (DC removed) | both |
|---|---|---|---|
| `ab-r2-bench-g30`, VTX still, `--start 2 --seconds 4` (240 frames) | 0, EVM −7.9 dB | 231, −13.2 dB | **238**, −16.3 dB, 0 dropped |
| `ab-r2-move-g30`, VTX carried by hand, `--start 5 --seconds 5` (300 frames) | 119, −15.4 dB | 98, −15.1 dB | **206**, −16.0 dB |

On the still take B is the better antenna by 8 dB but weak at the low band edge, where A is strong; A has a hole
mid-band. Combining with one weight in front of the resampler gains nothing there (228 frames: the best weight is
all B). Seconds 0–4 of the moving take are overload on both antennas (level 530–790 at gain 30), which no
combining helps. ctest `antennas` (`tests/check_antennas.py`) holds these numbers and: the same samples on both
antennas, a silent B, any chunking, a B file that ends early.

One antenna costs what it did (r1-g12 `--bench`, sync + FFT 0.109 s before and after).

**What the second antenna costs (this PC, `ab-r2-move-g30` 5–10 s, best of 3):**

| stage | one antenna | two | × |
|---|---|---|---|
| resample (`--bench`) | 0.623 s | 1.235 s | 1.98 |
| sync + FFT (`--bench`) | 0.274 s | 0.469 s | 1.71 |
| equalize + demap (`--bench`) | 0.440 s | 0.712 s | 1.62 |
| front-end thread's load, `hdz_queue` at scale 1 / 8 | 8 % / 61 % | 13 % / 101 %, 15 963 of 48 828 blocks dropped | 1.66 |

`hdz_queue REC.cs16 0 SCALE REC-b.cs16` replays the radio's front-end queue with both antennas. Against the Quest's
loads at 1.65 GHz (round 22 flight: resample 55–60 %, front end 58–68 %, equalize ~35 %) that is a second resample
thread at 55–60 %, the equalizer at ~57 %, and **the front-end thread at 96–113 %: with both FFTs on that thread
two antennas do not fit a Quest core.**

Measured on the Quest 3S the same night (the tools pinned to cpu2 with the app in front, cap read back 1.6512 GHz
before every run, two runs each; `logs/20261124-0115-quest3s-two-antenna-bench/bench.txt`). Load = share of real
time on that one core:

| | one antenna | two | × |
|---|---|---|---|
| clean signal (`r1-g12`, as both antennas): front end (`hdz_queue`) | 48 % | 85–88 % | 1.8 |
| the same: equalizer | 39–40 % | 68–69 % | 1.73 |
| the same: resample (`--bench`, 2.0 s of signal) | 1.109 s = 55 % | 2.230 s: two threads of 55 % | |
| the same: sync + FFT / equalize (`--bench`) | 0.756 / 0.779 s | 1.371 / 1.351 s | 1.81 / 1.73 |
| poor signal on A (`ab-r2-bench-g30` 2.1–4.2 s): front end | 71–73 % (0 frames) | 91–92 % (125 frames) | 1.3 |
| the same: equalizer | 32 % | 70 % | |

No block was dropped in these 2 s replays (deepest queue 78 of 256). But the round 22 flight's one-antenna front
end ran at 58–68 % where this bench says 48 %, so in flight two antennas would sit at or over 100 %. (With a poor
antenna A alone the front end is dearer than usual: the cyclic-prefix check runs every 64 symbols while the pilots
are incoherent. Two antennas take that away, hence only × 1.3 there.)

**After that bench, the same night:** stage timers in a scratch build on the Quest (no profiler there: the kernel
gives `simpleperf` no events) put half the front end in the FFT, 21 % of real time per antenna = 8 µs per
1024-point FFT. The NDK's Clang had left the stride-4 pass scalar for arm64. Every pass is now written four wide
by the vector type (`fft.cpp`), and the ring is filled by two straight copies. Same core, same cap:

| front end (`hdz_queue`) | one antenna | two |
|---|---|---|
| clean signal, before | 45–49 % | 85–90 % |
| clean signal, after | **39 %** | **71–72 %** |
| poor signal on A, before | 71–73 % | 91–92 % |
| poor signal on A, after | 62 % | 71 % |

What is left in the two-antenna front end, from the timers before the FFT change (share of real time): the copy
to the equalizer 9.4 %, taking the carrier out before the FFT 6.3 % + its ramp 2.3 %, the band's ramp and turn
6.3 %, the ring copy 5.9 %, the pilot-phase vote 4.3 %, the pilot fit 2.6 %, the h2 sums 1.5 %. On this PC nothing
changed (sync + FFT 0.108 s: GCC had vectorised those loops).

**Then:** the pilot-phase vote on one symbol in 8 once a lock is 64 symbols old, and half a window of symbols kept
instead of a whole one (each symbol's 28 pilot squares are kept apart for taking them out of the sums; r1-g12
sync + FFT on this PC 0.108 → 0.093 s). All builds in one batch on the Quest (01:47, headset just woken and not
worn: quieter than the runs above, whose figures are about 1.18 × these; compare within a batch only):

| front end (`hdz_queue`, r1-g12, cpu2 at 1.6512 GHz) | one antenna | two |
|---|---|---|
| as first built | 41–42 % | 74–75 % |
| + FFT passes by hand, ring by straight copies | 32–33 % | 58–59 % |
| + vote one in 8, half window | **29–30 %** | **53 %** |

The equalizer's side of the same runs: 33 % and 57–60 %. Stage timers of the last build, two antennas (share of
real time): FFT 23.5 % (4.6 µs each: near what the core's two multiply units give for radix 4), the copy to the
equalizer 7.8 %, the band's ramp and turn 5.4 %, the carrier out before the FFT 4.9 % + its ramp 1.9 %, the ring
copy 4.1 %, pilot fit 2.2 %, h2 sums 1.1 %, vote 0.7 %. `spike/scratch/stage_times.py` writes that instrumented
copy. The headset must be awake for the cap: asleep, cpu2 runs at 2.36 GHz (`input keyevent KEYCODE_WAKEUP`, then
the cap is back within 10–40 s with the app in front).

**Live on this PC (2026-11-24 09:39, T4U, VTX on R2 a few metres away, automatic gain,
`hdz_live --watch 5695 --antennas N`; `logs/20261124-0939-pc-two-antenna-live/`):**

| run, in this order | fps after 5 s (min) | EVM | frames / dropped | gain, level A / B | loads: resample (b), front end, equalize |
|---|---|---|---|---|---|
| 2 antennas, 60 s | 60.0 (60) | −17.5 dB | 3604 / 33 (25 while locking) | 29 dB, 90 / 195 | 29 % (17 %), 14 %, 17 % |
| 1 antenna, 60 s | 40.3 (0) | −12.6 dB, −7.7 at the end | 2458 / 530 | 30–36 dB, 92–138 | 19 %, 8 %, 12 % |
| 1 antenna, 30 s | 60.0 (60) | −15.9 dB | 1828 / 14 | 35 dB, 189 | 18 %, 8 %, 12 % |
| 2 antennas, 30 s | 60.0 (60) | −17.8 dB | 1852 / 15 | 24 dB, 50 / 99 | 27 % (16 %), 13 %, 17 % |
| 1 antenna, 30 s | 60.0 (60) | −16.1 dB | 1834 / 14 | 35 dB, 163 | 19 %, 8 %, 12 % |
| 2 antennas, 30 s | 60.0 (60) | −17.7 dB | 1852 / 14 | 24–29 dB, 73 / 158 | 27 % (16 %), 14 %, 17 % |

No USB, front-end, equalizer or decode drops and no stream restart in any run. Two antennas held 60 fps every time
with the EVM 1.6–1.9 dB better than antenna A's best. Antenna A alone faded out over the second run (to 0 fps
with its level unchanged: the room changed, nothing was touched here) and was back at 60 fps ten minutes later, so
that run says the two antennas ride through what one does not, not how often that happens. Antenna B is the
stronger here by 6 dB and the gain follows it: A then runs 6–11 dB under the gain it gets alone (level 50–100).
The resample figure with two antennas includes the wait for B's thread. Not tried: one antenna shadowed by hand
(they are inside the adapter's case).

**Live on the Quest 3S (2026-11-24 10:07, app in front, headset awake, cap read back 1.6512 GHz, VTX on R2 on the
bench, `--ei antennas N`; `logs/20261124-1007-quest3s-two-antenna-live2/`, the first try with the waiting helper in
`logs/20261124-0953-quest3s-two-antenna-live/`). Mean / max load of each thread from the status lines:**

| | resample | resample b | front end | equalize | decode | fps mean (min) | front-end blocks dropped |
|---|---|---|---|---|---|---|---|
| 1 antenna, 2 min | 58 / 62 % | – | 52 / 59 % | 36 / 40 % | 24 / 27 % | 58.6 (48, one adapter reopen) | 0 |
| 2 antennas, 2 min | 75 / 84 % | 67 / 74 % | **92 / 99 %** | 71 / 82 % | 28 / 35 % | 51.2 (0) | 5734 |
| 2 antennas, 1 min | 76 / 85 % | 68 / 71 % | **91 / 98 %** | 73 / 78 % | 29 / 34 % | 57.1 (37) | 529 |
| 1 antenna, 1 min | 57 / 59 % | – | 49 / 54 % | 37 / 39 % | 24 / 26 % | 60.0 (60) | 0 |

**Two antennas do not fit the Quest at 1.65 GHz: the front end is full.** No USB bank was dropped, but the stream
restarted on missed deadlines 3–6 times a minute (`deadline: bank N ended ... after due`), which one antenna did
not show. For the first 30–60 s after the app starts the cap is not yet in force (2.36 GHz): there two antennas ran
60 fps with resample 50 %, b 47 %, front end 62–71 %, equalize 47–54 %, decode 20 % and nothing dropped, which is
the loads above × 1.65 / 2.36. Read the cap before believing a number.

The front end costs more live than `hdz_queue` says on the same core at the same clock (one antenna 52 % against
30–33 %, two 92 % against 53–62 %): in the radio its input comes from another core and its symbols go to another
(two antennas: 88 kB in and 89 kB out per 0.2 ms block), in the bench everything is in one thread's cache. All six
cores are the same part (A78C, `CPU part 0xd4b`), cpu0–1 capped at 1.92 GHz and cpu2–5 at 1.65 GHz.

Tried and taken out again: the resamplers and the equalizer pinned to a core each (cpu3–5) with two antennas. It
was worse (resample 91 %, 21 370 USB banks dropped in 2 minutes; unpinned they also use cpu0–1). Not measured:
two antennas at `debug.oculus.cpuLevel 5` (2.05 GHz, loads × 0.8 if they scale): the app, restarted for it, found
no channel (the scan read no samples, as on 2026-11-22; it wants the adapter replugged).

### Less work for the Quest (2026-11-24, later the same day)

The morning's Quest log, read again: when the front end's queue backed up, the thread had had 0.1–0.3 ms of cpu in
gaps of 2–20 ms (the `stall:` lines). It was waiting for its core, not only working: with two antennas the six
threads and the headset's own work fill the six cores. So the work of every thread counts, not only the front
end's. Three cuts, all antennas counts:

- **Equalizer: the channel's gains once per pilot cycle** (every 4th symbol) instead of every symbol. Working them
  out (`channel_gain`: square roots and interpolation over 112 comb carriers, twice with two antennas) was 58 % of
  the equalizer on this PC. The window's sums change by one pilot in 8 per comb carrier over those 4 symbols.
- **Resampler: 24 taps per phase** for 32 (cutoff 12.9 MHz, Kaiser beta 4.0): 46 dB instead of 55 from 15.25 MHz,
  −1.3 dB instead of −0.5 dB at the outermost carrier. It is the largest single cost (two threads with two
  antennas). What it gives up matters only with another transmitter 15–20 MHz away.
- **Front end: each symbol's band written once**, straight into the `EqIn` the equalizer gets. It was written to a
  window of 16 symbols and copied out when the symbol reached the window's centre. Now an `EqIn` carries the band
  of the newest symbol and the sums for the one 15 before it; `FrontEnd::equalize` takes whole batches, keeps
  those it still reads bands from and hands back the ones it is done with.

Frames and EVM, base (3d8b3ef) → after, `--offset 0` on the R2 takes: still take 238 → 238 of 240 (−16.3 dB both);
moving take 206 → 209 of 300 (−16.0 dB both), antenna A alone 119 → 123; `r1-g12` 119 → 119 (−21.2 dB). The weak
phone fade (`phone-124122`, −6.9 dB, no usable picture either way) 60 → 53: the gains' share of that is 60 → 55
(every 2nd symbol: 58; every 8th: 46), the taps' the rest.

| `r1-g12` as both antennas | base | after | |
|---|---|---|---|
| this PC, `--bench`: resample (both) | 0.517 s | 0.434 s | −16 % |
| this PC: sync + FFT | 0.165 s | 0.169 s | (now with handing the sums over) |
| this PC: equalize + demap | 0.282 s | 0.163 s | −42 % |
| this PC, `hdz_queue` × 8: front end / equalizer | 83 % / 113 % | 78 % / 66 % | |
| Quest cpu2 at 2.36 GHz (headset not worn, so no cap), `--bench`: resample (both) | 1.345 s | 1.163 s | −13.5 % |
| the same: equalize + demap | 0.70 s | 0.45 s | −36 % |
| the same, `hdz_queue`: front end / equalizer | 31 % / 35.5 % | 29.5 % / 23 % | −5 % / −35 % |

One antenna on this PC: resample 0.241 → 0.200 s, equalize 0.177 → 0.118 s. Stage timers of the new front end on
the Quest (share of its time, two antennas): FFT 47 %, the band's ramp and turn 18 %, the carrier out before the
FFT 10.5 % + its ramp 4 %, the ring copy 8.7 %, pilot fit 4.5 %, the rest 7 %. With the headset awake and the app
in front the same bench reads 39–41 % (cap then 2.21 GHz): a busy headset costs the thread a quarter more time for
the same work, beyond what the clock explains.

Also: the status line ends with each thread's cpu time over the wall clock (`cpu time: resample ... decode`),
beside the loads, which are busy time by the wall clock: a load well above its cpu time is a thread waiting for a
core. And the front-end thread is no longer pinned where several cores share the top speed (a Quest's cpu2–5): the
pin is for a phone's one prime core. `adb shell am start -n com.kepyurhd.app/.MainActivity --ei pin 1` (0, −1)
switches it while watching.

**Live on the Quest 3S, the same day 11:23–11:46 (headset worn, cap read back 1.6512 GHz before and after every
run, VTX on R2 on the bench, automatic gain; `logs/20261124-1123-quest3s-two-antenna-cuts/`, `run.sh` there made
each row). Load mean / max of each thread, in brackets its mean cpu time:**

| run | resample | resample b | front end | equalize | decode | fps mean (min) | queue drops usb / front end / equalizer | restarts: deadline, framing | reopens |
|---|---|---|---|---|---|---|---|---|---|
| 1 antenna, 1 min | 50 / 53 [45] | – | 34 / 36 [33] | 28 / 30 [27] | 24 / 26 [19] | 59.4 (55) | 0 / 0 / 0 | 0, 0 | 0 |
| 2 antennas, not pinned, 2 min | 66 / 69 [52] | 58 / 62 [47] | **61 / 65 [50]** | 48 / 52 [38] | 28 / 32 [20] | 59.6 (48) | 0 / 0 / 0 | 3, 4 | 1 |
| 2 antennas, front end pinned (`--ei pin 1`), 2 min | 66 / 74 [51] | 57 / 64 [44] | **82 / 96 [49]** | 48 / 62 [35] | 26 / 33 [17] | 52.5 (0) | 0 / 2486 / 0 | 2, 1 | 2 |
| + USB stream thread at nice −19, 2 min | 73 / 87 [51] | 62 / 73 [45] | 65 / 77 [48] | 54 / 66 [37] | 29 / 36 [19] | 57.4 (0) | 0 / 0 / 0 | 1, 1 | 2 |
| the same with the gap counters, 2.5 min | 79 / 88 [52] | 67 / 73 [46] | 68 / 74 [50] | 57 / 62 [38] | 31 / 36 [19] | 59.2 (49) | 135 / 0 / 0 | 2, 2 | 0 |
| + 768 transfers posted for 256, 3 min | 75 / 100 [50] | 63 / 77 [45] | 66 / 90 [48] | 56 / 79 [37] | 29 / 43 [18] | 57.1 (0) | 1165 / 495 / 0 | 0, 1 | 2 |
| the same again, 3 min | 76 / 100 [52] | 64 / 83 [46] | 67 / 90 [50] | 57 / 80 [38] | 31 / 47 [19] | 59.5 (51) | 46 / 0 / 40 | 0, 0 | 1 |

(This morning's build, two antennas, same cap: resample 75, b 67, front end 92 / 99, equalize 71, 51–57 fps, 5734
front-end blocks dropped in 2 minutes. One antenna then: 58, front end 52, equalize 36.)

- **The pin was what held the front end back.** Pinned to cpu2 its load is 82 % (96 % at most) on 49 % of cpu
  time: a third of the time it had work and no core, and 2486 blocks were dropped. Left to the scheduler: 61 % on
  the same 50 %, nothing dropped. So on a Quest it is not pinned (the rule above).
- **Two antennas fit at 1.65 GHz:** every thread's mean load is under 80 %, its cpu time 50 % or less.
- **The stream's restarts on a missed deadline were the USB thread standing still.** Counted in the status line
  (`usb gaps 2/5/8 ms`: times that thread went so long without a bank; they come every 0.2 ms): 2–5 ms about 8
  times a second, over 8 ms 2 to 5 times a minute (counted at nice −19 only). The chip gives up a bank the host has
  not taken once the posted transfers are used up: 256 × 16 kB is 10 ms. With 768 posted (31 ms; one number in
  wifi-sdr's `receiver.cpp`) there was no deadline restart in 6 minutes with 30 gaps over 8 ms, against 2–3 every
  2 minutes before. The USB thread is also above the others now (nice −19; the others −10): restarts 7 → 2 in the
  one pair of runs, which is not much of a sample.
- **What still loses frames:** the adapter jams on the Quest's port (`reopens`: 1.6 s without picture each, twice
  in a row once; known since 2026-11-20, one antenna has them too), and bursts of a few seconds in which every
  thread's load jumps by 20 points with its cpu time unchanged, so the headset's own work had the cores (the
  maxima in the table; that is where the usb and front-end drops of the last rows are from). The wall loads also
  crept up over the 20 minutes (resample 66 → 76) with the cpu time flat.
- Where the headset's six cores go with two antennas (`top-2ant.txt`, `threads-10s-raw.txt`): 9 % idle. This app
  317 % (user 244, kernel 73): dsp 58, front end 58, USB stream 53 (41 of it in the kernel: 20 000 transfers a
  second), dsp b 51, equalizer 43, decode 21 + 19, UI 14. The Quest's shell 60 % (`ShellFrameLoop` 50), the
  compositor and the tracking the rest; 53 % of a core in interrupts.

Tried, no gain: the resampler in blocks of 1024 or 512 inputs for 4096 (this PC: 0.240 → 0.244 s); the FFT's
work arrays at chosen places against each other in one block (Quest: 39–41 % every layout). Left, by size: the
carrier taken out in the resampler's mixer instead of before the FFT (about 12 % of the front end; needs the
front end's carrier fed back to the resampler threads), a small ring while locked (the 4 MB ring per antenna is
always cold; 5–9 %).

## Best antenna (2026-12-01)

Diversity "Best": one antenna at a time through the one-antenna decoder, for about what one antenna costs
(this PC, `ab-r2-move-g30` 5–10 s, resample + sync + FFT + equalize: 1.05 s for one antenna, 1.99 s for two;
the selector's own sums are over an eighth of the samples, about 9 ms per second of signal).
`AntennaSelect` (select.h) sits in front of the one resampler, in the radio's sample thread and in
`hdz_replay REC.cs16 --b REC-b.cs16 --select`:

- Every 4096 pairs (0.1 ms): each antenna's power with its own offset out, smoothed over 0.8 ms.
- **It changes antenna only while the front end is unlocked or reads the antenna in use under 20 dB, and the other
  has 1.5 dB more power over its own noise floor.** No minimum time on an antenna.
- Each antenna's floor (2026-12-19): every eighth block, a 64-point spectrum of its first 256 pairs, the mean of its
  12 quietest bins (not 0 Hz's, not the stream's edges: a wide band leaves 13 of the 40 MHz empty), smoothed over
  6.4 ms. Until then it compared power alone, and the paths' floors differ: path B's sat 4.6 dB under A's to 2 dB
  over it on the phone's adapter by which antennas were on, 0.1 to 2 dB under on the PC's. Weak, the power is mostly
  noise, so the path with the higher floor was taken whatever its signal (`hdz_tests` `best_by_each_floor`: B
  with 6 dB more noise taken by power, a third of the cells right where A gives two thirds; on the phone's weak
  recordings with B's floor 3.5 dB under, power and power over the floor took different antennas in 21 to 46 % of
  the stretches looked at).
- The antenna in use goes on with its own offset removed (B's is ~21 LSB, A's 2.4: one shared estimate is wrong
  for milliseconds after a change). B's 6-sample delay runs whether B is in use or not, so a symbol sits at the
  same samples on both.

**Why the 20 dB line: a change of antenna damages the frame it falls in.** The equalizer's channel is an average
over the symbols around the one in hand (32 then, 16 now), and the pilots' phase reference is the old antenna's until 8 symbols
have disagreed with it. Forced changes on a clean recording (`r1-g12`, 26 dB) between it and a copy of it with an
echo (another channel, as clean): every frame with a change in it had 8 to 15 % of its cells wrong on average, up
to 90 %; frames without one were untouched. A clean antenna is therefore never left (the reading of `r1-g12` is
25 to 29 dB), a weak one is left freely: there the damage costs less than staying.

Tried on the moving take and worse: a new pilot reference at the change (`have_ref_ = false`: 136 frames, and
far more damage on the clean test, the equalizer's window then mixes two phase conventions); changes only where a
frame ends (98 to 132); waiting for the antenna in use to fail and holding the new one 30 to 300 ms (101 to 121,
no better than antenna A: the fades there are as short as a frame).

Frames decoded, `--offset 0` (ctest `antennas` holds the last column):

| | antenna A | antenna B (offset out) | best possible choice per frame | **best** | both combined |
|---|---|---|---|---|---|
| `ab-r2-bench-g30`, `--start 2 --seconds 4` (240) | 0 | 230 | 230 | **228**, 1 change | 238 |
| `ab-r2-move-g30`, `--start 5 --seconds 5` (300) | 122 | 94 | 161 | **149**, 127 changes | 209 |
| `r1-g12` as A at half amplitude, as B louder from half-way (119) | 119 | | | **119**, no change | |
| `r1-g12` with a silent A / a silent B (119) | | | | **119**, 1 change / no change | |

60 frames of the moving take decode only combined, by neither antenna alone: its fades are holes in parts of the
band, which only the carrier-by-carrier weights fill. Best is one antenna that changes over when it is weak, not
a cheaper Combine. Power is also a poor judge there: in the frames only A decodes, A was the stronger antenna in
47 of 67. Not done: a change the equalizer is told of (its window restarted at the change), which would let it
switch freely without the damage. Known limit: an antenna that reads above 20 dB and still decodes badly is kept.

## How the front end works

- `Resampler`: mix the carrier to 0 Hz (an oscillator table, rebuilt from the exact phase every 4096 inputs),
  40 → 27 MS/s with a 27-phase polyphase FIR (24 taps per phase, Kaiser, cutoff 12.9 MHz: 46 dB from 15.25 MHz,
  where what aliases onto the band starts; −0.8 dB at 11.5 MHz and −1.3 dB at the outermost carrier, which the
  equalizer takes out with the channel).
- Acquire: `ofdm.cp_start` over 200 symbols (prefix timing, fine carrier; metric ≥ 0.5), then the whole-carrier
  offset from 64 symbols' power against the band and the empty centre (±6 carriers; refused unless the centre
  is below a quarter of the band's power).
- Track, per symbol: FFT with the window 8 samples inside the prefix; common phase and timing slope from the 24
  continual pilots against their running reference, each by its strength (`pilots.h`); the slope drives a timing
  loop (PI: symbol period, so clock offset), the phase steps a carrier loop (less the 2π × advance / 1024 the
  transmitter's centre being one carrier up gives every symbol). Lock is lost after 8 symbols in a row with
  incoherent pilots.
- Equalize the symbols in the middle of the channel window (16 symbols): the channel per comb carrier from the
  scattered pilots, whose signs and size are known, and a smooth fit through them (worked out once per pilot cycle of
  4 symbols), which gives the scale and the 180° too; 16QAM decisions at ±0.67.
- Frames: a run of 13 QPSK-like symbols starts a frame 3 symbols earlier (since 2026-12-23 the first of them, always the
  same, does: `sequences.h`); picture symbols (after the 17-symbol
  preamble, not QPSK-like) give their cells from the highest carrier down, XORed with the pattern; a frame is
  delivered at its 426th symbol, only if its preamble was seen while locked.
