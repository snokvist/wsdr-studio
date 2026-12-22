# Analog video from several adapters: merged pictures

Several adapters on one analog transmitter make one picture in Fleet. Each adapter decodes its own picture as before,
with both of its antennas joined. The pictures are then merged row by row, each row weighted by how clean it came
out. Fleet's Watch merges the adapters of this PC that scan for analog video (the Analog job) and reach the channel;
ELRS and spectrum adapters keep their jobs.

## How

- **When each line was taken.** Every bank carries its capture time on the system clock (`BankMeta::t_utc`), so
  two adapters of one PC share a clock. The video tap now gives the decoder that time (`Demodulated::t_end`), and each
  field comes out with its `LineTimes`. Two adapters' fields of the same moment are 11 µs apart on average and 24 µs
  at most; the merge takes fields within 6 ms of each other (a third of a field) as the same moment.
- **How clean each line is** (`src/kp/line_quality.*`). The noise over the carrier (N/S) of the IQ each line was
  made of, by M2M4: an FM carrier has a constant envelope and noise has not, so the 2nd and 4th moments of the samples
  tell them apart. The moments are kept per 6.4 µs block with the block's capture time, and a field's rows are placed
  in time by its `LineTimes`. A line over samples that never arrived (a dropped bank: the decoder does not draw it and
  its row keeps the picture before's) is unknown, which reads as very noisy. The meter costs 1.2–1.7 % of a core at
  40 MS/s.
- **The merge** (`src/kp/field_merge.*`). For each row, the weighted mean of the adapters' rows, each weighted by
  1 / (N/S)², with N/S no lower than 0.01 for its weight. It works in 16-bit fixed point on the decoder's RGBX picture
  before Studio turns it into Y, U and V (RGB is a fixed matrix of Y, U and V, so the mean is the same picture). The
  merged fields go out in time order, each once every adapter has given its field of that moment or one after it, so an
  adapter whose decoder runs behind is waited for; one whose decoder lost the signal says so and is not, nor one
  that has gone or has given nothing for 0.1 s. A field that comes after
  its moment went out, or of another size (another standard), is left out. The merge costs 0.44 ms a field with two
  adapters and 0.79 ms with four.
- **In Studio** (`src/video.cpp`, `src/video.h`). Fleet's Watch opens the picture's adapter as the lead of a merge and
  the others with the same key; they come and go without the lead's picture starting again. A decoder still searching
  gives nothing to it. The video panel shows how many adapters were merged and this one's share.
- **Cost.** Each adapter's decoder (both antennas, 40 MS/s) takes about 40 % of a core; the merge and line quality
  2–3 % more. The analog finder runs only on the picture's adapter, which keeps the channel lit, not on the others
  merged into it (10 % of a core each). Live, two RTL8812BUs: 159 % of a core for the backend with one on the picture
  and the other on spectrum, 207 % with both merged. This PC's adapters on the picture also make their spectrum rows
  from a share of the samples, as nodes do (their waterfall is thinner while the picture is shown): live 145 % with
  one on the picture, 180 % with both merged.

`src/kp/` is written to be offered to fpvDROID as it is (`src/kp/README.md`).

## What it gives

Measured offline on a real 40 MS/s recording of a PAL camera at 5806 MHz. Each simulated adapter got its own noise
(and its own fading, where marked), was decoded on its own and was merged, and the result was scored against the
clean recording's decode. PSNR is of Y, in dB, higher is better. Sparkles are pixels off by more than a quarter of
black to white, per field.

| Adapters | Signal | One adapter | Cleanest field | Cleanest row | Weighted mean (this) | Sparkles: one → mean |
|---|---|---|---|---|---|---|
| 2 | steady, 6 dB CNR | 26.3 | 26.3 | 26.3 | **29.0** | 60 → 15 |
| 2 | steady, 10 dB | 30.0 | 30.0 | 30.0 | **32.7** | 26 → 7 |
| 2 | steady, 20 dB | 38.0 | 37.5 | 37.6 | **39.8** | 10 → 4 |
| 3 | steady, 10 dB | 30.0 | 30.0 | 30.0 | **34.1** | 26 → 4 |
| 4 | steady, 10 dB | 30.0 | 30.0 | 30.0 | **35.0** | 26 → 3 |
| 2 | fading (8 Hz), 10 dB | 19.9 | 25.3 | 26.0 | **26.7** | 12860 → 1805 |
| 2 | fading (8 Hz), 15 dB | 24.6 | 30.1 | 31.7 | **32.6** | 3920 → 184 |
| 3 | fading (8 Hz), 15 dB | 24.6 | 33.6 | 34.0 | **35.7** | 3920 → 8 |
| 4 | fading (8 Hz), 15 dB | 24.6 | 34.4 | 34.9 | **37.2** | 3920 → 5 |

In steady noise the mean adds the adapters' signal-to-noise ratios: +2.7, +4.1 and +5.0 dB with two, three and four
adapters, near the +3, +4.8 and +6 dB of theory. Choosing the cleanest row gains nothing there, since the adapters
are equally good. In fading the mean is 0.7 to 2.3 dB better than choosing.

Two real adapters recorded at the same moment (two RTL8812BUs, both antennas each, joined as Studio joins them).
The score is the noise in the still parts of the picture, in grey levels, lower is better:

| Signal | Adapter 1 | Adapter 2 | Cleanest row | Weighted mean |
|---|---|---|---|---|
| as received | 4.82 | 4.56 | 4.31 | **3.62** |
| 12 dB of noise added | 6.06 | 6.17 | 5.94 | **4.64** |
| 5 dB of noise added | 9.20 | 10.01 | 9.29 | **7.17** |
| as received, a second recording (22:44) | 3.37 | 6.66 | | **3.14** |

The adapters change from minute to minute (the first one's noise alone ranged 3.4 to 9 grey levels over an hour),
so one adapter alone and the merge are compared on recordings made at the same moment. On the second recording the
merge gave the first adapter 86 % of the weight.

## At 20 MS/s

Fleet watches at 40 MS/s (`WATCH_FS`). A plan entry can ask for 20 (its `fs`; the MediaTek cards, which have no
narrower span, stay at 40), which costs about a fifth of a core less an adapter but loses the colour now and then
(below), so Fleet does not ask it. Two RTL8812BUs recorded at the same moment at 40 and then at 20 MS/s (comb off, grey levels of noise on still
parts): alone 3.92 / 7.02 at 40, 4.54 / 6.36 at 20; merged 3.55 at 40, 3.97 at 20 (the best fixed split 3.76). In the
simulator (white noise, fades) 20 MS/s gives the same as 40 against a reference decoded at its own rate; against one
decoded at 40 it tops out at 33.7 dB PSNR, a steady difference between the two decodes (sharpness), for the eye.

The line quality needed one change. This FM video's spectrum spreads over 40 MHz, and a 20 MHz span cuts its outer
sidebands (about -13 dB of its power), so the carrier's envelope ripples: a clean carrier reads about -14 dB N/S, the
noise under that unreadable, and the two adapters' small differences in gain ripple ranked them the wrong way round
(shares 0.42 / 0.58, merged 4.22). Below 30 MS/s a line now reads at least `kCut` (0.05): clean adapters weigh alike,
and a fade or burst, which reads far above it, still weighs its lines down (the simulated fades gave the same with and
without it).

What it costs: live, the backend took 109–111 % of a core with one adapter on the picture (145 at 40) and 115–118 %
with two merged (180 at 40), but each decoder loses the colour for half a second now and then, 2–4 times in 90 s on
a quiet run and up to 47 on a bad one; at 40 it did not once. A merged frame is grey only when both have lost it at
once (5 % of the frames on that bad run), and a decoder without the colour weighs a hundredth while another has it.
The picture's decoders are opened once their adapters are on the channel at the rate asked, so a picture starts once.

## What was measured and left out

- Instead of the 20 MS/s floor: the decoder's discriminator noise (its channel filter narrows in noise, so fades
  read cleaner: 3 to 4 dB worse in fades), the phase noise of the raw samples (bounded, so a deep fade no longer
  counts against its adapter: up to 8 dB worse), M2M4 over each line's cleanest blocks (worse at 20 MS/s), leaving
  out samples near the band edges (no better).
- **Level matching.** The two adapters' pictures differ by 0.3 to 0.6 % in gain and under one grey level in offset.
  Each decoder sets its levels by the signal's own sync, so no correction is needed.
- **Sub-pixel alignment.** The two adapters' pictures are 0.02 to 0.04 px apart: each decoder places a line by its
  own sync pulse. The merged picture is as sharp as one adapter's.
- **A noise measure from the discriminator.** The power of the FM discriminator's output above the video band
  sees all noise that moves the picture. On one adapter, M2M4 rated its antenna B cleaner than A, while B's picture was
  the noisier one (6.04 against 4.15 grey levels), and the discriminator measure got it right. For the merge, though,
  it was 3 to 5 dB worse in fading (it saturates in a deep fade, so a faded line is not weighted down far enough) and the
  same in steady noise and on the real recording, so M2M4 stays.
- **The antennas' lag.** Antenna B is 0.77 samples off A on both adapters, and the combiner turns only whole samples.
  Moving B by the fraction first changed nothing (±0.1 grey level).

## fpvDROID's antenna combiner

With the combiner before fpvDROID d641d2c, which weighted each antenna by M2M4, one antenna alone could give a cleaner
picture than both joined at strong signal (4.15 against 4.70 grey levels on one adapter). It now weights them by the
noise beside the carrier and how much of it the two share (`antenna_weights.h`); not measured again here.

## Not done yet

- Removing single-adapter sparkles where the others are clean (with two adapters, taking the other one's pixel where
  one clicks). After the mean, 4 to 15 sparkles a field are left in steady noise.
- A temporal filter (a causal, motion-adaptive average with the field before). It helps one adapter as well.
- Nodes: their decoders would send fields with their capture time and each row's N/S, and these would go into the same
  merge.
