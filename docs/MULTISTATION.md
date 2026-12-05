# Multi-station: coordinated live scans with N adapters (groundwork and handover)

Goal: one live picture of the whole band, assembled from N adapters on several hosts, all on one LAN.
Today there is one 8812BU plus some 8812CU/EU; the design must scale to N 8812BUs. When there are fewer
adapters than slots, each adapter hops through several slots, and as adapters are added each one covers
fewer slots, down to one (continuous coverage).

Status: steps 1-3 below are done on branch `ccr-798e8c07-1fcjm1` in both repositories (wifi-sdr first;
wsdr-studio pins it). They build and their offline tests pass. **They have not run on hardware yet:**
see "Bench checks".

## The model

- **Slot:** one hardware centre and rate. `sweepPlan()` (`web/src/bands.ts`) cuts a band into slots of
  0.875·fs: at 40 MS/s, 3 slots in 2.4 GHz and about 23 in 5 GHz.
- **Adapter:** identified by its efuse MAC (`caps.mac`), whatever port or host it is on. It publishes its
  caps: chip, USB 2/3, continuous and gapped rates, bands.
- **Assignment (planned):** per adapter, a versioned `{rate, slots[], period, gain, t0}`.
  - With one slot the adapter stares (`set`).
  - With more than one it hops (`sweep` with `period_ms` and `t0`).
- **Grid:** slot n of the clock is `[t0 + n·period, + period)`, and it is step n mod (number of centres).
  Adapters given the same t0 and period change step together on any host whose clock is synced (chrony).
  So pass p of every adapter covers the same seconds, and the hub assembles a full band from one pass of
  each.
  - Revisit time is about `ceil(slots / adapters) · period`. For 5 GHz at a 300 ms period: one adapter
    about 6.9 s, four about 1.8 s, 23 continuous.
- **Planner (planned):** `plan(bands, adapters + caps) -> assignments`, a pure function at the hub.
  - Deals the slots out according to each adapter's caps.
  - Keeps each adapter in one band where it can. Since devourer #612 a cross-band hop is fine for
    spectrum, but the IQK stays the bring-up band's (demodulator SNR 52 vs 60). So an adapter that decodes
    Wi-Fi is opened in the band it stares at.
  - Runs again whenever an adapter is added or lost.

## What steps 1-3 built

| Step | wifi-sdr | wsdr-studio |
|---|---|---|
| 1 Time and identity | `BankMeta::t_utc`: the bank's first sample, on the system clock. `CaptureClock` subtracts the chip's own shipping delay (`end_us`, guard included). It anchors a continuous run on the least-delayed bank, allowing 100 ppm drift, so a host backlog does not make stamps late. `Session::mac()` / `RxCaps::mac`: efuse MAC, read at open. | `caps.mac` |
| 2 Grid sweep and step rows | `Receiver::sweep(..., SweepGrid{t0_utc, period_s})`. Each step is tuned before its slot, streams from the slot's start, and stops `gap_s` (30 ms) before its end. A late step takes the rest of its slot if more than gap + 50 ms is left. A bank captured after the slot is dropped. Missed slots are skipped. `wsdr_rxtest --sweep … --grid-ms P [--t0 S]` measures it. | The `sweep` command takes `period_ms` and `t0`. `StepHold` (`src/step_hold.h`) sends one held row per step and antenna when the step ends: the mean of the averages and the max of the maxima, with the first 80 ms left out. It is flagged as a step row. |
| Fast steps (option 1 of the fast-retune bench) | On the 8812BU a sweep step retunes with devourer's `FastRetune` where the width stays (`Session::hop`, 0.31 ms instead of 5.7) and restarts with a 2 ms drain (`StreamCfg::drain_ms`). Bench: 86 → 21 ms without listening per step at 40 MS/s, 0 faults in 1000 steps, floors within 0.07 dB. The gap stays a setting. `wsdr_rxtest --gap-ms` and `dead_*` measure it. | The `sweep` default `gap_ms` is 0 (was 30). |
| 3 Streams and row frame v2 | none | Engines are streams. 0 and 1 (views A and B) always exist; `open` with `"stream": n` (up to 15) creates another. Events carry `stream` (and `slot`, the same number). Row frame v2 (`src/protocol.h`) has a 64-byte header: u16 stream, f64 t_utc, u16 step (0xffff for none), u32 pass. The web UI decodes it; rows of streams 2 and up reach no view yet. |

## Bench checks (to do on the bench host)

The full checklist is below. Report the numbers back.

```sh
cd ~/wifi-sdr && git fetch origin ccr-798e8c07-1fcjm1 && git checkout ccr-798e8c07-1fcjm1
cmake -S . -B build && cmake --build build -j && build/recording_test | tail -4
# step 1: stamps and MAC (the MAC must survive a replug and another port)
sudo build/wsdr_rxtest --pid 0xb812 --freq 5190e6 --rate 1 --seconds 20
sudo build/wsdr_rxtest --pid 0xc812 --rate 4 --seconds 20          # or 0xa81a
# step 2 + fast steps: grid sweep, 5 GHz, 40 MHz steps (FastRetune + 2 ms drain on every same-width step)
sudo build/wsdr_rxtest --pid 0xb812 --rate 1 --sweep 5190e6:5750e6:40e6 --grid-ms 300 --seconds 60
sudo build/wsdr_rxtest --pid 0xb812 --rate 2 --sweep 5190e6:5750e6:40e6 --grid-ms 300 --seconds 60
sudo build/wsdr_rxtest --pid 0xb812 --rate 1 --sweep 5190e6:5750e6:40e6 --grid-ms 1000 --seconds 300   # restarts over 5 min
sudo build/wsdr_rxtest --pid 0xb812 --rate 1 --sweep 5190e6:5750e6:40e6 --grid-ms 300 --gap-ms 30 --seconds 300   # the old gap, to compare
sudo build/wsdr_rxtest --pid 0xb812 --rate 1 --sweep 5190e6:5750e6:40e6 --dwell-ms 270 --seconds 60   # set() per dwell (the Map's way)
# (also once on the host port that stalled before, gap 0 vs 30: does it still need the gap?)
# two adapters on one grid: T0=$(( $(date +%s) + 10 )), then both with --t0 $T0 (within 10 s)
```

What to expect:

**Step 1 (`rxtest` line)**
- `stamp_err_max_us`: tens of µs at most.
- `stamp_age_max_us`: the host's delay. It should be well under 1 ms, unless the host falls behind.
- `t_utc_first`: within a few ms of when the run started.

**Step 2 (`grid` line)**
- `late_min_ms` ≥ 0.
- `late_med_ms` / `late_max_ms`: with gap 0 the tune and restart happen inside the slot, so this is the
  step's cost. Expect about 21 ms at 40 MS/s and 27 at 20 MS/s, as on the bench (it was ~86 before).
- `dead_*`: the time between one step's last sample and the next step's first. It includes the slot's
  unused tail.
- `listened`: the share of each slot listened to.
- Grid restarts no more often than with dwell.

**wsdr-studio**
- Steps:
  1. `git submodule update --init`
  2. build
  3. `build/test_core`
  4. `(cd web && npm ci && npm test)`
  5. `node tests/e2e.mjs [--record]` and `node tests/e2e-dual.mjs` with the BU open
- Then send `{"cmd":"sweep","centres":[5190e6,5230e6,5270e6],"period_ms":500}` and check:
  - each step gives one step row per antenna, with its step and pass;
  - the Single and Map views behave as before.
- Without an adapter, `tests/e2e.mjs` reports two failures ("out-of-range frequency", "frequency as a
  string"). Those checks assume an open adapter (`set` answers "closed" first). This is not a regression.

## Next steps (in order)

4. **Node and hub modes.**
   - `wsdr-studiod --node` dials a hub on the LAN (found by discovery, with one shared LAN token) over the
     same WebSocket protocol.
   - The node keeps and runs its last assignment while the hub is away, and reports the version it runs.
   - `--hub` serves stations and UIs.
   - The local UI stays as it is.
5. **`plan()`** (port `sweepPlan` to C++).
   - Caps-aware deal-out, and a replan when an adapter is unplugged (its slots move to the others).
   - A **coverage count** per slot, so a slot can be given on purpose to k adapters at different sites.
6. **Live Band view.**
   - Built from step rows: the latest row per (slot, stream), shaded by age.
   - Merged (max across stations), per-station layers, and a difference view (A − B) for two sites on
     the same frequency.
   - Click to drill into an adapter's full-rate stream.
7. **Faster hops.** Option 1 is in: about 21 ms per step. Two further options from the bench, both on the
   streamer side:
   - **Persistent reader:** don't cancel and re-post the URBs, and don't reload the CPU program, between
     steps. Estimated about 6 ms saved.
   - **Live hop (about 5 ms; the stream stays up):**
     - a hop request handled like the live gain change;
     - per-channel write words, ideally from a devourer API that returns FastRetune's write list;
     - the IGI toggle when 0x958 changes;
     - banks flagged until settled;
     - a live hop still bumps `gen` ("new tuning"), so the Spectrum, StepHold and taps keep working.

Deferred: history in SQLite (per-station occupancy), cue-and-focus (a temporary one-slot override),
cross-station frame matching (t_utc ± ms + channel + content; BSSIDs are only a hint because MACs are
randomised), and position from signal level (needs each unit calibrated against a reference first).
TDOA is not possible with free-running crystals and USB timing.

## Tasks for the local session (the bench host)

1. **Run the bench checks above** (steps 1–2 and the fast steps) and put the numbers in both PRs.
2. **File the devourer issue** from `wifi-sdr/notes/devourer-issue-fastretune-igi.md`. Then send the small
   fix it proposes (`igi_toggle()` in `HalJaguar2::fast_retune` when 0x958 changes) as a devourer PR,
   with the before/after check from the draft. Write the issue and PR numbers into that note and here.
   Once the fix is merged upstream, re-pin `external/devourer`.
3. **Turn `fast-retune-probe` (3559d2b) into a wifi-sdr PR**, rebased on this branch (#35). It conflicts
   only in `src/stream88xx.{h,cpp}`, where both add `StreamCfg::drain_ms`: keep this branch's field and
   comment, and the probe's `marks` and `tab_words`. It brings `wsdr_hop`, `tools/hop_check.py`, the
   evidence and the FINDINGS section "Sweep steps in milliseconds".
4. **Merge order:** wifi-sdr #35, the probe PR, then wsdr-studio #49, re-pinned to wifi-sdr main.

## Review notes left open (decided, with reasons)

- **Timestamps.** `t` (now_s) and `t_utc` both stay in the frame: the UI's waterfall times on now_s.
  Moving the stamps into `Spectrum`/`Row`, and making now_s the steady-clock epoch, is worth doing with
  node mode.
- **Engines and Claims.** Engines are still numbered locally, and `Claims` still keys on bus-port (which
  is right for local USB ownership). With node mode, hand out a stream id per opened adapter keyed by MAC,
  and let the hub address (node, MAC).
- **Grid as a schedule.** `SweepGrid` is a closed-form schedule. Generalise it to
  `Receiver::schedule(...)` when the planner sends timed assignments. The 5 ms polling wait could become
  a condition variable then.
- **`StepHold` checks the run itself** as well as the engine's flush: it keeps the class self-contained.
- **A stall of more than 100 ms inside a step** flushes it, and the rest of that step gives a second step
  row with the same step and pass. That is rare (a fault ends the run anyway). The hub keeps the latest.
- **The app's device picker** does not show which adapter a stream of 2 or more holds. `Claims` still
  refuses a second open. It will be shown when the views can pick streams.
