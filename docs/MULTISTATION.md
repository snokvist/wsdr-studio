# Multi-station: coordinated live scans with N adapters (groundwork and handover)

Goal: one live picture of the whole band, assembled from N adapters on several hosts, all on one LAN.
Today there is one 8812BU plus some 8812CU/EU; the design must scale to N 8812BUs. When there are fewer
adapters than slots, each adapter hops through several slots, and as adapters are added each one covers
fewer slots, down to one (continuous coverage).

Status: steps 1-3 below are done on branch `ccr-798e8c07-1fcjm1` in both repositories (wifi-sdr first;
wsdr-studio pins it). They build and their offline tests pass, and they have run on the bench host (see "Bench results").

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

## Bench results (2026-12-05, bench host)

wifi-sdr `6975062` (#35), studio `63d812a` (#49). RTL8812BU on bus 8 (USB 3, the port that never stalled)
unless noted.

| Check | Result |
|---|---|
| `recording_test` | 21/21 ok |
| Step 1, BU 40 MS/s, 20 s | MAC 40:a5:ef:51:56:61; `stamp_err_max` 24 µs; `stamp_age_max` 3.3 ms (1.1 ms in a 6 s repeat); first stamp 39 ms after `open` printed (the tune and start); 0 restarts |
| Step 1, CU 5 MS/s, 20 s | MAC 40:a5:ef:2f:22:9b; `stamp_err_max` 11 µs; `stamp_age_max` 3.0 ms; first stamp 157 ms after `open` printed; 0 restarts |
| Grid 300 ms, 40 MS/s, 60 s | 195 steps; `late_min/med/max` 10.0 / **20.3** / 33.0 ms; `dead_med/p95` 20.2 / 22.9; listened 0.932; 0 restarts |
| Grid 300 ms, 20 MS/s, 60 s | 197 steps; late 18.2 / **26.8** / 36.5 ms; dead 26.6 / 28.2; listened 0.914; 0 restarts |
| Grid 1000 ms, 40 MS/s, 5 min | 299 steps; late 10.3 / 18.6 / 23.0 ms; dead 18.5 / 20.4; listened 0.981; **0 restarts**. A first run had 2 restarts (a framing error, then a deadline, both at t = 209 s), during a `-j16` build that filled `/tmp`; the run on a quiet host had none. |
| Grid 300 ms, gap 30, 40 MS/s, 5 min | 997 steps; late 7.6 / 8.0 / 11.7 ms; dead 37.9 / 38.8; listened 0.873; 0 restarts |
| Dwell 270 ms (the Map's way), 60 s | 222 tunings; 0 restarts |
| Port that stalled before (bus 6), gap 0 vs 30 | **Port-dependent, not gap-dependent:** gap 0: 87 and 80 restarts in 5 min (late med 15.8 / 14.6 ms, listened 0.889 / 0.885); gap 30: 82 and 90 (late med 7.1, listened 0.814 / 0.808); 3 restarts in a 10 s stare without a sweep. The gap does not help; the port stalls far more than before (FINDINGS: 9 stalls in 240 s). MAC unchanged after the replug: 40:a5:ef:51:56:61 |
| Studio: `test_core`, web `npm test` | all passed; 23/23 |
| Studio: `e2e.mjs --record` (BU in view A) | passed: rows, retune, DSP, a 2 s SigMF recording (1.00x) and a pk48 one (2.68x smaller) |
| Studio: `e2e-dual.mjs` | skipped (needs a second 8812BU) |
| Studio: grid `sweep` 3 centres, 500 ms | v2 rows. One step row per step and antenna (paths `a`: A only; `ab`: A and B), no duplicates, step and pass right, centres 5190 / 5230 / 5270, `t_utc` 500 ms apart |
| Studio: Map-style sweep, then Single | a `dwell_ms` 270 sweep gives step rows for its 4 centres. After `sweep []` + `set`, the rows carry step 0xffff, sit at the set centre and include no step rows. Only checked at the protocol level, not in the UI. |
| devourer FastRetune IGI | no offset once settled; issue not filed (below) |

## Next steps (in order)

4. **Node and hub modes: built** (branch `multistation-node-hub`, `src/lan.{h,cpp}`, `src/lan_auth.{h,cpp}`).
   - **Usage:**
     - A hub serves nodes on TCP 8090 and sends a UDP beacon on port 8090 every 2 s: with `--hub`, once it
       has a paired node, or from the first Add a node in Fleet.
     - Each node is paired once (docs/NODE.md: Fleet, Add a node; `wsdr-studiod --pair` on the node) and
       has a secret of its own (2026-12-06; it replaced one shared `lan-token`). Then `wsdr-studiod --node`
       (the hubs whose beacons it hears) or `--node-url ws://HOST:8090`.
     - `--hub` and `--node` exclude each other. A hub runs its own adapters as streams 0–15 anyway.
   - **The link:**
     - Both sides prove the node's secret with HMAC-SHA256 over fresh nonces and the TCP connection's two endpoints.
       The secret never travels, an old exchange can't be replayed, and a host that relays the handshake
       fails it.
     - The node then hands the connection to its own Server as one more client. The hub gets what any UI
       gets (hello, caps, settings, status, events, row frames; taps' frames excluded) and sends the commands
       a UI sends.
     - The node's own UI stays as it is.
   - **At the hub:**
     - Each (node, node stream) becomes stream 16+ (`kFirstRemoteStream`), carrying `node` and `node_name`.
       Commands to it go to the node, and the answer comes back with the client's own `id`.
     - `{"type":"node"}` events report each node up or down, with its adapters.
     - While no UI client shows the fleet (`{"cmd":"fleet","watch":true}`; at first: while none was connected), the hub tells its nodes to pause their rows
       (`{"cmd":"rows","on":false}`). That saves about 13 Mbit/s per node at 40 MS/s with an FFT of 16384.
   - **Assignment:** a command may carry `"assignment": N`. Each stream's `status` reports the version of the
     last accepted open, set, sweep or close. A refused command does not change it; a command without a
     version (a local change) clears it to −1.
   - **When the hub goes away:** the node keeps running and dials again: by beacon, or every 1–10 s with
     `--node-url`.
   - **Limits:** at most 16 unauthenticated connections, 4 KiB messages and a 5 s handshake before the proof;
     30 s idle timeouts with pings on both ends. Anything malformed closes that link, never the process.
   - **Deferred:**
     - Remote streams are keyed by (node, node stream), not yet by adapter MAC (step 5 re-keys them when the
       planner deals slots to adapters).
     - TLS: after the handshake the link is plain TCP on the LAN.
     - The UI does not show remote streams yet (step 6).
   - **Checked on the bench host** (the hub, and a node with the 8812CU, as separate instances):
     - The node joined by beacon. Its streams appeared as 16 and 17 with the CU's MAC, and rows were relayed.
     - A `set` with assignment 7 retuned the node and was acked, and its status then reported 7. A refused one
       left it at 7.
     - Hub restart: the node kept running and joined the new hub. Wrong secret: refused.
     - Commands to a node that has gone: an `away` error.
     - Malformed beacons, handshakes and commands (`{"cmd":5}`, `{"type":1}`, 10 KB before the proof): refused,
       with no crash. Of 30 idle connections, 16 were held, then all were dropped after 5 s.
     - Rows paused with no UI client (status only, about 1.5 KB/s). `e2e.mjs` still passes, and `test_core` has
       the SHA-256 (FIPS 180-4) and HMAC (RFC 4231) vectors.
   - **Since then (branch `multistation-band-view`):** remote streams are keyed by the adapter's efuse
     MAC, wherever it is plugged.
     - A node stream without an adapter is keyed by node and stream.
     - An adapter that leaves its stream is announced as `{"type":"caps","open":false,"detached":true}`.
     - Checked: opening the CU on a node moved it from its placeholder number to its MAC's, and a reopen
       kept the number.
5. **Planner: built** (`src/planner.{h,cpp}`, the `plan` command; branch `multistation-band-view`).
   - **`plan(stretches, adapters)`** is pure and unit-tested.
     - All adapters step at the same period, so the revisit time is the most steps any adapter takes.
       The planner finds the fewest steps per adapter that cover the range. Then each adapter that can
       tune the band (the 8812EU: 5 GHz only), widest span first, gets one contiguous share: as much as
       it covers in that many steps, ends on whole MHz. An adapter that is not needed gets nothing.
     - Two 8812BUs at 40 MHz over channels 36-64 and 100-144 (400 MHz): 6 steps each, a 1.8 s revisit
       at 300 ms per step, against 12 steps and 3.6 s for one, all 400 MHz seen (measured 2026-12-05).
       Sizing shares by MHz, as first built, gave 7 and 6 steps: the cut after the gap cost a step.
     - Within its share it steps as the web `sweepPlan` (checked against it), except that a share
       narrow enough for one step stares. That one step must cover the whole share: a centre on the
       5 MHz grid within the span's flat part (the first build snapped it without checking and left
       1 MHz unheard).
   - **`{"cmd":"plan","stretches":[[lo,hi],...],"period_ms":P,"chans":[...],"adapters":{mac:"out"|{"stretches":[...],"chans":[...]}}}`** applies the plan.
     - It goes to every open fleet adapter at the hub and on its connected nodes, except those `"out"` by
       MAC in `adapters`: a `set`, then a `sweep` on one shared grid (`t0`), each carrying the plan's
       version as `assignment`.
     - A `plan` event (`assignments`, `revisit_s`, `chans`, `adapters`) reaches the UIs.
     - **Own channels** (PR C): an adapter with its own `{stretches, chans}` in `adapters` takes no share. It sweeps its own
       stretches on the same grid, or stares when one step covers them. Own stretches may overlap the
       shared range or another adapter's: two adapters of the same span on the same channels step
       together, which is what A − B needs. Each own adapter is on one band, and it may be a different
       band from the shared range. The shared stretches may be empty when some adapter has its own.
       `revisit_s` is the slowest of all: the most steps any adapter takes, times the period. Each
       assignment carries `own`.
     - **Gapped shares** (node caps): an adapter takes part on its widest continuous span if it is 5 MHz
       at least, else on its widest gapped one (at most 40 MHz): it covers its share as fast, sampling
       part of each step. The assignment carries `gapped` and its `set` asks for `allow_gapped`. A link's
       continuous rate comes from the adapter's caps, which wifi-sdr's Receiver measures on USB 2 when it
       opens (`ship_us` in caps); `--max-cont-msps X` caps it on a host.
     - **Checked, two machines** (2026-12-06): the desktop as hub with two 8812BUs, the Cardputer Zero
       (8812CU behind its USB 2 hub) as a node over Ethernet. The node announced 2.5 MS/s continuous and
       5-40 MS/s gapped (ship 1746 us); over all of 5 GHz each took 7 steps of 40 MHz, the Cardputer's
       gapped (5659-5895 MHz), 0 restarts; with ch 149 its own it stared there gapped while the BUs split
       the rest. Its lane filled once Fleet stopped dropping a gapped step's only row as the transient.
       At a 150 ms step it sends one row a step (its CU restarts between steps). Its first rows came
       minutes late while the FFT plans were measured (10-25 s a size on the A53, holding FFTW's planner):
       a child process (`wsdr-studiod --measure-fft`) measures now and the backend imports its wisdom; a
       time limit would not do, as a measurement cut short leaves no wisdom.
     - The 2 Hz tick plans again (a new version) when the set of adapters changes: plugged, unplugged, a
       node joining or leaving. A join plans at once. A leave waits 3 s, so a flapping link does not retune
       the fleet twice a flap. An adapter that had a share and comes back gets its share sent again,
       because its node may have restarted.
     - **Only what changed is sent** (PR C). The grid's `t0` stays while the period does, so an adapter
       whose share is unchanged gets no command, keeps sweeping in step, and its status keeps the version
       that last moved it. A new period, a plan started afresh, or the same plan sent again sends to all;
       another adapter on the same stream is sent its share.
     - **`"dry_run":true`** answers `{able, assignments}` and touches nothing: how many adapters could
       share the range, and every assignment (own ones too). It is the same build as the
       applied plan, so the Plan drawer's preview is what runs.
     - `"chans"` (the UI's picked channels, the split's and each own adapter's) are only echoed in the
       event, for the drawer's Revert.
     - An adapter's bands come from its caps (`bands`; the 8812EU: 5 GHz only; the MT7922: 6 GHz too).
     - `{"cmd":"plan","stop":true}` stops the sweeps.
   - **Checked**, with the BU at the hub and the CU on a node over 36–80:
     - v1 gave the BU 5170–5380 MHz and the CU 5380–5410 MHz, 7 steps each.
     - Stopping the node gave v2 within 0.3 s, the BU alone over the whole range.
     - Its return gave v3, shared again.
     - Each adapter's status reported the version it ran.
   - **Checked (PR C), two 8812BUs:**
     - A dry run answered 2 adapters, 3 steps each (0.9 s at 300 ms), and both kept assignment −1.
     - Leaving one out by MAC stopped it, and the other took the range.
     - The same plan sent again (v3) left the running adapter on v2.
     - A new period moved both.
     - Own channels: one BU staring on ch 149 while the other swept 36–80; the same plan again sent
       nothing; both own on ch 36–48 stepped together (5185 / 5210 / 5235 MHz at the same moments);
       own on 2.4 GHz while the shared range was 5 GHz; one `"out"` stopped and the other took the range;
       an empty, two-band or malformed entry was refused.
     - With one BU on a node: a node killed and back within ~3 s kept the shares, and only its adapter
       was sent its share again; the other stayed on its version. A node gone 8 s was planned out
       3.1 s after it left, and planned back in on its return.
   - **Not done:**
     - A coverage count per slot (k adapters on purpose).
     - Gapped spans in a plan.
     - Keeping each adapter in its bring-up band (IQK).
6. **Fleet view: built** (`web/src/BandView.tsx`, mode **Fleet**; first called Band).
   - **Ownership (mode rework, 2026-12-05):** streams 0 and 1 are views A and B and are never planned.
     The fleet is every adapter of this PC (opened on streams 2-15, but for those switched off) and every
     node's adapters (16+); the plan takes only these (`plan_adapters`). Switching mode closes the old
     mode: entering Fleet stops views A and B, leaving it stops the plan and closes this PC's fleet
     adapters. A switch that would end a
     recording asks first. The per-adapter ▶ Sweep went: one adapter sweeping is a plan of one.
   - **Data:** every live row of every fleet stream, as Panorama takes them. Each adapter
     keeps, per MHz, the newest power in that MHz and when it was heard.
     - A staring adapter updates its part at its row rate (25 rows/s); a sweeping one updates each part
       while it is on that step. (First built from the server's held step rows, one per step: a part
       refreshed once a pass, and a staring adapter showed nothing.)
     - The Mean line is smoothed across a run's rows by the Smoothing setting, as in the other views.
     - The first 80 ms after a retune are left out (the server's step rows do the same).
     - Checked with two 8812BUs: both staring at 5190 MHz, and both sweeping ch 36-48 in lockstep, the
       lines track each other live, with some differences between the two (antennas).
     - Its bins are summed, so a 5 MS/s and a 40 MS/s adapter agree.
     - Its fixed gain is taken off; with AGC the gain stays in.
     - Checked: the BU and the CU agree within a few dB on quiet channels, where they were about 20 dB
       apart in raw dBFS per bin.
   - **Display:**
     - The merged spectrum (the max over adapters heard within 10 s / 1 min / 5 min), with each adapter's
       line as a layer.
     - One lane per adapter, faded by age, under a merged lane.
     - An A − B difference lane for two picked adapters.
     - A table with each adapter's plan share and when its last row came.
     - Two traces, toggled by the same average / peak buttons as the other views: the average (smoothed,
       in the colour of the adapter that gave it; what A − B and the layers use) and a floating peak
       (the peak detector per MHz, held and sinking 10 dB/s by time, so a swept part sinks between
       visits and is caught again on the next pass). The lanes show the floating peak by default (strong signals stand out, however seldom they send), or the average (how busy each channel is), by the top bar's colour control (max | mean), shared with the other modes.
     - A coverage readout over the plot: over the plan's range (or what has been heard), how often
       every MHz is heard (the stalest, held 3 s, up to the half second), or how many MHz were not
       heard within the window. Two 8812BUs over all of 5 GHz (11 and 10 steps at 300 ms): "every MHz
       of the plan heard at least every 3.5 s".
     - Click-through: a click on the plot (or an adapter's lane) opens that frequency's live rows at
       full resolution under the plot (`BandDetail.tsx`, drawn as the Single view), from the adapter
       heard there most recently; buttons switch to the others that heard it, remote ones included. A
       sweeping adapter's rows count only while its step holds the frequency. It only watches.
   - **Controls:**
     - **Jobs** (`web/src/fleetjobs.ts`). Two switches in the panel (**Look for**: ELRS, Analog video) say what the
       fleet is for; each adapter on Auto gets a job from them, and its line can set one by hand (ELRS, Analog,
       Spectrum, Off; kept by MAC, `fleetJobs`). The page sends the plan whenever this changes; there is no start or stop.
       - ELRS: one adapter stays at 2442 MHz, two at 2422 and 2462, a third at 2442 between them (with Analog on, two
         at most). Adapters that show 40 MHz first; of those, ones the scan has less use for.
       - Analog: the rest scan 5645-5945 MHz in 25 MHz steps (the low band, from 5370, as an option), shared out between
         them; the low steps go to a card that does not tune to the top. It takes 40 MHz without gaps.
       - A node searches with one adapter. Where there are adapters for one of the two only, one switch turns the other off.
       - The others are on Spectrum: they share the sweep's channels, or sweep their own.
     - In the hub's `plan`, an ELRS or analog adapter is given its steps (`{"centres":[...]}`, on its widest span
       without gaps); a Spectrum one nothing (it shares), or stretches of its own.
     - **Analog transmitters found** (`web/src/look/analog.ts`): the finder's marks, joined with the rows (where the
       adapter was tuned, how strong it was). Left out: a mark whose sync tip or white is at the span's edge (its
       frequency is wrong), and one seen once. A signal 34 to 42 MHz from a stronger one is probably its copy made in
       the adapter, if it is 18 dB weaker, on a MediaTek card 5 dB (measured with one strong transmitter near by,
       2026-12-20: 21 to 38 dB on two 8812BUs, 7 to 10 on an MT7921): it is named under its transmitter, not listed.
       Raceband channels are 37 MHz apart, so a MediaTek card may take a weaker neighbour for a copy.
     - The sidebar has the sweep's channels (**Change…**, `PlanDrawer.tsx`: one row of cells for the shared ones and one per adapter
       on its own; at most 16 stretches a row) and the step time, which is the analog scan's too.
     - Above the plot, each adapter's share is a bar in its colour: the shared ones on one line, own ones on lines above it.
   - **An A − B readout** gives the median difference of two adapters within the window, with signals
     (6 dB over each one's own floor) and the noise floor kept apart.
   - **Levels across rates and units** (2026-12-05, 8812BU at 20 dB fixed gain, Mean detector unless
     noted; the CU was on a USB 2 port, so 5 MS/s only):
     - **Signals convert right at every rate.** The ch 36 AP's beacon peak-hold, 5186–5187.5 MHz, centre
       5185 MHz, per MHz:

       | Rate | 40 MS/s | 20 MS/s | 10 MS/s | 5 MS/s |
       |---|---|---|---|---|
       | Round 1 | −11.7 | −12.3 | −12.3 | −12.9 dBFS |
       | Round 2 | −11.1 | −12.9 | −11.7 | −12.9 dBFS |

       Per bin it falls about 3 dB per halving: the chain keeps the power.
     - **The noise floor is higher at narrow spans.** In the same MHz (5346.5–5347.8, a quiet channel),
       per MHz, the same in both rounds:

       | Rate | 40 MS/s | 20 MS/s | 10 MS/s | 5 MS/s |
       |---|---|---|---|---|
       | Noise per MHz | −57.7 | −56.5 | −55.6 | −52.6 dBFS |

       Per bin it falls only 4 dB from 40 to 5 MS/s, not 9. This is the receiver's narrow modes, not the
       display. The Fleet view warns when two compared adapters run different spans.
     - **Two units at the same span agree.**
       - 8812CU at 5 MS/s in that MHz: −53.2, against the BU's −52.6.
       - Both sweeping ch 36–48 in lockstep at 5 MS/s: noise floor A − B 0.0 dB, signals +2.2 dB (spread
         4.3 dB).
     - **Gain settings are not exact dB.** They are steps of each chip's gain table. Measured at 2.4 GHz
       on the same signal, 30/20/10/0:
       - The 8812BU moved 11, 6 and 12 dB per step.
       - The 8812CU moved about 6 dB from 30 to 20 (it was clipping), then 21 dB from 20 to 10, then
         43 dB from 10 to 0 with the C3 close.
       - An MT7922 and a Realtek adapter do not compare even then: each gain counts from its receiver's
         own lowest one. Measured 2026-12-18 on the same centres (2437, 5190, 5755 MHz; 10, 20, 30 dB),
         the MT7922 read 5 to 25 dB lower than an RTL8812BU, by band and gain, antennas and place
         included. So there is no fixed correction; the Fleet view says that they do not compare. An MT7921
         has a gain table of its own and was not measured against the others: treated the same.
       - "Gain removed" is only good when the adapters compared run the same setting. The Fleet view
         warns when they don't.
     - **2.4 GHz, ESP32-C3 at 1 m from both** (1 Mb/s ESP-NOW, 5 dBm, 300 frames/s, gain 20, 5 MS/s at
       2437 MHz, mean per MHz):
       - Steady with the C3 off: the BU −32.0 and the CU −38.6 dBFS. The BU's floor is about 7 dB higher.
       - With the C3 sending, the CU rose by 30 dB (−8.8 and −6.5 in two rounds). The BU rose by only
         0.5–3 dB (−28.8 and −31.5).
       - Both antennas alike. This 8812BU hears 2.4 GHz about 25 dB worse than the 8812CU here: mostly
         its antennas and their orientation (a second 8812BU heard the C3 6 dB better), not the display. Earlier T-Display-S3 and C3 tests found the same weak link into
         it.
       - Peak-hold is no good for this at the desk: nearby bursts moved it by up to 12 dB between runs at
         the same settings.
       - With the C3 close, the CU clipped (a reading stuck at +5.7 dBFS/MHz at any gain).
     - **8812BU against 8812BU** (2026-12-05; both USB 3, gain 20, same moments, different antennas
       and orientations):
       - 5 GHz, 40 MS/s at 5190 MHz, channels 36-48, mean per MHz in four 6 MHz stretches, two rounds:
         within 2.4 dB on both antennas where there is traffic. Up to 5-7 dB apart in the quiet top
         stretch (5202-5208 MHz), where antenna pattern and weak, bursty signals dominate. Peaks within
         2.4 dB everywhere.
       - 2.4 GHz, C3 at 300 frames/s, 5 MS/s at 2437 MHz: the second BU rose 7 dB on both antennas,
         the first 1 dB. Floors with the C3 off: within 2.4 dB on antenna A, 9.7 dB apart on B.
       - The units agree. What differs is the antennas: their type and orientation set 2.4 GHz
         reception (the owner's dongles differ in both). A calibration offset per MAC would carry the
         antenna as mounted, so it holds only while the antenna stays as it was.
     - **Not calibrated.** Levels are relative to each adapter's own dBFS less its nominal gain. They are
       not corrected for antenna, cable or unit. A calibration would be per adapter (MAC), band and gain
       setting, and covers the antenna as mounted.
       - A per-adapter offset needs a steady source both hear at once. The desk's pixel-clock lines were
         too weak on 2026-12-05 (1–5 dB over the floor).
       - An ESP32-C3 sending frames at 2.4 GHz is the next check.
   - **Not done:**
     - A remote stream in the Single / Compare views (they hold this host's two streams). The Fleet
       view's click-through shows one meanwhile.
     - Per-adapter calibration offsets (stored by MAC at the hub).
     - **Gapped spans in a plan: deferred.** Multi-station is meant for 8812BUs at USB 3, which have
       40 MHz continuous. Only a USB 2-only adapter (the 8812CU) would need gapped spans: 20 MHz gapped
       matched the BU's floor and read beacons the same as 5 MHz continuous. 40 MHz gapped missed
       beacons in one of two rounds.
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
2. **~~File the devourer issue~~: not filed, because the bench found no such bug** (wifi-sdr
   `evidence/fastretune-igi/`). A devourer test program compared the floor after devourer's own
   `FastRetune` with the floor after a full `SetMonitorChannel` (IGI 0x30, CCA off, as in the probe),
   with no streamer in between.
   - **Settled (2–100 ms):** the floors match within capture noise. At 20 ms, ch 36 / 52 / 100 / 149, a
     stock run: −0.16 / +0.36 / −0.48 / −0.74 dB.
   - **Right after the hop:** a transient of −3 to −7 dB on ch 36 and up to +14 dB on ch 100.
   - **The proposed toggle:**
     - Settled, it changes nothing: −0.15 / −0.46 / −1.51 / +1.25 dB.
     - Right after the hop, it does not reliably remove the transient (one run: −11 dB on ch 36).
   - **The lasting 3.8 dB offset belongs to wifi-sdr's live-hop replica.** Step 7's live hop keeps the
     toggle. devourer stays pinned as it is.
3. **Done: wifi-sdr #37.** Turn `fast-retune-probe` (3559d2b) into a wifi-sdr PR, rebased on this branch (#35). It conflicts
   only in `src/stream88xx.{h,cpp}`, where both add `StreamCfg::drain_ms`: keep this branch's field and
   comment, and the probe's `marks` and `tab_words`. It brings `wsdr_hop`, `tools/hop_check.py`, the
   evidence and the FINDINGS section "Sweep steps in milliseconds".
4. **Merge order:** wifi-sdr #35, the probe PR (#37), then wsdr-studio #49, re-pinned to wifi-sdr main.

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
