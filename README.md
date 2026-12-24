# wsdr-studio

A desktop app that turns a Realtek RTL8812BU (or RTL8812CU / RTL8812EU) USB Wi-Fi dongle into a live spectrum
receiver: plug it in, press Start, pick a Wi-Fi channel, watch the spectrum and waterfall. With two
dongles it shows two views side by side on one axis (Two views: Extend) or stacked on the same
channel (Two views: Compare), one dongle can sweep a whole band into a heatmap (Sweep), and a fleet
of dongles, on this PC and on other PCs running as nodes, can share a band between them (Fleet).

It can also look for signals in the samples and mark them on the waterfall (Look for): Wi-Fi frames,
with who sent them and their constellation; Bluetooth and other narrow bursts; analog video, with its
picture; and ExpressLRS radio-control links, with their sticks, switches and telemetry.

**Latest release:** [0.6.0](https://github.com/snokvist/wsdr-studio/releases/tag/v0.6.0) (2026-12-20),
which added Look for ELRS in Fleet, with the adapters you choose. Each release's notes on the
[Releases](https://github.com/snokvist/wsdr-studio/releases) page say what changed.

- **How it works:** it uses the receive path from [wifi-sdr](https://github.com/snokvist/wifi-sdr),
  which streams the chip's baseband sample ring (LA mode) over USB with custom on-chip code, brought
  up by [devourer](https://github.com/OpenIPC/devourer). A C++ backend owns the dongle and computes
  the spectrum; the UI (React) runs in a bundled Electron window. No browser needs to be installed.
- **What you get:**
  - 8812BU on USB 3: spans of 2.5–40 MHz, and the full 40 MHz band at 40 MS/s. Also an 80 MHz span,
    gapped: one 8192-sample slice at 80 MS/s (~77 MHz at −6 dB), ~0.2 ms to ship it, ~33 % of the time
    sampled (an 8812BU left at USB 2 offers it too, ~6 %). The chip's 80 MHz filter has a ~±2.5 dB
    ripple across the band.
  - 8812BU on USB 2, or the 8812CU / 8812EU: 2.5 and 5 MHz continuous (the 8812BU is normally switched to USB 3
    at Start, see below). The 8812EU is 5 GHz only (its board has no 2.4 GHz front end), so the app
    offers it 5 GHz channels only.
  - 8812CU / 8812EU (and an 8812BU left at USB 2), gapped: 10, 20 and 40 MHz spans listed as "gapped" in the Span list. The dongle captures
    one 8192-sample slice, ships it over USB 2 (~1.5 ms), and repeats: 35 / 21 / 12 % of the time is
    sampled. Good for watching a band; short bursts can fall in the gaps, and recording needs a
    continuous span. Gapped spans are only used when picked.
  - Experimental: a MediaTek MT7922 M.2 card (the PC's own Wi-Fi card) in SDR mode, under the separate
    mt-wifi-sdr kernel module: 40 MHz with both antennas, or 80 MHz with one, both continuous; no narrower spans.
    Also 160 MHz with one antenna, gapped: ~57 % of the time is sampled, in pieces of about 0.5 ms.
    It also receives 6 GHz (5925–6440 MHz); at 5 GHz it centres within 5150–5945 MHz (mt-wifi-sdr 0228e70 or
    later: older modules refuse centres from 5850 to 5925 MHz, and the stream ends with an error).
    An MT7921 (PCIe) works the same way, without 160 MHz and 6 GHz.
    The app lists it while that module has it (its `sdr-up.sh`, which takes the PC's Wi-Fi and Bluetooth until
    `sdr-down.sh`); the app never switches the card itself.
  - The app shows what the adapter itself sees: the 8822C notches its tuned centre (~±0.6 MHz), the
    8812BU dips at its centre on 2.4 GHz at 10 MS/s and up; both are shaded and labelled. On the
    8812CU, "Avoid the chip's centre notch" (off by default) cuts the 10 and 20 MHz views on 5 GHz
    from a 40 MHz capture tuned beside them, so the notch sits outside the channel.
  - Both adapters: two antennas (A, B, or both overlaid). The 8812BU's are coherent at 20 and 40 MHz
    spans; at its narrower spans the chip only drops samples, so there they are two separate views.
  - Fixed gain or the chip's AGC, and raw IQ recording (SigMF, or lossless pk48 with both antennas).
  - Look for, on continuous 20 and 40 MHz spans (an 8812BU on USB 3; ExpressLRS on any span without gaps): Wi-Fi
    frames, Bluetooth, analog video and ExpressLRS links are found in the samples and marked; see [Using it](#using-it).
- **Receive only**, with one exception you have to switch on: [test transmissions](#test-transmissions) on an MT7922.
- **Platform:** Linux, x86-64, glibc ≥ 2.35 (Ubuntu 22.04+, Debian 12+ and similar; libstdc++ is built in).

## Screenshots

**Single:** one 8812BU at 40 MHz on 2.4 GHz ch 6, Look for: All. Wi-Fi frames are marked on the
waterfall, and the band ruler's bars show the strongest signal per channel.

![Single view on 2.4 GHz](docs/screenshots/single.webp)

**Two views, Extend:** an 8812CU (A, gapped) and an 8812BU (B) side by side, 80 MHz across UNII-1. The
shaded slot at A's centre is the 8812CU's own notch.

![Two views (Extend) across UNII-1](docs/screenshots/panorama.webp)

**Sweep:** one 8812BU sweeps all of 5 GHz, ch 68–96 included, one row per sweep.

![Sweep of 5 GHz](docs/screenshots/map.webp)

**Look for: ELRS** (Two views, Extend): two 8812BUs at 2422 and 2462 MHz cover 78 of the band's 80
hop channels. The packets of a 250 Hz ExpressLRS link are marked on the waterfall, and the panel
shows its sticks, switches, telemetry and levels.

![ExpressLRS link in Two views (Extend)](docs/screenshots/elrs.webp)

## Quick start

1. **Download** `wsdr-studio-x86_64.AppImage` from the
   [Releases](https://github.com/snokvist/wsdr-studio/releases) page and make it executable:
   ```sh
   chmod +x wsdr-studio-x86_64.AppImage
   ```
2. **Allow your user to open the dongles** (once, needs root), then unplug and replug the dongle:
   ```sh
   sudo tee /etc/udev/rules.d/70-wsdr.rules > /dev/null <<'RULES'
   SUBSYSTEM=="usb", ATTRS{idVendor}=="0bda", ATTRS{idProduct}=="b812", TAG+="uaccess", MODE="0660", GROUP="plugdev"
   SUBSYSTEM=="usb", ATTRS{idVendor}=="0bda", ATTRS{idProduct}=="c812", TAG+="uaccess", MODE="0660", GROUP="plugdev"
   SUBSYSTEM=="usb", ATTRS{idVendor}=="0bda", ATTRS{idProduct}=="a81a", TAG+="uaccess", MODE="0660", GROUP="plugdev"
   SUBSYSTEM=="usb", ATTRS{idVendor}=="2357", ATTRS{idProduct}=="0138", TAG+="uaccess", MODE="0660", GROUP="plugdev"
   SUBSYSTEM=="usb", ATTRS{idVendor}=="2357", ATTRS{idProduct}=="0115", TAG+="uaccess", MODE="0660", GROUP="plugdev"
   SUBSYSTEM=="usb", ATTRS{idVendor}=="2357", ATTRS{idProduct}=="012d", TAG+="uaccess", MODE="0660", GROUP="plugdev"
   SUBSYSTEM=="usb", ATTRS{idVendor}=="2357", ATTRS{idProduct}=="0116", TAG+="uaccess", MODE="0660", GROUP="plugdev"
   RULES
   sudo rm -f /etc/udev/rules.d/99-wsdr.rules   # (the rule's old name, if an earlier setup left it)
   sudo udevadm control --reload
   ```
3. **Optional: keep the kernel's Wi-Fi driver off the dongles.** Start takes a dongle over from the
   kernel driver anyway, but the driver grabs it again at every plug-in. If you don't use these
   dongles as normal Wi-Fi adapters, block that driver:
   ```sh
   printf 'blacklist rtw88_8822bu\nblacklist rtw88_8822cu\n' | sudo tee /etc/modprobe.d/wsdr-studio.conf
   sudo modprobe -r rtw88_8822bu rtw88_8822cu 2>/dev/null; true
   ```
   (Delete that file to undo it.)
4. **Run it:** `./wsdr-studio-x86_64.AppImage`. Pick the dongle under **Adapter** in the sidebar,
   press **▶ Start**, then click a channel on the band ruler above the plots. Press **?** for the
   keyboard shortcuts.

## Run it

```sh
./wsdr-studio-x86_64.AppImage
```

The app window opens and starts the backend. Closing the window ends the app (it asks first while a
recording is running; the file is always saved). Starting it again while it runs brings the window
to the front. Options for the backend can be given on the command line, e.g.
`./wsdr-studio-x86_64.AppImage --pid 0xb812 --freq 5190e6 --rate 40` starts streaming right away.

**Sandbox:** Electron's Chromium sandbox needs unprivileged user namespaces, and an AppImage cannot
ship the setuid helper that replaces them. Where they are blocked (Ubuntu 24.04+ by default) the app
runs without that sandbox. The window only ever loads the app's own page from 127.0.0.1 (navigation,
new windows and permissions are locked down), so no outside web content is ever shown in it.

**One-time setup** (needs root; see the quick start):
- **USB access:** the udev rule above (the same as wifi-sdr's `tools/70-wsdr.rules`; its number keeps
  it before `73-seat-late.rules`, where `uaccess` is applied, so the logged-in user gets access on
  every distribution, `plugdev` or not). Without it the app shows a "cannot open it" card with the
  command to run and a Copy button.
- **Kernel drivers:** the in-kernel drivers (rtw88_8822bu/cu; for the 8812EU the out-of-tree rtl88x2eu) claim the dongle on plug-in; Start
  takes it over. The blacklist in the quick start (or wifi-sdr's `tools/rtw88_guard.sh on`) keeps
  them away for good.
- **USB 3 on the 8812BU:** this dongle enumerates at USB 2 after a plain replug. Start switches it to
  USB 3 the way the kernel driver does (a few register writes, lost when it is unplugged; nothing is
  written to the dongle permanently). In a port or cable without USB 3 it stays at USB 2 and the app
  says so; then 10-40 MHz spans are offered gapped. `--no-usb3` leaves it at USB 2. At USB 3 the
  chip is also told to refuse USB 3 link sleep (U1/U2; again lost when it is unplugged): on a host
  that asks for it the link kept waking and samples arrived late. A host that never asks sees no
  change.
- **A slow USB 2 link** (a hub on a small board): each adapter on USB 2 measures its link when it opens
  and streams continuously only what it carries (the Cardputer Zero: 2.5 MS/s, wider spans gapped).
  `--max-cont-msps X` sets a limit for a host instead.

**Recording:** press **● Rec** (or Ctrl+R) in a view's header while it streams a continuous span;
press it again to stop. Recordings go to `~/.local/share/wsdr-studio/recordings/`, in the format chosen
under **Format** in the sidebar:
- **SigMF** (default): the antenna shown, `.sigmf-data` (int16 I/Q, 12-bit samples << 4, at the hardware
  centre frequency) plus `.sigmf-meta`; any tool that reads complex int16 I/Q can open it. 160 MB/s at
  40 MS/s.
- **pk48**: both antennas, the adapter's samples packed losslessly, `.pk48` plus `.json`; about 2.8x
  smaller than the raw words on the 8812BU (~115 MB/s at 40 MS/s for two antennas), 1.3-1.7x on the
  8812CU. Read it with wifi-sdr's `tools/pk48.py` (`Pk48File(path).words(...)`, `iq(words)`).

The recorder is wifi-sdr's (`external/wifi-sdr/src/recording.h`, README "Recording format"). A retune, a
span change, a stream restart or a disk that falls behind ends the current file, so each file has one
centre and one rate and no gaps; the view says why a file ended. The sidebar shows the rate and how many
minutes the disk has room for.

## Using it

The window needs at least 1280 × 720.

- **Modes** (top bar): **Single** (one view); **Two views**, with **Extend** (B continues where A
  ends: one spectrum and waterfall across both; views far apart get a broken axis) or **Compare** (B
  on A's frequency and gain, the two stacked, each with the other's trace overlaid; X switches);
  **Sweep** (one dongle sweeps a range of channels; each sweep is a row of a heatmap); **Fleet** (all of
  this PC's dongles and the nodes' at once, opened and put to work by themselves: switch on **ELRS** or
  **Analog video** in the panel at the right, or both, and they set themselves up for it; the rest share the
  channels of a spectrum sweep. The analog FPV channels with video on them light up there; a press on one shows
  its picture. Each line under the plots says what a dongle does, and **Job** gives it another, or Off;
  docs/MULTISTATION.md; other Linux hosts and boards join as nodes with the wsdr-node package: docs/NODE.md). Switching
  mode closes the old one (what the new mode does not show stops; only a recording that would end is
  asked about). Two views need two dongles. Beside the modes: what the colours show (the waterfall,
  the heatmap or Fleet's lanes): max or mean.
- **Each view's header**: ‹ frequency › (type a value, Enter), channel and span, a note when the
  radio centres elsewhere than asked ("requested … · tuned …"), Start / Stop and Rec.
- **Band ruler** (above the plots): one range at a time (2.4 GHz, 5 GHz, the 5 GHz sections
  36–80, 84–144, 149–177, or 6 GHz on an MT7922: channels 1–93), a cell per channel (click: tune there), a bracket per view; the bar under
  a cell is the strongest signal seen on that channel this session. Channels 68–96 (between UNII-2
  and UNII-2e) are no Wi-Fi channels; their cells are hatched, and the radio receives there.
- **Sidebar** (Ctrl+B): Editing A | B (two views), the view's adapter, span and gain (AGC), the links
  between A and B (frequency keeps their distance, span, gain), and the display settings.
- **Sweep**: pick the range and how long each step is listened to (120 ms, 250 ms, 1 s) in
  the sidebar. Each channel is heard only while the sweep is on it; the header says how long of how
  often. A click on a channel leaves the map onto it; leaving puts both views back as they were.
  "Gapped N MHz steps" (8812CU: 40 MHz; 8812BU: 80 MHz) takes fewer, wider steps:
  all of 5 GHz in 11 steps of 80 MHz (~3.2 s a sweep) instead of 21 of 40 MHz (~6 s), but only part
  of each listen is sampled.
- **Look for** (top bar; Single and Compare, 20 and 40 MHz spans; ELRS on any without gaps, and in Extend; the
  Fleet has switches of its own): what the app searches the samples for. **Off**: nothing. **All**: Wi-Fi frames and the
  other signals below. **Wi-Fi** and **Analog**: that family alone (only it is searched for and
  marked). **ELRS**: ExpressLRS links, with a panel of their own (next item). Not in Sweep. On a span
  that is not searched the top bar says why.
  With All or Wi-Fi the app finds Wi-Fi frames in
  the samples themselves (their preamble, then the legacy header: rate, length, airtime, and whether
  it is 802.11n or ac; at 2.4 GHz also 802.11b) and marks each on the waterfall at its channel's
  centre (white legacy, magenta 11n, lavender 11ac, pale yellow 11b); hover the waterfall for what was
  there. Nothing is transmitted; it costs about a
  third to half of a CPU core at 40 MS/s. Very weak frames get no mark; 802.11b frames need the long
  preamble (most beacons have it) and are read whole at 1 and 2 Mb/s. At 6 GHz (an MT7922) it searches
  channels 1–93.
  Frames sent at 6 Mb/s (beacons, ACKs, RTS/CTS), and 802.11b frames at 1 or 2 Mb/s, are decoded
  whole when the signal allows: the band
  ruler then names the networks heard on each channel (from their beacons), and the hover names who
  sent the frames under the pointer (other devices' addresses too, often randomised ones). Only
  addresses and network names are read; no payload is decoded, nothing is saved.
  Other signals get an aquamarine mark, named in the hover: narrow bursts (up to 2.5 MHz) are
  "Bluetooth" when they hop between frequencies and "narrowband" otherwise (wireless mice and
  keyboards, ...), and a microwave oven is recognised by the span switching on and off with the mains.
  BLE advertising on the channels inside the span (2402, 2426, 2480 MHz; a 40 MHz span holds at most
  two) is decoded: the hover shows the advertiser's address (most are random and change) and its name
  when it sends one.
  A narrow line that stays on is a "steady carrier"; when evenly spaced lines around it repeat at a
  video line rate (67.5 kHz for 1080p60, ...) the hover says it is most likely a display's clock
  harmonic (an HDMI/DisplayPort cable, a monitor or a GPU nearby: they show up as a ladder of such
  lines across 5 GHz).
  Analog video sent as FM (an analog FPV drone's camera transmitter at 5.8 GHz, a 2.4 GHz video
  sender) is found by its line sync after FM demodulation, about five times a second, beside Wi-Fi
  too, and two at once when they are 20 MHz apart. The hover, anywhere over its band, names its standard from the line rate
  (PAL/SECAM 625 lines or NTSC 525), its mean frequency (≈: the picture can shift it by a MHz or so)
  with the FPV channels near it (bands A, B, E, F, R, L), and its deviation (sync tip to white). It
  is found down to about where its picture breaks up into sparklies. Narrow bursts and steady
  carriers inside its band (its swing and 7 MHz either side) are not marked: its own carrier makes
  them, and anything else there is under it. **Click it for its picture** (below). These are cheap rules, close enough to tag what the waterfall shows;
  signals at the very edge of the span are missed.
  Analog video is only marked when its carrier is within about ±13 MHz of the centre at 40 MS/s, or
  ±5 MHz at 20 MS/s: tune closer to it.
- **Look for: ELRS** (2.4 GHz, any span without gaps; also in Two views › Extend and in
  Fleet, see docs/NODE.md): ExpressLRS radio-control links. The app finds a link's packets on the
  band's 80 hop channels (2400.4 to 2479.4 MHz), demodulates them (LoRa, 50 Hz and
  250 Hz packet rates) and checks their checksum. Each
  packet is marked on the waterfall in its link's colour, and the panel at the right lists the links
  with level and share of packets seen, and for the one picked: the four sticks, the arm switch and
  channels 6 to 12, the transmitter's and the receiver's level, and the hop channels. Of what the
  receiver sends back it shows the link as the receiver hears it (signal, link quality, SNR) and the
  flight controller's battery, flight mode and attitude. A link whose packets stop is shown as
  lost, its last values dimmed, and leaves the list after a minute. One adapter at 40 MHz spans 40 of the 80
  channels, so it sees about half the packets; a second one on the other half
  (Extend, A 2422 and B 2462 MHz) covers 78, and so does one MT7922 with an 80 MHz span at 2442 MHz. Sticks are shown for any link that decodes: the links are
  not encrypted. Enter your binding phrase to have your own link marked "yours"; the phrase stays in
  memory until the app closes and is never saved or sent anywhere. Nothing is transmitted.
  Limits: ExpressLRS 3 with "hybrid" switches only. With "wide" switches the checksum of a stick
  packet takes in its place in the hop, so one link is listed as several (its sticks apart from its
  telemetry) and its switches are not read right; ExpressLRS 4 has not been tried. The other packet
  rates and the FLRC modes (F500, F1000) are not recognised; other telemetry (GPS, altitude) is
  named, not read. A strong packet just outside the
  span also appears, weaker, on the channel 40 MHz away inside it, so one adapter counts some packets
  on a wrong channel. Checked on one link at a desk (a strong one, about 40 dB over the noise), 20 s
  each: with two adapters every packet was seen at 250 Hz (5004 of 5000 expected) and at 50 Hz (999 of
  1000); with one adapter 59 % and 56 % (the wrong-channel packets included); 94 to 97 % of the bursts
  found decoded. Weak links and several links at once were tried with made signals only.
- **Analog video picture** (click an analog video mark): the transmitter's picture, NTSC or PAL, in
  colour when it can, with how many of its lines hold their sync (a clean signal reads about 97 %: the vertical
  sync's lines have none), the sync's signal over noise, and a strip at its right edge, a row for each of its lines:
  green where the line came out clean, yellow to red where noise or interference hit it, grey where samples were
  lost; ⤢ makes it cover the plots. Continuous
  20 and 40 MS/s spans (an 8812BU on USB 3). The decoder is [fpvDROID](https://github.com/Auburn/fpvDROID)'s
  (`third_party/fpvdroid/`); see [docs/FPV.md](docs/FPV.md). Not yet tried on a drone's transmitter in this app.
- **Frame inspector** (click a Wi-Fi mark): that frame's equalised subcarriers as a constellation:
  L-SIG, the HT/VHT signal field, and the payload's first 32 symbols, with the EVM, the SNR and the
  sender's carrier offset (kHz, ppm; both crystals' errors), plus the sender and network when the
  frame was decoded whole. 802.11n/ac frames show their MCS, streams, width and guard interval (from
  their own signal field, CRC-checked); their payload is shown when they use one stream at 20 MHz
  without STBC, equalised on their own HT/VHT training field, and otherwise the panel says why. EVM
  counts the sender, the path and this receiver: a strong sender at a high fixed gain overloads the
  adapter (lower the gain). The backend keeps the latest few thousand frames' points in memory only
  (a mark older than that answers "no longer kept"); they are constellation points, not decoded
  bytes, and are never saved.
- **Adapter spurs**: weak steady lines at every multiple of 40 MHz, most likely from the dongle's own
  40 MHz crystal; the spectrum marks them "spur" (the hover says "likely adapter spur") so they are not
  taken for signals.
- **Overview** (the screen icon, top right; or http://127.0.0.1:8073/overview in any browser on
  this PC): a view-only page of what runs, for a second screen or a wall: each adapter's spectrum
  and the max, the last 5 minutes as a waterfall, and the heat lanes (both max or mean; where two
  adapters overlap, a lane of their difference), over only the range the adapters are tuned to. Everything has a fixed
  place: nothing moves when an adapter or a link comes or goes, and a colour always means the same level (-90 to
  -10 dB). It fits windows from 1280x800 (1280x700 with a browser's bars) to 1920x1080; on a larger one it is
  centred. Six adapters have a lane; more count in the max and the waterfall. While ELRS is looked for, up to three
  links show on the right: sticks, level, share of packets seen, battery, armed or not. **2.4 GHz** and
  **5 / 6 GHz** hide or show a band here (the radios go on), each with its busiest channel; **reset** shows both and
  starts the picture afresh. Point at the plots for levels, and at the waterfall for the time. Double-click or F:
  full screen. An adapter's part of the waterfall holds its newest value until it comes back (a sweep's pass; a
  node's link pausing a few seconds), so its rows are whole. It changes nothing: the app runs the radios. Its
  waterfall starts when the page opens.
- **Keyboard** (? shows the list): ←/→ tune 5 MHz (Shift 20), [ ] span, digits or Enter type a
  frequency, A / B select the view, Space Start/Stop, Ctrl+R record.
- **Unplugged** while streaming: the view says so, keeps its picture and starts again by itself when
  the dongle is back (an 8812BU comes back at USB 3 and its span).

### Test transmissions

Experimental, MT7922 only, and only when its SDR mode was started with `SDR_TX=1` (mt-wifi-sdr's `sdr-up.sh`): the view
then has a **Transmit…** button. Without that nothing in the app can transmit.

- **What:** a test tone 0.1 MHz above the chosen frequency, or a SigMF recording at 1 to 5.85 MS/s from the recordings folder (an
  8812BU's 5 MHz span records one), scaled so that its strongest sample is as strong as the tone; one shorter than the
  time set repeats.
- **Where and how strong:** 2422, 2437, 2452, 5745, 5765, 5785, 5805 (the default) or 5825 MHz; the module allows
  no other (older ones from 2026-12-20: no 2.4 GHz; before that: 5805 only). The power slider starts at the card's lowest,
  adds up to 9.5 dB (measured at 5805 MHz only), and goes back to the lowest after each start.
- **Copies:** the card filters its output only a little, so weaker copies of the signal go out on both sides of it, spaced by the
  sample rate (at 5805 MHz and 5 MS/s: around 5800, 5810, 5795 MHz and so on). Measured on an 8812BU, the test tone's strongest copy is
  34 dB below it. A recording's are stronger: at 5 MS/s, 12 dB down for what lies 1 MHz off its centre, and by calculation
  not weaker at all at its edges. Many fainter lines, from about 35 dB down, go out between them. (All measured before mt-wifi-sdr's filter of 2026-12-20, which
  mainly weakens the copies 10 MHz and further away.)
- **How long:** 2 to 60 s. It ends earlier with Stop, when the view is stopped, or when the app's window closes.
- The card can't receive meanwhile: its view pauses and then goes on. A second adapter in view B shows what is sent.
- Only a view on this PC transmits: no Fleet adapter, no node. Check that you are allowed to transmit there.

## Troubleshooting

- **"cannot open it" / no permission:** the udev rule is missing, or the dongle was not replugged
  after adding it.
- **No adapter listed:** check `lsusb` for `0bda:b812` (8812BU), `0bda:c812` (8812CU) or `0bda:a81a` (8812EU), or
  `2357:0138`, `2357:0115`, `2357:012d` or `2357:0116` (TP-Link Archer T3U Plus, T4U v3, T3U or T5U Plus: 8812BUs);
  the app looks again every few seconds.
- **The 8812BU stays at USB 2** ("The 8812BU stayed at USB 2: this port or cable may not carry USB 3";
  only 2.5 and 5 MHz continuous): use a USB 3 port and cable (SuperSpeed, often blue), then replug.
  Until then the wider spans are offered as "gapped" only.
- **"stream restarted after a fault"** in a view's footer: the stream stopped and was started again
  by itself (a short gap). It disappears a minute after the last one. The reason is logged in
  `~/.config/wsdr-studio/backend.log` (this launch's backend output). At 40 MS/s on the 8812BU the
  usual one is a bank shipped a few microseconds late: the USB link has little margin there, and a
  busy computer makes it more likely; it is not the second dongle. If it keeps coming, replug the
  dongle or try another USB 3 port.
- **Settings reset / a blank window:** the preferences live in `~/.config/wsdr-studio/prefs.json`
  (not in the page's storage, so they survive the backend moving to another port). A page that
  crashes is loaded again by itself; `backend.log` says so.
- **Unplugged by accident:** plug it back in; the view starts again by itself.
- **The two dongles' levels differ** in Compare: two units of the same model can read several dB
  apart. The app shows each as it is.

## Build

```sh
git clone --recursive https://github.com/snokvist/wsdr-studio   # or: git submodule update --init external/wifi-sdr
git -C external/wifi-sdr submodule update --init external/devourer   # not --recursive (reference trees)
# deps (Ubuntu): cmake g++ pkg-config libusb-1.0-0-dev libfftw3-dev libboost-dev nlohmann-json3-dev
#                binutils-mipsel-linux-gnu xxd nodejs npm
cmake -S . -B build && cmake --build build -j
(cd web && npm ci && npm run build)
(cd desktop && npm ci && npm start)  # the app window (Electron) on build/wsdr-studiod
build/test_core                        # unit tests (no hardware); build/test_core --bench: DSP at 40 MS/s
(cd web && npm test)                   # the UI's unit tests (band axis, sweep plans, survey, ELRS links; Node 24)
node tests/e2e.mjs [--record]          # against the running app, view A open
node tests/e2e-dual.mjs                # view B (a second 8812BU); B is put back as it was
scripts/fpv_sim.py make --out /tmp/fpv   # a simulated analog FPV recording (SigMF; docs/FPV.md)
build/test_core --wifi /tmp/fpv.sigmf-data   # the signal finder over a recording: "A 5806 MHz line 15.73 kHz"
build/test_core --video /tmp/fpv.sigmf-data 5806 /tmp/field.ppm   # the picture decoder over it (its last field)
```

**Desktop shell (dev):** `cd desktop && npm ci && npm start` runs Electron on `build/wsdr-studiod`
and `web/dist` (if Electron's binary is missing, run `node node_modules/electron/install.js`).
`WSDR_DEV_URL=http://localhost:5173 npm start` with `npm run dev` in `web/` uses the Vite dev server.

**AppImage:** `scripts/build-appimage.sh` builds the web UI on the host and the backend inside an
Ubuntu 22.04 container (Docker), then packages it with pinned, checksummed linuxdeploy, appimagetool,
AppImage runtime and Electron (about 115 MB). Output: `build-appimage/wsdr-studio-x86_64.AppImage`.
It carries the backend twice, for any x86-64 and for x86-64-v3 (AVX2, FMA: analog video decodes about a fifth
faster); its launcher takes the second where the CPU runs it. `GLIBC_TUNABLES=glibc.cpu.hwcaps=-AVX2` in front of
the AppImage makes it take the first.

**Headless check:** `build/wsdr-studiod --headless-seconds 20 --pid 0xb812 --freq 5190e6 --rate 40`
runs the engine and DSP without a UI and prints status JSON. `build/wsdr-studiod --pid 0xb812` alone
runs the server without a window (for scripts). `node tests/e2e.mjs [--record]` checks a running
instance: security gates, protocol, a retune, and a recording.

## Security model

The backend listens on 127.0.0.1 only and checks every request's `Host` header against DNS rebinding.
- **The WebSocket** needs the per-launch session token (`?t=`), and a browser's `Origin` must be the
  app's own. The overview's `/ws/view` needs no token, as `GET /api` (state for anyone on this PC):
  it only receives (spectrum rows, state and, while ELRS is looked for, its packets with sticks and telemetry; no video,
  other decoded frames or home folder) and may send nothing but the fleet and rows watch commands.
- **The token is never in a page URL, on a command line or in an HTTP response.** The backend prints
  it once on a private pipe to the Electron shell, which hands it to its own page over IPC (the page
  cannot get it any other way; no HTTP endpoint returns it, no cookies); the page then presents it on
  the WebSocket upgrade only. Scripts read it from a private per-user file
  (`$XDG_RUNTIME_DIR/wsdr-studio/instance`, mode 0600).
- **The window is locked to the app:** context isolation, sandboxed renderer, no Node in the page,
  navigation only within the app's origin, no new windows (the overview opens in the system
  browser), no permissions except writing the clipboard.
- **No remote access.**

## Layout

| Path | What |
|---|---|
| `src/` | backend: `engine` (adapter, DSP thread, recorder, the Wi-Fi thread), `dsp` (FFT), `wifi` (the Wi-Fi frame finder and decoder), `signals` (other signals: video, Bluetooth, ...), `elrs` (ExpressLRS links), `server` (HTTP/WebSocket), `protocol`, `recorder` (SigMF), `device_scan` |
| `web/` | React + TypeScript UI (Vite): `App.tsx` shell (modes, sidebar, links), `Station.tsx` one view, `display.ts` spectrum + waterfall (also the stitched Panorama) and the signal marks, `look/` what Look for offers and the ELRS panel, `Panorama.tsx`, `Constellation.tsx` the frame inspector, `BandRuler.tsx` + `bands.ts` + `channels.ts` the channel axis, `survey.ts` its per-channel survey, `SpectralMap.tsx` the sweep, `hub.ts` the shared socket |
| `desktop/` | Electron shell: `main.js` (starts the backend, window, lock-down; `backend.log` and `prefs.json` in `~/.config/wsdr-studio`), `preload.js` (token and preferences bridge) |
| `external/wifi-sdr` | the receive core (submodule; brings devourer) |
| `docs/` | design and build plan; `FPV.md`: analog FPV video (what the adapters can do, the analog video mark, the picture); `ANALOG-MERGE.md`: several adapters' pictures merged; `MULTISTATION.md`: the fleet's plan; `NODE.md`: nodes; `FUTURE-DECODERS.md`: possible future decoders |
| `third_party/fpvdroid/` | fpvDROID's analog video decoder, vendored unchanged (its README: source commit, licence) |
| `web/src/fonts/` | Oxanium, the overview's type (SIL OFL 1.1, its text: `web/public/oxanium-OFL.txt`) |
| `scripts/` | `build-appimage.sh` (the AppImage); `fpv_sim.py` (simulated analog FPV recordings, and a reference decoder for them) |
| `tests/` | unit tests (C++), the end-to-end checks against a running app (`e2e.mjs` view A, `e2e-dual.mjs` view B); `web/tests` the UI's unit tests (`npm test`) |

License: GPL-2.0-only (it links wifi-sdr and devourer, both GPL-2.0).
