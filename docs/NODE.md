# wsdr-node: lend a host's adapters to a fleet

A node is a Linux host, such as a Raspberry Pi-class board, the Cardputer Zero or a spare PC, with one or more of the
adapters (RTL8812BU, 8812CU, 8812EU; also an [MT7921 or MT7922 card](#an-mt7921-or-mt7922-card)). It runs the studio's backend as a service. It joins a hub, which is the
studio on your PC, and its adapters then show up in the hub's Fleet view, where it gives them their jobs. The studio
starts listening for nodes when you first press **Add a node**, and at every start once a node is paired
(`--hub` starts it at launch).
A node has no window of its own.

## Install

Packages are for Debian 12+, Raspberry Pi OS bookworm+ and Ubuntu 22.04+, on x86_64 (amd64) and arm64:

    sudo apt install ./wsdr-node_<version>_arm64.deb

The package installs and starts `wsdr-node.service`, which runs as the system user `wsdr-node`. It also
installs the udev rule `70-wsdr.rules`, which grants the plugdev group access to the adapters. Until the node
is paired, the service waits.

## Pair it with a hub

1. In the studio on the hub PC, open Fleet and press **Add a node**. Pairing stays open for 2 minutes.
2. On the node, run `sudo wsdr-node pair`. It finds the hub by its beacon (UDP 8090) and prints a 6-digit
   code. On another subnet, give the hub's address: `sudo wsdr-node pair 192.168.2.242`.
3. The studio shows the node, its address and a code. Press **Pair** if the node shows the same code. The node then joins, and
   its adapters appear in Fleet. Once a code shows, the studio keeps pairing open for at least a minute.

The node remembers its hub: it dials it where it was last, also on another network, and follows that hub's
beacon when its address changes. It never dials another studio on the LAN.

How it works: the two sides run an X25519 exchange in which the node commits to its key first, and both
derive the code from it. Someone in between would make the two sides show different codes. Each node
then has a secret of its own, derived on both sides and never sent: the hub keeps it in
`~/.config/wsdr-studio/nodes.json`, the node in `/var/lib/wsdr-node/wsdr-studio/node-secret` (both 0600).
**Forget node**, under **More** on the node's rows in Fleet (or **Forget** after its name under "Paired, offline" when it is
not connected), removes it from the hub: it cannot join again until it is paired again.
Once a node is paired, the studio listens for its nodes every time it starts.

`wsdr-node status` (no sudo needed) shows whether the node runs, whether it is paired and with which hub,
whether it has joined (or why not), the adapters it lends and its last log lines. `wsdr-node logs -f` follows
the log.

While it is joined to a hub, the node opens every adapter that is plugged in, and the hub plans each one
as it appears. It looks every 3 s for one that was replugged. If an adapter is in use, it tries again after
30 s. With `--pid` in the settings, it opens only adapters of that kind.

## Its local API

The node answers on `http://127.0.0.1:8073` (the next free port if that one is taken), on this host only,
for a board's own display:

- `GET /api/node` returns its state: `paired`, `hub` (`up`, `name`, `host`, `hub`; while not joined `error`,
  and `not_paired` when the hub said it does not know this node), its open `adapters`, and `pairing`
  (`state`: idle, looking, code, paired, refused, failed or cancelled, with `code`, `hub`, `msg`, and while a
  code shows `left`: the seconds the hub still waits).
- `POST /api/node/pair[?host=HOST]` starts pairing, `POST /api/node/pair/cancel` stops it. It needs a token (`?t=TOKEN`): the pair token in
  `/run/wsdr-node/pair-token`, which members of `plugdev` can read (they can open the adapters anyway),
  or the node's own token. `sudo wsdr-node pair` uses it and follows the steps with `GET /api/node`; a
  board's own app (wsdr-pocket on the Cardputer Zero) does the same. The pair token is good for
  nothing else than starting and cancelling pairing.

## Settings

`/etc/default/wsdr-node` holds `WSDR_NODE_ARGS`, the options for `wsdr-studiod --node`. Two are useful here:

- `WSDR_NODE_HUB`, a hub to dial always (`ws://HOST:8090`; empty: the one it paired with), which
  `sudo wsdr-node hub HOST[:PORT]` sets and `sudo wsdr-node hub auto` clears;
- `--max-cont-msps X`, which caps the continuous rate on this host.

The backend measures a USB 2 link when it opens, so the cap is rarely needed.

Restart the service after a change: `sudo systemctl restart wsdr-node`.

## What a node computes

A node sends spectrum rows, not samples. To leave room for several adapters on a small board it makes them from an even
share of the samples of a continuous span: 1 in 8 at 80 MS/s, 1 in 4 at 40, 1 in 2 at 20, all from 10 down. Average
levels are the same; the peak trace of noise reads about 0.5 to 1.5 dB lower, and a burst shorter than about 1 ms (2 ms
with an FFT of 16384) can fall between. **Full receive** (the adapter's line in Fleet, More) uses every sample instead, until
the node restarts; a small board may then not keep up with two adapters at 40 MS/s.

With **ELRS** switched on in Fleet, its adapters on that job stay on 2.4 GHz and are searched for ExpressLRS links. They get
every sample: the share above is the picture's only. On Auto a node searches with one adapter, for ELRS or analog
video; its line in Fleet sets another. On USB 2 the span without gaps is 2.5 or 5 MHz, 2 or 4 of the 80 hop channels: with 2, about 6 packets
a second of a 250 Hz link, 1 of a 50 Hz one. (A node of version 0.6.0 or older finds none there.) With 2.5 MHz alone the
panel's "decoded" share says nothing: bursts that did not decode are not counted there. Each node decodes its own and
sends the packets' contents (sticks, switches, telemetry), not samples. The ELRS panel merges them, each packet once:
adapters on different spans cover more of the band (two 40 MHz spans at 2422 and 2462 MHz have 78 of the 80 hop
channels; a third at 2442 MHz hears the middle, where both are weak), and adapters on the same span miss less.

- With **Analog video** on, a node's adapter that shows 40 MHz without gaps may take a part of the scan. A Radxa X2L
  did that on its MT7921 with 1.2 to 1.6 of its 4 cores.
- A small board has room for one listening adapter at 40 MS/s. The panel says when one skips samples.
- For this the hosts' clocks need not agree: the studio asks each node for its time every 2 s and corrects its packets'
  times, to half the link's round trip or better (a slow Wi-Fi link may be too slow for the 2 ms this takes). A node of
  0.6.0 or before can't answer: its clock must be within about 2 ms (NTP), or packets are lost or count twice.

## When it does not join

- **The studio shows "no node reached this PC"**, or the node says it cannot pair (a timeout): the hub PC's
  firewall drops TCP 8090. Open it there.
- **The node finds no hub** (`no hub is pairing`): the node's firewall drops UDP 8090 (the hub's beacon), or
  the hub is on another network. Give its address: `sudo wsdr-node pair 192.168.2.242`.
- **A hub PC with two networks** sends its beacon on one of them only. Give its address on the node's network.
- **"The hub does not know this node"** (the node's status, or the studio's Fleet: "... is not paired with
  this PC"): it was forgotten there, or the studio's `nodes.json` is gone. Pair it again.
- **Joined, but no adapter lent** (Fleet shows the node with "no adapter lent"): plug one in; if one is
  plugged in, `wsdr-node logs` on the node says why it did not open (in use by another program, say).

## An MT7921 or MT7922 card

A node also lends a MediaTek MT7921 or MT7922 card (PCIe) while it is in SDR mode, beside its USB adapters. That mode
comes from the separate mt-wifi-sdr kernel module: its `tools/sdr-up.sh` takes the host's Wi-Fi and Bluetooth, and the
node opens the card within seconds. The node never switches the card itself, and SDR mode does not survive a reboot.
Before `tools/sdr-down.sh`, stop the node (`sudo systemctl stop wsdr-node`): it holds the card open.
For an MT7921 the hub's studio must be newer than 0.4.0 too: an older one plans frequencies the card does not tune.

## Kernel drivers

Opening an adapter detaches the kernel's Wi-Fi driver (rtw88) from it. A host that never uses these
adapters as Wi-Fi can keep the drivers off for good with `sudo wsdr-node blacklist on`. That writes
`/etc/modprobe.d/wsdr-studio.conf`, the same file the studio's README uses. Undo it with `blacklist off`.
Do not turn the blacklist on if the host's own network runs over such a dongle.

## Small boards

- The FFT plans are measured once per host, in a child process at low priority. This takes 1–2 min on a
  Cortex-A53. The result is kept in `/var/cache/wsdr-node`, so later starts skip it.
- On the Cardputer Zero, the Ethernet adapter and the 8812CU share one USB 2 hub. While the node streams,
  the network has little room left, and large file copies to the board can reset. Copy files while the
  node is stopped (`sudo systemctl stop wsdr-node`).

## Remove

    sudo apt remove wsdr-node    # the service and the rule go
    sudo apt purge wsdr-node     # also its secret, its node id and its cache

## Build

    scripts/build-node.sh [--clean] x86_64|arm64   # build-node/wsdr-node_<version>_<arch>.deb

This builds in `packaging/build.Dockerfile`: Ubuntu 22.04 with g++-12, cross-compiling for arm64, and runs
the tests, under qemu-user for arm64. Docker caches the image, and the build directory is kept in
`build-node/cache/<arch>`, so a rebuild compiles only what changed. `--clean` wipes it first.
