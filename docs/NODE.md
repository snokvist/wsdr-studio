# wsdr-node: lend a host's adapters to a fleet

A node is a Linux host, such as a Raspberry Pi-class board, the Cardputer Zero or a spare PC, with one or more of the
adapters (RTL8812BU, 8812CU, 8812EU). It runs the studio's backend as a service. It joins a hub, which is the
wsdr-studio app started with `--hub`, and its adapters then show up in the hub's Fleet view, where the plan tunes them.
A node has no window of its own.

## Install

Packages are for Debian 12+, Raspberry Pi OS bookworm+ and Ubuntu 22.04+, on x86_64 (amd64) and arm64:

    sudo apt install ./wsdr-node_<version>_arm64.deb

The package installs and enables `wsdr-node.service`, which runs as the system user `wsdr-node`. It also
installs the udev rule `70-wsdr.rules`, which grants the plugdev group access to the adapters. The service
starts once it has the hub's secret.

## Join a hub

1. On the hub, start the app with `--hub`. This creates `~/.config/wsdr-studio/lan-token`.
2. Copy that file to the node and run: `sudo wsdr-node token lan-token`
3. The node finds the hub by its beacon (UDP 8090, every 2 s). When the beacon cannot reach the node, as on
   another subnet, set the hub's address with `sudo wsdr-node hub ws://HOST:8090`.

`wsdr-node status` shows whether the node is running, whether it has the secret, which hub it uses and its
last log lines. `wsdr-node logs -f` follows the log.

While it is joined to a hub, the node opens every adapter that is plugged in, and the hub plans each one
as it appears. It looks every 3 s for one that was replugged. If an adapter is in use, it tries again after
30 s. With `--pid` in the settings, it opens only adapters of that kind.

## Settings

`/etc/default/wsdr-node` holds `WSDR_NODE_ARGS`, the options for `wsdr-studiod --node`. Two are useful here:

- `--node-url ws://HOST:8090`, which `wsdr-node hub` sets;
- `--max-cont-msps X`, which caps the continuous rate on this host.

The backend measures a USB 2 link when it opens, so the cap is rarely needed.

Restart the service after a change: `sudo systemctl restart wsdr-node`.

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

    scripts/build-node.sh x86_64|arm64   # build-node/wsdr-node_<version>_<arch>.deb

This builds in `packaging/build.Dockerfile`: Ubuntu 22.04 with g++-12, cross-compiling for arm64, and runs
the tests, under qemu-user for arm64. Docker caches the image.
