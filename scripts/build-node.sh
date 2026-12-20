#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-2.0-only
# Build the wsdr-node package: build-node/wsdr-node_<version>_<amd64|arm64>.deb
#   scripts/build-node.sh [--clean] x86_64|arm64
# The build directory is kept (build-node/cache/<arch>), so a rebuild compiles only what changed;
# --clean wipes it first (after a toolchain or CMake change, or a strange build).
# The backend (wsdr-studiod, without the web UI: the hub shows a node) is built in packaging/build.Dockerfile
# (Ubuntu 22.04, g++-12; arm64 cross-built), libstdc++ linked in; libusb and FFTW are the host's (Depends).
# test_core runs for both (arm64 under qemu-user: too big for a small board's memory).
# The package: packaging/node (the service, its settings, the wsdr-node command, the udev rule of wifi-sdr).
set -euo pipefail
R="$(cd "$(dirname "$0")/.." && pwd)"
CLEAN='' ARCH=''
for a in "$@"; do
  case "$a" in
    --clean) CLEAN=1 ;;
    *) [ -z "$ARCH" ] && ARCH="$a" || ARCH=bad ;;
  esac
done
case "$ARCH" in
  x86_64) DEB_ARCH=amd64 TRIPLE=x86_64-linux-gnu ;;
  arm64) DEB_ARCH=arm64 TRIPLE=aarch64-linux-gnu ;;
  *) echo "usage: $0 [--clean] x86_64|arm64" >&2; exit 2 ;;
esac
[ -f "$R/external/wifi-sdr/external/devourer/CMakeLists.txt" ] || {
  echo "submodules missing: git submodule update --init external/wifi-sdr && git -C external/wifi-sdr submodule update --init external/devourer" >&2
  exit 1
}
# 0+git<commit time, UTC>.<commit>: a later commit sorts higher (the hash alone does not: dpkg compares it as
# text); a release tag on this commit (v0.3.0) gives its version (0.3.0) instead
VERSION="$(git -C "$R" describe --tags --exact-match --match 'v[0-9]*' 2>/dev/null | sed 's/^v//')" || true # (no tag here: git fails, and pipefail would end the script)
[ -n "$VERSION" ] || VERSION="0+git$(TZ=UTC git -C "$R" log -1 --format=%cd --date=format-local:%Y%m%d%H%M%S).$(git -C "$R" rev-parse --short HEAD)"
OUT="$R/build-node"
CACHE="$OUT/cache/$ARCH"
[ -n "$CLEAN" ] && rm -rf "$CACHE"
mkdir -p "$OUT" "$CACHE"

DOCKER=docker
docker ps >/dev/null 2>&1 || DOCKER="sudo docker"
IMAGE="wsdr-studio-build:$ARCH"
echo "== build image $IMAGE"
$DOCKER build -q -t "$IMAGE" --build-arg ARCH="$ARCH" -f "$R/packaging/build.Dockerfile" "$R/packaging" >/dev/null

echo "== wsdr-studiod ($ARCH) and wsdr-node_${VERSION}_$DEB_ARCH.deb"
# (as this user: the kept build directory and the package stay this user's to remove)
$DOCKER run --rm --user "$(id -u):$(id -g)" -e HOME=/tmp -v "$R":/src:ro -v "$OUT":/out -v "$CACHE":/b \
    -e ARCH="$ARCH" -e DEB_ARCH="$DEB_ARCH" -e VERSION="$VERSION" -e TRIPLE="$TRIPLE" "$IMAGE" bash -euo pipefail -c '
  cmake -S /src -B /b -DCMAKE_BUILD_TYPE=Release -DCMAKE_TOOLCHAIN_FILE=/src/packaging/$TRIPLE.cmake \
      -DCMAKE_EXE_LINKER_FLAGS="-static-libstdc++ -static-libgcc -s" >/dev/null
  cmake --build /b -j"$(nproc)" --target wsdr-studiod test_core
  if [ "$ARCH" = x86_64 ]; then /b/test_core; else qemu-aarch64 -L /usr/aarch64-linux-gnu /b/test_core; fi
  P=/tmp/pkg N=/src/packaging/node
  install -D -m 0755 /b/wsdr-studiod $P/usr/lib/wsdr-node/wsdr-studiod
  install -D -m 0755 $N/wsdr-node $P/usr/bin/wsdr-node
  install -D -m 0644 $N/wsdr-node.service $P/usr/lib/systemd/system/wsdr-node.service
  install -D -m 0644 $N/sysusers.conf $P/usr/lib/sysusers.d/wsdr-node.conf
  install -D -m 0644 /src/external/wifi-sdr/tools/70-wsdr.rules $P/usr/lib/udev/rules.d/70-wsdr.rules
  install -D -m 0644 $N/default $P/etc/default/wsdr-node
  install -D -m 0644 /src/LICENSE $P/usr/share/doc/wsdr-node/copyright
  install -d $P/DEBIAN
  install -m 0755 $N/postinst $N/prerm $N/postrm $P/DEBIAN/
  echo /etc/default/wsdr-node > $P/DEBIAN/conffiles
  sed -e "s/@VERSION@/$VERSION/" -e "s/@ARCH@/$DEB_ARCH/" $N/control > $P/DEBIAN/control
  echo "Installed-Size: $(du -sk --exclude=DEBIAN $P | cut -f1)" >> $P/DEBIAN/control
  deb=/out/wsdr-node_${VERSION}_$DEB_ARCH.deb
  dpkg-deb --root-owner-group -Zxz -b $P "$deb" >/dev/null
  file $P/usr/lib/wsdr-node/wsdr-studiod | sed "s/, BuildID[^,]*//"
'
ls -la "$OUT"/wsdr-node_"${VERSION}"_"$DEB_ARCH".deb
