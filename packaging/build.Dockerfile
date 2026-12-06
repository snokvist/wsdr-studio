# SPDX-License-Identifier: GPL-2.0-only
# The release build environment (scripts/build-appimage.sh, scripts/build-node.sh): Ubuntu 22.04, so the
# binaries need glibc >= 2.35 (Debian 12+, Raspberry Pi OS bookworm+, Ubuntu 22.04+), with g++-12 (not 22.04's
# default g++ 11: GCC 11 codes the Wi-Fi finder badly, complex accumulators in memory, and the finder thread
# then drops banks on a busy channel). ARCH x86_64 builds natively; arm64 cross-builds with jammy's multiarch
# libraries (packaging/aarch64-linux-gnu.cmake). Built once and cached by docker: a rebuild does not apt-get.
FROM ubuntu:22.04
ARG ARCH=x86_64
RUN set -eu; export DEBIAN_FRONTEND=noninteractive; \
    pkgs="cmake make pkg-config nlohmann-json3-dev binutils-mipsel-linux-gnu xxd file ca-certificates unzip dpkg-dev"; \
    case "$ARCH" in \
      x86_64) pkgs="$pkgs g++-12 libboost-dev libusb-1.0-0-dev libfftw3-dev" ;; \
      arm64) dpkg --add-architecture arm64; \
             sed -i 's/^deb http/deb [arch=amd64] http/' /etc/apt/sources.list; \
             for s in jammy jammy-updates jammy-security; do \
               echo "deb [arch=arm64] http://ports.ubuntu.com/ubuntu-ports $s main universe" >> /etc/apt/sources.list; done; \
             pkgs="$pkgs g++-12-aarch64-linux-gnu qemu-user libboost-dev:arm64 libusb-1.0-0-dev:arm64 libfftw3-dev:arm64" ;; \
      *) echo "ARCH: x86_64 or arm64" >&2; exit 1 ;; \
    esac; \
    apt-get update -qq; apt-get install -y -qq --no-install-recommends $pkgs >/dev/null; rm -rf /var/lib/apt/lists/*
