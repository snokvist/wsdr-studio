# SPDX-License-Identifier: GPL-2.0-only
# Cross-building for arm64 in packaging/build.Dockerfile (ARCH=arm64): jammy's g++-12 cross compiler and its
# multiarch libraries (/usr/lib/aarch64-linux-gnu); build tools (the MIPS assembler, xxd) are the host's.
set(CMAKE_SYSTEM_NAME Linux)
set(CMAKE_SYSTEM_PROCESSOR aarch64)
set(CMAKE_C_COMPILER aarch64-linux-gnu-gcc-12)
set(CMAKE_CXX_COMPILER aarch64-linux-gnu-g++-12)
set(CMAKE_LIBRARY_ARCHITECTURE aarch64-linux-gnu)
set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
set(ENV{PKG_CONFIG_LIBDIR} /usr/lib/aarch64-linux-gnu/pkgconfig:/usr/share/pkgconfig)
