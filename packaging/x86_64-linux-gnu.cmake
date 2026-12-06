# SPDX-License-Identifier: GPL-2.0-only
# Building for x86_64 in packaging/build.Dockerfile (ARCH=x86_64): jammy's g++-12, not its default g++ 11
# (the Dockerfile says why).
set(CMAKE_C_COMPILER gcc-12)
set(CMAKE_CXX_COMPILER g++-12)
