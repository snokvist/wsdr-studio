// fpvDROID DSP: sums taken in the order they are written.
// The DSP libraries are built with -ffast-math, which lets the compiler add a sum's terms in whatever order suits
// it. Mostly it takes them as written; where it does not, the result's last bits go by how the loop around the
// sum happens to be laid out, and a loop laid out anew for speed gives other bits than it did. (The halfband's
// twelve terms: in their order for I and in another for Q, once four groups of outputs went side by side.)
// KP_SUMS_AS_WRITTEN, first in a block, keeps the order within that block; the products still go into the adds
// (fused multiply-adds on arm64). clang only, which builds the phone's and the web's libraries: g++ has no such
// switch for a block, and takes the sums as it did.
#pragma once

#if defined(__clang__)
#define KP_SUMS_AS_WRITTEN _Pragma("clang fp reassociate(off)")
#else
#define KP_SUMS_AS_WRITTEN
#endif
