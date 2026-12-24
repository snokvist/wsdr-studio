// fpvDROID HDZero: what the work on the samples counts in, the resampler (resample.h) and the front end's symbols
// (symbol.h), between which the samples are 16-bit floats either way; and the picture's (block_pixels.h).
#pragma once
#include <atomic>

#include "../half.h"

namespace hdz {

// Float: 32-bit floats. Every machine has it; the PC and the browser run it.
// Half: 16-bit floats (IEEE half precision: 11 bits and an exponent), eight to a register, on an arm64 core that has
// the arithmetic (ARMv8.2's FP16: the Cortex-A55 and A75 and Arm's cores since; found at run time). What it gives is
// Float's within the rounding, 60 dB and more under the signal at any level: a float's error goes with the number.
// Elsewhere than arm64 it is Float with every step rounded to 16 bits and held to their range, slowly, for the tests
// and the tools (eight.h).
enum class Arithmetic { Float, Half };

inline bool has_half() {  // whether this machine can run Half (an arm64 core: by its own instructions)
#if defined(__aarch64__)
  return kp::half::cpu_has_fp16();
#else
  return true;
#endif
}

// What a FrontEnd is made with, a Resampler unless it is told, and what decode_rows counts in: Half on an arm64 core that
// has it and Float elsewhere, until set_default_arithmetic (the tools and the tests: either on any machine; a core
// without FP16 stays with Float).
inline std::atomic<bool> g_half{
#if defined(__aarch64__)
    has_half()
#else
    false
#endif
};
inline Arithmetic default_arithmetic() { return g_half.load(std::memory_order_relaxed) ? Arithmetic::Half : Arithmetic::Float; }
inline void set_default_arithmetic(Arithmetic a) { g_half.store(a == Arithmetic::Half && has_half(), std::memory_order_relaxed); }

}  // namespace hdz
