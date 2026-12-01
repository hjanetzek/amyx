// mi_glue.h -- shared helpers of the MI-based amyx_dsp plugins (macro_osc, modal_res).
// SPDX-License-Identifier: MIT
//
// Each plugin instance is its own copy of the MI code, symbol-prefixed (mi.cmake, via
// logue/tools/logue_prefix.py), so stmlib's globals (Random::rng_state_, static members) are
// per instance. The per-instance externals below are bound at that step (--bind):
//   amyx_mi_name                  the instance's plugin name ("macro_osc_0")
//   amyx_mi_state_start/_end      the instance's whole mutable state (one section)
//   amyx_mi_snap                  its snapshot twin (.bss)
// mi_state_restore() at init: the first init takes the snapshot (the state after boot), later
// inits restore it -- a (re)loaded instance always starts exactly as after boot.
#pragma once

#include <stddef.h>
#include <stdint.h>
#include <string.h>

extern "C" {
extern const char amyx_mi_name[];
#ifdef AMYX_MI_PREFIXED
extern uint8_t amyx_mi_state_start[], amyx_mi_state_end[], amyx_mi_snap[];
#endif
}

namespace amyx_mi {

#ifdef AMYX_MI_PREFIXED   // mi.cmake: per-instance prefixed objects with a state snapshot
static inline void state_restore()
{
    const uint32_t kMagic = 0x534e4150u;   // in the snapshot's first word (the state's sentinel)
    size_t len = (size_t)(amyx_mi_state_end - amyx_mi_state_start);
    uint32_t flag;
    memcpy(&flag, amyx_mi_snap, 4);
    if (flag != kMagic) {
        memcpy(amyx_mi_snap, amyx_mi_state_start, len);
        memcpy(amyx_mi_snap, &kMagic, 4);
    } else {
        memcpy(amyx_mi_state_start, amyx_mi_snap, len);
        memset(amyx_mi_state_start, 0, 4);
    }
}
#else
// unprefixed builds (a host compiling the MI code once, without logue_prefix.py/objcopy): nothing
// to restore. modal_res keeps all its state in mem (its RNG streams included) and needs nothing;
// macro_osc's noise sources draw from stmlib's global Random, which then just continues across
// instances and reloads (not reproducible per load, otherwise the same).
static inline void state_restore() {}
#endif

// MI code is written for 48 kHz. At 44.1 kHz it runs 8.8 % slow (time constants, filters) and
// is retuned by this many semitones (12 * log2(48000 / 44100); a constant, not log2f: libm may
// differ in the last bit between glibc and newlib, which would break host/board parity).
static inline float retune_semitones(float sr)
{
    return sr > 47999.0f && sr < 48001.0f ? 0.0f : 1.4677993f;
}

static inline float clampf(float x, float lo, float hi) { return x < lo ? lo : x > hi ? hi : x; }

} // namespace amyx_mi
