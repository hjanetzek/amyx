/* logue_adapter.h -- portable host for Korg logue SDK v2 units (NTS-1 mkII platform: osc,
 * modfx, delfx, revfx) as amyx_dsp plugins. Plain C99, no allocation, no I/O: compiled
 * unchanged into the native ESP32-S3 firmware and the Linux host harness.
 *
 * SPDX-License-Identifier: MIT. Compiles against the logue SDK headers (BSD-3-Clause,
 * https://github.com/korginc/logue-sdk), fetched by fetch.sh, not part of this repository.
 *
 * One logue unit instance = one amyx_dsp_plugin_<unit>_<k>: the unit's sources are compiled
 * once, partially linked, and every defined symbol is prefixed per instance (lgu_<unit>_<k>_...,
 * tools/logue_prefix.py) -- the static answer to logue's singleton globals. A generated glue
 * file per instance (tools/logue_gen.py) fills an amyx_logue_unit_t with that instance's
 * entry points and the probed facts (params, SDRAM need, 48 kHz) and defines the descriptor
 * on top of the functions below.
 *
 * Mapping (amyx_dsp.h API v2 <-> logue SDK v2):
 *   unit_runtime_desc_t  samplerate = the host's (44100 or 48000); at 44100, units that refuse
 *                        it run at 48000 ("forced_48k": osc retuned, fx 8.8 % slow),
 *                        frames_per_buffer = n, fx 2 in/2 out, osc 2 in/1 out (interleaved);
 *                        hooks.sdram_alloc -> a bump arena inside our mem (size probed at
 *                        build time), hooks.runtime_context -> an osc context inside our mem.
 *   busses               fx: USB OUT 3/4 in, result added to the DAC; osc: ADC in, mono out x a
 *                        gate envelope added to DAC L/R. Param "route" (last): 0 = default,
 *                        1 = insert on the DAC bus, 2 = ADC in, added to the DAC.
 *   params               int16 raw / 10^frac (decimal mode) or / 2^frac (fixed) <-> float;
 *                        param_str via unit_get_param_str_value() for enum/strings params.
 *   events               note_on/off -> unit_note_on/off + osc context pitch + gate envelope
 *                        (the NTS-1 applies its amp EG outside the unit), unit_gate_on/off if
 *                        the unit has them; all_notes_off -> unit_all_note_off; pitch_bend ->
 *                        osc context pitch; tempo -> unit_set_tempo (UQ16.16).
 *   (re)init             a compiled-in instance's state is restored to its boot image at every
 *                        init after the first (snapshot), so a reload starts as after boot;
 *                        the runtime noise generator is also reseeded at reset() (rt_reset_*)
 *                        -- output is reproducible from init/reset, as the host's.
 *   48 kHz units         on a 44.1 kHz host, run at 48000: an osc is retuned through the context
 *                        pitch (+1.468 semitones), fx run 8.8 % slow (flagged in the
 *                        description). On a 48 kHz host (Phase 4e firmware) they run natively.
 * Mutable global: one pointer to the instance whose unit_init() is running (sdram_alloc has no
 * context argument); set and cleared inside amyx_logue_init(), which the amyx_dsp contract
 * runs on one thread. Whitelisted (esp-lint), like the units' own globals after prefixing. */
#ifndef AMYX_LOGUE_ADAPTER_H
#define AMYX_LOGUE_ADAPTER_H

#include <stddef.h>
#include <stdint.h>

#include "amyx_dsp.h"
#include "runtime.h"     /* logue SDK, platform/nts-1_mkii/common */

#ifdef __cplusplus
extern "C" {
#endif

#define AMYX_LOGUE_MAX_PARAMS 11   /* UNIT_MAX_PARAM_COUNT of the NTS-1 mkII headers */

typedef struct {
    const char *name;                  /* unit id, e.g. "waves" */
    const unit_header_t *header;       /* the prefixed instance's unit_header */
    uint32_t module;                   /* k_unit_module_* */
    uint32_t in_ch, out_ch;
    uint32_t run_sr;                   /* the rate at a 44.1 kHz host: 44100, or 48000 when forced
                                        * (a 48 kHz host always runs units at 48000) */
    uint32_t forced_48k;
    uint32_t sdram_need;               /* bytes, probed */
    uint32_t nparams;                  /* unit params (without "route") */
    float scale[AMYX_LOGUE_MAX_PARAMS];   /* raw = float * scale */
    uint8_t ptype[AMYX_LOGUE_MAX_PARAMS];
    /* entry points (NULL = the unit doesn't define it) */
    int8_t (*init)(const unit_runtime_desc_t *);
    void (*teardown)(void);
    void (*reset)(void);
    void (*resume)(void);
    void (*render)(const float *, float *, uint32_t);
    const char *(*get_param_str_value)(uint8_t, int32_t);
    void (*set_param_value)(uint8_t, int32_t);
    void (*set_tempo)(uint32_t);
    void (*note_on)(uint8_t, uint8_t);
    void (*note_off)(uint8_t);
    void (*gate_on)(uint8_t);
    void (*gate_off)(void);
    void (*all_note_off)(void);
    /* the instance's runtime reset (websim osc_api/fx_api noise generator, see
     * tools/logue_prepare.py); called at init and reset. NULL = none */
    void (*rt_reset_osc)(void);
    void (*rt_reset_fx)(void);
    /* compiled-in instances (logue_prefix.py --ld): the instance's whole mutable state, a
     * same-sized snapshot buffer and a "snapshot taken" flag. amyx_logue_init() snapshots at
     * the first init and restores at every later one. NULL = not available (dlopen path:
     * every load is a fresh copy anyway) */
    uint8_t *state_start, *state_end, *snap;
    uint8_t *bss_start, *bss_end;   /* the zero-initialized state (its own section; may be PSRAM) */
    uint8_t *snap_done;
} amyx_logue_unit_t;

/* static destructors of compiled-in units are never registered (logue_prefix.py) */
int amyx_logue_no_atexit(void (*fn)(void));
int amyx_logue_no_cxa_atexit(void (*fn)(void *), void *arg, void *dso);

amyx_dsp_mem_req_t amyx_logue_mem_req(const amyx_logue_unit_t *u, float sample_rate, uint32_t max_block);
int amyx_logue_init(const amyx_logue_unit_t *u, void *mem, void *fast_mem, float sample_rate, uint32_t max_block);
void amyx_logue_process(void *mem, amyx_dsp_io_t *io);
void amyx_logue_reset(void *mem);
void amyx_logue_set_param(void *mem, uint32_t index, float value);
float amyx_logue_get_param(void *mem, uint32_t index);
void amyx_logue_param_str(void *mem, uint32_t index, float value, char *buf, uint32_t len);
void amyx_logue_note_on(void *mem, uint8_t note, float velocity);
void amyx_logue_note_off(void *mem, uint8_t note);
void amyx_logue_all_notes_off(void *mem);
void amyx_logue_pitch_bend(void *mem, float semitones);
void amyx_logue_tempo(void *mem, float bpm);

#ifdef AMYX_LOGUE_PROBE
/* the SDRAM need of a unit: run unit_init() once with a counting allocator (calloc-backed),
 * then teardown. Host only (compile with -DAMYX_LOGUE_PROBE): the build-time probe
 * (tools/logue_probe.c) and the host's dlopen front end. Returns the unit_init() result,
 * *bytes the requested total. */
int amyx_logue_probe(const amyx_logue_unit_t *u, uint32_t sample_rate, uint32_t *bytes);
#endif

#ifdef __cplusplus
}
#endif
#endif
