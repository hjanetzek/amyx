// dsp_host_priv.h -- shared state of the slot host (rt = audio/worker side,
// ctl = control side). Not part of any API.
#ifndef AMYX_DSP_HOST_PRIV_H
#define AMYX_DSP_HOST_PRIV_H

#include <stdint.h>
#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "amyx_port.h"
#include "amyx_dsp.h"
#include "usb_audio.h"   // AMYX_SAMPLE_RATE

#define DSP_SLOTS        8
#define DSP_MAX_PARAMS   32
#define DSP_MAPS         32
#define DSP_QN           64          // per-slot event queue entries (power of 2)
#define DSP_B            AMYX_BLOCK_FRAMES
#define DSP_SR           ((float)AMYX_SAMPLE_RATE)
#define DSP_CPU_HZ       240000000u
#define DSP_BLOCK_CYCLES ((uint32_t)((uint64_t)DSP_CPU_HZ * DSP_B / AMYX_SAMPLE_RATE))
#define DSP_FADE_BLOCKS  ((256 + DSP_B - 1) / DSP_B)   // ~5.8 ms crossfades
#define DSP_INLINE_PCT   70          // admission: inline slots <= 70 % of a block (core 1)
#define DSP_WORKER_PCT   85          // admission: worker slots <= 85 % (core 0)
#define DSP_OVER_PCT     85          // runtime overrun threshold (inline total)
#define DSP_OVER_N       8           // consecutive overruns/misses -> auto-bypass
#define DSP_HIST_N       200         // 1/8-octave buckets: 2^(i/8) cycles, up to 2^25

enum { SL_EMPTY = 0, SL_LOADING, SL_ACTIVE, SL_RETIRING, SL_RETIRED };
enum { EV_PARAM = 0, EV_MIDI, EV_NOTE_ON, EV_NOTE_OFF, EV_ALL_OFF, EV_BEND, EV_TEMPO, EV_PRESET, EV_RESET };

typedef struct {
    uint8_t kind, len;
    uint8_t b[3];
    uint16_t idx;
    float v;
} dsp_ev_t;

typedef struct {
    const amyx_dsp_plugin_t *pl;
    void *mem, *fast;
    volatile uint8_t state;
    uint8_t core;             // 1 = inline (audio task), 0 = core-0 worker
    uint8_t par;              // inline: parallel
    uint8_t fwd;              // cable-0 notes/bend/clock/raw MIDI -> this slot
    uint8_t fwd_ch;           // forward only this MIDI channel (1..16), 0 = all
    volatile uint8_t bypass;  // requested by control
    volatile uint8_t autob;   // auto-bypassed (overruns / misses)
    float fade;               // executing thread: 0..1 wet gain
    float values[DSP_MAX_PARAMS];   // control-side mirror
    // event queue: producers under ev_mux, consumer = the executing thread
    dsp_ev_t q[DSP_QN];
    volatile uint32_t qh, qt;
    uint32_t qdrop;
    // stats (executing thread writes)
    uint32_t est;             // admitted cycles per block (measured at load)
    volatile uint32_t last, max;
    // profile stats (D H): exact sum/max + a 1/8-octave log histogram of cycles per block
    uint64_t h_sum;
    uint32_t h_n, h_max;
    uint16_t hist[DSP_HIST_N];
    volatile uint8_t h_reset;   // set by control, applied by the executing thread
    volatile uint32_t h_miss;   // worker misses since the last D H R
    uint8_t core_src;           // 0 default, 1 profile, 2 manual (D A core=)
    uint8_t measure;            // loaded with D A measure=1 (profiling: admission ignored the profile)
    uint32_t est_noise;         // the load-time noise measurement (est = max(this, profile max))
    // background preparation (API v4): served by the dsp_bg task (core 0, lowest priority)
    volatile uint32_t bg_busy;  // the bg task is inside background() for this slot
    volatile uint32_t bg_hold;  // control/audio: don't start background() (reset/unload pending)
    volatile uint32_t bg_calls;
    volatile uint64_t bg_cycles;
    volatile uint32_t bg_max;
    uint32_t h_swaps0, h_late0;  // swap_stats() at the last D H R (counts since then)
    float mean;
    volatile uint32_t overs, consec, misses, autocount;
} dsp_slot_t;

typedef struct {
    uint8_t used, src, ch;        // src: DSP_SRC_*, ch 0 = omni
    uint16_t num;                 // CC number / NRPN number (14 bit)
    uint8_t slot, param, curve;
    float lo, hi;
} dsp_map_t;
enum { DSP_SRC_CC = 0, DSP_SRC_NRPN, DSP_SRC_PB, DSP_SRC_CV0, DSP_SRC_CV1, DSP_SRC_N };
enum { DSP_CURVE_LIN = 0, DSP_CURVE_LOG, DSP_CURVE_SQ, DSP_CURVE_N };

extern dsp_slot_t dsp_slot[DSP_SLOTS];
extern dsp_map_t dsp_map[DSP_MAPS];
extern portMUX_TYPE dsp_ev_mux;
extern volatile bool dsp_cap_dac;     // USB IN 1/2 = DAC bus (device compare)
extern volatile bool dsp_force_delay;
extern volatile uint8_t dsp_worker_depth;   // worker deadline in blocks (1 or 2) // keep the one-block worker path engaged (fixed latency)
extern volatile float dsp_bend_range;  // semitones
extern volatile uint32_t dsp_worker_misses, dsp_blocks, dsp_over_blocks;
extern volatile uint32_t dsp_total_last, dsp_total_max;
extern volatile uint32_t dsp_worker_last, dsp_worker_max;

// registry (generated from plugins.list + built-ins)
extern const amyx_dsp_plugin_t *const amyx_dsp_registry[];
extern const uint32_t amyx_dsp_registry_n;
const amyx_dsp_plugin_t *dsp_find_plugin(const char *name);

bool dsp_push_ev(dsp_slot_t *s, const dsp_ev_t *e);   // any task
uint32_t dsp_hist_edge(int bucket);                     // upper edge (cycles) of a bucket
// Profile table (generated from dsp/profiles/esp32s3_<rate>_<block>x<dma>.txt)
typedef struct {
    const char *name;
    uint32_t mean, p99;     // p99: typical use (placement came from it)
    uint32_t sp99;          // stress-phase p99, 0 = not in the profile
    uint32_t max;
    uint8_t core, wdelay, heavy;
    uint8_t spike;          // reconfiguration (model/engine change) spikes above max
    uint32_t spike_cyc;     // their size, cycles (0 = unknown)
} amyx_dsp_profile_t;
// API v5 helpers: output (read-only monitor) params, current values
static inline int dsp_param_is_out(const amyx_dsp_plugin_t *p, uint32_t k) {
    return p->api_version >= 5 && k < p->num_params && (p->params[k].flags & AMYX_DSP_PARAM_OUTPUT);
}
extern const amyx_dsp_profile_t amyx_dsp_profiles[];
extern const uint32_t amyx_dsp_profiles_n;
// the profile cost used for admission: sp99 if present, else p99
static inline uint32_t dsp_prof_adm(const amyx_dsp_profile_t *pr) { return pr->sp99 ? pr->sp99 : pr->p99; }
extern const char *const amyx_dsp_profile_file;   // "" if none
const amyx_dsp_profile_t *dsp_find_profile(const char *name);
extern volatile uint8_t dsp_wdelay_manual;   // 0 = from the loaded worker slots' profiles
float dsp_map_value(const dsp_map_t *m, float x01);
void dsp_rt_init(void);
void dsp_bg_kick(void);                 // any task: run background() of the slots that have it

#endif
