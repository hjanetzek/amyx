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
float dsp_map_value(const dsp_map_t *m, float x01);
void dsp_rt_init(void);

#endif
