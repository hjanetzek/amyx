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
#include "dsp_host_svc.h"   // API v10 host services

#define DSP_SLOTS        8
#define DSP_MAX_PARAMS   128         // values[] mirror per slot (D P pages: D P <plugin> <from>)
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
#define DSP_SILENT_MIN_PCT 10        // admission floor of a note-driven plugin silent in measure()
#define DSP_HIST_N       200         // 1/8-octave buckets: 2^(i/8) cycles, up to 2^25

// Voice-parallel split (4i, API v6): inline slots of plugins with max_parts render their
// parts on both cores in the same block (dsp_host_rt.c); s->v6 = the plugin when it splits.
#define DSP_MAX_PARTS    8           // the board: <= AMYX_DSP_MAX_PARTS (16); more parts: serial
#define DSP_MAX_PART_CH  AMYX_DSP_MAX_PART_CHANNELS
#define DSP_SPLIT_DL_PCT 90          // barrier deadline: % of the block from the block start
#define DSP_SPLIT_CORE0_PCT 90       // admission: core 0 (worker slots + split shares) <= 90 %
#define DSP_SPLIT_SYNC_CYC 4000      // admission: wake/barrier allowance on core 1 (measured ~2k, max ~5k)

typedef struct {
    volatile uint32_t word;                 // (seq << 8) | next part to claim; seq = 24 bits
    volatile uint32_t arm;                  // seq being prepared (core 0 waits for word to match)
    uint8_t np;                             // num_parts() this block
    volatile uint8_t c0_ok;                 // core 0 may claim (not for a single part: core 1 renders it)
    volatile uint8_t pending[DSP_MAX_PARTS];   // claimed or to be claimed, not finished
    volatile uint32_t done[DSP_MAX_PARTS];  // the seq each part finished for
    volatile uint32_t cyc[DSP_MAX_PARTS];   // render cycles
    volatile uint8_t by0[DSP_MAX_PARTS];    // rendered by core 0
    volatile int64_t t_post;                // us, for the wake latency
    volatile uint32_t wake_us, wake_seq;
    amyx_dsp_io_t io;                       // in/cv_in/frame of the block (out unused)
} sp_ctx_t;

typedef struct dsp_split {
    sp_ctx_t ctx;
    float *mem;              // scratch (internal SRAM): max_parts x part_channels x (B + extra)
    float *ch[DSP_MAX_PARTS][DSP_MAX_PART_CH];
    float *const *scr[DSP_MAX_PARTS];   // scr[p] = ch[p]
    uint8_t posted;          // audio task: this block's parts are posted
    uint32_t np_cyc;         // num_parts() cycles this block
    volatile uint8_t off;    // serial (all parts on core 1): leaky bucket tripped
    uint8_t consec;
    volatile uint8_t reset;  // D Y R: the audio task clears the split stats
    // split stats (audio task writes): per block sums / maxima, cycles (wake: us)
    uint32_t n, serial;
    uint64_t crit, c1, c0, wait, mix, wake;
    uint32_t crit_max, c1_max, c0_max, wait_max, mix_max, wake_max, wake_n;
    uint32_t parts_c0, parts_c1, late, offs;
    uint32_t hard, hard_max;   // block starts that waited for a late part (ordering rule)
    uint8_t serial_only;       // admitted serial (core 0 couldn't take its share): never splits
    uint8_t half;              // ceil(parts / 2): core 1's share (steals = parts beyond it)
    uint32_t steals;           // parts core 1 rendered beyond its share (D W, since W R)
    // D H (since D H R, applied with the slot's h_reset): histograms (PSRAM) + exact sums/maxima
    uint16_t *hist;            // 4 x DSP_HIST_N: c0 per block, each part, mix (+num_parts), wait
    uint64_t h_c0_sum;
    uint32_t h_n, h_c0_max, h_part_max, h_mix_max, h_wait_max, h_late, h_steals, h_offs;
} dsp_split_t;
enum { DSP_SH_C0 = 0, DSP_SH_PART, DSP_SH_MIX, DSP_SH_WAIT };

enum { SL_EMPTY = 0, SL_LOADING, SL_ACTIVE, SL_RETIRING, SL_RETIRED };
enum { EV_PARAM = 0, EV_MIDI, EV_NOTE_ON, EV_NOTE_OFF, EV_ALL_OFF, EV_BEND, EV_TEMPO, EV_PRESET, EV_RESET,
       EV_NOTE_ON_EX, EV_NOTE_OFF_EX, EV_NOTE_EXPR };   // API v9: b[0] key, b[1] channel, id; EXPR: idx kind

typedef struct {
    uint8_t kind, len;
    uint8_t b[3];
    uint16_t idx;
    float v;
    int32_t id;               // API v9 note id
} dsp_ev_t;

typedef struct {
    const amyx_dsp_plugin_t *pl;
    void *mem, *fast;
    volatile uint8_t state;
    uint8_t core;             // 1 = inline (audio task), 0 = core-0 worker
    uint8_t par;              // inline: parallel
    uint8_t fwd;              // cable-0 notes/bend/clock/raw MIDI -> this slot
    uint8_t fwd_ch;           // forward only this MIDI channel (1..16), 0 = all
    // API v9 plugins (note_on_ex): forwarded MIDI goes through the MPE translator (dsp/mpe), run
    // by the MIDI task; allocated (PSRAM) at the first such load and kept. mpe_want: 1 = MPE zones
    // (D A/D F mpe=1; the channel filter is then off), 0 = plain MIDI; mpe_reinit: control asks
    // the MIDI task to re-initialize it
    struct amyx_mpe_s *mpe;
    uint8_t mpe_want;
    uint8_t mpe_bend;         // the MPE member bend range (D F ... mpe_bend=, default 48)
    volatile uint8_t mpe_reinit;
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
    uint8_t core_src;           // 0 default, 1 profile, 2 manual (D A core=), 3 fallback (inline full: worker)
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
    uint32_t over_cyc;           // audio task: cycles in inline overrun blocks since the bucket was empty
    // voice-parallel split (4i): v6 = the plugin's split table, sp = its state (allocated
    // in internal RAM at load; NULL = the slot runs the serial process())
    // frame counters (compare protocol): frames process() (or the split path) rendered since
    // load / since the last reset() (executing thread writes)
    uint64_t frames_load, frames_reset;
    int64_t reset_frame;        // io->frame (bus frame) of the block where the last reset was applied
    int64_t s0_slot_frame;      // io->frame of the block in which stream0_y was taken
    int64_t marker_y;           // frames_reset when the first USB OUT 1 sample == 0.5 (compare's marker) was the input
    volatile uint8_t ym_pending;
    int64_t reset_at;           // frames_load when the last reset() was applied (exact compare X; -1 none)
    // meters (D G meters=1): in L/R, out L/R peaks (linear), held ~0.5 s then falling ~20 dB/s;
    // written by the executing thread, read by control
    float mtr[4];
    uint32_t silent_skips;      // API v7 is_silent: blocks whose process() was skipped
    uint32_t silent_no[4];      // why not: events, cv_in, an input bus, the plugin
    uint8_t silent_this;        // split slots: the block-start check said silent (run_slot skips)
    uint16_t mtr_hold[4];
    int64_t stream0_y;          // frames_reset when USB OUT stream frame 0 was (or would have been) the
                                // slot's input (exact compare Y; -1 = unknown / no stream since load)
    volatile uint8_t y_pending; // the audio task armed it at the stream's first data block
    const amyx_dsp_plugin_t *v6;   // == pl when the slot splits
    uint32_t est0;              // split slots: core 0's admitted share (cycles per block)
    struct dsp_split *sp;
    dsp_hsvc_t svc;             // API v10 host services of the instance (init_ex plugins)
} dsp_slot_t;

typedef struct {
    uint8_t used, src, ch;        // src: DSP_SRC_*, ch 0 = omni
    uint16_t num;                 // CC number / NRPN number (14 bit)
    uint8_t slot, curve;
    uint16_t param;
    float lo, hi;
} dsp_map_t;
enum { DSP_SRC_CC = 0, DSP_SRC_NRPN, DSP_SRC_PB, DSP_SRC_CV0, DSP_SRC_CV1, DSP_SRC_N };
enum { DSP_CURVE_LIN = 0, DSP_CURVE_LOG, DSP_CURVE_SQ, DSP_CURVE_N };

extern dsp_slot_t dsp_slot[DSP_SLOTS];
extern dsp_map_t dsp_map[DSP_MAPS];
extern portMUX_TYPE dsp_ev_mux;
extern volatile bool dsp_cap_dac;     // USB IN 1/2 = DAC bus (device compare)
extern volatile bool dsp_force_delay;
// Frame counters sampled in one audio block (D S): control requests, the audio task copies
typedef struct {
    uint64_t load[DSP_SLOTS], reset[DSP_SLOTS];
    uint64_t usb_out_frames;   // USB OUT frames consumed since the playback stream (alt) started
    uint64_t block_frames;     // frame counter of the sampled block
    // USB OUT continuity since the stream started: pads (silence in the bus: underruns, blocks
    // without data) and skips (stream frames that never reached the bus), events / frames / the
    // stream index of the first one
    uint32_t pads, pad_frames, pad_first, skips, skip_frames, skip_first;
} dsp_frames_snap_t;
bool dsp_frames_snapshot(dsp_frames_snap_t *out);   // false: no audio block within 20 ms (live values)
extern volatile uint32_t dsp_meter_poll;   // dsp_blocks at the last D G meters=1 (meters run while recent)
extern volatile bool dsp_split_on;
extern volatile bool dsp_bg_sync;
extern volatile bool dsp_silent_nobus;
extern volatile bool dsp_silent_off;
extern volatile bool dsp_wdrop;     // D O bgsync=1 (debug): the executing thread runs background() before each block    // D O split=on|off (off: v6 parts all on core 1)
const amyx_dsp_plugin_t *dsp_v6_of(const amyx_dsp_plugin_t *p);   // p if it has a usable v6 split, else NULL
bool dsp_split_idle(int slot);
bool dsp_split_task(void);
bool dsp_run_on_worker(void (*fn)(void *), void *arg, int timeout_ms);   // debug (D T ctx=worker)        // create the core-0 part task (first v6 load)    // no part of the slot pending/rendering
extern volatile uint8_t dsp_worker_depth;   // worker deadline in blocks (1 or 2) // keep the one-block worker path engaged (fixed latency)
extern volatile float dsp_bend_range;  // semitones
extern volatile uint32_t dsp_worker_misses, dsp_blocks, dsp_over_blocks;
extern volatile uint32_t dsp_worker_drops, dsp_worker_skips;   // stale jobs dropped / posts skipped (slot busy)
extern volatile uint64_t dsp_worker_drop_frame, dsp_worker_skip_frame;   // bus frame of the last one
extern volatile uint32_t dsp_total_last, dsp_total_max;
extern volatile uint32_t dsp_worker_last, dsp_worker_max;

// registry (generated from plugins.list + built-ins)
extern const amyx_dsp_plugin_t *const amyx_dsp_registry[];
extern const uint32_t amyx_dsp_registry_n;
const amyx_dsp_plugin_t *dsp_find_plugin(const char *name);

bool dsp_push_ev(dsp_slot_t *s, const dsp_ev_t *e);   // any task
uint32_t dsp_hist_edge(int bucket);                     // upper edge (cycles) of a bucket
uint32_t dsp_hist_p99(const uint16_t *hist, uint32_t max);   // 99th percentile edge (<= max)
// Profile table (generated from dsp/profiles/esp32s3_<rate>_<block>x<dma>.txt)
typedef struct {
    const char *name;
    uint32_t mean, p99;     // p99: typical use (placement came from it)
    uint32_t sp99;          // stress-phase p99, 0 = not in the profile
    uint32_t max;
    uint8_t core, wdelay, heavy;
    uint8_t spike;          // reconfiguration (model/engine change) spikes above max
    uint32_t spike_cyc;     // their size, cycles (0 = unknown)
    // voice-parallel split (4i): per-part and mix (num_parts + process_mix) costs, cycles
    uint8_t split, parts;   // split: the line has split costs; parts: the profiled num_parts bound
    uint32_t part, part_sp99, mix, mix_sp99;
    uint32_t c0_sp99;       // measured core-0 part share (profiled inline with split); 0 = not recorded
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
