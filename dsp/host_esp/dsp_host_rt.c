// dsp_host_rt.c -- the real-time half of the DSP slot host: the per-block bus
// conversion, the inline slot chain (audio task, core 1) and the core-0
// worker. Placed in IRAM by the native firmware's linker.lf (amyx_dsp_rt).
// See amyx_dsp_host.h for the topology.
#include <math.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/idf_additions.h"
#include "esp_heap_caps.h"
#include "esp_cpu.h"
#include "esp_timer.h"
#include "esp_task.h"
#include "usb_audio.h"
#include "cv_midi.h"
#include "dsp_host_priv.h"
#include "amyx_dsp_host.h"

extern float cv_input_hook(uint16_t channel);

dsp_slot_t dsp_slot[DSP_SLOTS];
portMUX_TYPE dsp_ev_mux = portMUX_INITIALIZER_UNLOCKED;
volatile bool dsp_cap_dac;
volatile bool dsp_force_delay;
volatile float dsp_bend_range = 2.0f;
volatile uint32_t dsp_worker_misses, dsp_blocks, dsp_over_blocks;
volatile uint32_t dsp_worker_drops, dsp_worker_skips;
volatile uint64_t dsp_worker_drop_frame, dsp_worker_skip_frame;
volatile uint32_t dsp_total_last, dsp_total_max;
volatile uint32_t dsp_worker_last, dsp_worker_max;
volatile bool dsp_split_on = true;
volatile uint32_t dsp_meter_poll = 0xFFFFFFFFu - 100000u;   // "long ago": meters idle until polled
#define MTR_HOLD_BLOCKS ((uint16_t)(AMYX_SAMPLE_RATE / DSP_B / 2))   // ~0.5 s
#define MTR_IDLE_BLOCKS ((uint32_t)(AMYX_SAMPLE_RATE / DSP_B * 3))   // no poll for ~3 s: skip the work
static float mtr_decay = 1.0f;   // per block, ~20 dB/s (set in dsp_rt_init)

static inline float blk_peak(const float *x) {
    float m = 0.0f;
    for (uint32_t i = 0; i < DSP_B; i++) {
        float a = fabsf(x[i]);
        if (a > m) m = a;
    }
    return m;
}
static inline void mtr_update(dsp_slot_t *s, int k, float pk) {
    if (pk >= s->mtr[k]) {
        s->mtr[k] = pk;
        s->mtr_hold[k] = MTR_HOLD_BLOCKS;
    } else if (s->mtr_hold[k]) {
        s->mtr_hold[k]--;
    } else {
        s->mtr[k] *= mtr_decay;
    }
}
// the slot's input pair: for the send-style categories (mod/del/rev fx) the first declared input
// bus pair (fx send USB 3/4, USB 1/2, ADC L/R); else -- inserts (masterfx, util), sources (osc,
// synth) or nothing declared -- the DAC bus before the slot (the pre-fill)
static inline void mtr_in(const dsp_slot_t *s, const amyx_dsp_io_t *io, const float **l, const float **r) {
    uint32_t m = s->pl->api_version >= 5 ? s->pl->bus_in : 0;
    uint32_t cat = s->pl->category;
    bool send = cat == AMYX_DSP_CAT_MODFX || cat == AMYX_DSP_CAT_DELFX || cat == AMYX_DSP_CAT_REVFX;
    if (send && m && !(m & AMYX_DSP_BUS_NONE)) {
        if (m & (AMYX_DSP_BUS(AMYX_DSP_IN_USB_3) | AMYX_DSP_BUS(AMYX_DSP_IN_USB_4))) {
            *l = io->in[AMYX_DSP_IN_USB_3]; *r = io->in[AMYX_DSP_IN_USB_4]; return;
        }
        if (m & (AMYX_DSP_BUS(AMYX_DSP_IN_USB_1) | AMYX_DSP_BUS(AMYX_DSP_IN_USB_2))) {
            *l = io->in[AMYX_DSP_IN_USB_1]; *r = io->in[AMYX_DSP_IN_USB_2]; return;
        }
        if (m & (AMYX_DSP_BUS(AMYX_DSP_IN_ADC_L) | AMYX_DSP_BUS(AMYX_DSP_IN_ADC_R))) {
            *l = io->in[AMYX_DSP_IN_ADC_L]; *r = io->in[AMYX_DSP_IN_ADC_R]; return;
        }
    }
    *l = io->out[AMYX_DSP_OUT_DAC_L];
    *r = io->out[AMYX_DSP_OUT_DAC_R];
}
volatile bool dsp_bg_sync;
volatile bool dsp_silent_nobus;
volatile bool dsp_silent_off;     // D O silent=0 (debug): never skip   // D O silentbus=0 (debug): ignore the input-bus check (ADC noise) to test is_silent
volatile bool dsp_wdrop = true;   // D O wdrop=0 (debug): render stale worker jobs too (state continuity)

// Busses of the current block (audio task)
static float bin[AMYX_DSP_NUM_IN][DSP_B];
static float bout[AMYX_DSP_NUM_OUT][DSP_B];
static float bpre[AMYX_DSP_NUM_OUT][DSP_B];   // before the inline chain (par slots)
static float bpar[AMYX_DSP_NUM_OUT][DSP_B];   // par slot scratch
static float bslot[AMYX_DSP_NUM_OUT][DSP_B];  // before one slot (crossfade)
static float bacc[AMYX_DSP_NUM_OUT][DSP_B];   // sum of par changes
static float bfin[AMYX_DSP_NUM_OUT][DSP_B];   // final busses in the worker path
static bool delayed_mode;                     // output one block behind (worker slots present)
static int32_t dac_block[DSP_B * 2];
static uint32_t in_block[DSP_B];
static uint64_t frame_ctr;
static uint64_t usb_out_frames;   // USB OUT frames consumed since the playback stream started
static uint8_t usb_alt_last;
static volatile uint32_t snap_req, snap_ack;
// USB OUT stream position (exact compare Y): the bus frame / stream index of the first data block
static bool s0_known;
static uint64_t s0_frame;
uint32_t s0_idx;
int32_t usb_out_marker = -1;
static uint64_t ym_frame;   // bus frame of the block holding the marker
static uint32_t ym_off;     // its offset in that block   // debug: stream index of the first USB OUT 1 sample == 0.5 (compare's marker)
static uint32_t last_idx, last_got;
static uint32_t st_pads, st_pad_frames, st_pad_first, st_skips, st_skip_frames, st_skip_first;
static dsp_frames_snap_t snap;
static float cv_last_out[2] = { NAN, NAN };
static float cv_map_last[DSP_MAPS];

// Worker jobs (core 0), dsp_worker_depth blocks behind (1, or 2 = the worker
// may take up to two blocks per job: pipelined, +2 blocks latency).
#define DSP_JOBS 2
typedef struct {
    float in[AMYX_DSP_NUM_IN][DSP_B];
    float out[AMYX_DSP_NUM_OUT][DSP_B];
    float cvin[2], cvout[2];
    uint64_t frame;
    volatile uint32_t seq;     // block number it was posted in
    volatile int state;        // 0 idle, 1 posted, 2 done
} dsp_job_t;
static dsp_job_t jobs[DSP_JOBS];
static float bhist[DSP_JOBS][AMYX_DSP_NUM_OUT][DSP_B];   // chain output of the last blocks (delayed dry)
static float wslot[AMYX_DSP_NUM_OUT][DSP_B];
static volatile uint32_t blk;         // host block counter (read by the worker)
static uint32_t worker_posts;         // posts since the worker path engaged
static uint32_t worker_consec_miss;
static uint32_t inline_over_bucket;   // inline overruns: +2 per overrun block, -1 per good block
static TaskHandle_t worker_task;
volatile uint8_t dsp_worker_depth = 1;

// 1/8-octave bucket: 8 * log2(c), from the top bits (no FPU, no log)
static inline int dsp_hist_bucket(uint32_t c) {
    if (c < 2) return 0;
    int e = 31 - __builtin_clz(c);                       // floor(log2 c)
    uint32_t m = e >= 3 ? (c >> (e - 3)) & 7 : (c << (3 - e)) & 7;   // next 3 bits
    int b = e * 8 + (int)m;
    return b < DSP_HIST_N ? b : DSP_HIST_N - 1;
}

uint32_t dsp_hist_edge(int b) {   // upper edge: 2^e * (1 + (m+1)/8)
    int e = b / 8, m = b % 8;
    uint64_t v = ((uint64_t)(8 + m + 1) << e) >> 3;
    return v > 0xFFFFFFFFu ? 0xFFFFFFFFu : (uint32_t)v;
}

uint32_t dsp_hist_p99(const uint16_t *hist, uint32_t max) {   // where the cumulative count reaches 99 %
    uint32_t tot = 0, acc = 0, p99 = 0;
    for (int k = 0; k < DSP_HIST_N; k++) tot += hist[k];
    if (!tot) return 0;
    for (int k = 0; k < DSP_HIST_N; k++) {
        acc += hist[k];
        if (acc * 100ull >= tot * 99ull) { p99 = dsp_hist_edge(k); break; }
    }
    return p99 > max ? max : p99;
}

bool dsp_push_ev(dsp_slot_t *s, const dsp_ev_t *e) {
    bool ok;
    portENTER_CRITICAL_SAFE(&dsp_ev_mux);
    ok = s->qh - s->qt < DSP_QN;
    if (ok) {
        s->q[s->qh & (DSP_QN - 1)] = *e;
        __atomic_store_n(&s->qh, s->qh + 1, __ATOMIC_RELEASE);
    } else {
        s->qdrop++;
    }
    portEXIT_CRITICAL_SAFE(&dsp_ev_mux);
    return ok;
}

static TaskHandle_t bg_task;

void dsp_bg_kick(void) {
    if (bg_task) xTaskNotifyGive(bg_task);
}

// Executing thread: apply queued control events between blocks. A reset waits
// (stays queued) while the background task is inside this slot's background().
static void drain(dsp_slot_t *s, uint64_t drain_frame) {   // drain_frame: io->frame of the block being prepared
    const amyx_dsp_plugin_t *p = s->pl;
    uint32_t h = __atomic_load_n(&s->qh, __ATOMIC_ACQUIRE);
    bool applied = false;
    while (s->qt != h) {
        dsp_ev_t e = s->q[s->qt & (DSP_QN - 1)];
        if (e.kind == EV_RESET && p->background) {
            __atomic_store_n(&s->bg_hold, 1, __ATOMIC_SEQ_CST);
            if (__atomic_load_n(&s->bg_busy, __ATOMIC_SEQ_CST)) {
                break;   // retry next block
            }
        }
        __atomic_store_n(&s->qt, s->qt + 1, __ATOMIC_RELEASE);
        applied = true;
        switch (e.kind) {
            case EV_PARAM: if (p->set_param) p->set_param(s->mem, e.idx, e.v); break;
            case EV_MIDI: if (p->midi) p->midi(s->mem, e.b, e.len); break;
            case EV_NOTE_ON: if (p->note_on) p->note_on(s->mem, e.b[0], e.v); break;
            case EV_NOTE_OFF: if (p->note_off) p->note_off(s->mem, e.b[0]); break;
            case EV_ALL_OFF: if (p->all_notes_off) p->all_notes_off(s->mem); break;
            case EV_BEND: if (p->pitch_bend) p->pitch_bend(s->mem, e.v); break;
            case EV_NOTE_ON_EX:
            case EV_NOTE_OFF_EX: {   // API v9
                amyx_dsp_note_t nt = { e.id, e.b[0], e.b[1], e.v };
                if (e.kind == EV_NOTE_ON_EX) { if (p->note_on_ex) p->note_on_ex(s->mem, &nt); }
                else if (p->note_off_ex) p->note_off_ex(s->mem, &nt);
                break;
            }
            case EV_NOTE_EXPR: if (p->note_expr) p->note_expr(s->mem, e.id, e.idx, e.v); break;
            case EV_TEMPO: if (p->tempo) p->tempo(s->mem, e.v); break;
            case EV_PRESET: if (p->load_preset) p->load_preset(s->mem, e.idx); break;
            case EV_RESET:
                if (p->reset) p->reset(s->mem);
                s->reset_at = (int64_t)s->frames_load;   // written by the executing thread: race-free X
                s->reset_frame = (int64_t)drain_frame;
                s->frames_reset = 0;
                __atomic_store_n(&s->bg_hold, 0, __ATOMIC_SEQ_CST);
                break;
            default: break;
        }
    }
    if (applied && p->background) {
        dsp_bg_kick();   // "called after any control call"
    }
}

// Background task (API v4): core 0, lowest priority -- it only gets what the
// worker, the MIDI/CV tasks and the console leave. Serves every active slot
// with a background(); keeps calling while any returns nonzero.
static void bg_fn(void *arg) {
    (void)arg;
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        bool more = true;
        while (more) {
            more = false;
            for (int i = 0; i < DSP_SLOTS; i++) {
                dsp_slot_t *s = &dsp_slot[i];
                const amyx_dsp_plugin_t *p = s->pl;
                if (s->state != SL_ACTIVE || !p || !p->background || dsp_bg_sync) continue;
                __atomic_store_n(&s->bg_busy, 1, __ATOMIC_SEQ_CST);
                if (__atomic_load_n(&s->bg_hold, __ATOMIC_SEQ_CST) || s->state != SL_ACTIVE) {
                    __atomic_store_n(&s->bg_busy, 0, __ATOMIC_SEQ_CST);
                    continue;
                }
                uint32_t c0 = esp_cpu_get_cycle_count();
                int r = p->background(s->mem);
                uint32_t dc = esp_cpu_get_cycle_count() - c0;
                __atomic_store_n(&s->bg_busy, 0, __ATOMIC_SEQ_CST);
                s->bg_calls++;
                s->bg_cycles += dc;
                if (dc > s->bg_max) s->bg_max = dc;
                if (r) more = true;
            }
            if (more) taskYIELD();
        }
    }
}

//--------------------------------------------------------------------+
// Voice-parallel split (4i). Per block of an inline v6 slot, at the block start
// (sp_post): wait for any late part of the previous block (ordering rule; a hard
// miss), drain the slot's events, arm and wake the dsp_part task (core 0, MAX-1)
// FIRST, then num_parts() -- hidden in the wake latency -- and publish the block's
// part count. Both cores claim parts one at a time from a shared word; the audio
// task, reaching the slot in the chain (sp_finish), takes what core 0 hasn't
// (stealing), waits at a barrier with a deadline and runs process_mix with
// done[] (a late part = silence, still pending; the next block waits for it).
// Sync state lives in internal DRAM (s32c1i is not valid on PSRAM).
//--------------------------------------------------------------------+

static TaskHandle_t part_task;
static uint32_t block_cc;                   // cycle count at the block start (audio task)

static int sp_claim(sp_ctx_t *c, uint32_t seq) {
    uint32_t w = __atomic_load_n(&c->word, __ATOMIC_ACQUIRE);
    for (;;) {
        if ((w >> 8) != seq || (w & 0xFF) >= c->np) return -1;
        if (__atomic_compare_exchange_n(&c->word, &w, w + 1, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE))
            return (int)(w & 0xFF);
    }
}

static void sp_render(dsp_slot_t *s, sp_ctx_t *c, int p, uint32_t seq, int core0) {
    uint32_t c0 = esp_cpu_get_cycle_count();
    s->v6->process_part(s->mem, &c->io, (uint32_t)p, s->sp->scr[p]);
    c->cyc[p] = esp_cpu_get_cycle_count() - c0;
    c->by0[p] = (uint8_t)core0;
    __atomic_store_n(&c->done[p], seq, __ATOMIC_RELEASE);
    __atomic_store_n(&c->pending[p], 0, __ATOMIC_RELEASE);
}

static inline bool sp_split_active(const dsp_slot_t *s) {
    return dsp_split_on && !s->sp->off && !s->sp->serial_only && part_task;
}

static void sp_hist_add(dsp_split_t *sp, int h, uint32_t c) {
    uint16_t *hh = sp->hist + h * DSP_HIST_N;
    int b = dsp_hist_bucket(c);
    if (hh[b] < 0xFFFF) hh[b]++;
    else {
        for (int k = 0; k < DSP_HIST_N; k++) hh[k] >>= 1;
        hh[b]++;
    }
}

static void sp_stats_reset(dsp_slot_t *s) {
    s->sp->reset = 0;
    s->sp->n = s->sp->serial = 0;
    s->sp->crit = s->sp->c1 = s->sp->c0 = s->sp->wait = s->sp->mix = s->sp->wake = 0;
    s->sp->crit_max = s->sp->c1_max = s->sp->c0_max = s->sp->wait_max = s->sp->mix_max = s->sp->wake_max = 0;
    s->sp->wake_n = s->sp->parts_c0 = s->sp->parts_c1 = s->sp->late = s->sp->offs = s->sp->hard = 0;
    s->sp->hard_max = 0;
}

// The ordering rule: nothing (events, num_parts, next parts, reset, process) touches
// the plugin while a part of an earlier block is still running. Returns the cycles waited.
static uint32_t sp_wait_pending(dsp_slot_t *s) {
    sp_ctx_t *c = &s->sp->ctx;
    uint32_t t0 = esp_cpu_get_cycle_count();
    bool waited = false;
    for (int p = 0; p < DSP_MAX_PARTS; p++)
        while (__atomic_load_n(&c->pending[p], __ATOMIC_ACQUIRE)) waited = true;
    uint32_t w = esp_cpu_get_cycle_count() - t0;
    if (waited) {
        s->sp->hard++;
        if (w > s->sp->hard_max) s->sp->hard_max = w;
    }
    return w;
}

// API v7 is_silent: process() may be skipped for this block when the plugin says so (asked on the
// executing thread right before the block), nothing was drained or is pending, and every input bus
// it reads plus cv_in is exactly zero. The plugin guarantees out[] and its state stay unchanged.
static bool silent_ok(dsp_slot_t *s, const amyx_dsp_io_t *io, uint32_t qt_before) {
    const amyx_dsp_plugin_t *p = s->pl;
    if (p->api_version < 7 || !p->is_silent || dsp_silent_off) return false;
    if (s->qt != qt_before || __atomic_load_n(&s->qh, __ATOMIC_ACQUIRE) != s->qt) { s->silent_no[0]++; return false; }
    bool reads_cv = !(p->flags & AMYX_DSP_FLAG_NO_CV_IN);   // "never reads io->cv_in"
    uint32_t m, cvm = AMYX_DSP_BUS_CV_IN(0) | AMYX_DSP_BUS_CV_IN(1);
    if (p->api_version >= 7 && p->bus_in_now) {
        m = p->bus_in_now(s->mem);   // the busses read with the current settings (0: none)
        cvm = m;                     // and the CV inputs (AMYX_DSP_BUS_CV_IN)
    } else {
        m = p->bus_in;               // 0 = undeclared: all busses; AMYX_DSP_BUS_NONE: none
        if (!m) m = 0x7FFFFFFFu;
    }
    if (reads_cv && (((cvm & AMYX_DSP_BUS_CV_IN(0)) && io->cv_in[0] != 0.0f) ||
                     ((cvm & AMYX_DSP_BUS_CV_IN(1)) && io->cv_in[1] != 0.0f))) {
        s->silent_no[1]++;
        return false;
    }
    for (int b = 0; b < AMYX_DSP_NUM_IN; b++) {
        if (dsp_silent_nobus && b <= AMYX_DSP_IN_ADC_R) continue;   // debug: ADC noise ignored
        if (m & AMYX_DSP_BUS(b))
            for (uint32_t i = 0; i < DSP_B; i++)
                if (io->in[b][i] != 0.0f) { s->silent_no[2]++; return false; }
    }
    if (!p->is_silent(s->mem, DSP_B)) { s->silent_no[3]++; return false; }
    return true;
}

// D O bgsync=1 (debug): the executing thread runs background() to completion before the block, as
// the host emulation does (the dsp_bg task skips the slot then). No bg_hold juggling: in bgsync mode
// the dsp_bg task never enters the slot, so nothing can be busy.
static void bg_sync_run(dsp_slot_t *s) {
    if (!dsp_bg_sync || !s->pl->background || __atomic_load_n(&s->bg_busy, __ATOMIC_SEQ_CST)) return;
    for (int g = 0; g < 100000 && s->pl->background(s->mem); g++) {
    }
}

// Audio task, block start (split mode only).
static void sp_post(dsp_slot_t *s, const amyx_dsp_io_t *io, uint32_t seq) {
    sp_ctx_t *c = &s->sp->ctx;
    if (s->sp->reset) sp_stats_reset(s);
    sp_wait_pending(s);
    uint32_t qt0 = s->qt;
    drain(s, io->frame);
    bg_sync_run(s);
    if (s->fade == 1.0f && !s->bypass && !s->autob && s->state == SL_ACTIVE && silent_ok(s, io, qt0)) {
        s->silent_this = 1;   // nothing posted; run_slot skips the block (unless events arrive meanwhile)
        return;
    }
    c->io = *io;
    __atomic_store_n(&c->arm, seq, __ATOMIC_RELEASE);
    c->t_post = esp_timer_get_time();
    xTaskNotifyGive(part_task);   // first: the wake latency hides num_parts()
    uint32_t t0 = esp_cpu_get_cycle_count();
    uint32_t np = s->v6->num_parts(s->mem, io);
    s->sp->np_cyc = esp_cpu_get_cycle_count() - t0;
    if (np > s->v6->max_parts) np = s->v6->max_parts;
    if (np > DSP_MAX_PARTS) np = DSP_MAX_PARTS;
    c->np = (uint8_t)np;
    // a single part gains nothing from core 0 and would cost the wake-up latency on the
    // critical path (core 0, woken first, would win the claim): core 1 renders it
    c->c0_ok = np > 1;
    for (uint32_t p = 0; p < np; p++) c->pending[p] = 1;
    __atomic_store_n(&c->word, seq << 8, __ATOMIC_RELEASE);   // publish: claims may start
    s->sp->posted = 1;
}

// Audio task, at the slot's chain position: steal, barrier, mix.
static void sp_finish(dsp_slot_t *s, amyx_dsp_io_t *io, uint32_t seq) {
    sp_ctx_t *c = &s->sp->ctx;
    uint32_t t0 = esp_cpu_get_cycle_count();
    int p;
    while ((p = sp_claim(c, seq)) >= 0) sp_render(s, c, p, seq, 0);
    uint32_t t1 = esp_cpu_get_cycle_count();
    uint32_t dl = block_cc + (uint32_t)((uint64_t)DSP_BLOCK_CYCLES * DSP_SPLIT_DL_PCT / 100);
    uint8_t done[DSP_MAX_PARTS];
    uint32_t late = 0, c0 = 0, c1 = 0, n0 = 0, n1 = 0;
    for (p = 0; p < c->np; p++) {
        while (__atomic_load_n(&c->done[p], __ATOMIC_ACQUIRE) != seq &&
               (int32_t)(esp_cpu_get_cycle_count() - dl) < 0) {
        }
        done[p] = __atomic_load_n(&c->done[p], __ATOMIC_ACQUIRE) == seq;
        if (!done[p]) { late++; continue; }
        if (c->by0[p]) { c0 += c->cyc[p]; n0++; }
        else { c1 += c->cyc[p]; n1++; }
    }
    uint32_t t2 = esp_cpu_get_cycle_count();
    s->v6->process_mix(s->mem, io, (float *const *const *)s->sp->scr, done, c->np);
    uint32_t t3 = esp_cpu_get_cycle_count();
    s->sp->posted = 0;
    uint32_t crit = t3 - t0, wait = t2 - t1, mix = t3 - t2 + s->sp->np_cyc;   // mix includes num_parts
    s->sp->n++;
    s->sp->crit += crit; if (crit > s->sp->crit_max) s->sp->crit_max = crit;
    s->sp->c1 += c1;     if (c1 > s->sp->c1_max) s->sp->c1_max = c1;
    s->sp->c0 += c0;     if (c0 > s->sp->c0_max) s->sp->c0_max = c0;
    s->sp->wait += wait; if (wait > s->sp->wait_max) s->sp->wait_max = wait;
    s->sp->mix += mix;   if (mix > s->sp->mix_max) s->sp->mix_max = mix;
    if (n0 && c->wake_seq == seq) {
        s->sp->wake += c->wake_us;
        s->sp->wake_n++;
        if (c->wake_us > s->sp->wake_max) s->sp->wake_max = c->wake_us;
    }
    s->sp->parts_c0 += n0;
    s->sp->parts_c1 += n1;
    s->sp->late += late;
    uint32_t st = n1 > s->sp->half ? n1 - s->sp->half : 0;
    s->sp->steals += st;
    // D H: reset together with the slot's histogram (run_slot clears its own after this)
    dsp_split_t *sp = s->sp;
    if (s->h_reset) {
        if (sp->hist) memset(sp->hist, 0, sizeof(uint16_t) * 4 * DSP_HIST_N);
        sp->h_c0_sum = 0;
        sp->h_n = sp->h_c0_max = sp->h_part_max = sp->h_mix_max = sp->h_wait_max = 0;
        sp->h_late = sp->h_steals = sp->h_offs = 0;
    }
    sp->h_n++;
    sp->h_c0_sum += c0;
    if (c0 > sp->h_c0_max) sp->h_c0_max = c0;
    if (mix > sp->h_mix_max) sp->h_mix_max = mix;
    if (wait > sp->h_wait_max) sp->h_wait_max = wait;
    sp->h_late += late;
    sp->h_steals += st;
    if (sp->hist) {
        sp_hist_add(sp, DSP_SH_C0, c0);
        sp_hist_add(sp, DSP_SH_MIX, mix);
        sp_hist_add(sp, DSP_SH_WAIT, wait);
        for (p = 0; p < c->np; p++) {
            if (!done[p]) continue;
            sp_hist_add(sp, DSP_SH_PART, c->cyc[p]);
            if (c->cyc[p] > sp->h_part_max) sp->h_part_max = c->cyc[p];
        }
    }
    // a late part is an audible voice dropout: leaky bucket into serial mode
    if (late) {
        s->sp->consec += 2;
        if (s->sp->consec >= 2 * DSP_OVER_N && !s->sp->off) {
            s->sp->off = 1;
            s->sp->offs++;
            s->sp->h_offs++;
        }
    } else if (s->sp->consec) {
        s->sp->consec--;
    }
}

static void part_fn(void *arg) {
    (void)arg;
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        for (int i = 0; i < DSP_SLOTS; i++) {
            dsp_slot_t *s = &dsp_slot[i];
            if (!s->v6 || s->state != SL_ACTIVE) continue;
            sp_ctx_t *c = &s->sp->ctx;
            uint32_t seq = __atomic_load_n(&c->arm, __ATOMIC_ACQUIRE);
            // the audio task arms, wakes us, then runs num_parts() and publishes: wait for
            // the publication (a few us), bounded so a stale wake-up can't hang here
            int64_t t0 = esp_timer_get_time();
            while ((__atomic_load_n(&c->word, __ATOMIC_ACQUIRE) >> 8) != seq) {
                if (esp_timer_get_time() - t0 > 200) break;
            }
            bool first = true;
            int p;
            if (!__atomic_load_n(&c->c0_ok, __ATOMIC_ACQUIRE)) continue;
            while ((p = sp_claim(c, seq)) >= 0) {
                if (first) {
                    c->wake_us = (uint32_t)(esp_timer_get_time() - c->t_post);
                    c->wake_seq = seq;
                    first = false;
                }
                sp_render(s, c, p, seq, 1);
            }
        }
    }
}

// Runs one slot on io (out busses in place), with bypass/retire crossfades.
// pre: scratch for the bus state before the slot. Returns the cycles spent.
static uint32_t run_slot(dsp_slot_t *s, amyx_dsp_io_t *io, float (*pre)[DSP_B]) {
    uint8_t st = s->state;
    if (st != SL_ACTIVE && st != SL_RETIRING) {
        return 0;
    }
    float target = (st == SL_RETIRING || s->bypass || s->autob) ? 0.0f : 1.0f;
    float f0 = s->fade;
    float step = 1.0f / DSP_FADE_BLOCKS;
    float f1 = target > f0 ? fminf(f0 + step, target) : target < f0 ? fmaxf(f0 - step, target) : f0;
    s->fade = f1;
    bool posted = s->v6 && s->sp->posted;
    if (s->v6 && !posted) sp_wait_pending(s);   // ordering rule (serial after a late part)
    uint32_t qt0 = s->qt;
    if (!posted) drain(s, io->frame);
    bool pre_silent = s->silent_this;
    s->silent_this = 0;
    if (f0 == 0.0f && f1 == 0.0f) {
        // fully bypassed: no processing
        if (posted) {   // posted before the bypass took effect: complete, discard
            amyx_dsp_io_t dummy = *io;
            for (int b = 0; b < AMYX_DSP_NUM_OUT; b++) memcpy(pre[b], io->out[b], sizeof(float) * DSP_B);
            for (int b = 0; b < AMYX_DSP_NUM_OUT; b++) dummy.out[b] = pre[b];
            sp_finish(s, &dummy, blk & 0xFFFFFF);
        }
        s->last = 0;
        if (st == SL_RETIRING) {
            s->state = SL_RETIRED;
        }
        return 0;
    }
    bool fading = f0 != 1.0f || f1 != 1.0f;
    if (fading) {
        for (int b = 0; b < AMYX_DSP_NUM_OUT; b++) {
            memcpy(pre[b], io->out[b], sizeof(float) * DSP_B);
        }
    }
    if (!posted) bg_sync_run(s);   // debug (D O bgsync=1); split slots: in sp_post
    if (s->ym_pending && io->frame == ym_frame) {   // anchored on the marker sample itself
        s->marker_y = (int64_t)s->frames_reset + ym_off;
        s->ym_pending = 0;
    }
    if (s->y_pending && io->frame == s0_frame) {
        s->stream0_y = (int64_t)s->frames_reset - (int64_t)s0_idx;
        s->s0_slot_frame = (int64_t)io->frame;
        s->y_pending = 0;
    }
    bool mtr_on = (uint32_t)(dsp_blocks - dsp_meter_poll) < MTR_IDLE_BLOCKS;
    if (mtr_on) {   // in: before the slot (an insert's pre-fill is the DAC bus now)
        const float *ml, *mr;
        mtr_in(s, io, &ml, &mr);
        mtr_update(s, 0, blk_peak(ml));
        mtr_update(s, 1, blk_peak(mr));
    }
    uint32_t c0 = esp_cpu_get_cycle_count();
    bool skip = false;
    if (!posted && !fading) {   // is_silent: the split check ran at the block start (pre_silent)
        if (pre_silent) skip = s->qt == qt0;   // no events arrived since
        else skip = silent_ok(s, io, qt0);
    }
    if (skip) s->silent_skips++;
    else if (posted) sp_finish(s, io, blk & 0xFFFFFF);
    else s->pl->process(s->mem, io);   // also split=off / serial: process() == the split path
    uint32_t dc = esp_cpu_get_cycle_count() - c0;
    if (fading) {
        float g = f0, dg = (f1 - f0) / DSP_B;
        for (uint32_t i = 0; i < DSP_B; i++, g += dg) {
            for (int b = 0; b < AMYX_DSP_NUM_OUT; b++) {
                io->out[b][i] = pre[b][i] + g * (io->out[b][i] - pre[b][i]);
            }
        }
    }
    if (mtr_on) {   // out: the DAC bus after the slot (crossfade included)
        mtr_update(s, 2, blk_peak(io->out[AMYX_DSP_OUT_DAC_L]));
        mtr_update(s, 3, blk_peak(io->out[AMYX_DSP_OUT_DAC_R]));
    }
    s->frames_load += DSP_B;
    s->frames_reset += DSP_B;
    s->last = dc;
    if (dc > s->max) s->max = dc;
    s->mean += ((float)dc - s->mean) * (1.0f / 64.0f);
    if (s->h_reset) {
        s->h_reset = 0;
        s->h_sum = 0;
        s->h_n = s->h_max = 0;
        memset(s->hist, 0, sizeof(s->hist));
    }
    s->h_sum += dc;
    s->h_n++;
    if (dc > s->h_max) s->h_max = dc;
    int b = dsp_hist_bucket(dc);
    if (s->hist[b] < 0xFFFF) s->hist[b]++;
    else {   // saturating: halve all (keeps the shape)
        for (int k = 0; k < DSP_HIST_N; k++) s->hist[k] >>= 1;
        s->hist[b]++;
    }
    return dc;
}

static inline float s16f(uint32_t packed, int hi) {
    return (float)(int16_t)(hi ? packed >> 16 : packed & 0xFFFF) * (1.0f / 32768.0f);
}

static inline int16_t f2s16(float x) {
    float y = x * 32768.0f;
    y = y > 32767.0f ? 32767.0f : y < -32768.0f ? -32768.0f : y;
    return (int16_t)lrintf(y);
}

static void cv_maps(void) {
    float cv[2] = { cv_input_hook(0), cv_input_hook(1) };
    for (int i = 0; i < DSP_MAPS; i++) {
        dsp_map_t *m = &dsp_map[i];
        if (!m->used || (m->src != DSP_SRC_CV0 && m->src != DSP_SRC_CV1)) continue;
        float x = (cv[m->src - DSP_SRC_CV0] + 5.0f) * 0.1f;
        x = x < 0 ? 0 : x > 1 ? 1 : x;
        if (fabsf(x - cv_map_last[i]) < 0.002f) continue;   // ~10 bits
        cv_map_last[i] = x;
        dsp_slot_t *s = &dsp_slot[m->slot];
        if (s->state != SL_ACTIVE || dsp_param_is_out(s->pl, m->param)) continue;
        dsp_ev_t e = { .kind = EV_PARAM, .idx = m->param, .v = dsp_map_value(m, x) };
        dsp_push_ev(s, &e);
        if (m->param < DSP_MAX_PARAMS) s->values[m->param] = e.v;
    }
}

static void cv_out_apply(const float v[2]) {
    for (int c = 0; c < 2; c++) {
        if (isnan(v[c]) || fabsf(v[c] - cv_last_out[c]) < 0.0005f) continue;
        cv_last_out[c] = v[c];
        cv_midi_user_out((uint8_t)c, v[c]);
    }
}

// control: no part of slot i is being rendered (unload waits for this before freeing mem)
// Control, at a v6 load: the core-0 part task (above the worker; it renders at most its
// share of one block's parts and blocks again). false = no memory (the slot runs serial).
bool dsp_split_task(void) {
    if (!part_task)
        xTaskCreatePinnedToCore(part_fn, "dsp_part", 4096, NULL, ESP_TASK_PRIO_MAX - 1, &part_task, 0);
    return part_task != NULL;
}

bool dsp_split_idle(int i) {
    for (int p = 0; p < DSP_MAX_PARTS; p++)
        if (dsp_slot[i].sp && __atomic_load_n(&dsp_slot[i].sp->ctx.pending[p], __ATOMIC_ACQUIRE)) return false;
    return true;
}


bool dsp_frames_snapshot(dsp_frames_snap_t *out) {
    uint32_t want = snap_req + 1;
    __atomic_store_n(&snap_req, want, __ATOMIC_RELEASE);
    for (int t = 0; t < 20 && __atomic_load_n(&snap_ack, __ATOMIC_ACQUIRE) != want; t++) vTaskDelay(pdMS_TO_TICKS(1));
    if (__atomic_load_n(&snap_ack, __ATOMIC_ACQUIRE) == want) {
        *out = snap;
        return true;
    }
    for (int i = 0; i < DSP_SLOTS; i++) {   // no audio blocks: live values
        out->load[i] = dsp_slot[i].frames_load;
        out->reset[i] = dsp_slot[i].frames_reset;
    }
    out->usb_out_frames = usb_out_frames;
    out->block_frames = frame_ctr;
    out->pads = st_pads; out->pad_frames = st_pad_frames; out->pad_first = st_pad_first;
    out->skips = st_skips; out->skip_frames = st_skip_frames; out->skip_first = st_skip_first;
    return false;
}

bool amyx_dsp_host_active(void) {
    if (dsp_cap_dac || dsp_force_delay) return true;
    for (int i = 0; i < DSP_SLOTS; i++) {
        if (dsp_slot[i].state != SL_EMPTY) return true;
    }
    return false;
}

static void auto_bypass_worst(bool worker) {
    dsp_slot_t *w = NULL;
    for (int i = 0; i < DSP_SLOTS; i++) {
        dsp_slot_t *s = &dsp_slot[i];
        if (s->state != SL_ACTIVE || s->autob || s->bypass || (s->core == 0) != worker) continue;
        if (!w || s->last > w->last) w = s;
    }
    if (w) {
        w->autob = 1;
        w->autocount++;
    }
}

const int32_t *amyx_dsp_host_block(const int32_t *adc) {
    const uint32_t *u12, *u34;
    uint32_t got_out = usb_audio_block_usb(&u12, &u34);
    uint8_t alt = usb_audio_alt_out();
    uint32_t pos_got, pos_idx = usb_audio_out_pos(&pos_got);
    if (alt && !usb_alt_last) {   // a new playback stream
        usb_out_frames = 0;
        usb_out_marker = -1;
        s0_known = false;
        st_pads = st_pad_frames = st_pad_first = st_skips = st_skip_frames = st_skip_first = 0;
        for (int i = 0; i < DSP_SLOTS; i++) dsp_slot[i].stream0_y = dsp_slot[i].marker_y = -1;
    }
    usb_alt_last = alt;
    usb_out_frames += got_out;
    if (alt && pos_got) {
        if (!s0_known) {   // stream frame 0 sits pos_idx frames before this block's first frame
            s0_known = true;
            s0_frame = frame_ctr;
            s0_idx = pos_idx;
            for (int i = 0; i < DSP_SLOTS; i++)
                if (dsp_slot[i].state == SL_ACTIVE) dsp_slot[i].y_pending = 1;
        } else if (pos_idx != last_idx + last_got) {   // stream frames that never reached the bus
            if (!st_skips) st_skip_first = last_idx + last_got;
            st_skips++;
            st_skip_frames += pos_idx - (last_idx + last_got);
        }
        if (pos_got < DSP_B) {
            if (!st_pads) st_pad_first = pos_idx + pos_got;
            st_pads++;
            st_pad_frames += DSP_B - pos_got;
        }
        last_idx = pos_idx;
        last_got = pos_got;
    } else if (alt && s0_known) {   // streaming, but no data this block
        if (!st_pads) st_pad_first = last_idx + last_got;
        st_pads++;
        st_pad_frames += DSP_B;
    }
    if (snap_req != snap_ack) {   // D S: all frame counters from this one block
        for (int i = 0; i < DSP_SLOTS; i++) {
            snap.load[i] = dsp_slot[i].frames_load;
            snap.reset[i] = dsp_slot[i].frames_reset;
        }
        snap.usb_out_frames = usb_out_frames;
        snap.block_frames = frame_ctr;
        snap.pads = st_pads; snap.pad_frames = st_pad_frames; snap.pad_first = st_pad_first;
        snap.skips = st_skips; snap.skip_frames = st_skip_frames; snap.skip_first = st_skip_first;
        __atomic_store_n(&snap_ack, snap_req, __ATOMIC_RELEASE);
    }
    const uint32_t *insrc = usb_audio_block_in_frames();
    block_cc = esp_cpu_get_cycle_count();
    usb_audio_config_t cfg;
    usb_audio_get_config(&cfg);
    bool loop = cfg.in_source == AMYX_SRC_LOOPBACK;
    bool dry34 = cfg.ch34 == AMYX_CH34_DRY;

    // 1. busses
    for (uint32_t i = 0; i < DSP_B; i++) {
        bin[AMYX_DSP_IN_ADC_L][i] = (float)adc[2 * i] * (1.0f / 2147483648.0f);
        bin[AMYX_DSP_IN_ADC_R][i] = (float)adc[2 * i + 1] * (1.0f / 2147483648.0f);
        float a = s16f(u12[i], 0), b = s16f(u12[i], 1), c = s16f(u34[i], 0), d = s16f(u34[i], 1);
        bin[AMYX_DSP_IN_USB_1][i] = a;
        bin[AMYX_DSP_IN_USB_2][i] = b;
        bin[AMYX_DSP_IN_USB_3][i] = c;
        bin[AMYX_DSP_IN_USB_4][i] = d;
        // dry routing as usb_audio_block_out(NULL): loopback sends OUT to IN, not the DAC
        bout[AMYX_DSP_OUT_DAC_L][i] = loop ? 0.0f : a + (dry34 ? c : 0.0f);
        bout[AMYX_DSP_OUT_DAC_R][i] = loop ? 0.0f : b + (dry34 ? d : 0.0f);
        bout[AMYX_DSP_OUT_USB_IN_1][i] = s16f(insrc[i], 0);
        bout[AMYX_DSP_OUT_USB_IN_2][i] = s16f(insrc[i], 1);
    }
    // compare's marker (USB OUT 1 sample == 0.5) in THIS block's data (bin[] filled just above)
    if (alt && pos_got && usb_out_marker < 0)
        for (uint32_t i = 0; i < pos_got; i++)
            if (bin[AMYX_DSP_IN_USB_1][i] == 0.5f) {
                usb_out_marker = (int32_t)(pos_idx + i);
                ym_frame = frame_ctr;
                ym_off = i;
                for (int q = 0; q < DSP_SLOTS; q++)
                    if (dsp_slot[q].state == SL_ACTIVE) dsp_slot[q].ym_pending = 1;
                break;
            }
    amyx_dsp_io_t io = { .n = DSP_B, .frame = frame_ctr };
    for (int k = 0; k < AMYX_DSP_NUM_IN; k++) io.in[k] = bin[k];
    io.cv_in[0] = cv_input_hook(0);
    io.cv_in[1] = cv_input_hook(1);
    io.cv_out[0] = io.cv_out[1] = NAN;
    cv_maps();

    // 1b. v6 slots (inline): post their parts now, so core 0 starts while core 1 runs the chain
    for (int i = 0; i < DSP_SLOTS; i++) {
        dsp_slot_t *s = &dsp_slot[i];
        if (!s->v6 || s->core == 0 || (s->state != SL_ACTIVE && s->state != SL_RETIRING)) continue;
        bool off = s->state == SL_RETIRING || s->bypass || s->autob;
        if (off && s->fade == 0.0f) continue;   // fully bypassed: nothing to render
        if (!sp_split_active(s)) {   // serial: process() at the chain position
            if (s->sp->reset) sp_stats_reset(s);
            s->sp->serial++;
            continue;
        }
        sp_post(s, &io, blk & 0xFFFFFF);
    }

    // 2. inline slots: serial ones in place, parallel ones on a copy of the pre-chain busses
    bool any_par = false, any_worker = false;
    for (int i = 0; i < DSP_SLOTS; i++) {
        dsp_slot_t *s = &dsp_slot[i];
        if (s->state != SL_ACTIVE && s->state != SL_RETIRING) continue;
        if (s->core == 0) any_worker = true;
        else if (s->par) any_par = true;
    }
    if (any_par) {
        memcpy(bpre, bout, sizeof(bpre));
        memset(bacc, 0, sizeof(bacc));
    }
    uint32_t total = 0;
    for (int i = 0; i < DSP_SLOTS; i++) {
        dsp_slot_t *s = &dsp_slot[i];
        if (s->core == 0 || s->par) continue;
        for (int k = 0; k < AMYX_DSP_NUM_OUT; k++) io.out[k] = bout[k];
        total += run_slot(s, &io, bslot);
    }
    for (int i = 0; any_par && i < DSP_SLOTS; i++) {
        dsp_slot_t *s = &dsp_slot[i];
        if (s->core == 0 || !s->par || (s->state != SL_ACTIVE && s->state != SL_RETIRING)) continue;
        memcpy(bpar, bpre, sizeof(bpar));
        for (int k = 0; k < AMYX_DSP_NUM_OUT; k++) io.out[k] = bpar[k];
        total += run_slot(s, &io, bslot);
        for (int k = 0; k < AMYX_DSP_NUM_OUT; k++)
            for (uint32_t j = 0; j < DSP_B; j++) bacc[k][j] += bpar[k][j] - bpre[k][j];
    }
    if (any_par) {
        for (int k = 0; k < AMYX_DSP_NUM_OUT; k++)
            for (uint32_t j = 0; j < DSP_B; j++) bout[k][j] += bacc[k][j];
    }
    cv_out_apply(io.cv_out);
    dsp_total_last = total;
    if (total > dsp_total_max) dsp_total_max = total;
    dsp_blocks++;
    if (total > (uint64_t)DSP_BLOCK_CYCLES * DSP_OVER_PCT / 100) {
        dsp_over_blocks++;
        // the costliest inline slot takes the blame (a single culprit: DSP_OVER_N consecutive)
        dsp_slot_t *w = NULL;
        bool tripped = false;
        for (int i = 0; i < DSP_SLOTS; i++) {
            dsp_slot_t *s = &dsp_slot[i];
            if (s->core == 0 || s->state != SL_ACTIVE) continue;
            if (!s->autob && !s->bypass) s->over_cyc += s->last;
            if (!w || s->last > w->last) w = s;
        }
        for (int i = 0; i < DSP_SLOTS; i++) {
            dsp_slot_t *s = &dsp_slot[i];
            if (s == w) {
                s->overs++;
                if (++s->consec >= DSP_OVER_N && !s->autob) {
                    s->autob = 1;
                    s->autocount++;
                    tripped = true;
                }
            } else {
                s->consec = 0;
            }
        }
        // Sustained overload shared by similar slots: the costliest changes from block to block,
        // so no single slot collects DSP_OVER_N in a row. A leaky bucket over all inline overruns
        // (+2 per overrun block, -1 per good block, as the worker's misses) trips after ~8-16
        // blocks and bypasses the slot with the most cycles in those overrun blocks (ties: the
        // highest slot index, usually the latest load), deterministic for equal-cost slots.
        inline_over_bucket += 2;
        if (tripped) {   // the single culprit went: start over
            inline_over_bucket = 0;
            for (int i = 0; i < DSP_SLOTS; i++) dsp_slot[i].over_cyc = 0;
        } else if (inline_over_bucket >= 2 * DSP_OVER_N) {
            dsp_slot_t *b = NULL;
            for (int i = 0; i < DSP_SLOTS; i++) {
                dsp_slot_t *s = &dsp_slot[i];
                if (s->core == 0 || s->state != SL_ACTIVE || s->autob || s->bypass) continue;
                if (!b || s->over_cyc >= b->over_cyc) b = s;
            }
            if (b) {
                b->autob = 1;
                b->autocount++;
            }
            inline_over_bucket = 0;
            for (int i = 0; i < DSP_SLOTS; i++) dsp_slot[i].over_cyc = 0;
        }
    } else {
        for (int i = 0; i < DSP_SLOTS; i++) dsp_slot[i].consec = 0;
        if (inline_over_bucket && !--inline_over_bucket)
            for (int i = 0; i < DSP_SLOTS; i++) dsp_slot[i].over_cyc = 0;
    }

    // 3. worker slots, one block behind. While any worker slot exists the
    //    output is the delayed path: the worker's result for the previous
    //    block, or -- on a miss, or before the first result -- the previous
    //    block's chain output (delayed dry), so a miss never shifts the timing.
    //    Entering/leaving the delayed path (first worker slot loaded / last one
    //    gone) is a one-block time step; with dsp_force_delay (D O delay=on)
    //    the path stays delayed and loading worker slots never shifts it.
    float (*final)[DSP_B] = bout;
    uint32_t depth = dsp_worker_depth >= 2 ? 2 : 1;
    bool workers = any_worker && worker_task;
    bool want_delay = workers || dsp_force_delay;
    if (want_delay) {
        memcpy(bfin, bhist[(blk - depth) % DSP_JOBS], sizeof(bfin));   // delayed dry (default)
    }
    if (workers) {
        uint32_t want = blk - depth;   // the job posted depth blocks ago
        bool have = false, pending = false;
        for (int j = 0; j < DSP_JOBS; j++) {
            dsp_job_t *jb = &jobs[j];
            if (jb->state == 2 && jb->seq == want) {
                memcpy(bfin, jb->out, sizeof(bfin));
                cv_out_apply(jb->cvout);
                have = true;
                jb->state = 0;
            } else if (jb->state == 2 && (int32_t)(jb->seq - want) < 0) {
                jb->state = 0;   // stale (came too late)
            } else if (jb->state == 1 && jb->seq == want) {
                pending = true;
            }
        }
        if (have) {
            if (worker_consec_miss) worker_consec_miss--;   // leaky bucket: a result drains one
        } else if (worker_posts >= depth) {
            (void)pending;
            dsp_worker_misses++;
            for (int i = 0; i < DSP_SLOTS; i++)
                if (dsp_slot[i].core == 0 && dsp_slot[i].state == SL_ACTIVE) { dsp_slot[i].misses++; dsp_slot[i].h_miss++; }
            // a miss adds two: sustained misses (also alternating with late
            // results, i.e. a worker load just above 100 %) trip it after ~8-16 blocks
            worker_consec_miss += 2;
            if (worker_consec_miss >= 2 * DSP_OVER_N) {
                auto_bypass_worst(true);
                worker_consec_miss = 0;
            }
        }
        dsp_job_t *jb = &jobs[blk % DSP_JOBS];
        if (jb->state == 1) {
            dsp_worker_skips++;
            dsp_worker_skip_frame = frame_ctr;
        }
        if (jb->state != 1) {   // free (a still-running job keeps its slot; this block's job is skipped)
            memcpy(jb->in, bin, sizeof(jb->in));
            memcpy(jb->out, bout, sizeof(jb->out));
            jb->cvin[0] = io.cv_in[0];
            jb->cvin[1] = io.cv_in[1];
            jb->frame = frame_ctr;
            jb->seq = blk;
            __atomic_store_n(&jb->state, 1, __ATOMIC_RELEASE);
            worker_posts++;
            xTaskNotifyGive(worker_task);
        }
    } else {
        worker_posts = 0;
        for (int j = 0; j < DSP_JOBS; j++)
            if (jobs[j].state == 2) jobs[j].state = 0;
    }
    if (want_delay) {
        final = bfin;
    }
    delayed_mode = want_delay;
    memcpy(bhist[blk % DSP_JOBS], bout, sizeof(bhist[0]));
    blk++;

    // 4. busses -> DAC and USB IN
    for (uint32_t i = 0; i < DSP_B; i++) {
        int16_t l = f2s16(final[AMYX_DSP_OUT_DAC_L][i]), r = f2s16(final[AMYX_DSP_OUT_DAC_R][i]);
        // never exact zero: the PCM510x mutes after ~1024 zeros (as usb_audio_block_out)
        dac_block[2 * i] = l ? (int32_t)l << 16 : (1 << 16);
        dac_block[2 * i + 1] = r ? (int32_t)r << 16 : (1 << 16);
        int16_t a, b;
        if (dsp_cap_dac) {
            a = l;
            b = r;
        } else {
            a = f2s16(final[AMYX_DSP_OUT_USB_IN_1][i]);
            b = f2s16(final[AMYX_DSP_OUT_USB_IN_2][i]);
        }
        in_block[i] = (uint16_t)a | ((uint32_t)(uint16_t)b << 16);
    }
    usb_audio_block_in_push(in_block);
    usb_audio_block_out_external();
    frame_ctr += DSP_B;
    return dac_block;
}

// D T ctx=worker (debug): run a function in the worker task (no jobs meanwhile)
static void (*volatile worker_hook)(void *);
static void *volatile worker_hook_arg;
static volatile int worker_hook_done;
bool dsp_run_on_worker(void (*fn)(void *), void *arg, int timeout_ms) {
    if (!worker_task) return false;
    worker_hook_arg = arg;
    worker_hook_done = 0;
    worker_hook = fn;
    xTaskNotifyGive(worker_task);
    for (int t = 0; t < timeout_ms && !worker_hook_done; t++) vTaskDelay(pdMS_TO_TICKS(1));
    return worker_hook_done;
}

static void worker_fn(void *arg) {
    (void)arg;
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        if (worker_hook) {
            void (*fn)(void *) = worker_hook;
            worker_hook = NULL;
            fn(worker_hook_arg);
            worker_hook_done = 1;
        }
        int64_t busy_since = esp_timer_get_time();
        for (;;) {   // posted jobs, oldest first
            dsp_job_t *jb = NULL;
            for (int j = 0; j < DSP_JOBS; j++)
                if (jobs[j].state == 1 && (!jb || (int32_t)(jobs[j].seq - jb->seq) < 0)) jb = &jobs[j];
            if (!jb) break;
            // A job the audio task can no longer use (older than blk - depth): drop it
            // instead of burning core 0 on it.
            if (dsp_wdrop && (int32_t)(jb->seq - (blk - dsp_worker_depth)) < 0) {
                dsp_worker_drops++;
                dsp_worker_drop_frame = jb->frame;
                __atomic_store_n(&jb->state, 0, __ATOMIC_RELEASE);
                continue;
            }
            // An overloaded worker (jobs back to back) must not starve core 0's lower
            // tasks (CV I2C, MIDI, console): after ~4 ms of continuous work, give up one
            // tick. The legacy I2C driver times out mid-transaction when starved, and its
            // FSM reset then storms its ISR into the interrupt watchdog (reset bug, 4g).
            if (esp_timer_get_time() - busy_since > 4000) {
                vTaskDelay(1);
                busy_since = esp_timer_get_time();
            }
            amyx_dsp_io_t io = { .n = DSP_B, .frame = jb->frame };
            for (int k = 0; k < AMYX_DSP_NUM_IN; k++) io.in[k] = jb->in[k];
            for (int k = 0; k < AMYX_DSP_NUM_OUT; k++) io.out[k] = jb->out[k];
            io.cv_in[0] = jb->cvin[0];
            io.cv_in[1] = jb->cvin[1];
            io.cv_out[0] = io.cv_out[1] = NAN;
            uint32_t total = 0;
            for (int i = 0; i < DSP_SLOTS; i++) {
                dsp_slot_t *s = &dsp_slot[i];
                if (s->core != 0) continue;
                total += run_slot(s, &io, wslot);
            }
            jb->cvout[0] = io.cv_out[0];
            jb->cvout[1] = io.cv_out[1];
            dsp_worker_last = total;
            if (total > dsp_worker_max) dsp_worker_max = total;
            __atomic_store_n(&jb->state, 2, __ATOMIC_RELEASE);
        }
    }
}

void dsp_rt_init(void) {
    mtr_decay = powf(10.0f, -20.0f / 20.0f / ((float)AMYX_SAMPLE_RATE / DSP_B));   // -20 dB per second
    for (int i = 0; i < DSP_MAPS; i++) cv_map_last[i] = -1.0f;
    // Core 0, above the MIDI/CV tasks (usb_midi MAX-3, cv_writer MAX-4): a heavy
    // worker slot delays those by up to its block budget.
    xTaskCreatePinnedToCore(worker_fn, "dsp_worker", 4096, NULL, ESP_TASK_PRIO_MAX - 2, &worker_task, 0);
    // background preparation (API v4): lowest priority on core 0; a big stack for
    // engine Reset()s (e.g. the MI engines' allocators/initialisers)
    // Its stack is in PSRAM (16 KB of internal RAM saved): a non-real-time task that never
    // touches flash; while a flash operation has the cache off it is not running (the other
    // core is parked in the IPC task, this core runs the flash op), so nothing uses the
    // stack then. Internal RAM if PSRAM is missing.
    if (xTaskCreatePinnedToCoreWithCaps(bg_fn, "dsp_bg", 16384, NULL, ESP_TASK_PRIO_MIN + 1, &bg_task, 0,
                                        MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT) != pdPASS)
        xTaskCreatePinnedToCore(bg_fn, "dsp_bg", 16384, NULL, ESP_TASK_PRIO_MIN + 1, &bg_task, 0);
    // the dsp_part task (4i) is created on the first v6 load (dsp_split_task): internal RAM is
    // tight at boot (usb_midi's 12 KB stack is allocated at USB mount)
}
