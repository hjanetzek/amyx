// dsp_host_rt.c -- the real-time half of the DSP slot host: the per-block bus
// conversion, the inline slot chain (audio task, core 1) and the core-0
// worker. Placed in IRAM by the native firmware's linker.lf (amyx_dsp_rt).
// See amyx_dsp_host.h for the topology.
#include <math.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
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
volatile uint32_t dsp_total_last, dsp_total_max;
volatile uint32_t dsp_worker_last, dsp_worker_max;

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
static void drain(dsp_slot_t *s) {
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
            case EV_TEMPO: if (p->tempo) p->tempo(s->mem, e.v); break;
            case EV_PRESET: if (p->load_preset) p->load_preset(s->mem, e.idx); break;
            case EV_RESET:
                if (p->reset) p->reset(s->mem);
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
                if (s->state != SL_ACTIVE || !p || !p->background) continue;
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
    drain(s);
    if (f0 == 0.0f && f1 == 0.0f) {
        // fully bypassed: no processing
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
    uint32_t c0 = esp_cpu_get_cycle_count();
    s->pl->process(s->mem, io);
    uint32_t dc = esp_cpu_get_cycle_count() - c0;
    if (fading) {
        float g = f0, dg = (f1 - f0) / DSP_B;
        for (uint32_t i = 0; i < DSP_B; i++, g += dg) {
            for (int b = 0; b < AMYX_DSP_NUM_OUT; b++) {
                io->out[b][i] = pre[b][i] + g * (io->out[b][i] - pre[b][i]);
            }
        }
    }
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
    usb_audio_block_usb(&u12, &u34);
    const uint32_t *insrc = usb_audio_block_in_frames();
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
    amyx_dsp_io_t io = { .n = DSP_B, .frame = frame_ctr };
    for (int k = 0; k < AMYX_DSP_NUM_IN; k++) io.in[k] = bin[k];
    io.cv_in[0] = cv_input_hook(0);
    io.cv_in[1] = cv_input_hook(1);
    io.cv_out[0] = io.cv_out[1] = NAN;
    cv_maps();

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
        // the costliest inline slot takes the blame
        dsp_slot_t *w = NULL;
        for (int i = 0; i < DSP_SLOTS; i++) {
            dsp_slot_t *s = &dsp_slot[i];
            if (s->core == 0 || s->state != SL_ACTIVE) continue;
            if (!w || s->last > w->last) w = s;
        }
        for (int i = 0; i < DSP_SLOTS; i++) {
            dsp_slot_t *s = &dsp_slot[i];
            if (s == w) {
                s->overs++;
                if (++s->consec >= DSP_OVER_N && !s->autob) {
                    s->autob = 1;
                    s->autocount++;
                }
            } else {
                s->consec = 0;
            }
        }
    } else {
        for (int i = 0; i < DSP_SLOTS; i++) dsp_slot[i].consec = 0;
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

static void worker_fn(void *arg) {
    (void)arg;
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        int64_t busy_since = esp_timer_get_time();
        for (;;) {   // posted jobs, oldest first
            dsp_job_t *jb = NULL;
            for (int j = 0; j < DSP_JOBS; j++)
                if (jobs[j].state == 1 && (!jb || (int32_t)(jobs[j].seq - jb->seq) < 0)) jb = &jobs[j];
            if (!jb) break;
            // A job the audio task can no longer use (older than blk - depth): drop it
            // instead of burning core 0 on it.
            if ((int32_t)(jb->seq - (blk - dsp_worker_depth)) < 0) {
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
    for (int i = 0; i < DSP_MAPS; i++) cv_map_last[i] = -1.0f;
    // Core 0, above the MIDI/CV tasks (usb_midi MAX-3, cv_writer MAX-4): a heavy
    // worker slot delays those by up to its block budget.
    xTaskCreatePinnedToCore(worker_fn, "dsp_worker", 4096, NULL, ESP_TASK_PRIO_MAX - 2, &worker_task, 0);
    // background preparation (API v4): lowest priority on core 0; a big stack for
    // engine Reset()s (e.g. the MI engines' allocators/initialisers)
    xTaskCreatePinnedToCore(bg_fn, "dsp_bg", 16384, NULL, ESP_TASK_PRIO_MIN + 1, &bg_task, 0);
}
