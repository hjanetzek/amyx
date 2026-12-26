// dsp_host_ctl.c -- the control half of the DSP slot host: arenas, slot
// load/unload (with admission control), parameters, MIDI/CV mappings, MIDI
// event parsing for slots, the SysEx 'D' text interface and the stats text.
// Runs in the control context (the usb_midi task for SysEx and cable-0 MIDI).
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_cpu.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "dsp_host_priv.h"
#include "amyx_dsp_host.h"
#include "amyx_mpe.h"

static const char *TAG = "dsp";

dsp_map_t dsp_map[DSP_MAPS];

//--------------------------------------------------------------------+
// Built-in test plugin: "burn" spends a set number of cycles per block
// (admission, overrun and auto-bypass tests). Not in plugins.list.
//--------------------------------------------------------------------+
static const amyx_dsp_param_t burn_params[] = {
    { "kcycles", "kcyc", 0.0f, 1000.0f, 0.0f, AMYX_DSP_PARAM_STEPPED, "Burn" },
};
typedef struct { uint32_t cycles; } burn_t;
static amyx_dsp_mem_req_t burn_mem_req(float sr, uint32_t mb) {
    (void)sr; (void)mb;
    amyx_dsp_mem_req_t r = { sizeof(burn_t), 0 };
    return r;
}
static int burn_init(void *m, void *f, float sr, uint32_t mb) {
    (void)f; (void)sr; (void)mb;
    ((burn_t *)m)->cycles = 0;
    return 0;
}
static void burn_set(void *m, uint32_t i, float v) {
    if (i == 0) ((burn_t *)m)->cycles = (uint32_t)(v * 1000.0f);
}
static void burn_process(void *m, amyx_dsp_io_t *io) {
    (void)io;
    uint32_t c0 = esp_cpu_get_cycle_count(), n = ((burn_t *)m)->cycles;
    while (esp_cpu_get_cycle_count() - c0 < n) {
    }
}
static const amyx_dsp_plugin_t burn_plugin = {
    .api_version = AMYX_DSP_API_VERSION, .name = "burn",
    .description = "Spends kcycles x 1000 CPU cycles per block (host test)", .license = "MIT",
    .version = 0x010000, .category = AMYX_DSP_CAT_UTIL, .num_params = 1, .params = burn_params,
    .mem_req = burn_mem_req, .init = burn_init, .process = burn_process, .set_param = burn_set,
};

// "burn_split": the voice-parallel (API v6, 4i) test plugin -- parts x kcycles each,
// then mix_kcycles in process_mix; process() is the serial equivalent.
static const amyx_dsp_param_t burn_split_params[] = {
    { "kcycles", "kcyc", 0.0f, 500.0f, 0.0f, AMYX_DSP_PARAM_STEPPED, "Burn" },
    { "parts", "", 0.0f, (float)DSP_MAX_PARTS, 4.0f, AMYX_DSP_PARAM_STEPPED, "Burn" },
    { "mix_kcycles", "kcyc", 0.0f, 500.0f, 0.0f, AMYX_DSP_PARAM_STEPPED, "Burn" },
};
typedef struct { uint32_t cycles, parts, mix; float chk; } burn_split_t;
static amyx_dsp_mem_req_t burn_split_mem_req(float sr, uint32_t mb) {
    (void)sr; (void)mb;
    amyx_dsp_mem_req_t r = { sizeof(burn_split_t), 0 };
    return r;
}
static int burn_split_init(void *m, void *f, float sr, uint32_t mb) {
    (void)f; (void)sr; (void)mb;
    memset(m, 0, sizeof(burn_split_t));
    ((burn_split_t *)m)->parts = 4;
    return 0;
}
static void burn_split_set(void *m, uint32_t i, float v) {
    burn_split_t *b = m;
    if (i == 0) b->cycles = (uint32_t)(v * 1000.0f);
    else if (i == 1) b->parts = (uint32_t)v;
    else if (i == 2) b->mix = (uint32_t)(v * 1000.0f);
}
static void spin(uint32_t n) {
    uint32_t c0 = esp_cpu_get_cycle_count();
    while (esp_cpu_get_cycle_count() - c0 < n) {
    }
}
static uint32_t burn_split_num_parts(void *m, const amyx_dsp_io_t *io) { (void)io; return ((burn_split_t *)m)->parts; }
static void burn_split_part(void *m, const amyx_dsp_io_t *io, uint32_t part, float *const *sc) {
    spin(((burn_split_t *)m)->cycles);
    for (uint32_t i = 0; i < io->n; i++) {   // a part-specific, deterministic signal
        sc[0][i] = (float)(part + 1) * 1e-6f;
        sc[1][i] = -(float)(part + 1) * 1e-6f;
    }
}
static void burn_split_mix(void *m, amyx_dsp_io_t *io, float *const *const *sc, const uint8_t *done, uint32_t n) {
    burn_split_t *b = m;
    float chk = 0;
    for (uint32_t p = 0; p < n; p++)
        if (done[p]) chk += sc[p][0][0] - sc[p][1][io->n - 1];
    b->chk = chk;   // 2e-6 * sum(p+1) when all parts arrived
    spin(b->mix);
}
static void burn_split_process(void *m, amyx_dsp_io_t *io) {
    burn_split_t *b = m;
    static float s0[2][DSP_B];
    float *sc[2] = { s0[0], s0[1] };
    float chk = 0;
    for (uint32_t p = 0; p < b->parts; p++) {
        burn_split_part(m, io, p, sc);
        chk += sc[0][0] - sc[1][io->n - 1];
    }
    b->chk = chk;
    spin(b->mix);
}
static const amyx_dsp_plugin_t burn_split_plugin = {
    .api_version = AMYX_DSP_API_VERSION, .name = "burn_split",
    .description = "Voice-parallel test: parts x kcycles on both cores, then mix_kcycles (host test, 4i)",
    .license = "MIT", .version = 0x010000, .category = AMYX_DSP_CAT_UTIL, .num_params = 3,
    .params = burn_split_params, .mem_req = burn_split_mem_req, .init = burn_split_init,
    .process = burn_split_process, .set_param = burn_split_set,
    .max_parts = DSP_MAX_PARTS, .part_channels = 2, .part_extra_frames = 0, .num_parts = burn_split_num_parts,
    .process_part = burn_split_part, .process_mix = burn_split_mix,
};
const amyx_dsp_plugin_t *dsp_v6_of(const amyx_dsp_plugin_t *p) {
    if (p->api_version < 6 || !p->max_parts || !p->part_channels || p->part_channels > DSP_MAX_PART_CH ||
        !p->num_parts || !p->process_part || !p->process_mix)
        return NULL;
    return p;
}
static const amyx_dsp_plugin_t *const builtins[] = { &burn_plugin, &burn_split_plugin };
#define N_BUILTINS (sizeof(builtins) / sizeof(builtins[0]))

static const amyx_dsp_plugin_t *plugin_at(uint32_t i) {
    return i < amyx_dsp_registry_n ? amyx_dsp_registry[i] : i - amyx_dsp_registry_n < N_BUILTINS ?
           builtins[i - amyx_dsp_registry_n] : NULL;
}

const amyx_dsp_plugin_t *dsp_find_plugin(const char *name) {
    for (uint32_t i = 0; plugin_at(i); i++) {
        if (!strcmp(plugin_at(i)->name, name)) return plugin_at(i);
    }
    return NULL;
}

//--------------------------------------------------------------------+
// Arenas: one PSRAM arena (mem) and one internal-SRAM arena (fast_mem).
// Each loaded slot owns one block of each, sized by its plugin's mem_req()
// (16-byte aligned, at least 16 bytes), placed first-fit in the gaps left by
// the other slots and freed on unload. A load is refused when no gap is big
// enough (budget exhausted). Blocks are zeroed on every (re)load.
//--------------------------------------------------------------------+
#define MEM_TOTAL   (6u * 1024 * 1024)   // PSRAM (8 MB chip; 2 MB left for the rest)
#define FAST_TOTAL  (64u * 1024)         // internal SRAM
static uint8_t *arena_mem, *arena_fast;
static size_t mem_total, fast_total;
static bool mem_in_psram;
static size_t slot_mem_off[DSP_SLOTS], slot_mem_len[DSP_SLOTS];
static size_t slot_fast_off[DSP_SLOTS], slot_fast_len[DSP_SLOTS];

void amyx_dsp_host_init(void) {
    mem_total = MEM_TOTAL;
    arena_mem = heap_caps_aligned_alloc(16, mem_total, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    mem_in_psram = arena_mem != NULL;
    if (!arena_mem) {   // no PSRAM: a small internal arena instead
        mem_total = 128 * 1024;
        arena_mem = heap_caps_aligned_alloc(16, mem_total, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    }
    if (!arena_mem) mem_total = 0;
    fast_total = FAST_TOTAL;
    arena_fast = heap_caps_aligned_alloc(16, fast_total, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (!arena_fast) fast_total = 0;
    ESP_LOGI(TAG, "slots %d, mem arena %u KB (%s), fast_mem arena %u KB, block %d = %lu cycles, %u plugins",
             DSP_SLOTS, (unsigned)(mem_total / 1024), mem_in_psram ? "PSRAM" : "internal",
             (unsigned)(fast_total / 1024), DSP_B, (unsigned long)DSP_BLOCK_CYCLES,
             (unsigned)(amyx_dsp_registry_n + N_BUILTINS));
    dsp_svc_init();
    dsp_rt_init();
    ESP_LOGI(TAG, "internal heap free %u, largest %u", (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
             (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL));
}

// First fit of len bytes in [0, total), avoiding the blocks of the other slots.
// Returns the offset, or (size_t)-1.
static size_t arena_fit(const size_t *off, const size_t *len, int except, size_t total, size_t want) {
    size_t at = 0;
    for (;;) {
        bool moved = false;
        for (int j = 0; j < DSP_SLOTS; j++) {
            if (j == except || !len[j]) continue;
            if (at < off[j] + len[j] && off[j] < at + want) {   // overlap: skip past it
                at = (off[j] + len[j] + 15) & ~(size_t)15;
                moved = true;
            }
        }
        if (!moved) break;
    }
    return at + want <= total ? at : (size_t)-1;
}

static size_t arena_free_largest(const size_t *off, const size_t *len, size_t total) {
    // largest gap: try the starts of all gaps
    size_t best = 0, starts[DSP_SLOTS + 1];
    int n = 0;
    starts[n++] = 0;
    for (int j = 0; j < DSP_SLOTS; j++)
        if (len[j]) starts[n++] = (off[j] + len[j] + 15) & ~(size_t)15;
    for (int k = 0; k < n; k++) {
        size_t a = starts[k], end = total;
        bool inside = false;
        for (int j = 0; j < DSP_SLOTS; j++) {
            if (!len[j]) continue;
            if (a >= off[j] && a < off[j] + len[j]) inside = true;
            if (off[j] >= a && off[j] < end) end = off[j];
        }
        if (!inside && end > a && end - a > best) best = end - a;
    }
    return best;
}

static size_t arena_used(const size_t *len) {
    size_t u = 0;
    for (int j = 0; j < DSP_SLOTS; j++) u += len[j];
    return u;
}

//--------------------------------------------------------------------+
// Slot management
//--------------------------------------------------------------------+
static void update_wdelay(void);

// swap_stats() (API v4, optional): cumulative swaps and late ones; 0/0 if not reported
static uint32_t swap_counts(dsp_slot_t *s, uint32_t *late) {
    *late = 0;
    if (!s->pl || !s->pl->swap_stats || s->state == SL_EMPTY || s->state == SL_LOADING) return 0;
    return s->pl->swap_stats(s->mem, late);
}

static float pct(uint32_t cyc) {
    return 100.0f * (float)cyc / (float)DSP_BLOCK_CYCLES;
}

static void split_free(dsp_slot_t *s) {
    if (!s->sp) return;
    s->v6 = NULL;
    vTaskDelay(pdMS_TO_TICKS(2));   // a part task that saw v6 just before moves on
    dsp_split_t *sp = s->sp;
    s->sp = NULL;
    if (sp->mem) heap_caps_free(sp->mem);
    if (sp->hist) heap_caps_free(sp->hist);
    heap_caps_free(sp);
}

static void unload(int i) {
    dsp_slot_t *s = &dsp_slot[i];
    if (s->state == SL_EMPTY) return;
    // stop background() for this slot before it goes away (handshake with dsp_bg)
    __atomic_store_n(&s->bg_hold, 1, __ATOMIC_SEQ_CST);
    for (int t = 0; t < 2000 && __atomic_load_n(&s->bg_busy, __ATOMIC_SEQ_CST); t++) {
        vTaskDelay(1);
    }
    if (s->state == SL_ACTIVE) {
        s->state = SL_RETIRING;
        for (int t = 0; t < 200 && s->state != SL_RETIRED; t++) {
            vTaskDelay(pdMS_TO_TICKS(1));
        }
    }
    for (int t = 0; t < 200 && !dsp_split_idle(i); t++) {   // a late part still rendering on core 0
        vTaskDelay(pdMS_TO_TICKS(1));
    }
    s->state = SL_EMPTY;
    split_free(s);
    dsp_svc_release(&s->svc);   // API v10: the shared blocks it held
    s->pl = NULL;
    slot_mem_len[i] = slot_fast_len[i] = 0;   // free its arena blocks
    update_wdelay();
}

// Initial parameter values from the 'A' command ("<param>=<value>" tokens),
// applied after init() and before the admission measurement.
static float clamp_param(const amyx_dsp_param_t *d, float v);
static const char *load_opts;

static void apply_load_opts(dsp_slot_t *s) {
    if (!load_opts) return;
    char buf[160];
    strncpy(buf, load_opts, sizeof(buf) - 1);
    buf[sizeof(buf) - 1] = 0;
    char *save = NULL;
    for (char *kv = strtok_r(buf, " ", &save); kv; kv = strtok_r(NULL, " ", &save)) {
        char *e = strchr(kv, '=');
        if (!e) continue;
        *e++ = 0;
        int k = -1;
        for (uint32_t i = 0; i < s->pl->num_params; i++)
            if (!strcmp(s->pl->params[i].name, kv)) k = (int)i;
        if (k < 0 || dsp_param_is_out(s->pl, (uint32_t)k)) continue;   // core=, mode=, fwd=, measure=, unknown, output
        float v = clamp_param(&s->pl->params[k], strtof(e, NULL));
        if (s->pl->set_param) s->pl->set_param(s->mem, (uint32_t)k, v);
        if (k < DSP_MAX_PARAMS) s->values[k] = v;
    }
}

static int instance_init(dsp_slot_t *s) {
    const amyx_dsp_plugin_t *p = s->pl;
    int i = (int)(s - dsp_slot);
    memset(s->mem, 0, slot_mem_len[i]);
    if (s->fast && slot_fast_len[i]) memset(s->fast, 0, slot_fast_len[i]);
    // API v10: init_ex with the board's services (re-opened: drops what an earlier init held)
    if (p->api_version >= 10 && p->init_ex) {
        if (p->init_ex(s->mem, s->fast, DSP_SR, DSP_B, dsp_svc_open(&s->svc, i)) != 0) return -1;
    } else if (p->init(s->mem, s->fast, DSP_SR, DSP_B) != 0) {
        return -1;
    }
    for (uint32_t k = 0; k < p->num_params; k++) {
        if (p->set_param && !dsp_param_is_out(p, k)) p->set_param(s->mem, k, p->params[k].def);
        if (k < DSP_MAX_PARAMS) s->values[k] = p->params[k].def;
    }
    apply_load_opts(s);
    return 0;
}

// Note-driven plugins (OSC/SYNTH with note_on or midi) sleep without a note (is_silent, idle voices): the admission
// measurement would see ~0. They get a held note (48, velocity 0.8) after the warm-up, so the
// estimate is the playing cost. instance_init() after the measurement drops it again.
static bool note_driven(const amyx_dsp_plugin_t *p) {
    return (p->note_on || p->midi) && (p->category == AMYX_DSP_CAT_OSC || p->category == AMYX_DSP_CAT_SYNTH);
}
static void measure_note_on(dsp_slot_t *s) {   // as the audio task delivers notes: note_on, else raw MIDI
    static const uint8_t on[3] = { 0x90, 48, 102 };
    if (!note_driven(s->pl)) return;
    if (s->pl->note_on) s->pl->note_on(s->mem, 48, 0.8f);
    else s->pl->midi(s->mem, on, 3);
}
// Set by measure(): a note-driven plugin that reported is_silent on every measured block (it
// ignored the note, or its note handling isn't what the measurement assumes) -- the estimate then
// gets a floor of DSP_SILENT_MIN_PCT of the block instead of the ~0 it measured.
static bool measure_was_silent;

// Measures the plugin's cost on -20 dBFS noise (16 blocks, control context). process() is always
// called here (is_silent never skips a measured block).
static uint32_t measure(dsp_slot_t *s) {
    static float in[AMYX_DSP_NUM_IN][DSP_B], out[AMYX_DSP_NUM_OUT][DSP_B];
    amyx_dsp_io_t io = { .n = DSP_B };
    uint32_t r = 22222, worst = 0, second = 0;
    for (int k = 0; k < AMYX_DSP_NUM_IN; k++) io.in[k] = in[k];
    for (int k = 0; k < AMYX_DSP_NUM_OUT; k++) io.out[k] = out[k];
    // Background-prepared plugins (API v4) apply load-time params (e.g. modal_res polyphony) only
    // after background() prepared them and swap_blocks process() calls passed: warm up first, so
    // the measurement sees the load-time configuration. The slot is not active yet, so calling
    // background() here (control task) is safe; a tick every 4 blocks keeps core 0's I2C fed.
    if (s->pl->background) {
        memset(in, 0, sizeof(in));
        uint32_t wb = s->pl->api_version >= 7 && s->pl->swap_frames ? (s->pl->swap_frames + DSP_B - 1) / DSP_B
                                                                    : s->pl->swap_blocks;
        for (uint32_t b = 0; b < wb + 4; b++) {
            for (int g = 0; g < 64 && s->pl->background(s->mem); g++) {
                if ((g & 3) == 3) vTaskDelay(1);
            }
            for (int k = 0; k < AMYX_DSP_NUM_OUT; k++) memset(out[k], 0, sizeof(out[k]));
            io.cv_out[0] = io.cv_out[1] = NAN;
            io.frame = (uint64_t)b * DSP_B;
            s->pl->process(s->mem, &io);
            if ((b & 3) == 3) vTaskDelay(1);
        }
    }
    measure_note_on(s);
    int silent = 0;
    bool ask_silent = note_driven(s->pl) && s->pl->api_version >= 7 && s->pl->is_silent;
    for (int blk = 0; blk < 16; blk++) {
        for (int k = 0; k < AMYX_DSP_NUM_IN; k++)
            for (int j = 0; j < DSP_B; j++) {
                r = r * 1664525u + 1013904223u;
                in[k][j] = 0.1f * ((float)(int32_t)r * (1.0f / 2147483648.0f));
            }
        for (int k = 0; k < AMYX_DSP_NUM_OUT; k++) memcpy(out[k], in[k < 2 ? k + 2 : k - 2], sizeof(out[k]));
        io.cv_out[0] = io.cv_out[1] = NAN;
        io.frame = (uint64_t)blk * DSP_B;
        // Scheduler suspended during the call: this runs on core 0, where the
        // (higher-priority) worker would otherwise preempt it and inflate the
        // measurement. The worker waits at most one call; 1 tick between calls.
        vTaskSuspendAll();
        uint32_t c0 = esp_cpu_get_cycle_count();
        s->pl->process(s->mem, &io);
        uint32_t dc = esp_cpu_get_cycle_count() - c0;
        xTaskResumeAll();
        vTaskDelay(1);
        if (dc > worst) { second = worst; worst = dc; }
        else if (dc > second) second = dc;
        if (ask_silent && s->pl->is_silent(s->mem, DSP_B)) silent++;
    }
    uint32_t est = second + second / 5;   // second worst (one preemption excused) + 20 %
    measure_was_silent = ask_silent && silent == 16;
    if (measure_was_silent) {
        uint32_t floor = (uint32_t)((uint64_t)DSP_BLOCK_CYCLES * DSP_SILENT_MIN_PCT / 100);
        if (est < floor) est = floor;
    }
    return est;
}

// Admission cost with a profile line: the profile's measured value, deterministic for the same load;
// this load's noise estimate only as a safety bound -- used when it exceeds the profile by more than
// 25 % (an unusual configuration the profile didn't cover). Without a profile value: the noise estimate.
static uint32_t prof_bound(uint32_t prof, uint32_t noise) {
    if (!prof) return noise;
    return noise > prof + prof / 4 ? noise : prof;
}

static uint32_t admitted(int core, int except) {
    uint32_t sum = 0;
    for (int i = 0; i < DSP_SLOTS; i++) {
        dsp_slot_t *s = &dsp_slot[i];
        if (i != except && s->state == SL_ACTIVE && s->core == core && !s->autob) sum += s->est;
        if (core == 0 && i != except && s->state == SL_ACTIVE && s->core && !s->autob) sum += s->est0;   // split shares
    }
    return sum;
}

static bool split_shares(int except) {   // any admitted core-0 split share
    for (int i = 0; i < DSP_SLOTS; i++)
        if (i != except && dsp_slot[i].state == SL_ACTIVE && dsp_slot[i].core && dsp_slot[i].est0) return true;
    return false;
}

// Split costs (4i) of a v6 slot measured as measure() does, serially on this core: the
// worst part (each process_part timed separately) and num_parts + process_mix.
static void measure_split(dsp_slot_t *s, uint32_t *part, uint32_t *mix, uint32_t *nmax) {
    static float in[AMYX_DSP_NUM_IN][DSP_B], out[AMYX_DSP_NUM_OUT][DSP_B];
    amyx_dsp_io_t io = { .n = DSP_B };
    uint8_t done[DSP_MAX_PARTS];
    memset(done, 1, sizeof(done));
    uint32_t r = 22222, pw = 0, ps = 0, mw = 0, ms = 0, nm = 0;
    for (int k = 0; k < AMYX_DSP_NUM_IN; k++) io.in[k] = in[k];
    for (int k = 0; k < AMYX_DSP_NUM_OUT; k++) io.out[k] = out[k];
    measure_note_on(s);   // (as measure(); the note of measure() may still be held: harmless)
    for (int blk = 0; blk < 16; blk++) {
        for (int k = 0; k < AMYX_DSP_NUM_IN; k++)
            for (int j = 0; j < DSP_B; j++) {
                r = r * 1664525u + 1013904223u;
                in[k][j] = 0.1f * ((float)(int32_t)r * (1.0f / 2147483648.0f));
            }
        for (int k = 0; k < AMYX_DSP_NUM_OUT; k++) memcpy(out[k], in[k < 2 ? k + 2 : k - 2], sizeof(out[k]));
        io.cv_out[0] = io.cv_out[1] = NAN;
        io.frame = (uint64_t)blk * DSP_B;
        vTaskSuspendAll();
        uint32_t c0 = esp_cpu_get_cycle_count();
        uint32_t np = s->pl->num_parts(s->mem, &io);
        uint32_t mc = esp_cpu_get_cycle_count() - c0;
        if (np > s->pl->max_parts) np = s->pl->max_parts;
        if (np > DSP_MAX_PARTS) np = DSP_MAX_PARTS;
        uint32_t worst_part = 0;
        for (uint32_t p = 0; p < np; p++) {
            uint32_t t0 = esp_cpu_get_cycle_count();
            s->pl->process_part(s->mem, &io, p, s->sp->scr[p]);
            uint32_t dc = esp_cpu_get_cycle_count() - t0;
            if (dc > worst_part) worst_part = dc;
        }
        uint32_t t1 = esp_cpu_get_cycle_count();
        s->pl->process_mix(s->mem, &io, (float *const *const *)s->sp->scr, done, np);
        mc += esp_cpu_get_cycle_count() - t1;
        xTaskResumeAll();
        vTaskDelay(1);
        if (np > nm) nm = np;
        if (worst_part > pw) { ps = pw; pw = worst_part; } else if (worst_part > ps) ps = worst_part;
        if (mc > mw) { ms = mw; mw = mc; } else if (mc > ms) ms = mc;
    }
    *part = ps + ps / 5;   // as measure(): second worst + 20 %
    *mix = ms + ms / 5;
    *nmax = nm;
}

static int load(int i, const char *name, int core, int par, int fwd, int meas, int mpe, char *out, size_t outlen) {
    const amyx_dsp_plugin_t *p = dsp_find_plugin(name);
    if (!p) { snprintf(out, outlen, "error: no plugin '%s'", name); return -1; }
    // statically linked descriptors are compiled against this header (current layout); an older
    // api_version only means the v5 fields are 0/NULL, which the host treats as "not provided"
    if (p->api_version < 2 || p->api_version > AMYX_DSP_API_VERSION) {
        snprintf(out, outlen, "error: '%s' is API %lu, host %u", name, (unsigned long)p->api_version, AMYX_DSP_API_VERSION);
        return -1;
    }
    if (!arena_mem) { snprintf(out, outlen, "error: no arena"); return -1; }
    amyx_dsp_mem_req_t req = p->mem_req ? p->mem_req(DSP_SR, DSP_B) : (amyx_dsp_mem_req_t){ 0, 0 };
    // Singleton plugins (e.g. compiled logue unit instances with prefixed globals) keep state
    // outside mem and may be in one slot only. Normal amyx_dsp plugins keep all state in mem.
    if (p->flags & AMYX_DSP_FLAG_SINGLETON) {
        for (int j = 0; j < DSP_SLOTS; j++) {
            if (j != i && dsp_slot[j].state != SL_EMPTY && dsp_slot[j].pl == p) {
                snprintf(out, outlen, "error: '%s' is a single-instance plugin, already in slot %d (use another instance)",
                         name, j);
                return -1;
            }
        }
    }
    unload(i);
    size_t want_mem = (req.mem + 15) & ~(size_t)15, want_fast = (req.fast_mem + 15) & ~(size_t)15;
    if (!want_mem) want_mem = 16;
    size_t mo = arena_fit(slot_mem_off, slot_mem_len, i, mem_total, want_mem);
    size_t fo = want_fast ? arena_fit(slot_fast_off, slot_fast_len, i, fast_total, want_fast) : 0;
    if (mo == (size_t)-1 || fo == (size_t)-1) {
        snprintf(out, outlen, "error: '%s' needs mem %u / fast_mem %u bytes; largest free %u / %u (arenas %u / %u)",
                 name, (unsigned)req.mem, (unsigned)req.fast_mem,
                 (unsigned)arena_free_largest(slot_mem_off, slot_mem_len, mem_total),
                 (unsigned)arena_free_largest(slot_fast_off, slot_fast_len, fast_total),
                 (unsigned)mem_total, (unsigned)fast_total);
        return -1;
    }
    slot_mem_off[i] = mo;
    slot_mem_len[i] = want_mem;
    slot_fast_off[i] = fo;
    slot_fast_len[i] = want_fast;
    dsp_slot_t *s = &dsp_slot[i];
    s->state = SL_LOADING;
    s->pl = p;
    s->mem = arena_mem + mo;
    s->fast = want_fast ? arena_fast + fo : NULL;
    const amyx_dsp_profile_t *pr = dsp_find_profile(name);
    s->core_src = core >= 0 ? 2 : pr ? 1 : 0;   // manual / profile / default
    if (core < 0) core = pr ? pr->core : 1;
    s->core = core ? 1 : 0;
    s->par = par && core;
    s->fwd = fwd;
    s->measure = meas ? 1 : 0;
    s->fwd_ch = 0;
    s->mpe_want = mpe ? 1 : 0;
    s->mpe_bend = 48;
    s->mpe_reinit = 1;
    if (p->note_on_ex && !s->mpe) {   // API v9: the MIDI translator (MIDI task; PSRAM, kept)
        s->mpe = heap_caps_malloc(sizeof(amyx_mpe_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (!s->mpe) s->mpe = heap_caps_malloc(sizeof(amyx_mpe_t), MALLOC_CAP_8BIT);
    }
    s->bypass = s->autob = 0;
    s->qh = s->qt = s->qdrop = 0;
    s->last = s->max = s->overs = s->consec = s->misses = s->autocount = s->over_cyc = 0;
    s->h_reset = 1;
    s->frames_load = s->frames_reset = 0;
    s->silent_skips = 0;
    memset(s->silent_no, 0, sizeof(s->silent_no));
    s->silent_this = 0;
    s->stream0_y = -1;
    s->marker_y = -1;
    s->ym_pending = 0;
    s->reset_at = -1;
    s->y_pending = 0;
    s->h_miss = 0;
    s->mean = 0;
    s->fade = 0;
    if (instance_init(s) != 0) {
        s->state = SL_EMPTY;
        dsp_svc_release(&s->svc);
        s->pl = NULL;
        slot_mem_len[i] = slot_fast_len[i] = 0;
        snprintf(out, outlen, "error: '%s' init failed", name);
        return -1;
    }
    // voice-parallel split (4i): inline v6 slots get host-owned scratch in internal SRAM (and
    // their D H histograms in PSRAM); without it (or on a worker slot) they run process()
    split_free(s);
    s->est0 = 0;
    const amyx_dsp_plugin_t *v6 = s->core ? dsp_v6_of(p) : NULL;   // split slots are inline (mix on core 1)
    bool have_task = v6 && dsp_split_task();   // without it the slot runs serial
    if (v6) {
        uint32_t np = v6->max_parts > DSP_MAX_PARTS ? DSP_MAX_PARTS : v6->max_parts;
        uint32_t fr = (DSP_B + v6->part_extra_frames + 3) & ~3u;   // 16-byte aligned channels
        dsp_split_t *sp = heap_caps_calloc(1, sizeof(dsp_split_t), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
        float *m = sp ? heap_caps_aligned_alloc(16, sizeof(float) * np * v6->part_channels * fr,
                                                MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT) : NULL;
        if (m) {
            memset(m, 0, sizeof(float) * np * v6->part_channels * fr);
            sp->mem = m;
            sp->hist = heap_caps_calloc(4 * DSP_HIST_N, sizeof(uint16_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
            for (uint32_t q = 0; q < DSP_MAX_PARTS; q++) {
                for (uint32_t ch = 0; ch < DSP_MAX_PART_CH; ch++)
                    sp->ch[q][ch] = q < np && ch < v6->part_channels ? m + (q * v6->part_channels + ch) * fr : NULL;
                sp->scr[q] = sp->ch[q];
            }
            sp->reset = 1;
            s->sp = sp;   // s->v6 is set once the slot is admitted split (v6 != NULL implies sp)
        } else if (sp) {
            heap_caps_free(sp);
        }
    }
    s->est = measure(s);   // serial (process())
    bool silent_floor = measure_was_silent;
    s->est_noise = s->est;
    // admission: the profile's sp99 (or p99), the noise estimate only beyond +25 % (prof_bound);
    // measure=1 (profiling runs): the noise estimate only
    if (pr && !meas) s->est = prof_bound(dsp_prof_adm(pr), s->est);
    // worker limit: 85 % with a one-block deadline; with two blocks (wdelay=2, from the
    // profile or manual) the bound is throughput, 100 % of a block on average
    uint32_t wpct = DSP_WORKER_PCT;
    if (!s->core && ((pr && pr->wdelay >= 2 && !dsp_wdelay_manual) || dsp_wdelay_manual >= 2)) wpct = 100;
    if (!s->core && meas) wpct = 100;   // profiling: the worker may be loaded up to a full block
    if (!s->core && wpct > DSP_SPLIT_CORE0_PCT && split_shares(i)) wpct = DSP_SPLIT_CORE0_PCT;   // 4i cap
    // profiling (measure=1): inline up to a full block as well -- the profile must see the
    // configurations above the budget (overruns are counted; auto-bypass still protects)
    uint32_t ipct = meas ? 100 : DSP_INLINE_PCT;
    uint32_t limit = (uint32_t)((uint64_t)DSP_BLOCK_CYCLES * (s->core ? ipct : wpct) / 100);
    // split admission (4i): core 1 = mix + ceil(n/2) parts + sync, core 0 = floor(n/2) parts
    // (+ the worker slots, <= the worker limit, capped at 90 %). Core 0 short: serial if it fits.
    char why[128] = "";
    bool split_adm = false;
    uint32_t sp_part = 0, sp_mix = 0, sp_n = 0, c1 = 0, c0 = 0, load_parts = 0, show_part = 0;
    uint32_t est_serial = s->est;   // the serial estimate (process()), for the worker fallback
    if (s->sp) {
        uint32_t nmax = 0;
        measure_split(s, &sp_part, &sp_mix, &nmax);
        uint32_t noise_part = sp_part, noise_mix = sp_mix;   // this load's measurement, before the profile
        load_parts = nmax ? nmax : 1;
        if (load_parts > v6->max_parts) load_parts = v6->max_parts;
        // parts: num_parts() at the load-time settings (as the serial estimate uses the current
        // params), raised to the profiled bound when the profile has one
        sp_n = nmax ? nmax : 1;
        if (pr && pr->split && !meas) {
            uint32_t pp = pr->part_sp99 ? pr->part_sp99 : pr->part, pm = pr->mix_sp99 ? pr->mix_sp99 : pr->mix;
            if (pp > sp_part) sp_part = pp;
            if (pm > sp_mix) sp_mix = pm;
            if (pr->parts > sp_n) sp_n = pr->parts;
        }
        if (sp_n > v6->max_parts) sp_n = v6->max_parts;
        if (pr && pr->split && pr->c0_sp99 && !meas) {
            // measured split costs: c1 = the core-1 critical path as profiled inline with split (the
            // line's sp99), c0 = the profiled core-0 part share (c0_sp99); this load's noise estimate
            // only as a safety bound (prof_bound: beyond +25 %)
            uint32_t n1 = load_parts;   // the noise estimate at the load-time params
            uint32_t noise1 = noise_mix + (n1 + 1) / 2 * noise_part + DSP_SPLIT_SYNC_CYC, noise0 = n1 / 2 * noise_part;
            c1 = prof_bound(dsp_prof_adm(pr), noise1);
            c0 = prof_bound(pr->c0_sp99, noise0);
            show_part = noise_part;
        } else {
            c1 = sp_mix + (sp_n + 1) / 2 * sp_part + DSP_SPLIT_SYNC_CYC;
            c0 = sp_n / 2 * sp_part;
            show_part = sp_part;
        }
        uint32_t w0 = dsp_worker_depth >= 2 || dsp_wdelay_manual >= 2 ? 100 : DSP_WORKER_PCT;
        if (w0 > DSP_SPLIT_CORE0_PCT) w0 = DSP_SPLIT_CORE0_PCT;
        uint32_t lim0 = (uint32_t)((uint64_t)DSP_BLOCK_CYCLES * w0 / 100);
        bool fit1 = admitted(1, i) + c1 <= limit, fit0 = admitted(0, i) + c0 <= lim0;
        bool one = load_parts <= 1;   // one part at these params: nothing to split (serial)
        if (fit1 && fit0 && have_task && !one) {
            split_adm = true;
            s->est = c1;
            s->est0 = c0;
        } else {
            s->sp->serial_only = 1;
            snprintf(why, sizeof(why), " split=serial(%s: c1=%.1f%% c0=%.1f%%)", one ? "one part" : !fit0 ? "core 0 full" : !fit1 ? "core 1 full" : "no part task",
                     (double)pct(c1), (double)pct(c0));
        }
        size_t l = strlen(why);
        snprintf(why + l, sizeof(why) - l, " part=%.1f%% x%lu mix=%.1f%%", (double)pct(show_part), (unsigned long)load_parts,
                 (double)pct(sp_mix));
    }
    uint32_t sum = admitted(s->core, i) + s->est;
    if (sum > limit && s->core && s->core_src != 2 && !meas) {
        // no core= given and inline is full: the worker instead (serial), if it fits there
        // (e.g. modal_res at polyphony 1: one voice can't split and is just over the inline limit)
        uint32_t wp = DSP_WORKER_PCT;
        if ((pr && pr->wdelay >= 2 && !dsp_wdelay_manual) || dsp_wdelay_manual >= 2) wp = 100;
        if (wp > DSP_SPLIT_CORE0_PCT && split_shares(i)) wp = DSP_SPLIT_CORE0_PCT;
        uint32_t lim0 = (uint32_t)((uint64_t)DSP_BLOCK_CYCLES * wp / 100);
        if (admitted(0, i) + est_serial <= lim0) {
            split_free(s);   // worker slots run process()
            s->est0 = 0;
            s->core = 0;
            s->par = 0;
            s->est = est_serial;
            s->core_src = 3;
            split_adm = false;
            snprintf(why, sizeof(why), " (inline full at %.1f %%: worker)", (double)pct(sum));
            limit = lim0;
            wpct = wp;
            sum = admitted(0, i) + s->est;
        }
    }
    if (sum > limit) {
        split_free(s);
        s->est0 = 0;
        s->state = SL_EMPTY;
        dsp_svc_release(&s->svc);
        s->pl = NULL;
        slot_mem_len[i] = slot_fast_len[i] = 0;
        snprintf(out, outlen, "error: over budget: %s needs %.1f %%, core %d would be at %.1f %% (limit %d %%)%s",
                 name, (double)pct(s->est), s->core ? 1 : 0, (double)pct(sum),
                 s->core ? (int)ipct : (int)wpct, why);
        return -1;
    }
    if (instance_init(s) != 0) {   // fresh state after the measurement
        split_free(s);
        s->est0 = 0;
        s->state = SL_EMPTY;
        dsp_svc_release(&s->svc);
        s->pl = NULL;
        slot_mem_len[i] = slot_fast_len[i] = 0;
        snprintf(out, outlen, "error: '%s' init failed", name);
        return -1;
    }
    s->bg_calls = 0;
    s->bg_cycles = 0;
    s->bg_max = 0;
    if (s->sp) {
        s->sp->half = (uint8_t)((sp_n + 1) / 2);
        if (split_adm)
            snprintf(why, sizeof(why), " split c1=%.1f%% c0=%.1f%% part=%.1f%% x%lu mix=%.1f%%", (double)pct(c1),
                     (double)pct(c0), (double)pct(show_part), (unsigned long)load_parts, (double)pct(sp_mix));
        s->v6 = v6;   // last: v6 != NULL implies sp (serial_only slots keep the stats/ordering path)
    }
    s->h_swaps0 = s->h_late0 = 0;
    __atomic_store_n(&s->bg_hold, 0, __ATOMIC_SEQ_CST);
    __atomic_store_n(&s->state, SL_ACTIVE, __ATOMIC_RELEASE);
    update_wdelay();
    if (p->background) dsp_bg_kick();
    static const char *const csrc[] = { "default", "profile", "manual", "fallback" };
    snprintf(out, outlen, "ok slot=%d plugin=%s core=%d(%s) mode=%s est=%.2f%%%s%s%s%s", i, name, s->core ? 1 : 0,
             csrc[s->core_src], s->par ? "par" : "ser", (double)pct(s->est), why,
             meas ? " (noise measurement, measure=1)" : split_adm ? "" : pr && s->est == dsp_prof_adm(pr) ? (pr->sp99 ? " (profile sp99)" : " (profile p99)") : pr ? " (noise measurement: > profile + 25 %)" : " (noise measurement)",
             s->core ? "" : dsp_worker_depth >= 2 ? " latency=+2blocks" : " latency=+1block",
             pr && pr->heavy ? " warning: heavy plugin (see its profile)" : "");
    if (silent_floor && !(pr && !meas)) {
        size_t l = strlen(out);
        snprintf(out + l, outlen - l, " warning: silent in the measurement (with a held note): estimate floored at %d %%",
                 DSP_SILENT_MIN_PCT);
    }
    if (pr && pr->spike) {
        size_t l = strlen(out);
        if (pr->spike_cyc)
            snprintf(out + l, outlen - l, " warning: reconfiguration (model/engine changes) may glitch (spike %.1f blocks)",
                     (double)pr->spike_cyc / DSP_BLOCK_CYCLES);
        else
            snprintf(out + l, outlen - l, " warning: reconfiguration (model/engine changes) may glitch");
    }
    return 0;
}

//--------------------------------------------------------------------+
// Profiles (4g): defaults per plugin from the compiled-in profile table
//--------------------------------------------------------------------+
volatile uint8_t dsp_wdelay_manual;   // 0 = from the loaded worker slots' profiles

const amyx_dsp_profile_t *dsp_find_profile(const char *name) {
    for (uint32_t i = 0; i < amyx_dsp_profiles_n; i++)
        if (!strcmp(amyx_dsp_profiles[i].name, name)) return &amyx_dsp_profiles[i];
    return NULL;
}

// Effective worker deadline: the manual D O wdelay=, else the max of the profile
// wdelay of the loaded worker slots (1 without any). Re-evaluated on load/unload.
static void update_wdelay(void) {
    uint8_t d = 1;
    if (dsp_wdelay_manual) {
        d = dsp_wdelay_manual;
    } else {
        for (int i = 0; i < DSP_SLOTS; i++) {
            dsp_slot_t *s = &dsp_slot[i];
            if (s->state == SL_EMPTY || !s->pl || s->core != 0) continue;
            const amyx_dsp_profile_t *pr = dsp_find_profile(s->pl->name);
            if (pr && pr->wdelay > d) d = pr->wdelay;
        }
    }
    dsp_worker_depth = d;
}

static int find_param(const amyx_dsp_plugin_t *p, const char *t) {
    char *e;
    long k = strtol(t, &e, 10);
    if (*t && !*e) return k >= 0 && k < (long)p->num_params ? (int)k : -1;
    for (uint32_t i = 0; i < p->num_params; i++) {
        if (!strcmp(p->params[i].name, t)) return (int)i;
    }
    return -1;
}

static float clamp_param(const amyx_dsp_param_t *d, float v) {
    if (v < d->min) v = d->min;
    if (v > d->max) v = d->max;
    if (d->flags & AMYX_DSP_PARAM_STEPPED) v = roundf(v);
    return v;
}

// the current value: get_param (API v5) when the plugin has it, else the host-tracked one
static float cur_value(const dsp_slot_t *s, uint32_t k) {
    const amyx_dsp_plugin_t *p = s->pl;
    if (p->api_version >= 5 && p->get_param && s->state == SL_ACTIVE) return p->get_param(s->mem, k);
    return k < DSP_MAX_PARAMS ? s->values[k] : p->params[k].def;
}

static void set_param(dsp_slot_t *s, int k, float v) {
    if (dsp_param_is_out(s->pl, (uint32_t)k)) return;   // output params are read-only
    v = clamp_param(&s->pl->params[k], v);
    dsp_ev_t e = { .kind = EV_PARAM, .idx = (uint16_t)k, .v = v };
    dsp_push_ev(s, &e);
    if (k < DSP_MAX_PARAMS) s->values[k] = v;
}

float dsp_map_value(const dsp_map_t *m, float x) {
    switch (m->curve) {
        case DSP_CURVE_LOG:
            if (m->lo > 0 && m->hi > 0) return m->lo * powf(m->hi / m->lo, x);
            return m->lo + (m->hi - m->lo) * x;
        case DSP_CURVE_SQ: return m->lo + (m->hi - m->lo) * x * x;
        default: return m->lo + (m->hi - m->lo) * x;
    }
}

//--------------------------------------------------------------------+
// MIDI from cable 0 (usb_midi task)
//--------------------------------------------------------------------+
static uint8_t nrpn_msb[16], nrpn_lsb[16], nrpn_dmsb[16];
static bool nrpn_sel[16];
static uint32_t clock_ticks;
static int64_t clock_t0;
static float host_tempo = 120.0f;

static bool apply_maps(uint8_t src, uint8_t ch, uint16_t num, float x) {
    bool hit = false;
    for (int i = 0; i < DSP_MAPS; i++) {
        dsp_map_t *m = &dsp_map[i];
        if (!m->used || m->src != src || (m->ch && m->ch != ch) || (src != DSP_SRC_PB && m->num != num)) continue;
        dsp_slot_t *s = &dsp_slot[m->slot];
        if (s->state != SL_ACTIVE || m->param >= s->pl->num_params || dsp_param_is_out(s->pl, m->param)) continue;
        set_param(s, m->param, dsp_map_value(m, x));
        hit = true;
    }
    return hit;
}

static uint8_t fwd_cur_ch;   // channel of the event being forwarded (0 = system message)

static bool is_v9(const dsp_slot_t *s) { return s->pl && s->pl->api_version >= 9 && s->pl->note_on_ex && s->mpe; }

// the plain path: every forwarding slot except API v9 ones (they get the raw message through
// the MPE translator, mpe_fwd); tempo (all = true) reaches them too
static bool fwd_ev_x(dsp_ev_t *e, bool all) {
    bool any = false;
    for (int i = 0; i < DSP_SLOTS; i++) {
        dsp_slot_t *s = &dsp_slot[i];
        if (!all && is_v9(s)) continue;
        if (s->state == SL_ACTIVE && s->fwd && (!s->fwd_ch || !fwd_cur_ch || s->fwd_ch == fwd_cur_ch)) {
            dsp_push_ev(s, e);
            any = true;
        }
    }
    return any;
}
static bool fwd_ev(dsp_ev_t *e) { return fwd_ev_x(e, false); }

// API v9: the MPE translator's outputs -> the slot's event queue (MIDI task)
static void mx_on(void *c, const amyx_dsp_note_t *n) {
    dsp_ev_t e = { .kind = EV_NOTE_ON_EX, .b = { n->key, n->channel }, .v = n->velocity, .id = n->note_id };
    dsp_push_ev((dsp_slot_t *)c, &e);
}
static void mx_off(void *c, const amyx_dsp_note_t *n) {
    dsp_ev_t e = { .kind = EV_NOTE_OFF_EX, .b = { n->key, n->channel }, .v = n->velocity, .id = n->note_id };
    dsp_push_ev((dsp_slot_t *)c, &e);
}
static void mx_expr(void *c, int32_t id, uint32_t k, float v) {
    dsp_ev_t e = { .kind = EV_NOTE_EXPR, .idx = (uint16_t)k, .v = v, .id = id };
    dsp_push_ev((dsp_slot_t *)c, &e);
}
static void mx_bend(void *c, float b) {
    dsp_ev_t e = { .kind = EV_BEND, .v = b * dsp_bend_range };
    dsp_push_ev((dsp_slot_t *)c, &e);
}
static void mx_all_off(void *c) {
    dsp_ev_t e = { .kind = EV_ALL_OFF };
    dsp_push_ev((dsp_slot_t *)c, &e);
}
static void mx_midi(void *c, const uint8_t *m, uint32_t n) {
    if (n > 3) return;
    dsp_ev_t e = { .kind = EV_MIDI, .len = (uint8_t)n };
    memcpy(e.b, m, n);
    dsp_push_ev((dsp_slot_t *)c, &e);
}

// a channel message (not taken by a map) -> the API v9 forwarding slots, through their translator
static bool mpe_fwd(const uint8_t *m, uint32_t n) {
    bool any = false;
    for (int i = 0; i < DSP_SLOTS; i++) {
        dsp_slot_t *s = &dsp_slot[i];
        if (s->state != SL_ACTIVE || !s->fwd || !is_v9(s)) continue;
        if (!s->mpe_want && s->fwd_ch && fwd_cur_ch && s->fwd_ch != fwd_cur_ch) continue;   // (MPE: all channels)
        amyx_mpe_t *x = (amyx_mpe_t *)s->mpe;
        if (s->mpe_reinit) {
            s->mpe_reinit = 0;
            amyx_mpe_init_for(x, s->mpe_want, s->pl, (float)s->mpe_bend);
        }
        const amyx_mpe_out_t o = { s, mx_on, mx_off, mx_expr, mx_bend, mx_all_off, mx_midi };
        amyx_mpe_midi(x, m, n, &o);
        any = true;
    }
    return any;
}

bool amyx_dsp_midi_in(const uint8_t ev[4]) {
    uint8_t cin = ev[0] & 0x0F, st = ev[1];
    static const uint8_t len[16] = { 0, 0, 2, 3, 3, 1, 2, 3, 3, 3, 3, 3, 2, 2, 3, 1 };
    fwd_cur_ch = 0;
    if (st == 0xF8) {   // MIDI clock -> tempo, every 24 ticks (a quarter note)
        int64_t now = esp_timer_get_time();
        if (clock_ticks == 0) clock_t0 = now;
        if (++clock_ticks == 25) {
            float bpm = 60e6f / (float)(now - clock_t0);
            clock_ticks = 1;
            clock_t0 = now;
            dsp_ev_t e = { .kind = EV_TEMPO, .v = bpm };
            return fwd_ev_x(&e, true);
        }
        return true;
    }
    if (st == 0xFA || st == 0xFC) {
        clock_ticks = 0;
    }
    uint8_t ch = (st & 0x0F) + 1, type = st & 0xF0;
    fwd_cur_ch = st < 0xF0 ? ch : 0;
    if (type == 0xB0) {
        uint8_t num = ev[2], val = ev[3];
        int c = ch - 1;
        if (num == 99) { nrpn_msb[c] = val; nrpn_sel[c] = true; return true; }
        if (num == 98) { nrpn_lsb[c] = val; nrpn_sel[c] = true; return true; }
        if (num == 101 || num == 100) { nrpn_sel[c] = false; }
        if ((num == 6 || num == 38) && nrpn_sel[c]) {
            if (num == 6) nrpn_dmsb[c] = val;
            uint16_t v14 = (uint16_t)(nrpn_dmsb[c] << 7 | (num == 38 ? val : 0));
            uint16_t pn = (uint16_t)(nrpn_msb[c] << 7 | nrpn_lsb[c]);
            if (apply_maps(DSP_SRC_NRPN, ch, pn, (float)v14 / 16383.0f)) return true;
        }
        if (apply_maps(DSP_SRC_CC, ch, num, (float)val / 127.0f)) return true;
    } else if (type == 0xE0) {
        uint16_t v14 = (uint16_t)(ev[3] << 7 | ev[2]);
        if (apply_maps(DSP_SRC_PB, ch, 0, (float)v14 / 16383.0f)) return true;
    }
    uint8_t n = len[cin];
    bool sysex = n == 0 || cin == 0x4 || cin == 0x5 || cin == 0x6 || cin == 0x7;
    bool any = !sysex && st < 0xF0 && mpe_fwd(&ev[1], n);   // API v9 slots: the whole channel message
    if (type == 0xB0 && (ev[2] == 123 || ev[2] == 120)) {
        dsp_ev_t e = { .kind = EV_ALL_OFF };
        return fwd_ev(&e) || any;
    } else if (type == 0xE0) {
        uint16_t v14 = (uint16_t)(ev[3] << 7 | ev[2]);
        dsp_ev_t e = { .kind = EV_BEND, .v = ((float)v14 - 8192.0f) / 8192.0f * dsp_bend_range };
        return fwd_ev(&e) || any;
    } else if (type == 0x90 && ev[3] > 0) {
        dsp_ev_t e = { .kind = EV_NOTE_ON, .b = { ev[2] }, .v = (float)ev[3] / 127.0f };
        return fwd_ev(&e) || any;
    } else if (type == 0x80 || type == 0x90) {
        dsp_ev_t e = { .kind = EV_NOTE_OFF, .b = { ev[2] } };
        return fwd_ev(&e) || any;
    }
    // anything else (unmapped CC, aftertouch, program change, ...) -> raw midi()
    if (sysex) return false;   // SysEx: not forwarded
    dsp_ev_t e = { .kind = EV_MIDI, .len = n, .b = { ev[1], ev[2], ev[3] } };
    return fwd_ev(&e) || any;
}

//--------------------------------------------------------------------+
// Text interface (SysEx 'D')
//--------------------------------------------------------------------+
static const char *const cat_names[] = { "util", "osc", "synth", "modfx", "delfx", "revfx", "masterfx" };
static const char *const src_names[DSP_SRC_N] = { "cc", "nrpn", "pb", "cv0", "cv1" };
static const char *const curve_names[DSP_CURVE_N] = { "lin", "log", "sq" };

static const char *cat_name(uint32_t c) {
    return c < sizeof(cat_names) / sizeof(cat_names[0]) ? cat_names[c] : "?";
}

#define APPEND(...) do { if (n < outlen) n += snprintf(out + n, outlen - n, __VA_ARGS__); } while (0)

static void sanitize(char *dst, const char *src, size_t len) {
    size_t i = 0;
    for (; src && src[i] && i < len - 1; i++) dst[i] = (src[i] == ';' || src[i] == '=') ? ',' : src[i];
    dst[i] = 0;
}

static int slot_arg(const char **t, char *out, size_t outlen) {
    char *e;
    long k = strtol(*t, &e, 10);
    if (e == *t || k < 0 || k >= DSP_SLOTS) {
        snprintf(out, outlen, "error: slot 0..%d", DSP_SLOTS - 1);
        return -1;
    }
    *t = e;
    while (**t == ' ' || **t == ',') (*t)++;
    return (int)k;
}

// per-plugin FP modes (generated amyx_dsp_fp.c from fp_modes.txt): unit = name without "_<n>"
extern const char *const amyx_dsp_fp_global, *const amyx_dsp_fp_default, *const amyx_dsp_fp_shared;
extern const char *const amyx_dsp_fp_units[][2];
static const char *plugin_fp_mode(const char *name) {
    size_t l = strlen(name), u = l;
    while (u > 0 && name[u - 1] >= '0' && name[u - 1] <= '9') u--;
    if (u < l && u > 0 && name[u - 1] == '_') u--;   // instance suffix
    else u = l;
    for (int i = 0; amyx_dsp_fp_units[i][0]; i++)
        if (strlen(amyx_dsp_fp_units[i][0]) == u && !strncmp(amyx_dsp_fp_units[i][0], name, u))
            return amyx_dsp_fp_units[i][1];
    for (uint32_t i = 0; i < N_BUILTINS; i++)   // built-ins (burn): compiled with the slot host
        if (!strcmp(builtins[i]->name, name)) return amyx_dsp_fp_shared;
    return amyx_dsp_fp_default;
}

// D E <plugin> <param>: param_str() for every step min..max (<= 64; truncated=1 beyond). Uses a
// loaded slot's instance when there is one (read-only, as D G), else a scratch instance (own memory,
// init only; a plugin's globals are untouched by a live slot then, since none is loaded).
#define DSP_ENUM_MAX 64
static int find_param(const amyx_dsp_plugin_t *p, const char *t);
static int enum_cmd(const char *t, char *out, size_t outlen) {
    size_t n = 0;
    char name[32], pn[32];
    int k = 0, j = 0;
    while (t[k] && t[k] != ' ' && k < 31) { name[k] = t[k]; k++; }
    name[k] = 0;
    while (t[k] == ' ') k++;
    while (t[k] && t[k] != ' ' && j < 31) pn[j++] = t[k++];
    pn[j] = 0;
    const amyx_dsp_plugin_t *p = dsp_find_plugin(name);
    if (!p || !pn[0]) { snprintf(out, outlen, "error: E <plugin> <param>"); return -1; }
    int pi = find_param(p, pn);
    if (pi < 0) { snprintf(out, outlen, "error: no param '%s'", pn); return -1; }
    const amyx_dsp_param_t *q = &p->params[pi];
    if (!(q->flags & AMYX_DSP_PARAM_STEPPED)) { snprintf(out, outlen, "error: '%s' is not stepped", q->name); return -1; }
    int lo = (int)lroundf(q->min), hi = (int)lroundf(q->max);
    int cnt = hi - lo + 1, show = cnt > DSP_ENUM_MAX ? DSP_ENUM_MAX : cnt;
    void *mem = NULL, *fast = NULL;
    int src = -1;
    for (int i = 0; i < DSP_SLOTS && src < 0; i++)
        if (dsp_slot[i].state == SL_ACTIVE && dsp_slot[i].pl == p) { src = i; mem = dsp_slot[i].mem; }
    bool scratch = false;
    if (src < 0 && p->param_str) {
        amyx_dsp_mem_req_t req = p->mem_req ? p->mem_req(DSP_SR, DSP_B) : (amyx_dsp_mem_req_t){ 0, 0 };
        mem = heap_caps_aligned_calloc(16, 1, req.mem ? req.mem : 16, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        fast = req.fast_mem ? heap_caps_aligned_calloc(16, 1, req.fast_mem, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT) : NULL;
        if (!mem || (req.fast_mem && !fast) || p->init(mem, fast, DSP_SR, DSP_B) != 0) {
            heap_caps_free(mem);
            heap_caps_free(fast);
            snprintf(out, outlen, "error: no scratch instance of '%s' (no memory?): load it in a slot first", name);
            return -1;
        }
        scratch = true;
    }
    APPEND("plugin=%s;param=%s;from=%d;n=%d;truncated=%d;src=%s", name, q->name, lo, show, cnt > show ? 1 : 0,
           src >= 0 ? "slot" : p->param_str ? "scratch" : "none");
    if (src >= 0) APPEND("%d", src);
    for (int v = 0; v < show; v++) {
        char str[32] = "";
        if (p->param_str) p->param_str(mem, (uint32_t)pi, (float)(lo + v), str, sizeof(str));
        sanitize(str, str, sizeof(str));
        if (!str[0]) snprintf(str, sizeof(str), "%d", lo + v);
        APPEND(";v%d=%s", v, str);
    }
    if (scratch) {
        if (p->reset) { /* discarded with mem */ }
        heap_caps_free(mem);
        heap_caps_free(fast);
    }
    return 0;
}

static dsp_frames_snap_t frames_snap;   // D S: sampled once per request
static int opt_int(const char *t, const char *key, int def);
static int test_cmd(const char *t, char *out, size_t outlen);
typedef struct { const char *t; char *out; size_t outlen; int ret; } test_args_t;
static void test_on_worker(void *p) {
    test_args_t *a = p;
    a->ret = test_cmd(a->t, a->out, a->outlen);
}

//--------------------------------------------------------------------+
// D T: deterministic test renders for host/board arithmetic parity (control task)
//--------------------------------------------------------------------+
static inline uint32_t fnv_word(uint32_t h, uint32_t u) {
    for (int k = 0; k < 4; k++) h = (h ^ ((u >> (8 * k)) & 255u)) * 16777619u;
    return h;
}
static inline uint32_t fbits(float x) {
    uint32_t u;
    memcpy(&u, &x, 4);
    return u;
}

// T fp [n]: FNV-1a over the result bits of float ops on n LCG inputs x = m * 2^e, m in [1, 2),
// e = (i % 40) - 20 (y: the next LCG value, e = (i % 30) - 15): sqrtf(x), x / y, 1 / x,
// 1 / sqrtf(x), expf(x * 2^-e / 2 - 0.75 ... see docs), logf(x), sinf, cosf, powf, tanhf
static int test_fp(const char *t, char *out, size_t outlen) {
    size_t n = 0;
    uint32_t cnt = (uint32_t)strtoul(t, NULL, 10);
    if (!cnt) cnt = 100000;
    uint32_t rng = 12345u;
    uint32_t h[10];
    for (int k = 0; k < 10; k++) h[k] = 2166136261u;
    volatile float sink = 0;
    for (uint32_t i = 0; i < cnt; i++) {
        rng = rng * 1664525u + 1013904223u;
        uint32_t ux = (rng >> 9) | 0x3f800000u;
        rng = rng * 1664525u + 1013904223u;
        uint32_t uy = (rng >> 9) | 0x3f800000u;
        float mx, my;
        memcpy(&mx, &ux, 4);
        memcpy(&my, &uy, 4);
        float x = ldexpf(mx, (int)(i % 40) - 20), y = ldexpf(my, (int)(i % 30) - 15);
        float a = mx * 4.0f - 6.0f;   // [-2, 2): the transcendental functions' argument
        h[0] = fnv_word(h[0], fbits(sqrtf(x)));
        h[1] = fnv_word(h[1], fbits(x / y));
        h[2] = fnv_word(h[2], fbits(1.0f / x));
        h[3] = fnv_word(h[3], fbits(1.0f / sqrtf(x)));
        h[4] = fnv_word(h[4], fbits(expf(a * 4.0f)));
        h[5] = fnv_word(h[5], fbits(logf(x)));
        h[6] = fnv_word(h[6], fbits(sinf(a * 3.0f)));
        h[7] = fnv_word(h[7], fbits(cosf(a * 3.0f)));
        h[8] = fnv_word(h[8], fbits(powf(mx, a)));
        h[9] = fnv_word(h[9], fbits(tanhf(a)));
        if ((i & 4095) == 4095) vTaskDelay(1);
    }
    (void)sink;
    APPEND("n=%lu;sqrt=%08lx;div=%08lx;recip=%08lx;rsqrt=%08lx;exp=%08lx;log=%08lx;sin=%08lx;cos=%08lx;pow=%08lx;tanh=%08lx",
           (unsigned long)cnt, (unsigned long)h[0], (unsigned long)h[1], (unsigned long)h[2], (unsigned long)h[3],
           (unsigned long)h[4], (unsigned long)h[5], (unsigned long)h[6], (unsigned long)h[7], (unsigned long)h[8],
           (unsigned long)h[9]);
    return 0;
}

// T <plugin> <blocks> [split=1] [dump=<block>] [<param>=<value>...]: a scratch instance (own mem)
// renders <blocks> x DSP_B frames. Input on every in bus: frame f gets an LCG noise burst
// (rng = rng * 1664525 + 1013904223 per frame; x = ((int32)rng >> 8) * 0.5/2^23 when f % 24000
// < 960, else 0) plus +1e-20 on even / -1e-20 on odd frames (as part_render.cpp). Per block: out
// busses zeroed, background() run until it returns 0 (synchronous), then process() -- or with
// split=1 num_parts/process_part (in part order)/process_mix. FNV-1a over the out busses' float
// bits (bus 0..NUM_OUT-1, frame 0..B-1) -> "b<k>=<hash>" every 100 blocks (cumulative).
// D T ... cap=1: the rendered DAC L/R (out busses 0/1) as float32, kept in PSRAM for D T read
static float *tcap;
static uint32_t tcap_frames;

// T read <frame> [<count>]: interleaved L,R float32 (little-endian) as hex, <= 120 frames per reply
static int test_read(const char *t, char *out, size_t outlen) {
    size_t n = 0;
    char *e;
    uint32_t f = (uint32_t)strtoul(t, &e, 10), cnt = (uint32_t)strtoul(e, NULL, 10);
    if (!tcap) { snprintf(out, outlen, "error: no capture (D T <plugin> <blocks> cap=1)"); return -1; }
    if (!cnt || cnt > 120) cnt = 120;
    if (f > tcap_frames) f = tcap_frames;
    if (f + cnt > tcap_frames) cnt = tcap_frames - f;
    APPEND("f=%lu;n=%lu;total=%lu;d=", (unsigned long)f, (unsigned long)cnt, (unsigned long)tcap_frames);
    for (uint32_t i = 0; i < 2 * cnt && n + 9 < outlen; i++) {
        uint32_t u = fbits(tcap[2 * f + i]);
        APPEND("%02lx%02lx%02lx%02lx", (unsigned long)(u & 255), (unsigned long)((u >> 8) & 255),
               (unsigned long)((u >> 16) & 255), (unsigned long)(u >> 24));
    }
    return 0;
}

static int test_cmd(const char *t, char *out, size_t outlen) {
    size_t n = 0;
    if (!strncmp(t, "fp", 2)) return test_fp(t + 2, out, outlen);
    if (!strncmp(t, "read", 4)) return test_read(t + 4, out, outlen);
    if (!strncmp(t, "free", 4)) {
        heap_caps_free(tcap);
        tcap = NULL;
        tcap_frames = 0;
        snprintf(out, outlen, "ok");
        return 0;
    }
    char name[32];
    int k = 0;
    while (t[k] && t[k] != ' ' && k < 31) { name[k] = t[k]; k++; }
    name[k] = 0;
    const amyx_dsp_plugin_t *p = dsp_find_plugin(name);
    if (!p) { snprintf(out, outlen, "error: T fp [n] | T <plugin> <blocks> [split=1] [dump=<block>] [<param>=<v>...]"); return -1; }
    const char *a = t + k;
    uint32_t blocks = (uint32_t)strtoul(a, (char **)&a, 10);
    if (!blocks) blocks = 2000;
    int split = opt_int(t, "split=", 0), dump = opt_int(t, "dump=", -1);
    int cap = opt_int(t, "cap=", 0), notes = opt_int(t, "notes=", 0);   // notes=<period blocks>
    if (cap) {
        heap_caps_free(tcap);
        tcap_frames = 0;
        tcap = heap_caps_malloc(sizeof(float) * 2 * DSP_B * blocks, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (!tcap) { snprintf(out, outlen, "error: T cap: no PSRAM for %lu blocks", (unsigned long)blocks); return -1; }
    }
    if (split && (p->api_version < 6 || !p->num_parts)) { snprintf(out, outlen, "error: '%s' has no v6 parts", name); return -1; }
    // a scratch instance shares the plugin's globals (logue singletons; MI statics are per plugin
    // name, and init() restores them from the boot snapshot): never next to a live slot of it
    for (int j = 0; j < DSP_SLOTS; j++)
        if (dsp_slot[j].state != SL_EMPTY && dsp_slot[j].pl == p) {
            snprintf(out, outlen, "error: '%s' is loaded in slot %d (a test render would overwrite its globals)", name, j);
            return -1;
        }
    amyx_dsp_mem_req_t req = p->mem_req ? p->mem_req(DSP_SR, DSP_B) : (amyx_dsp_mem_req_t){ 0, 0 };
    void *mem = heap_caps_aligned_calloc(16, 1, req.mem ? req.mem : 16, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    void *fast = req.fast_mem ? heap_caps_aligned_calloc(16, 1, req.fast_mem, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT) : NULL;
    uint32_t np_max = split ? (p->max_parts > DSP_MAX_PARTS ? DSP_MAX_PARTS : p->max_parts) : 0;
    uint32_t fr = split ? ((DSP_B + p->part_extra_frames + 3) & ~3u) : 0;
    float *scr = split ? heap_caps_aligned_calloc(16, 1, sizeof(float) * np_max * p->part_channels * fr,
                                                  MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT) : NULL;
    float *buf = heap_caps_calloc(AMYX_DSP_NUM_IN + AMYX_DSP_NUM_OUT, sizeof(float) * DSP_B, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (!mem || (req.fast_mem && !fast) || (split && !scr) || !buf) {
        snprintf(out, outlen, "error: T: no memory");
        goto done;
    }
    if (p->init(mem, fast, DSP_SR, DSP_B) != 0) { snprintf(out, outlen, "error: '%s' init failed", name); goto done; }
    for (uint32_t q = 0; q < p->num_params; q++)
        if (p->set_param && !dsp_param_is_out(p, q)) p->set_param(mem, q, p->params[q].def);
    {   // <param>=<value> tokens (others ignored)
        char b2[160];
        strncpy(b2, a, sizeof(b2) - 1);
        b2[sizeof(b2) - 1] = 0;
        char *save = NULL;
        for (char *kv = strtok_r(b2, " ", &save); kv; kv = strtok_r(NULL, " ", &save)) {
            char *e = strchr(kv, '=');
            if (!e) continue;
            *e++ = 0;
            int pi = -1;
            for (uint32_t q = 0; q < p->num_params; q++)
                if (!strcmp(p->params[q].name, kv)) pi = (int)q;
            if (pi < 0 || dsp_param_is_out(p, (uint32_t)pi)) continue;
            if (p->set_param) p->set_param(mem, (uint32_t)pi, clamp_param(&p->params[pi], strtof(e, NULL)));
        }
    }
    {
        float *in[AMYX_DSP_NUM_IN], *o[AMYX_DSP_NUM_OUT];
        amyx_dsp_io_t io = { .n = DSP_B };
        for (int b = 0; b < AMYX_DSP_NUM_IN; b++) io.in[b] = in[b] = buf + b * DSP_B;
        for (int b = 0; b < AMYX_DSP_NUM_OUT; b++) io.out[b] = o[b] = buf + (AMYX_DSP_NUM_IN + b) * DSP_B;
        float *ch[DSP_MAX_PARTS][DSP_MAX_PART_CH];
        float *const *sc[DSP_MAX_PARTS];
        for (uint32_t q = 0; q < DSP_MAX_PARTS; q++) {
            for (uint32_t c = 0; c < DSP_MAX_PART_CH; c++)
                ch[q][c] = split && q < np_max && c < p->part_channels ? scr + (q * p->part_channels + c) * fr : NULL;
            sc[q] = ch[q];
        }
        uint8_t done[DSP_MAX_PARTS];
        memset(done, 1, sizeof(done));
        uint32_t rng = 12345u, h = 2166136261u;
        int64_t t0 = esp_timer_get_time();
        for (uint32_t blk = 0; blk < blocks; blk++) {
            for (uint32_t i = 0; i < DSP_B; i++) {
                uint32_t f = blk * DSP_B + i;
                rng = rng * 1664525u + 1013904223u;
                float x = f % 24000u < 960u ? (float)((int32_t)rng >> 8) * (0.5f / 8388608.0f) : 0.0f;
                x += (i & 1) ? -1e-20f : 1e-20f;
                for (int b = 0; b < AMYX_DSP_NUM_IN; b++) in[b][i] = x;
            }
            for (int b = 0; b < AMYX_DSP_NUM_OUT; b++) memset(o[b], 0, sizeof(float) * DSP_B);
            io.cv_in[0] = io.cv_in[1] = 0.0f;
            io.cv_out[0] = io.cv_out[1] = NAN;
            io.frame = (uint64_t)blk * DSP_B;
            if (notes > 0 && p->note_on) {   // note 48 + 7k mod 24 on at k*period, off at k*period + period/2
                uint32_t kq = blk / (uint32_t)notes, ph = blk % (uint32_t)notes;
                uint8_t note = (uint8_t)(48 + (kq * 7) % 24);
                if (ph == 0) p->note_on(mem, note, 0.8f);
                else if (ph == (uint32_t)notes / 2 && p->note_off) p->note_off(mem, note);
            }
            if (p->background)
                for (int g = 0; g < 100000 && p->background(mem); g++) {
                }
            if (split) {
                uint32_t np = p->num_parts(mem, &io);
                if (np > np_max) np = np_max;
                for (uint32_t q = 0; q < np; q++) p->process_part(mem, &io, q, sc[q]);
                p->process_mix(mem, &io, sc, done, np);
            } else {
                p->process(mem, &io);
            }
            for (int b = 0; b < AMYX_DSP_NUM_OUT; b++)
                for (uint32_t i = 0; i < DSP_B; i++) h = fnv_word(h, fbits(o[b][i]));
            if (cap && tcap)
                for (uint32_t i = 0; i < DSP_B; i++) {
                    tcap[2 * (blk * DSP_B + i)] = o[AMYX_DSP_OUT_DAC_L][i];
                    tcap[2 * (blk * DSP_B + i) + 1] = o[AMYX_DSP_OUT_DAC_R][i];
                }
            if ((int)blk == dump) {
                APPEND("dump%lu=", (unsigned long)blk);
                for (uint32_t i = 0; i < DSP_B; i += 4) APPEND("%s%08lx", i ? "," : "", (unsigned long)fbits(o[0][i]));
                APPEND(";");
            }
            if ((blk + 1) % 100 == 0) APPEND("b%lu=%08lx;", (unsigned long)(blk + 1), (unsigned long)h);
            if ((blk & 3) == 3) vTaskDelay(1);   // core 0's lower tasks (I2C) keep running
        }
        if (cap && tcap) tcap_frames = blocks * DSP_B;
        APPEND("plugin=%s;blocks=%lu;split=%d;hash=%08lx;ms=%lu;cap=%lu", name, (unsigned long)blocks, split, (unsigned long)h,
               (unsigned long)((esp_timer_get_time() - t0) / 1000), (unsigned long)tcap_frames);
    }
done:
    if (p->reset && mem) { /* plugin state is discarded with mem */ }
    heap_caps_free(mem);
    heap_caps_free(fast);
    heap_caps_free(scr);
    heap_caps_free(buf);
    return n ? 0 : -1;
}

static void slot_text(int i, char *out, size_t outlen) {
    dsp_slot_t *s = &dsp_slot[i];
    uint32_t late = 0, sw = swap_counts(s, &late);
    size_t n = 0;
    if (s->state == SL_EMPTY || !s->pl) {
        APPEND("s%d=-", i);
        return;
    }
    static const char *const stn[] = { "empty", "loading", "on", "retiring", "retired" };
    APPEND("s%d=%s,cat=%s,core=%d,core_src=%s,mode=%s,state=%s,bypass=%d,auto=%d,fwd=%d,ch=%d,mpe=%d,est=%.2f,mean=%.2f,max=%.2f,over=%lu,miss=%lu,autocount=%lu,qdrop=%lu,fade=%.3f,mem=%u,fast=%u,bg=%s,swap_blocks=%lu,bg_calls=%lu,bg_mean=%lu,bg_max=%lu,swaps=%lu,late=%lu,profiling=%d",
           i, s->pl->name, cat_name(s->pl->category), s->core ? 1 : 0,
           s->core_src == 3 ? "fallback" : s->core_src == 2 ? "manual" : s->core_src == 1 ? "profile" : "default", s->par ? "par" : "ser",
           stn[s->state < 5 ? s->state : 0], s->bypass, s->autob, s->fwd, s->fwd_ch,
           s->pl->api_version >= 9 && s->pl->note_on_ex ? (s->mpe_want ? 1 : 0) : -1, (double)pct(s->est),
           (double)pct((uint32_t)s->mean), (double)pct(s->max), (unsigned long)s->overs, (unsigned long)s->misses,
           (unsigned long)s->autocount, (unsigned long)s->qdrop, (double)s->fade,
           (unsigned)slot_mem_len[i], (unsigned)slot_fast_len[i], s->pl->background ? "yes" : "no",
           (unsigned long)s->pl->swap_blocks, (unsigned long)s->bg_calls,
           (unsigned long)(s->bg_calls ? s->bg_cycles / s->bg_calls : 0), (unsigned long)s->bg_max,
           (unsigned long)sw, (unsigned long)late, s->measure);
    APPEND(",silent=%lu,silent_no=%lu/%lu/%lu/%lu", (unsigned long)s->silent_skips, (unsigned long)s->silent_no[0],
           (unsigned long)s->silent_no[1], (unsigned long)s->silent_no[2], (unsigned long)s->silent_no[3]);
    APPEND(",frames_load=%llu,frames_reset=%llu,reset_at=%lld,stream0_y=%lld,marker_y=%lld,reset_frame=%lld,s0_frame=%lld",
           (unsigned long long)frames_snap.load[i], (unsigned long long)frames_snap.reset[i], (long long)s->reset_at,
           (long long)s->stream0_y, (long long)s->marker_y, (long long)s->reset_frame, (long long)s->s0_slot_frame);
    if (s->pl->api_version >= 10 && s->pl->init_ex) {   // API v10: the plugin's status line ("" = none)
        char st[AMYX_DSP_STATUS_MAX];
        dsp_svc_status(&s->svc, st, sizeof st);
        APPEND(",status=%s", st);
    }
    dsp_split_t *sp = s->v6 ? s->sp : NULL;
    if (sp) {   // split slots (4i): est = core 1's share (critical path), est0 = core 0's
        uint32_t nb = sp->n ? sp->n : 1;
        APPEND(",split=%s,est0=%.2f,c0=%.2f,wait=%.2f,part_late=%lu,steals=%lu,split_off=%lu",
               !dsp_split_on ? "off" : sp->serial_only ? "admit_serial" : sp->off ? "serial" : "on",
               (double)pct(s->est0), (double)pct((uint32_t)(sp->c0 / nb)), (double)pct((uint32_t)(sp->wait / nb)),
               (unsigned long)sp->late, (unsigned long)sp->steals, (unsigned long)sp->offs);
    }
}

void amyx_dsp_stats_text(char *out, size_t outlen) {
    size_t n = 0;
    APPEND("dsp=");
    for (int i = 0; i < DSP_SLOTS; i++) {
        dsp_slot_t *s = &dsp_slot[i];
        if (i) APPEND("|");
        if (s->state == SL_EMPTY || !s->pl) { APPEND("-"); continue; }
        APPEND("%s:c%d:%.1f/%.1f:o%lu:m%lu:%s", s->pl->name, s->core ? 1 : 0, (double)pct((uint32_t)s->mean),
               (double)pct(s->max), (unsigned long)s->overs, (unsigned long)s->misses,
               s->autob ? "auto" : s->bypass ? "byp" : "on");
    }
    APPEND(";dsp_total=%.1f/%.1f;dsp_worker=%.1f/%.1f;dsp_miss=%lu;dsp_over=%lu", (double)pct(dsp_total_last),
           (double)pct(dsp_total_max), (double)pct(dsp_worker_last), (double)pct(dsp_worker_max),
           (unsigned long)dsp_worker_misses, (unsigned long)dsp_over_blocks);
}

static void reset_stats(void) {
    for (int i = 0; i < DSP_SLOTS; i++) {
        dsp_slot_t *s = &dsp_slot[i];
        s->max = 0;
        s->overs = s->misses = s->autocount = s->qdrop = 0;
    }
    dsp_total_max = dsp_worker_max = 0;
    dsp_worker_misses = dsp_over_blocks = 0;
}

static int opt_int(const char *t, const char *key, int def) {
    const char *p = strstr(t, key);
    return p ? atoi(p + strlen(key)) : def;
}

int amyx_dsp_ctrl(const char *text, char *out, size_t outlen) {
    size_t n = 0;
    char cmd = text[0];
    const char *t = text[0] ? text + 1 : text;
    while (*t == ' ') t++;
    switch (cmd) {
        case 'L': {   // plugins: name:category:version
            APPEND("n=%lu;plugins=", (unsigned long)(amyx_dsp_registry_n + N_BUILTINS));
            for (uint32_t i = 0; plugin_at(i); i++) {
                const amyx_dsp_plugin_t *p = plugin_at(i);
                APPEND("%s%s:%s:%lu.%lu.%lu", i ? "," : "", p->name, cat_name(p->category),
                       (unsigned long)(p->version >> 16), (unsigned long)((p->version >> 8) & 0xFF),
                       (unsigned long)(p->version & 0xFF));
                const amyx_dsp_profile_t *pr = dsp_find_profile(p->name);
                if (p->background) APPEND(":bg=%lu", (unsigned long)p->swap_blocks);   // background prep, swap after N blocks
                if (p->api_version >= 5) {   // :bus=<in hex>/<out hex> (0 = not declared, 80000000 = none), :lat=<frames>
                    if (p->bus_in || p->bus_out) APPEND(":bus=%lx/%lx", (unsigned long)p->bus_in, (unsigned long)p->bus_out);
                    if (p->latency) APPEND(":lat=%lu", (unsigned long)p->latency);
                }
                APPEND(":fp=%s", plugin_fp_mode(p->name));
                if (p->flags & AMYX_DSP_FLAG_NO_CV_IN) APPEND(":nocv");   // never reads io->cv_in
                if (p->api_version >= 10 && p->init_ex) APPEND(":svc");      // API v10 host services (data files)
                if (pr)   // :prof=<mean>/<p99>/<sp99>/<max>/c<core>/w<wdelay>[/heavy][/spike=<cyc>] (cycles per block;
                {         //  sp99 = the admission value: the stress-phase p99, or p99 when the profile has none)
                    APPEND(":prof=%lu/%lu/%lu/%lu/c%d/w%d%s", (unsigned long)pr->mean, (unsigned long)pr->p99,
                           (unsigned long)dsp_prof_adm(pr), (unsigned long)pr->max, pr->core, pr->wdelay, pr->heavy ? "/heavy" : "");
                    if (pr->spike) APPEND("/spike=%lu", (unsigned long)pr->spike_cyc);
                    if (pr->split)   // /split=<parts>/<part>/<part_sp99>/<mix>/<mix_sp99> (4i)
                        APPEND("/split=%u/%lu/%lu/%lu/%lu", pr->parts, (unsigned long)pr->part,
                               (unsigned long)pr->part_sp99, (unsigned long)pr->mix, (unsigned long)pr->mix_sp99);
                }
            }
            APPEND(";fp=%s;mk_fixed=1", amyx_dsp_fp_global);   // mk_fixed: marker_y from the current block (compare)   // the build's AMYX_DSP_FP_MODE (table | strict | contract | fast)
            APPEND(";profiles=%s;wdelay=%d(%s)", amyx_dsp_profile_file[0] ? amyx_dsp_profile_file : "none",
                   dsp_worker_depth, dsp_wdelay_manual ? "manual" : "profile");
            APPEND(";slots=%d;block=%d;budget=%lu;mem=%u;mem_free=%u;fast=%u;fast_free=%u;psram=%d", DSP_SLOTS, DSP_B,
                   (unsigned long)DSP_BLOCK_CYCLES, (unsigned)mem_total,
                   (unsigned)arena_free_largest(slot_mem_off, slot_mem_len, mem_total), (unsigned)fast_total,
                   (unsigned)arena_free_largest(slot_fast_off, slot_fast_len, fast_total), mem_in_psram);
            return 0;
        }
        case 'I': {   // I <plugin> [<from>]: API v8 param labels, paged (D P is near the reply size already)
            // name=;n=<num_params>;from=;i<k>=<label>,<short label>,<v>:<label>|<v>:<label>...;[next=<k>]
            char pn[40];
            int from = 0;
            sscanf(t, "%39s %d", pn, &from);
            const amyx_dsp_plugin_t *p = dsp_find_plugin(pn);
            if (!p) { snprintf(out, outlen, "error: no plugin '%s'", pn); return -1; }
            if (from < 0) from = 0;
            APPEND("name=%s;n=%lu;from=%d", p->name, (unsigned long)p->num_params, from);
            for (uint32_t k = (uint32_t)from; k < p->num_params; k++) {
                const amyx_dsp_param_info_t *e = amyx_dsp_param_info(p, k);
                char ent[400], a[24], b[24];
                size_t m = 0;
                sanitize(a, e && e->label ? e->label : "", sizeof(a));
                sanitize(b, e && e->short_label ? e->short_label : "", sizeof(b));
                for (char *c = a; *c; c++) if (*c == ',' || *c == '|' || *c == ':') *c = ' ';
                for (char *c = b; *c; c++) if (*c == ',' || *c == '|' || *c == ':') *c = ' ';
                m += (size_t)snprintf(ent + m, sizeof(ent) - m, ";i%lu=%s,%s,", (unsigned long)k, a, b);
                for (uint32_t j = 0; e && e->points && j < e->num_points && m < sizeof(ent) - 40; j++) {
                    char pl[24];
                    sanitize(pl, e->points[j].label, sizeof(pl));
                    for (char *c = pl; *c; c++) if (*c == ',' || *c == '|' || *c == ':') *c = ' ';
                    m += (size_t)snprintf(ent + m, sizeof(ent) - m, "%s%g:%s", j ? "|" : "", (double)e->points[j].value, pl);
                }
                if (n + m + 16 >= outlen) {   // full: the client asks again from here
                    APPEND(";next=%lu", (unsigned long)k);
                    break;
                }
                APPEND("%s", ent);
            }
            return 0;
        }
        case 'P': {   // P <plugin> [<from>]: plugin info + params: pN=name,unit,min,max,def,flags,group,in|out,value
            // paged: params from <from> (default 0) while they fit, then ;next=<k> (the client asks
            // again from there; the plugin fields come with every page)
            char pname[40] = "";
            int from = 0;
            sscanf(t, "%39s %d", pname, &from);
            if (from < 0) from = 0;
            const amyx_dsp_plugin_t *p = dsp_find_plugin(pname);
            if (!p) { snprintf(out, outlen, "error: no plugin '%s'", pname); return -1; }
            char d[96];
            sanitize(d, p->description, sizeof(d));
            APPEND("name=%s;cat=%s;ver=%lu.%lu.%lu;license=%s;desc=%s;api=%lu", p->name, cat_name(p->category),
                   (unsigned long)(p->version >> 16), (unsigned long)((p->version >> 8) & 0xFF),
                   (unsigned long)(p->version & 0xFF), p->license ? p->license : "", d, (unsigned long)p->api_version);
            if (p->api_version >= 10 && p->display_name) {   // API v10
                char dn[AMYX_DSP_DISPLAY_NAME_MAX];
                sanitize(dn, p->display_name, sizeof(dn));
                APPEND(";display=%s", dn);
            }
            APPEND(";events=%s%s%s%s%s%s%s%s", p->note_on ? "n" : "", p->pitch_bend ? "b" : "", p->tempo ? "t" : "",
                   p->midi ? "m" : "", p->param_str ? "s" : "", p->reset ? "r" : "", p->background ? "g" : "",
                   p->api_version >= 9 && p->note_on_ex ? "x" : "");   // x: API v9 per-note events (MPE)
            if (p->background) APPEND(";swap_blocks=%lu", (unsigned long)p->swap_blocks);
            if (amyx_dsp_param_info(p, 0)) APPEND(";info=1");   // API v8 labels: D I <plugin>
            APPEND(";presets=%lu", (unsigned long)p->num_presets);
            for (uint32_t k = 0; k < p->num_presets && p->preset_name; k++) {
                char pn[40];
                sanitize(pn, p->preset_name(k), sizeof(pn));
                APPEND("%s%s", k ? "|" : ":", pn);
            }
            // the current values come from the first loaded instance (get_param, else the host-tracked
            // values); without one the value field is empty
            const dsp_slot_t *inst = NULL;
            for (int i = 0; i < DSP_SLOTS && !inst; i++)
                if (dsp_slot[i].state == SL_ACTIVE && dsp_slot[i].pl == p) inst = &dsp_slot[i];
            if (inst) APPEND(";slot=%d", (int)(inst - dsp_slot));
            APPEND(";np=%lu;from=%d", (unsigned long)p->num_params, from);
            for (uint32_t k = (uint32_t)from; k < p->num_params; k++) {
                const amyx_dsp_param_t *q = &p->params[k];
                char g[16] = "", ent[160];
                if (p->api_version >= 5 && q->group) {
                    sanitize(g, q->group, sizeof(g));
                    for (char *c = g; *c; c++) if (*c == ',') *c = ' ';
                }
                int m = snprintf(ent, sizeof(ent), ";p%lu=%s,%s,%g,%g,%g,%lu,%s,%s,", (unsigned long)k, q->name,
                                 q->unit ? q->unit : "", (double)q->min, (double)q->max, (double)q->def,
                                 (unsigned long)q->flags, g, dsp_param_is_out(p, k) ? "out" : "in");
                if (inst && m > 0 && m < (int)sizeof(ent)) snprintf(ent + m, sizeof(ent) - (size_t)m, "%g", (double)cur_value(inst, k));
                if (n + strlen(ent) + 16 >= outlen) {   // full: the client asks again from here
                    APPEND(";next=%lu", (unsigned long)k);
                    break;
                }
                APPEND("%s", ent);
            }
            return 0;
        }
        case 'S':   // slots
        case 0: {
            bool sampled = dsp_frames_snapshot(&frames_snap);
            for (int i = 0; i < DSP_SLOTS; i++) {
                char b[520];
                slot_text(i, b, sizeof(b));
                APPEND("%s%s", i ? ";" : "", b);
            }
            { uint32_t d[5]; usb_audio_stream_diag(d);
              extern uint32_t s0_idx;
              extern int32_t usb_out_marker;
              APPEND(";s0_idx=%lu;usb_out_marker=%ld", (unsigned long)s0_idx, (long)usb_out_marker);
              APPEND(";usb_out_start=%lu:%lu:%lu:%lu:%lu", (unsigned long)d[0], (unsigned long)d[1], (unsigned long)d[2],
                     (unsigned long)d[3], (unsigned long)d[4]); }
            APPEND(";worker_drops=%lu;worker_skips=%lu;worker_drop_frame=%llu;worker_skip_frame=%llu", (unsigned long)dsp_worker_drops,
                   (unsigned long)dsp_worker_skips, (unsigned long long)dsp_worker_drop_frame,
                   (unsigned long long)dsp_worker_skip_frame);
            APPEND(";usb_out_frames=%llu;block_frame=%llu;frames_sampled=%d;usb_out_pads=%lu:%lu:%lu;usb_out_skips=%lu:%lu:%lu",
                   (unsigned long long)frames_snap.usb_out_frames, (unsigned long long)frames_snap.block_frames,
                   sampled ? 1 : 0, (unsigned long)frames_snap.pads, (unsigned long)frames_snap.pad_frames,
                   (unsigned long)frames_snap.pad_first, (unsigned long)frames_snap.skips,
                   (unsigned long)frames_snap.skip_frames, (unsigned long)frames_snap.skip_first);
            APPEND(";total=%.2f/%.2f;worker=%.2f/%.2f;miss=%lu;over=%lu;cap=%s;bend=%g", (double)pct(dsp_total_last),
                   (double)pct(dsp_total_max), (double)pct(dsp_worker_last), (double)pct(dsp_worker_max),
                   (unsigned long)dsp_worker_misses, (unsigned long)dsp_over_blocks, dsp_cap_dac ? "dac" : "src",
                   (double)dsp_bend_range);
            return 0;
        }
        case 'A': {   // A <slot> <plugin> [core=0|1] [mode=ser|par] [fwd=0|1] [measure=0|1] [mpe=0|1] [<param>=<value> ...]
            int i = slot_arg(&t, out, outlen);
            if (i < 0) return -1;
            char name[32];
            int k = 0;
            while (t[k] && t[k] != ' ' && k < 31) { name[k] = t[k]; k++; }
            name[k] = 0;
            int core = opt_int(t, "core=", -1), fwd = opt_int(t, "fwd=", 0);   // no core= -> the profile's
            int par = strstr(t, "mode=par") != NULL;
            load_opts = t + k;
            int meas = opt_int(t, "measure=", 0);   // profiling: ignore the profile for admission
            int mpe = opt_int(t, "mpe=", 0);        // API v9 plugins: MPE zones on the forwarded MIDI
            int r = load(i, name, core, par, fwd, meas, mpe, out, outlen);
            load_opts = NULL;
            return r;
        }
        case 'U': {
            int i = slot_arg(&t, out, outlen);
            if (i < 0) return -1;
            unload(i);
            snprintf(out, outlen, "ok");
            return 0;
        }
        case 'V':     // V <slot> <param> <value>
        case 'G': {   // G <slot>
            int i = slot_arg(&t, out, outlen);
            if (i < 0) return -1;
            dsp_slot_t *s = &dsp_slot[i];
            if (s->state != SL_ACTIVE) { snprintf(out, outlen, "error: slot %d empty", i); return -1; }
            const amyx_dsp_plugin_t *p = s->pl;
            if (cmd == 'V') {
                char pn[32];
                int k = 0;
                while (t[k] && t[k] != ' ' && t[k] != ',' && k < 31) { pn[k] = t[k]; k++; }
                pn[k] = 0;
                int pi = find_param(p, pn);
                if (pi < 0 || !t[k]) { snprintf(out, outlen, "error: V <slot> <param> <value>"); return -1; }
                if (dsp_param_is_out(p, (uint32_t)pi)) {
                    snprintf(out, outlen, "error: '%s' is an output (read-only) param", p->params[pi].name);
                    return -1;
                }
                set_param(s, pi, strtof(t + k + 1, NULL));
            }
            for (uint32_t k = 0; k < p->num_params; k++) {
                float v = cur_value(s, k);
                char str[32] = "";
                if (p->param_str) p->param_str(s->mem, k, v, str, sizeof(str));   // read-only, control thread
                sanitize(str, str, sizeof(str));
                APPEND("%s%s=%g%s%s", k ? ";" : "", p->params[k].name, (double)v, str[0] ? "|" : "", str);
            }
            if (cmd == 'G' && opt_int(t, "meters=", 0)) {   // @in_l/@in_r/@out_l/@out_r: dBFS, floor -90
                if ((uint32_t)(dsp_blocks - dsp_meter_poll) > (uint32_t)(AMYX_SAMPLE_RATE / DSP_B * 3))
                    for (int q = 0; q < DSP_SLOTS; q++)   // meters were idle: drop stale holds
                        memset(dsp_slot[q].mtr, 0, sizeof(dsp_slot[q].mtr));
                dsp_meter_poll = dsp_blocks;
                static const char *const mn[4] = { "in_l", "in_r", "out_l", "out_r" };
                for (int q = 0; q < 4; q++) {
                    float m = s->mtr[q];
                    float db = m > 3.1623e-5f ? 20.0f * log10f(m) : -90.0f;
                    if (db < -90.0f) db = -90.0f;
                    APPEND(";@%s=%.1f", mn[q], (double)db);
                }
            }
            return 0;
        }
        case 'B':     // B <slot> <0|1>: bypass (0 also clears an auto-bypass)
        case 'F':     // F <slot> <0|1>: forward cable-0 notes/bend/clock/MIDI
        case 'K':     // K <slot> <preset>
        case 'Z': {   // Z <slot>: reset (clear tails)
            int i = slot_arg(&t, out, outlen);
            if (i < 0) return -1;
            dsp_slot_t *s = &dsp_slot[i];
            if (s->state != SL_ACTIVE) { snprintf(out, outlen, "error: slot %d empty", i); return -1; }
            int v = atoi(t);
            if (cmd == 'B') { s->bypass = v ? 1 : 0; if (!v) { s->autob = 0; s->consec = 0; } }
            else if (cmd == 'F') {   // F <slot> <0|1> [channel 1..16] [mpe=0|1]
                s->fwd = v ? 1 : 0;
                const char *c2 = strchr(t, ' ');
                s->fwd_ch = c2 && c2[1] >= '0' && c2[1] <= '9' ? (uint8_t)atoi(c2 + 1) : 0;
                if (s->fwd_ch > 16) s->fwd_ch = 0;
                const char *mp = strstr(t, "mpe=");
                if (mp) {   // API v9 plugins: MPE zones (all channels: the channel filter is ignored)
                    s->mpe_want = atoi(mp + 4) ? 1 : 0;
                    s->mpe_reinit = 1;
                }
                const char *mb = strstr(t, "mpe_bend=");   // the member bend range (0..96, default 48)
                if (mb) {
                    int b = atoi(mb + 9);
                    s->mpe_bend = (uint8_t)(b < 0 ? 0 : b > 96 ? 96 : b);
                    s->mpe_reinit = 1;
                }
            }
            else if (cmd == 'K') {
                if (v < 0 || (uint32_t)v >= s->pl->num_presets || !s->pl->load_preset) {
                    snprintf(out, outlen, "error: preset 0..%ld", (long)s->pl->num_presets - 1);
                    return -1;
                }
                dsp_ev_t e = { .kind = EV_PRESET, .idx = (uint16_t)v };
                dsp_push_ev(s, &e);
            } else {
                dsp_ev_t e = { .kind = EV_RESET };
                dsp_push_ev(s, &e);
            }
            slot_text(i, out, outlen);
            return 0;
        }
        case 'M': {   // M src=cc|nrpn|pb|cv0|cv1,ch=0..16,num=N,slot=S,param=P,lo=..,hi=..,curve=lin|log|sq
            if (!*t) {
                for (int i = 0; i < DSP_MAPS; i++) {
                    dsp_map_t *m = &dsp_map[i];
                    if (!m->used) continue;
                    APPEND("%sm%d=%s/%d/%d>%d.%d[%g,%g,%s]", n ? ";" : "", i, src_names[m->src], m->ch, m->num,
                           m->slot, m->param, (double)m->lo, (double)m->hi, curve_names[m->curve]);
                }
                if (!n) APPEND("none");
                return 0;
            }
            dsp_map_t m = { .used = 1, .src = 0xFF, .curve = DSP_CURVE_LIN, .slot = 0xFF };
            char pname[32] = "";
            bool have_lo = false, have_hi = false;
            char buf[160];
            strncpy(buf, t, sizeof(buf) - 1);
            buf[sizeof(buf) - 1] = 0;
            char *save = NULL;
            for (char *kv = strtok_r(buf, ",; ", &save); kv; kv = strtok_r(NULL, ",; ", &save)) {
                char *e = strchr(kv, '=');
                if (!e) continue;
                *e++ = 0;
                if (!strcmp(kv, "src")) { for (int k = 0; k < DSP_SRC_N; k++) if (!strcmp(e, src_names[k])) m.src = k; }
                else if (!strcmp(kv, "ch")) m.ch = (uint8_t)atoi(e);
                else if (!strcmp(kv, "num")) m.num = (uint16_t)atoi(e);
                else if (!strcmp(kv, "slot")) m.slot = (uint8_t)atoi(e);
                else if (!strcmp(kv, "param")) strncpy(pname, e, sizeof(pname) - 1);
                else if (!strcmp(kv, "lo")) { m.lo = strtof(e, NULL); have_lo = true; }
                else if (!strcmp(kv, "hi")) { m.hi = strtof(e, NULL); have_hi = true; }
                else if (!strcmp(kv, "curve")) { for (int k = 0; k < DSP_CURVE_N; k++) if (!strcmp(e, curve_names[k])) m.curve = k; }
            }
            if (m.src == 0xFF || m.slot >= DSP_SLOTS || dsp_slot[m.slot].state != SL_ACTIVE) {
                snprintf(out, outlen, "error: M src=cc|nrpn|pb|cv0|cv1,ch=,num=,slot=<loaded>,param=,lo=,hi=,curve=lin|log|sq");
                return -1;
            }
            const amyx_dsp_plugin_t *p = dsp_slot[m.slot].pl;
            int pi = find_param(p, pname);
            if (pi < 0) { snprintf(out, outlen, "error: no param '%s'", pname); return -1; }
            if (dsp_param_is_out(p, (uint32_t)pi)) {
                snprintf(out, outlen, "error: '%s' is an output (read-only) param", p->params[pi].name);
                return -1;
            }
            m.param = (uint8_t)pi;
            if (!have_lo) m.lo = p->params[pi].min;
            if (!have_hi) m.hi = p->params[pi].max;
            if (!(have_lo || have_hi) && (p->params[pi].flags & AMYX_DSP_PARAM_LOG)) m.curve = DSP_CURVE_LOG;
            for (int i = 0; i < DSP_MAPS; i++) {
                if (!dsp_map[i].used) {
                    dsp_map[i] = m;
                    snprintf(out, outlen, "ok map=%d", i);
                    return 0;
                }
            }
            snprintf(out, outlen, "error: map table full (%d)", DSP_MAPS);
            return -1;
        }
        case 'X': {   // X <map> | X *
            if (*t == '*') memset(dsp_map, 0, sizeof(dsp_map));
            else {
                int i = atoi(t);
                if (i < 0 || i >= DSP_MAPS) { snprintf(out, outlen, "error: map 0..%d", DSP_MAPS - 1); return -1; }
                dsp_map[i].used = 0;
            }
            snprintf(out, outlen, "ok");
            return 0;
        }
        case 'O': {   // O [cap=src|dac] [bend=<semitones>] [tempo=<bpm>] [delay=auto|on]
            const char *p;
            if ((p = strstr(t, "cap="))) {
                if (!strncmp(p + 4, "dac", 3)) dsp_cap_dac = true;
                else if (!strncmp(p + 4, "src", 3)) dsp_cap_dac = false;
                else { snprintf(out, outlen, "error: cap=src|dac"); return -1; }
            }
            if ((p = strstr(t, "bend="))) dsp_bend_range = strtof(p + 5, NULL);
            if ((p = strstr(t, "wdelay="))) {   // worker deadline: 1 | 2 blocks (manual), auto = from profiles
                if (!strncmp(p + 7, "auto", 4)) dsp_wdelay_manual = 0;
                else {
                    int d = atoi(p + 7);
                    if (d < 1 || d > 2) { snprintf(out, outlen, "error: wdelay=1|2|auto"); return -1; }
                    dsp_wdelay_manual = (uint8_t)d;
                }
                update_wdelay();
            }
            // "delay=" not as part of "wdelay="
            p = NULL;
            for (const char *q = strstr(t, "delay="); q; q = strstr(q + 1, "delay="))
                if (q == t || q[-1] != 'w') { p = q; break; }
            if (p) {
                if (!strncmp(p + 6, "on", 2)) dsp_force_delay = true;
                else if (!strncmp(p + 6, "auto", 4)) dsp_force_delay = false;
                else { snprintf(out, outlen, "error: delay=auto|on"); return -1; }
            }
            if ((p = strstr(t, "bgsync="))) dsp_bg_sync = p[7] == '1';
            if ((p = strstr(t, "silentadc="))) dsp_silent_nobus = p[10] == '0';   // debug: 0 = ignore the ADC busses
            for (const char *q = strstr(t, "silent="); q; q = strstr(q + 1, "silent="))
                if (q == t || q[-1] == ' ' || q[-1] == ';') dsp_silent_off = q[7] == '0';   // debug: 0 = never skip
            if ((p = strstr(t, "wdrop="))) dsp_wdrop = p[6] == '1';
            if ((p = strstr(t, "split="))) {   // voice-parallel split (4i): on (also re-arms tripped slots) | off
                if (!strncmp(p + 6, "on", 2)) {
                    dsp_split_on = true;
                    for (int i = 0; i < DSP_SLOTS; i++)
                        if (dsp_slot[i].sp) { dsp_slot[i].sp->off = 0; dsp_slot[i].sp->consec = 0; }
                } else if (!strncmp(p + 6, "off", 3)) dsp_split_on = false;
                else { snprintf(out, outlen, "error: split=on|off"); return -1; }
            }
            if ((p = strstr(t, "tempo="))) {
                host_tempo = strtof(p + 6, NULL);
                dsp_ev_t e = { .kind = EV_TEMPO, .v = host_tempo };
                for (int i = 0; i < DSP_SLOTS; i++)
                    if (dsp_slot[i].state == SL_ACTIVE) dsp_push_ev(&dsp_slot[i], &e);
            }
            APPEND("cap=%s;bend=%g;tempo=%g;delay=%s;wdelay=%d;wdelay_src=%s;split=%s", dsp_cap_dac ? "dac" : "src",
                   (double)dsp_bend_range, (double)host_tempo, dsp_force_delay ? "on" : "auto", dsp_worker_depth,
                   dsp_wdelay_manual ? "manual" : "profile", dsp_split_on ? "on" : "off");
            return 0;
        }
        case 'Q': {   // Q [n] [calls]: calibration kernel cycles (kernels.c), IRAM and flash copies
            extern int amyx_dsp_kbench(uint32_t n, uint32_t calls, char *out, size_t outlen);
            char *e;
            uint32_t nn = (uint32_t)strtoul(t, &e, 10);
            return amyx_dsp_kbench(nn, (uint32_t)strtoul(e, NULL, 10), out, outlen);
        }
        case 'Y': {   // Y <slot>: debug, first 8 words of the slot's mem as floats/hex
            int i = slot_arg(&t, out, outlen);
            if (i < 0 || !dsp_slot[i].mem) return -1;
            const uint32_t *w = (const uint32_t *)dsp_slot[i].mem;
            for (int k = 0; k < 8; k++) {
                float f;
                memcpy(&f, &w[k], 4);
                APPEND("%s%08lx:%g", k ? ";" : "", (unsigned long)w[k], (double)f);
            }
            return 0;
        }
        case 'T': {   // T fp [n] | T <plugin> <blocks> [split=1] [dump=<block>] [ctx=worker] [<param>=<v>...]
            if (!strstr(t, "ctx=worker")) return test_cmd(t, out, outlen);
            test_args_t a = { t, out, outlen, -1 };
            if (!dsp_run_on_worker(test_on_worker, &a, 60000)) { snprintf(out, outlen, "error: worker busy/timeout"); return -1; }
            return a.ret;
        }
        case 'E':   // E <plugin> <param>: the text of each step of a stepped param (enum labels)
            return enum_cmd(t, out, outlen);
        case 'N': {   // N: memory report -- heaps and task stack high-water marks (free bytes, min ever)
            APPEND("int_free=%u;int_largest=%u;int_min=%u;psram_free=%u;psram_largest=%u",
                   (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
                   (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL),
                   (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL),
                   (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM),
                   (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM));
            static const char *const tn[] = { "audio", "usb", "usb_midi", "din_tx", "din_rx", "console", "cv_read",
                                              "cv_writer", "cv_in", "dsp_worker", "dsp_bg", "dsp_part", "i2c_bg",
                                              "esp_timer", "Tmr Svc", "ipc0", "ipc1", "IDLE0", "IDLE1", "sys_evt",
                                              "main" };
            APPEND(";hwm=");
            bool first = true;
            for (size_t q = 0; q < sizeof(tn) / sizeof(tn[0]); q++) {
                TaskHandle_t h = xTaskGetHandle(tn[q]);
                if (!h) continue;
                APPEND("%s%s:%u", first ? "" : ",", tn[q], (unsigned)uxTaskGetStackHighWaterMark(h));
                first = false;
            }
            return 0;
        }
        case 'W': {   // W | W R: voice-parallel split stats per v6 slot (4i; cycles per block, wake in us)
            if (t[0] == 'R') {
                for (int i = 0; i < DSP_SLOTS; i++)
                    if (dsp_slot[i].sp) dsp_slot[i].sp->reset = 1;
                snprintf(out, outlen, "ok");
                return 0;
            }
            APPEND("split=%s", dsp_split_on ? "on" : "off");
            for (int i = 0; i < DSP_SLOTS; i++) {
                dsp_slot_t *s = &dsp_slot[i];
                if (s->state != SL_ACTIVE || !s->v6) continue;
                uint32_t nb = s->sp->n ? s->sp->n : 1;
                APPEND(";w%d=%s,mode=%s,n=%lu,serial=%lu,parts_c0=%lu,parts_c1=%lu,steals=%lu,late=%lu,offs=%lu,hard=%lu/%lu"
                       ",crit=%lu/%lu,c1=%lu/%lu,c0=%lu/%lu,wait=%lu/%lu,mix=%lu/%lu,wake_us=%lu/%lu",
                       i, s->pl->name, !dsp_split_on ? "off" : s->sp->serial_only ? "admit_serial" : s->sp->off ? "serial" : "split",
                       (unsigned long)s->sp->n, (unsigned long)s->sp->serial, (unsigned long)s->sp->parts_c0,
                       (unsigned long)s->sp->parts_c1, (unsigned long)s->sp->steals, (unsigned long)s->sp->late, (unsigned long)s->sp->offs,
                       (unsigned long)s->sp->hard, (unsigned long)s->sp->hard_max,
                       (unsigned long)(s->sp->crit / nb), (unsigned long)s->sp->crit_max,
                       (unsigned long)(s->sp->c1 / nb), (unsigned long)s->sp->c1_max,
                       (unsigned long)(s->sp->c0 / nb), (unsigned long)s->sp->c0_max,
                       (unsigned long)(s->sp->wait / nb), (unsigned long)s->sp->wait_max,
                       (unsigned long)(s->sp->mix / nb), (unsigned long)s->sp->mix_max,
                       (unsigned long)(s->sp->wake_n ? s->sp->wake / s->sp->wake_n : 0), (unsigned long)s->sp->wake_max);
            }
            return 0;
        }
        case 'H': {   // H [slot] | H R <slot|*>: per-slot cycle stats since the slot's last reset (4g)
            if (t[0] == 'R') {
                const char *a = t + 1;
                while (*a == ' ') a++;
                for (int i = 0; i < DSP_SLOTS; i++) {
                    if (*a != '*' && atoi(a) != i) continue;
                    dsp_slot[i].h_reset = 1;   // the executing thread clears at its next block
                    dsp_slot[i].h_miss = 0;
                    dsp_slot[i].h_swaps0 = swap_counts(&dsp_slot[i], &dsp_slot[i].h_late0);
                }
                snprintf(out, outlen, "ok");
                return 0;
            }
            int only = *t ? atoi(t) : -1;
            for (int i = 0; i < DSP_SLOTS; i++) {
                dsp_slot_t *s = &dsp_slot[i];
                if (s->state == SL_EMPTY || !s->pl || (only >= 0 && i != only)) continue;
                uint32_t hn = s->h_n, p99 = hn ? dsp_hist_p99(s->hist, s->h_max) : 0;
                uint32_t late = 0, sw = swap_counts(s, &late);
                APPEND("%sh%d=%s,core=%d,n=%lu,mean=%lu,p99=%lu,max=%lu,miss=%lu,swaps=%lu,late=%lu,bg_max=%lu",
                       n ? ";" : "", i, s->pl->name,
                       s->core ? 1 : 0, (unsigned long)hn, (unsigned long)(hn ? s->h_sum / hn : 0), (unsigned long)p99,
                       (unsigned long)s->h_max, (unsigned long)s->h_miss, (unsigned long)(sw - s->h_swaps0),
                       (unsigned long)(late - s->h_late0), (unsigned long)s->bg_max);
                dsp_split_t *sp = s->v6 ? s->sp : NULL;
                if (sp && sp->hist) {   // split slots (4i): h<i> mean/p99/max = the core-1 critical path
                    const uint16_t *H = sp->hist;
                    APPEND(",split=%s,c0=%lu/%lu/%lu,part=%lu,part_max=%lu,mix=%lu,mix_max=%lu,wait=%lu,wait_max=%lu"
                           ",part_late=%lu,steals=%lu,split_off=%lu",
                           !dsp_split_on ? "off" : sp->serial_only ? "admit_serial" : sp->off ? "serial" : "on",
                           (unsigned long)(sp->h_n ? sp->h_c0_sum / sp->h_n : 0),
                           (unsigned long)dsp_hist_p99(H + DSP_SH_C0 * DSP_HIST_N, sp->h_c0_max), (unsigned long)sp->h_c0_max,
                           (unsigned long)dsp_hist_p99(H + DSP_SH_PART * DSP_HIST_N, sp->h_part_max), (unsigned long)sp->h_part_max,
                           (unsigned long)dsp_hist_p99(H + DSP_SH_MIX * DSP_HIST_N, sp->h_mix_max), (unsigned long)sp->h_mix_max,
                           (unsigned long)dsp_hist_p99(H + DSP_SH_WAIT * DSP_HIST_N, sp->h_wait_max), (unsigned long)sp->h_wait_max,
                           (unsigned long)sp->h_late, (unsigned long)sp->h_steals, (unsigned long)sp->h_offs);
                }
            }
            APPEND("%sbudget=%lu;rate=%d;block=%d;wdelay=%d", n ? ";" : "", (unsigned long)DSP_BLOCK_CYCLES,
                   (int)AMYX_SAMPLE_RATE, DSP_B, dsp_worker_depth);
            return 0;
        }
        case 'R':
            reset_stats();
            snprintf(out, outlen, "ok");
            return 0;
        default:
            snprintf(out, outlen, "error: D L|P <plugin>|I <plugin> [from]|S|A <slot> <plugin> [core=0|1] [mode=par] [fwd=1] [measure=1] [mpe=1]|W [R]|U|V|G|B|F|K|Z|M|X|O|R");
            return -1;
    }
}
