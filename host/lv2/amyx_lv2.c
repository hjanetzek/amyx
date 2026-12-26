/* amyx_lv2.c -- runs one amyx_dsp plugin (dsp/amyx_dsp.h) as an LV2 plugin (4h).
 * SPDX-License-Identifier: MIT
 *
 * Compiled once per plugin with the plugin's objects linked in:
 *   -DAMYX_LV2_DESC=amyx_dsp_plugin_<name>   the descriptor symbol
 *   -DAMYX_LV2_URI="<plugin URI>"
 *   -DAMYX_LV2_VARIANTS_H="<header>"          optional: the plugin's LV2 variants (amyx_lv2_layout.h),
 *                                              lv2_descriptor(1..): their own URI, ports, fixed params
 * The port layout is amyx_lv2_layout.h (shared with the TTL generator, amyx-dsp lv2).
 *
 * Host model, as the board's slot host (the output is bit-identical with `amyx-dsp offline -n 32`
 * for any host period, given control changes at period starts):
 *   - instantiate: mem_req + zeroed 16-byte aligned memory + init(rate, max_block), max_block =
 *     32 (the board's block; smaller if the host's bufsz:maxBlockLength is).
 *   - host buffers are processed in chunks on a global 32-frame grid (held across run() calls),
 *     so swap_blocks and per-block smoothing (counted in blocks) mean the same time as on the
 *     board; MIDI/time events apply at the start of the first block at or after their frame
 *     (the board's MIDI timing, <= 0.67 ms at 48 kHz), control port changes at the first block
 *     start in the period; events after a period's last block start wait (queued) for the next.
 *   - audio: the LV2 inputs are copied to scratch first (in-place safe), then feed every input
 *     bus (ADC, USB OUT 1..4); the DAC busses are pre-filled with the input (the board's dry
 *     route, insert) for plugins with audio input, with silence for oscillators; the plugin's
 *     "route" param is fixed to its insert value. The LV2 outputs are the DAC busses.
 *   - control ports -> set_param() when the port value changes (first run: only where it differs
 *     from the plugin's current value, get_param, so a default port doesn't touch the plugin).
 *   - MIDI: note on/off (velocity 0 = off), pitch bend x the bend_range port, CC 120/123 ->
 *     all_notes_off, everything else -> midi(); time:Position beatsPerMinute -> tempo().
 *     Plugins with the API v9 per-note events: through the MPE translator (dsp/mpe/amyx_mpe.h;
 *     MPE zones from the MCM, before it a lower zone with 15 members -- plain keyboards play as
 *     before, only bend/pressure/CC 74 on channels 2..16 become per-note expression).
 *   - background() (API v4): with the host's LV2 worker on the worker thread (concurrent with
 *     run, as the contract allows), else synchronously in run() before the next chunk
 *     (deterministic: offline hosts).
 *   - output params -> their mon_ ports (get_param); meters are computed here.
 *   - API v6 parts: num_parts / process_part (in part order, serially) / process_mix instead of
 *     process() (the same output; a thread pool could run the parts later).
 *   - CV (cv_in_1/2, cv_out_1/2, volts): io->cv_in of a block is the mean of the CV input over
 *     the previous block (one block, 0.67 ms, of CV latency; less aliasing than one sample, and
 *     the same for any host period, which a block's own mean -- split over two periods -- would
 *     not be); unconnected inputs read 0 V. io->cv_out is written to the CV outputs, held per
 *     block (NaN = keep the last value; 0 V at the start).
 *   - API v10 host services (plugins with init_ex): dsp/host_posix/amyx_host_svc.c -- files under
 *     $AMYX_DATA_DIR, else ${XDG_DATA_HOME:-~/.local/share}/amyx; shared blocks per process image
 *     (per bundle binary); status -> the host's log (LV2 log feature, else stderr) and the
 *     "status" output port (1 while set). run() is marked as the audio side (services called
 *     there fail and are logged), except the synchronous background() pass without a worker.
 *     The latency port follows latency_now.
 */
#define _POSIX_C_SOURCE 200809L
#include <math.h>
#include <stdatomic.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include <lv2/atom/atom.h>
#include <lv2/atom/util.h>
#include <lv2/buf-size/buf-size.h>
#include <lv2/core/lv2.h>
#include <lv2/log/log.h>
#include <lv2/midi/midi.h>
#include <lv2/options/options.h>
#include <lv2/time/time.h>
#include <lv2/urid/urid.h>
#include <lv2/worker/worker.h>

#include "amyx_host_svc.h"
#include "amyx_lv2_layout.h"
#include "amyx_mpe.h"

#ifndef AMYX_LV2_DESC
#error "define AMYX_LV2_DESC (the plugin descriptor symbol)"
#endif
#ifndef AMYX_LV2_URI
#error "define AMYX_LV2_URI"
#endif

extern const amyx_dsp_plugin_t AMYX_LV2_DESC;
#define P (&AMYX_LV2_DESC)
#define AMYX_LV2_BLOCK 32u   /* the board's block */
#ifndef AMYX_LV2_CV_PARAMS
#define AMYX_LV2_CV_PARAMS 1   /* ports for the board-CV-only params (amyx_lv2_layout.h) */
#endif

#define AMYX_LV2_QUEUE 256   /* events carried to the next block boundary */
typedef struct {
    uint8_t msg[15], len;   /* MIDI (len > 0), else a tempo */
    float tempo;
} pend_t;

typedef struct {
    float level;   /* dBFS */
    uint32_t hold; /* frames left */
} meter_t;

typedef struct {
    void *mem, *fast;
    uint32_t max_block;
    double rate;
    amyx_lv2_layout_t L;
    float *port[AMYX_LV2_MAX_PORTS];
    float last[AMYX_LV2_MAX_PARAMS];   /* the values sent to set_param */
    int first_run;
    float bend;                        /* the last bend, normalized -1..1 */
    float *in_l, *in_r;                /* scratch copies of the inputs (in-place safe) */
    float *zero, *sink[2];
    meter_t m[4];                      /* in L, in R, out L, out R */
    /* features */
    LV2_URID_Map *map;
    LV2_Worker_Schedule *sched;
    LV2_URID midi_event, atom_blank, atom_object, time_position, time_bpm, atom_float, atom_double, atom_int,
        atom_long;
    atomic_int bg_pending;             /* a worker request is queued/running */
    int bg_dirty;                      /* a control call happened since the last background pass */
    uint64_t frame;
    pend_t q[AMYX_LV2_QUEUE];
    uint32_t nq;
    /* CV: the mean of each CV input over a block, summed exactly (double: 32 floats), is
     * io->cv_in for the next block; cv_out is held per block (NaN from the plugin = keep) */
    double cv_sum[2];
    uint32_t cv_cnt;
    float cv_cur[2], cv_hold[2];
    /* API v6 parts: called serially (bit-exact with process()); host-owned scratch */
    float *parts;
    uint32_t part_frames;
    amyx_mpe_t mpe;                    /* API v9: MIDI -> per-note events */
    float mpe_bend;                    /* the mpe_bend_range port value applied (-1: none yet) */
    const amyx_lv2_variant_t *var;     /* NULL: the base plugin */
    /* API v10: the host services (init_ex plugins) */
    amyx_hsvc_t *svc;
    LV2_URID log_note, log_error;
    LV2_Log_Log *log_feature;
    atomic_int status_set;
} inst_t;

#ifdef AMYX_LV2_VARIANTS_H
#include AMYX_LV2_VARIANTS_H   /* amyx_lv2_var[] (0: the base), amyx_lv2_var_uri[], AMYX_LV2_NVAR */
#else
static const amyx_lv2_variant_t amyx_lv2_var[1] = { { NULL, NULL, NULL, 0, NULL } };
static const char *const amyx_lv2_var_uri[1] = { AMYX_LV2_URI };
#define AMYX_LV2_NVAR 1
#endif
static LV2_Descriptor descriptors[AMYX_LV2_NVAR];

static void *amem(size_t n)
{
    size_t sz = (n + 15u) & ~(size_t)15u;
    void *m = aligned_alloc(16, sz ? sz : 16);
    if (m)
        memset(m, 0, sz ? sz : 16);
    return m;
}

/* API v10 status: the host's log (or stderr) and the status port */
static void on_status(void *user, const char *label, const char *text)
{
    inst_t *s = (inst_t *)user;
    atomic_store(&s->status_set, text && *text ? 1 : 0);
    if (!text || !*text)
        return;
    int missing = !strncmp(text, "MISSING", 7) || !strncmp(text, "ERROR", 5);
    if (s->log_feature)
        s->log_feature->printf(s->log_feature->handle, missing ? s->log_error : s->log_note, "amyx %s: %s\n", label,
                               text);
    else
        fprintf(stderr, "amyx %s: %s\n", label, text);
}

static LV2_Handle instantiate(const LV2_Descriptor *d, double rate, const char *bundle, const LV2_Feature *const *f)
{
    (void)d;
    (void)bundle;
    inst_t *s = (inst_t *)calloc(1, sizeof *s);
    if (!s)
        return NULL;
    uint32_t maxb = 0;
    const LV2_Options_Option *opts = NULL;
    for (int i = 0; f && f[i]; i++) {
        if (!strcmp(f[i]->URI, LV2_URID__map))
            s->map = (LV2_URID_Map *)f[i]->data;
        else if (!strcmp(f[i]->URI, LV2_WORKER__schedule))
            s->sched = (LV2_Worker_Schedule *)f[i]->data;
        else if (!strcmp(f[i]->URI, LV2_OPTIONS__options))
            opts = (const LV2_Options_Option *)f[i]->data;
        else if (!strcmp(f[i]->URI, LV2_LOG__log))
            s->log_feature = (LV2_Log_Log *)f[i]->data;
    }
    if (!s->map) {
        free(s);
        return NULL;
    }
    LV2_URID max_len = s->map->map(s->map->handle, LV2_BUF_SIZE__maxBlockLength);
    LV2_URID aint = s->map->map(s->map->handle, LV2_ATOM__Int);
    for (const LV2_Options_Option *o = opts; o && o->key; o++)
        if (o->key == max_len && o->type == aint && o->value)
            maxb = (uint32_t) * (const int32_t *)o->value;
    /* the plugin block: the board's 32 frames (or the host's maxBlockLength if smaller), so the
     * plugin sees what it sees on the board -- swap_blocks and per-block smoothing count blocks
     * -- and the output does not depend on the host's period */
    s->max_block = maxb && maxb < AMYX_LV2_BLOCK ? maxb : AMYX_LV2_BLOCK;
    s->rate = rate;
    amyx_dsp_mem_req_t r = P->mem_req((float)rate, s->max_block);
    s->mem = amem(r.mem);
    s->fast = amem(r.fast_mem);
    s->in_l = (float *)amem(s->max_block * sizeof(float));
    s->in_r = (float *)amem(s->max_block * sizeof(float));
    s->zero = (float *)amem(s->max_block * sizeof(float));
    s->sink[0] = (float *)amem(s->max_block * sizeof(float));
    s->sink[1] = (float *)amem(s->max_block * sizeof(float));
    if (P->init_ex) {   /* API v10: the host services */
        s->svc = (amyx_hsvc_t *)calloc(1, sizeof *s->svc);
        if (s->svc) {
            amyx_hsvc_init(s->svc, NULL, P->name);
            s->svc->on_status = on_status;
            s->svc->user = s;
            if (s->log_feature) {
                s->log_note = s->map->map(s->map->handle, LV2_LOG__Note);
                s->log_error = s->map->map(s->map->handle, LV2_LOG__Error);
            }
        }
    }
    if (!s->mem || !s->fast || !s->in_l || !s->in_r || !s->zero || !s->sink[0] || !s->sink[1] ||
        (P->init_ex && !s->svc) ||
        (s->svc ? P->init_ex(s->mem, s->fast, (float)rate, s->max_block, &s->svc->table)
                : P->init(s->mem, s->fast, (float)rate, s->max_block)) != 0) {
        if (s->svc)
            amyx_hsvc_release(s->svc);
        free(s->svc);
        free(s->mem);
        free(s->fast);
        free(s->in_l);
        free(s->in_r);
        free(s->zero);
        free(s->sink[0]);
        free(s->sink[1]);
        free(s);
        return NULL;
    }
    {
        ptrdiff_t vi = d - descriptors;
        s->var = vi > 0 && vi < (ptrdiff_t)AMYX_LV2_NVAR ? &amyx_lv2_var[vi] : NULL;
    }
    amyx_lv2_layout_v(P, s->mem, AMYX_LV2_CV_PARAMS, s->var, &s->L);
    for (uint32_t i = 0; s->var && i < P->num_params && P->set_param; i++) {   /* a variant's fixed params */
        float v;
        if (amyx_lv2_fixed(s->var, P->params[i].name, &v))
            P->set_param(s->mem, i, v);
    }
    amyx_mpe_init_for(&s->mpe, 1, P, 48.0f);
    s->mpe_bend = -1.0f;
    if (P->max_parts && P->num_parts && P->process_part && P->process_mix && P->max_parts <= AMYX_DSP_MAX_PARTS &&
        P->part_channels && P->part_channels <= AMYX_DSP_MAX_PART_CHANNELS) {
        s->part_frames = (s->max_block + P->part_extra_frames + 3u) & ~3u;
        s->parts = (float *)amem((size_t)P->max_parts * P->part_channels * s->part_frames * sizeof(float));
    }
    if (s->L.route_param >= 0 && P->set_param)
        P->set_param(s->mem, (uint32_t)s->L.route_param, (float)s->L.route_value);
    s->bg_dirty = 1;
    s->first_run = 1;
    s->midi_event = s->map->map(s->map->handle, LV2_MIDI__MidiEvent);
    s->atom_blank = s->map->map(s->map->handle, LV2_ATOM__Blank);
    s->atom_object = s->map->map(s->map->handle, LV2_ATOM__Object);
    s->time_position = s->map->map(s->map->handle, LV2_TIME__Position);
    s->time_bpm = s->map->map(s->map->handle, LV2_TIME__beatsPerMinute);
    s->atom_float = s->map->map(s->map->handle, LV2_ATOM__Float);
    s->atom_double = s->map->map(s->map->handle, LV2_ATOM__Double);
    s->atom_int = aint;
    s->atom_long = s->map->map(s->map->handle, LV2_ATOM__Long);
    for (int k = 0; k < 4; k++)
        s->m[k].level = -60.0f;
    return s;
}

static void connect_port(LV2_Handle h, uint32_t port, void *data)
{
    inst_t *s = (inst_t *)h;
    if (port < AMYX_LV2_MAX_PORTS)
        s->port[port] = (float *)data;
}

static void activate(LV2_Handle h) { (void)h; }

/* background(): synchronously (no worker) or through the worker */
static void kick_background(inst_t *s)
{
    if (!P->background || !s->bg_dirty)
        return;
    s->bg_dirty = 0;
    if (s->sched) {
        if (!atomic_exchange(&s->bg_pending, 1)) {
            char msg = 1;
            s->sched->schedule_work(s->sched->handle, 1, &msg);
        } else {
            s->bg_dirty = 1;   /* still running: ask again next run */
        }
    } else {
        int guard = 0;
        while (P->background(s->mem) && ++guard < 100000) {
        }
    }
}

static LV2_Worker_Status work(LV2_Handle h, LV2_Worker_Respond_Function respond, LV2_Worker_Respond_Handle rh,
                              uint32_t size, const void *data)
{
    (void)respond;
    (void)rh;
    (void)size;
    (void)data;
    inst_t *s = (inst_t *)h;
    int guard = 0;
    while (P->background(s->mem) && ++guard < 100000) {
    }
    atomic_store(&s->bg_pending, 0);
    return LV2_WORKER_SUCCESS;
}

static LV2_Worker_Status work_response(LV2_Handle h, uint32_t size, const void *body)
{
    (void)h;
    (void)size;
    (void)body;
    return LV2_WORKER_SUCCESS;
}

static float bend_range(inst_t *s)
{
    return s->L.bend_range >= 0 && s->port[s->L.bend_range] ? *s->port[s->L.bend_range] : 2.0f;
}

/* API v9: the translator's outputs */
static void mx_on(void *c, const amyx_dsp_note_t *e) { P->note_on_ex(((inst_t *)c)->mem, e); }
static void mx_off(void *c, const amyx_dsp_note_t *e)
{
    if (P->note_off_ex)
        P->note_off_ex(((inst_t *)c)->mem, e);
}
static void mx_expr(void *c, int32_t id, uint32_t k, float v)
{
    if (P->note_expr)
        P->note_expr(((inst_t *)c)->mem, id, k, v);
}
static void mx_bend(void *c, float b)
{
    inst_t *s = (inst_t *)c;
    s->bend = b;
    if (P->pitch_bend)
        P->pitch_bend(s->mem, b * bend_range(s));
}
static void mx_all_off(void *c)
{
    if (P->all_notes_off)
        P->all_notes_off(((inst_t *)c)->mem);
}
static void mx_midi(void *c, const uint8_t *m, uint32_t n)
{
    if (P->midi)
        P->midi(((inst_t *)c)->mem, m, n);
}

static void midi(inst_t *s, const uint8_t *m, uint32_t n)
{
    if (!n)
        return;
    if (P->note_on_ex) {
        const amyx_mpe_out_t o = { s, mx_on, mx_off, mx_expr, mx_bend, mx_all_off, mx_midi };
        amyx_mpe_midi(&s->mpe, m, n, &o);
        s->bg_dirty = 1;
        return;
    }
    uint8_t st = m[0] & 0xF0;
    if (st == 0x90 && n >= 3 && m[2] > 0) {
        if (P->note_on)
            P->note_on(s->mem, m[1], (float)m[2] / 127.0f);
    } else if (st == 0x80 || (st == 0x90 && n >= 3)) {
        if (P->note_off)
            P->note_off(s->mem, m[1]);
    } else if (st == 0xE0 && n >= 3) {
        float b = ((float)(m[1] | m[2] << 7) - 8192.0f) / 8192.0f;
        s->bend = b;
        if (P->pitch_bend)
            P->pitch_bend(s->mem, b * bend_range(s));
    } else if (st == 0xB0 && n >= 3 && (m[1] == 120 || m[1] == 123) && P->all_notes_off) {
        P->all_notes_off(s->mem);
    } else if (P->midi) {
        P->midi(s->mem, m, n);
    }
    s->bg_dirty = 1;
}

static void position(inst_t *s, const LV2_Atom_Object *obj)
{
    const LV2_Atom *bpm = NULL;
    lv2_atom_object_get(obj, s->time_bpm, &bpm, 0);
    if (!bpm || !P->tempo)
        return;
    float v = bpm->type == s->atom_float    ? ((const LV2_Atom_Float *)bpm)->body
              : bpm->type == s->atom_double ? (float)((const LV2_Atom_Double *)bpm)->body
                                            : 0.0f;
    if (v > 0.0f)
        P->tempo(s->mem, v);
}

static void apply_event(inst_t *s, const LV2_Atom_Event *ev)
{
    if (ev->body.type == s->midi_event) {
        midi(s, (const uint8_t *)LV2_ATOM_BODY_CONST(&ev->body), ev->body.size);
    } else if (ev->body.type == s->atom_object || ev->body.type == s->atom_blank) {
        const LV2_Atom_Object *obj = (const LV2_Atom_Object *)&ev->body;
        if (obj->body.otype == s->time_position)
            position(s, obj);
    }
}

static float peak_db(const float *x, uint32_t n)
{
    float p = 0.0f;
    for (uint32_t i = 0; i < n; i++) {
        float a = fabsf(x[i]);
        if (a > p)
            p = a;
    }
    return p > 1e-6f ? 20.0f * log10f(p) : -120.0f;
}

static void meter(inst_t *s, meter_t *m, const float *x, uint32_t n)
{
    float db = peak_db(x, n);
    if (db >= m->level) {
        m->level = db;
        m->hold = (uint32_t)(0.3 * s->rate);
    } else if (m->hold > n) {
        m->hold -= n;
    } else {
        m->hold = 0;
        m->level -= 60.0f * (float)n / (float)s->rate;
        if (m->level < db)
            m->level = db;
    }
    if (m->level < -60.0f)
        m->level = -60.0f;
}

static void process_chunk(inst_t *s, uint32_t off, uint32_t n)
{
    const amyx_lv2_layout_t *L = &s->L;
    const float *il = s->zero, *ir = s->zero;
    if (L->in_l >= 0 && s->port[L->in_l] && s->port[L->in_r]) {
        memcpy(s->in_l, s->port[L->in_l] + off, n * sizeof(float));
        memcpy(s->in_r, s->port[L->in_r] + off, n * sizeof(float));
        il = s->in_l;
        ir = s->in_r;
    }
    float *ol = s->port[L->out_l] + off, *orr = s->port[L->out_r] + off;
    amyx_dsp_io_t io;
    memset(&io, 0, sizeof io);
    io.in[AMYX_DSP_IN_ADC_L] = il;
    io.in[AMYX_DSP_IN_ADC_R] = ir;
    io.in[AMYX_DSP_IN_USB_1] = il;
    io.in[AMYX_DSP_IN_USB_2] = ir;
    io.in[AMYX_DSP_IN_USB_3] = il;
    io.in[AMYX_DSP_IN_USB_4] = ir;
    memcpy(ol, il, n * sizeof(float));   /* the dry pre-fill (insert) / silence */
    memcpy(orr, ir, n * sizeof(float));
    io.out[AMYX_DSP_OUT_DAC_L] = ol;
    io.out[AMYX_DSP_OUT_DAC_R] = orr;
    memcpy(s->sink[0], il, n * sizeof(float));   /* USB IN: as the board, ignored here */
    memcpy(s->sink[1], ir, n * sizeof(float));
    io.out[AMYX_DSP_OUT_USB_IN_1] = s->sink[0];
    io.out[AMYX_DSP_OUT_USB_IN_2] = s->sink[1];
    if (P->flags & AMYX_DSP_FLAG_NO_CV_IN) {   /* the plugin never reads cv_in: no averaging */
        io.cv_in[0] = io.cv_in[1] = 0.0f;
    } else if (s->frame % s->max_block == 0 && s->cv_cnt) {   /* a block start: the last block's mean */
        for (int c = 0; c < 2; c++) {
            s->cv_cur[c] = (float)(s->cv_sum[c] / (double)s->cv_cnt) * AMYX_LV2_CV_IN_VOLTS;   /* -1..1 -> volts */
            s->cv_sum[c] = 0.0;
        }
        s->cv_cnt = 0;
    }
    for (int c = 0; c < 2 && !(P->flags & AMYX_DSP_FLAG_NO_CV_IN); c++) {
        const float *x = L->cv_in[c] >= 0 ? s->port[L->cv_in[c]] : NULL;
        io.cv_in[c] = s->cv_cur[c];
        if (x)   /* unconnected: 0 V */
            for (uint32_t i = 0; i < n; i++)
                s->cv_sum[c] += (double)x[off + i];
    }
    if (!(P->flags & AMYX_DSP_FLAG_NO_CV_IN))
        s->cv_cnt += n;
    io.cv_out[0] = io.cv_out[1] = NAN;
    io.n = n;
    io.frame = s->frame;
    if (L->mon_in_l >= 0) {
        meter(s, &s->m[0], il, n);
        meter(s, &s->m[1], ir, n);
    }
    if (s->parts) {   /* API v6: num_parts, the parts in order, the mix */
        float *ch[AMYX_DSP_MAX_PARTS][AMYX_DSP_MAX_PART_CHANNELS];
        float *const *sp[AMYX_DSP_MAX_PARTS];
        uint32_t k = P->num_parts(s->mem, &io);
        if (k > P->max_parts)
            k = P->max_parts;
        for (uint32_t v = 0; v < k; v++) {
            for (uint32_t c = 0; c < P->part_channels; c++)
                ch[v][c] = s->parts + ((size_t)v * P->part_channels + c) * s->part_frames;
            sp[v] = ch[v];
            P->process_part(s->mem, &io, v, sp[v]);
        }
        P->process_mix(s->mem, &io, (float *const *const *)sp, NULL, k);
    } else {
        P->process(s->mem, &io);
    }
    for (int c = 0; c < 2; c++) {
        float *y = L->cv_out[c] >= 0 ? s->port[L->cv_out[c]] : NULL;
        if (!isnan(io.cv_out[c]))
            s->cv_hold[c] = io.cv_out[c];
        if (y)
            for (uint32_t i = 0; i < n; i++)
                y[off + i] = s->cv_hold[c];
    }
    meter(s, &s->m[2], ol, n);
    meter(s, &s->m[3], orr, n);
    s->frame += n;
}

/* control ports -> set_param (at a block boundary) */
static void apply_controls(inst_t *s)
{
    const amyx_lv2_layout_t *L = &s->L;
    for (uint32_t i = 0; i < P->num_params && i < AMYX_LV2_MAX_PARAMS; i++) {
        int32_t pi = L->param_port[i];
        if (pi < 0 || (P->params[i].flags & AMYX_DSP_PARAM_OUTPUT) || !s->port[pi])
            continue;
        float v = *s->port[pi];
        float cur = s->first_run ? (P->get_param ? P->get_param(s->mem, i) : P->params[i].def) : s->last[i];
        if (v != cur) {
            if (P->set_param)
                P->set_param(s->mem, i, v);
            s->bg_dirty = 1;
        }
        s->last[i] = v;
    }
    s->first_run = 0;
    /* the MPE member bend range: on a port change (an RPN 0 overrides it until the next one) */
    if (L->mpe_bend_range >= 0 && s->port[L->mpe_bend_range] && *s->port[L->mpe_bend_range] != s->mpe_bend) {
        s->mpe_bend = *s->port[L->mpe_bend_range];
        amyx_mpe_set_bend_range(&s->mpe, s->mpe_bend < 0.0f ? 0.0f : s->mpe_bend > 96.0f ? 96.0f : s->mpe_bend);
    }
}

/* an event after the period's last block boundary: kept for the next boundary (next run) */
static void queue_event(inst_t *s, const LV2_Atom_Event *ev)
{
    if (s->nq >= AMYX_LV2_QUEUE) {
        apply_event(s, ev);   /* full: apply now (early by < 1 block) */
        return;
    }
    pend_t *q = &s->q[s->nq];
    q->tempo = 0.0f;
    q->len = 0;
    if (ev->body.type == s->midi_event) {
        uint32_t n = ev->body.size < sizeof q->msg ? ev->body.size : (uint32_t)sizeof q->msg;
        memcpy(q->msg, LV2_ATOM_BODY_CONST(&ev->body), n);
        q->len = (uint8_t)n;
    } else if (ev->body.type == s->atom_object || ev->body.type == s->atom_blank) {
        const LV2_Atom_Object *obj = (const LV2_Atom_Object *)&ev->body;
        const LV2_Atom *bpm = NULL;
        if (obj->body.otype != s->time_position)
            return;
        lv2_atom_object_get(obj, s->time_bpm, &bpm, 0);
        if (!bpm)
            return;
        q->tempo = bpm->type == s->atom_float    ? ((const LV2_Atom_Float *)bpm)->body
                   : bpm->type == s->atom_double ? (float)((const LV2_Atom_Double *)bpm)->body
                                                 : 0.0f;
        if (q->tempo <= 0.0f)
            return;
    } else {
        return;
    }
    s->nq++;
}

static void apply_queue(inst_t *s)
{
    for (uint32_t k = 0; k < s->nq; k++) {
        if (s->q[k].len)
            midi(s, s->q[k].msg, s->q[k].len);
        else if (s->q[k].tempo > 0.0f && P->tempo)
            P->tempo(s->mem, s->q[k].tempo);
    }
    s->nq = 0;
}

static void run(LV2_Handle h, uint32_t nframes)
{
    inst_t *s = (inst_t *)h;
    const amyx_lv2_layout_t *L = &s->L;
    /* chunks on the global grid of max_block frames (the board's blocks, held across run()
     * calls by s->frame). Control changes, MIDI and time events apply at a block boundary: the
     * first one at or after their frame (events) or after the period start (controls) -- as the
     * board, which applies them per block, and as `amyx-dsp offline`. Events after the period's
     * last boundary wait for the next one, in the next run */
    const LV2_Atom_Sequence *seq = L->midi_in >= 0 ? (const LV2_Atom_Sequence *)s->port[L->midi_in] : NULL;
    const LV2_Atom_Event *ev = seq ? lv2_atom_sequence_begin(&seq->body) : NULL;
    uint32_t pos = 0;
    int ctl_done = 0;
    amyx_hsvc_audio_enter();   /* API v10: no host services from the audio side */
    while (pos < nframes) {
        if (s->frame % s->max_block == 0) {
            if (!ctl_done) {
                apply_controls(s);
                ctl_done = 1;
            }
            apply_queue(s);
            while (ev && !lv2_atom_sequence_is_end(&seq->body, seq->atom.size, ev) &&
                   ev->time.frames <= (int64_t)pos) {
                apply_event(s, ev);
                ev = lv2_atom_sequence_next(ev);
            }
            amyx_hsvc_audio_leave();   /* background() may use them (synchronous without a worker) */
            kick_background(s);
            amyx_hsvc_audio_enter();
        }
        uint32_t n = s->max_block - (uint32_t)(s->frame % s->max_block);
        if (n > nframes - pos)
            n = nframes - pos;
        process_chunk(s, pos, n);
        pos += n;
    }
    while (ev && !lv2_atom_sequence_is_end(&seq->body, seq->atom.size, ev)) {
        queue_event(s, ev);
        ev = lv2_atom_sequence_next(ev);
    }
    /* outputs */
    for (uint32_t i = 0; i < P->num_params && i < AMYX_LV2_MAX_PARAMS; i++)
        if ((P->params[i].flags & AMYX_DSP_PARAM_OUTPUT) && L->param_port[i] >= 0 && s->port[L->param_port[i]])
            *s->port[L->param_port[i]] = P->get_param ? P->get_param(s->mem, i) : 0.0f;
    const int32_t mp[4] = {L->mon_in_l, L->mon_in_r, L->mon_out_l, L->mon_out_r};
    for (int k = 0; k < 4; k++)
        if (mp[k] >= 0 && s->port[mp[k]])
            *s->port[mp[k]] = s->m[k].level > 6.0f ? 6.0f : s->m[k].level;
    if (L->latency >= 0 && s->port[L->latency])
        *s->port[L->latency] = (float)amyx_dsp_latency(P, s->mem);
    if (L->status >= 0 && s->port[L->status])
        *s->port[L->status] = (float)atomic_load(&s->status_set);
    amyx_hsvc_audio_leave();
}

static void deactivate(LV2_Handle h) { (void)h; }

static void cleanup(LV2_Handle h)
{
    inst_t *s = (inst_t *)h;
    /* the host doesn't call cleanup concurrently with work(); a request it never ran stays
     * pending -- don't wait for it forever */
    for (int i = 0; i < 2000 && atomic_load(&s->bg_pending); i++)
        nanosleep(&(struct timespec){0, 1000000}, NULL);
    free(s->mem);
    free(s->fast);
    free(s->in_l);
    free(s->in_r);
    free(s->zero);
    free(s->sink[0]);
    free(s->sink[1]);
    free(s->parts);
    if (s->svc)
        amyx_hsvc_release(s->svc);   /* the shared blocks it still holds */
    free(s->svc);
    free(s);
}

static const void *extension_data(const char *uri)
{
    static const LV2_Worker_Interface worker = {work, work_response, NULL};
    if (!strcmp(uri, LV2_WORKER__interface) && P->background)
        return &worker;
    return NULL;
}

/* 0: the base plugin, 1..: its variants (the same code; instantiate tells them apart by the
 * descriptor) */
LV2_SYMBOL_EXPORT const LV2_Descriptor *lv2_descriptor(uint32_t index)
{
    if (index >= AMYX_LV2_NVAR)
        return NULL;
    LV2_Descriptor *d = &descriptors[index];
    if (!d->URI) {
        LV2_Descriptor t = {amyx_lv2_var_uri[index], instantiate, connect_port, activate, run,
                            deactivate, cleanup, extension_data};
        *d = t;
    }
    return d;
}
