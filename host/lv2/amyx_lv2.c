/* amyx_lv2.c -- runs one amyx_dsp plugin (tulip/amyboard/dsp/amyx_dsp.h) as an LV2 plugin (4h).
 * SPDX-License-Identifier: MIT
 *
 * Compiled once per plugin with the plugin's objects linked in:
 *   -DAMYX_LV2_DESC=amyx_dsp_plugin_<name>   the descriptor symbol
 *   -DAMYX_LV2_URI="<plugin URI>"
 * The port layout is amyx_lv2_layout.h (shared with the TTL generator, amyx-dsp lv2).
 *
 * Host model, as the board's slot host (the output is bit-identical with `amyx-dsp offline -n 32`
 * for any host period, given control changes at period starts):
 *   - instantiate: mem_req + zeroed 16-byte aligned memory + init(rate, max_block), max_block =
 *     32 (the board's block; smaller if the host's bufsz:maxBlockLength is).
 *   - host buffers are processed in chunks on a global 32-frame grid (held across run() calls),
 *     so swap_blocks and per-block smoothing (counted in blocks) mean the same time as on the
 *     board; MIDI/time events apply at the start of the first block at or after their frame
 *     (the board's MIDI timing, <= 0.67 ms at 48 kHz).
 *   - audio: the LV2 inputs are copied to scratch first (in-place safe), then feed every input
 *     bus (ADC, USB OUT 1..4); the DAC busses are pre-filled with the input (the board's dry
 *     route, insert) for plugins with audio input, with silence for oscillators; the plugin's
 *     "route" param is fixed to its insert value. The LV2 outputs are the DAC busses.
 *   - control ports -> set_param() when the port value changes (first run: only where it differs
 *     from the plugin's current value, get_param, so a default port doesn't touch the plugin).
 *   - MIDI: note on/off (velocity 0 = off), pitch bend x the bend_range port, CC 120/123 ->
 *     all_notes_off, everything else -> midi(); time:Position beatsPerMinute -> tempo().
 *   - background() (API v4): with the host's LV2 worker on the worker thread (concurrent with
 *     run, as the contract allows), else synchronously in run() before the next chunk
 *     (deterministic: offline hosts).
 *   - output params -> their mon_ ports (get_param); meters are computed here.
 */
#include <math.h>
#include <stdatomic.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include <lv2/atom/atom.h>
#include <lv2/atom/util.h>
#include <lv2/buf-size/buf-size.h>
#include <lv2/core/lv2.h>
#include <lv2/midi/midi.h>
#include <lv2/options/options.h>
#include <lv2/time/time.h>
#include <lv2/urid/urid.h>
#include <lv2/worker/worker.h>

#include "amyx_lv2_layout.h"

#ifndef AMYX_LV2_DESC
#error "define AMYX_LV2_DESC (the plugin descriptor symbol)"
#endif
#ifndef AMYX_LV2_URI
#error "define AMYX_LV2_URI"
#endif

extern const amyx_dsp_plugin_t AMYX_LV2_DESC;
#define P (&AMYX_LV2_DESC)
#define AMYX_LV2_BLOCK 32u   /* the board's block */

typedef struct {
    float level;   /* dBFS */
    uint32_t hold; /* frames left */
} meter_t;

typedef struct {
    void *mem, *fast;
    uint32_t max_block;
    double rate;
    amyx_lv2_layout_t L;
    float *port[128];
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
} inst_t;

static void *amem(size_t n)
{
    size_t sz = (n + 15u) & ~(size_t)15u;
    void *m = aligned_alloc(16, sz ? sz : 16);
    if (m)
        memset(m, 0, sz ? sz : 16);
    return m;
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
    if (!s->mem || !s->fast || !s->in_l || !s->in_r || !s->zero || !s->sink[0] || !s->sink[1] ||
        P->init(s->mem, s->fast, (float)rate, s->max_block) != 0) {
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
    amyx_lv2_layout(P, s->mem, &s->L);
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
    if (port < 128)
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

static void midi(inst_t *s, const uint8_t *m, uint32_t n)
{
    if (!n)
        return;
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
        float range = s->L.bend_range >= 0 && s->port[s->L.bend_range] ? *s->port[s->L.bend_range] : 2.0f;
        if (P->pitch_bend)
            P->pitch_bend(s->mem, b * range);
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
    io.cv_out[0] = io.cv_out[1] = NAN;
    io.n = n;
    io.frame = s->frame;
    if (L->mon_in_l >= 0) {
        meter(s, &s->m[0], il, n);
        meter(s, &s->m[1], ir, n);
    }
    P->process(s->mem, &io);
    meter(s, &s->m[2], ol, n);
    meter(s, &s->m[3], orr, n);
    s->frame += n;
}

static void run(LV2_Handle h, uint32_t nframes)
{
    inst_t *s = (inst_t *)h;
    const amyx_lv2_layout_t *L = &s->L;
    /* control ports -> set_param */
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
    /* events and audio: chunks on the global grid of max_block frames (the board's blocks, held
     * across run() calls by s->frame); an event applies before the first chunk that starts at
     * or after its frame -- as the board, which applies MIDI at block boundaries, and as
     * `amyx-dsp offline` */
    const LV2_Atom_Sequence *seq = L->midi_in >= 0 ? (const LV2_Atom_Sequence *)s->port[L->midi_in] : NULL;
    const LV2_Atom_Event *ev = seq ? lv2_atom_sequence_begin(&seq->body) : NULL;
    uint32_t pos = 0;
    while (pos < nframes) {
        while (ev && !lv2_atom_sequence_is_end(&seq->body, seq->atom.size, ev) &&
               ev->time.frames <= (int64_t)pos) {
            apply_event(s, ev);
            ev = lv2_atom_sequence_next(ev);
        }
        kick_background(s);
        uint32_t n = s->max_block - (uint32_t)(s->frame % s->max_block);
        if (n > nframes - pos)
            n = nframes - pos;
        process_chunk(s, pos, n);
        pos += n;
    }
    /* events inside the last chunk: they belong to the next boundary, which is the next run's
     * first chunk -- apply them now */
    while (ev && !lv2_atom_sequence_is_end(&seq->body, seq->atom.size, ev)) {
        apply_event(s, ev);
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
        *s->port[L->latency] = (float)P->latency;
}

static void deactivate(LV2_Handle h) { (void)h; }

static void cleanup(LV2_Handle h)
{
    inst_t *s = (inst_t *)h;
    while (atomic_load(&s->bg_pending)) {
    }
    free(s->mem);
    free(s->fast);
    free(s->in_l);
    free(s->in_r);
    free(s->zero);
    free(s->sink[0]);
    free(s->sink[1]);
    free(s);
}

static const void *extension_data(const char *uri)
{
    static const LV2_Worker_Interface worker = {work, work_response, NULL};
    if (!strcmp(uri, LV2_WORKER__interface) && P->background)
        return &worker;
    return NULL;
}

static const LV2_Descriptor descriptor = {AMYX_LV2_URI, instantiate, connect_port, activate, run,
                                          deactivate, cleanup, extension_data};

LV2_SYMBOL_EXPORT const LV2_Descriptor *lv2_descriptor(uint32_t index)
{
    return index == 0 ? &descriptor : NULL;
}
