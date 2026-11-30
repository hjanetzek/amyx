/* logue_adapter.c -- see logue_adapter.h. SPDX-License-Identifier: MIT */
#include "logue_adapter.h"

#include <math.h>
#include <stdio.h>
#ifdef AMYX_LOGUE_PROBE
#include <stdlib.h>
#endif
#include <string.h>

/* the osc runtime context (unit_osc.h); declared here to keep the SDK's osc_api.h (inline
 * LUT helpers, C++-ish) out of this C file. Layout as platform/nts-1_mkii/common/unit_osc.h. */
typedef struct {
    int32_t shape_lfo;
    uint16_t pitch;
    uint16_t cutoff;
    uint16_t resonance;
    uint8_t amp_eg_phase;
    uint8_t amp_eg_state : 3;
    uint8_t padding0 : 5;
    void (*notify_input_usage)(uint8_t);
} amyx_logue_osc_ctx_t;

typedef struct {
    const amyx_logue_unit_t *u;
    unit_runtime_desc_t desc;
    amyx_logue_osc_ctx_t ctx;
    uint8_t *arena;
    uint32_t arena_size, arena_used;
    float *ibuf, *obuf;      /* interleaved, 2 * max_block */
    uint32_t max_block;
    int route;
    float vals[AMYX_LOGUE_MAX_PARAMS + 1];   /* the set values (get_param), + route */
    uint8_t notes[16];
    int nnotes;
    float vel, env, env_att, env_rel, bend;
    int pend_note;           /* a note-on deferred to the next process() (-1 = none): several in one
                              * block are coalesced to the last (logue units are mono; e.g. pluck's
                              * note-on fills its string with noise, 4 at once = >1 ESP block) */
    uint8_t pend_vel;
    float retune;            /* osc: context pitch offset (1/256 semitone) when the unit runs at
                              * another rate than the host (forced_48k on a 44.1 kHz host) */
} st_t;

static void flush_note_on(st_t *s);

#define ST_SIZE ((sizeof(st_t) + 15u) & ~(size_t)15u)

/* sdram_alloc has no context argument: the instance being initialized (see the header) */
static st_t *g_init_st;
#ifdef AMYX_LOGUE_PROBE
/* probe mode (host only: the build-time probe, the dlopen front end): count, back with
 * calloc, free after teardown */
static int g_probe;
static uint32_t g_probe_bytes;
static void *g_probe_ptr[16];
static int g_probe_n;
#endif

static uint8_t *hook_sdram_alloc(size_t size)
{
    size = (size + 15u) & ~(size_t)15u;
#ifdef AMYX_LOGUE_PROBE
    if (g_probe) {
        g_probe_bytes += (uint32_t)size;
        void *p = calloc(1, size);
        if (g_probe_n < 16)
            g_probe_ptr[g_probe_n++] = p;
        return (uint8_t *)p;
    }
#endif
    st_t *s = g_init_st;
    if (!s || s->arena_used + size > s->arena_size)
        return NULL;
    uint8_t *p = s->arena + s->arena_used;
    s->arena_used += (uint32_t)size;
    return p;
}
static void hook_sdram_free(const uint8_t *m) { (void)m; }
static size_t hook_sdram_avail(void) { return g_init_st ? g_init_st->arena_size - g_init_st->arena_used : (size_t)64 << 20; }
static void hook_notify_input(uint8_t x) { (void)x; }

int amyx_logue_no_atexit(void (*fn)(void)) { (void)fn; return 0; }
int amyx_logue_no_cxa_atexit(void (*fn)(void *), void *arg, void *dso) { (void)fn; (void)arg; (void)dso; return 0; }

static void rt_reset(const amyx_logue_unit_t *u)
{
    if (u->rt_reset_osc)
        u->rt_reset_osc();
    if (u->rt_reset_fx)
        u->rt_reset_fx();
}

static void fill_desc(st_t *s, const amyx_logue_unit_t *u, uint32_t max_block, uint32_t unit_sr)
{
    memset(&s->desc, 0, sizeof s->desc);
    s->desc.target = u->header->target;
    s->desc.api = UNIT_API_VERSION;
    s->desc.samplerate = unit_sr;
    s->desc.frames_per_buffer = (uint16_t)max_block;
    s->desc.input_channels = (uint8_t)u->in_ch;
    s->desc.output_channels = (uint8_t)u->out_ch;
    s->desc.hooks.runtime_context = &s->ctx;
    s->desc.hooks.sdram_alloc = hook_sdram_alloc;
    s->desc.hooks.sdram_free = hook_sdram_free;
    s->desc.hooks.sdram_avail = hook_sdram_avail;
    memset(&s->ctx, 0, sizeof s->ctx);
    s->ctx.pitch = 60u << 8;
    s->ctx.notify_input_usage = hook_notify_input;
}

amyx_dsp_mem_req_t amyx_logue_mem_req(const amyx_logue_unit_t *u, float sr, uint32_t max_block)
{
    (void)sr;
    amyx_dsp_mem_req_t r = { ST_SIZE + 2u * 2u * max_block * sizeof(float) + u->sdram_need + 64u, 0 };
    return r;
}

int amyx_logue_init(const amyx_logue_unit_t *u, void *mem, void *fast_mem, float sr, uint32_t max_block)
{
    (void)fast_mem;
    st_t *s = (st_t *)mem;
    memset(s, 0, sizeof *s);
    s->pend_note = -1;
    s->u = u;
    s->max_block = max_block;
    uint8_t *p = (uint8_t *)mem + ST_SIZE;
    s->ibuf = (float *)p;
    s->obuf = s->ibuf + 2u * max_block;
    s->arena = p + 2u * 2u * max_block * sizeof(float);
    s->arena_size = u->sdram_need + 64u;
    s->env_att = 1.0f - expf(-1.0f / (0.002f * sr));
    s->env_rel = 1.0f - expf(-1.0f / (0.05f * sr));
    /* the unit's rate: 48000 on a 48 kHz host (the logue platform's own rate), else the probed
     * run_sr (44100, or 48000 for units that refuse 44100) */
    uint32_t unit_sr = fabsf(sr - 48000.0f) < 1.0f ? 48000u : u->run_sr;
    /* a constant for the one real case: libm's log2f may differ in the last bit between glibc
     * and newlib, which would break host/board parity */
    if (fabsf((float)unit_sr - sr) < 1.0f)
        s->retune = 0.0f;
    else if (unit_sr == 48000u && fabsf(sr - 44100.0f) < 1.0f)
        s->retune = 375.7884f;   /* 12 * log2(48000 / 44100) * 256 */
    else
        s->retune = 12.0f * log2f((float)unit_sr / sr) * 256.0f;
    fill_desc(s, u, max_block, unit_sr);
    if (u->state_start && u->snap && u->snap_done && u->state_end > u->state_start) {
        size_t len = (size_t)(u->state_end - u->state_start);
        size_t blen = u->bss_start && u->bss_end > u->bss_start ? (size_t)(u->bss_end - u->bss_start) : 0;
        if (!*u->snap_done) {   /* first init: the boot state (data, then the zero-initialized part) */
            memcpy(u->snap, u->state_start, len);
            if (blen)
                memcpy(u->snap + len, u->bss_start, blen);
            *u->snap_done = 1;
        } else {
            memcpy(u->state_start, u->snap, len);
            if (blen)
                memcpy(u->bss_start, u->snap + len, blen);
        }
    } else {
        rt_reset(u);
    }
    g_init_st = s;
    int8_t e = u->init(&s->desc);
    g_init_st = NULL;
    if (e != k_unit_err_none)
        return e ? e : -1;
    if (u->resume)
        u->resume();
    if (u->set_param_value)
        for (uint32_t i = 0; i < u->nparams; i++)
            u->set_param_value((uint8_t)i, u->header->params[i].init);
    for (uint32_t i = 0; i < u->nparams; i++)
        s->vals[i] = (float)u->header->params[i].init / u->scale[i];
    s->vals[u->nparams] = 0.0f;
    return 0;
}

#ifdef AMYX_LOGUE_PROBE
int amyx_logue_probe(const amyx_logue_unit_t *u, uint32_t sample_rate, uint32_t *bytes)
{
    st_t s;
    amyx_logue_unit_t tmp = *u;
    tmp.run_sr = sample_rate;
    memset(&s, 0, sizeof s);
    fill_desc(&s, &tmp, 32, sample_rate);
    g_probe = 1;
    g_probe_bytes = 0;
    g_probe_n = 0;
    int8_t e = u->init(&s.desc);
    if (e == k_unit_err_none && u->teardown)
        u->teardown();
    g_probe = 0;
    for (int i = 0; i < g_probe_n; i++)
        free(g_probe_ptr[i]);
    *bytes = g_probe_bytes;
    return e;
}
#endif

static void set_osc_pitch(st_t *s)
{
    float note = s->nnotes ? (float)s->notes[s->nnotes - 1] : 60.0f;
    float p = (note + s->bend) * 256.0f;
    p += s->retune;
    p = p < 0.0f ? 0.0f : p > 32767.0f ? 32767.0f : p;
    s->ctx.pitch = (uint16_t)lrintf(p);
}

void amyx_logue_process(void *mem, amyx_dsp_io_t *io)
{
    st_t *s = (st_t *)mem;
    flush_note_on(s);
    const amyx_logue_unit_t *u = s->u;
    uint32_t n = io->n;
    int osc = u->module == k_unit_module_osc;
    int route = s->route;
    const float *il, *ir;
    if (route == 1) {
        il = io->out[AMYX_DSP_OUT_DAC_L];
        ir = io->out[AMYX_DSP_OUT_DAC_R];
    } else if (route == 2 || osc) {
        il = io->in[AMYX_DSP_IN_ADC_L];
        ir = io->in[AMYX_DSP_IN_ADC_R];
    } else {
        il = io->in[AMYX_DSP_IN_USB_3];
        ir = io->in[AMYX_DSP_IN_USB_4];
    }
    for (uint32_t i = 0; i < n; i++) {
        s->ibuf[2 * i] = il[i];
        s->ibuf[2 * i + 1] = ir[i];
    }
    u->render(s->ibuf, s->obuf, n);
    float *ol = io->out[AMYX_DSP_OUT_DAC_L], *orr = io->out[AMYX_DSP_OUT_DAC_R];
    if (osc) {
        float target = s->nnotes ? s->vel : 0.0f;
        for (uint32_t i = 0; i < n; i++) {
            s->env += (target > s->env ? s->env_att : s->env_rel) * (target - s->env);
            if (target == 0.0f && s->env < 1e-9f)
                s->env = 0.0f;
            float v = s->obuf[i] * s->env;
            if (route == 1) {
                ol[i] = v;
                orr[i] = v;
            } else {
                ol[i] += v;
                orr[i] += v;
            }
        }
    } else {
        for (uint32_t i = 0; i < n; i++) {
            if (route == 1) {
                ol[i] = s->obuf[2 * i];
                orr[i] = s->obuf[2 * i + 1];
            } else {
                ol[i] += s->obuf[2 * i];
                orr[i] += s->obuf[2 * i + 1];
            }
        }
    }
}

void amyx_logue_reset(void *mem)
{
    st_t *s = (st_t *)mem;
    rt_reset(s->u);
    if (s->u->reset)
        s->u->reset();
}

void amyx_logue_set_param(void *mem, uint32_t i, float v)
{
    st_t *s = (st_t *)mem;
    const amyx_logue_unit_t *u = s->u;
    if (i <= u->nparams)
        s->vals[i] = v;
    if (i == u->nparams) {   /* the adapter's "route" */
        s->route = (int)lrintf(v);
        return;
    }
    if (i >= u->nparams || !u->set_param_value)
        return;
    int32_t raw = (int32_t)lrintf(v * u->scale[i]);
    const unit_param_t *p = &u->header->params[i];
    raw = raw < p->min ? p->min : raw > p->max ? p->max : raw;
    u->set_param_value((uint8_t)i, raw);
}

float amyx_logue_get_param(void *mem, uint32_t i)
{
    st_t *s = (st_t *)mem;
    return i <= s->u->nparams ? s->vals[i] : 0.0f;
}

void amyx_logue_param_str(void *mem, uint32_t i, float v, char *buf, uint32_t len)
{
    st_t *s = (st_t *)mem;
    const amyx_logue_unit_t *u = s->u;
    if (!buf || !len)
        return;
    if (i == u->nparams) {
        static const char *const names[3] = { "default", "insert DAC", "ADC -> DAC" };
        int k = (int)lrintf(v);
        snprintf(buf, len, "%s", names[k < 0 ? 0 : k > 2 ? 2 : k]);
        return;
    }
    if (i > u->nparams) {
        buf[0] = 0;
        return;
    }
    const char *str = NULL;
    if (u->get_param_str_value && (u->ptype[i] == k_unit_param_type_strings || u->ptype[i] == k_unit_param_type_enum))
        str = u->get_param_str_value((uint8_t)i, (int32_t)lrintf(v * u->scale[i]));
    if (str)
        snprintf(buf, len, "%s", str);
    else
        snprintf(buf, len, "%g", (double)v);
}

static void flush_note_on(st_t *s)
{
    if (s->pend_note < 0)
        return;
    if (s->u->note_on)
        s->u->note_on((uint8_t)s->pend_note, s->pend_vel);
    if (s->u->gate_on)
        s->u->gate_on(s->pend_vel);
    s->pend_note = -1;
}

void amyx_logue_note_on(void *mem, uint8_t note, float vel)
{
    st_t *s = (st_t *)mem;
    if (s->nnotes < 16)
        s->notes[s->nnotes++] = note;
    s->vel = vel;
    set_osc_pitch(s);
    s->pend_note = note;   /* unit_note_on at the next process(): coalesced */
    s->pend_vel = (uint8_t)lrintf(vel * 127.0f);
}

void amyx_logue_note_off(void *mem, uint8_t note)
{
    st_t *s = (st_t *)mem;
    flush_note_on(s);   /* on + off in one block: the unit still sees both, in order */
    for (int i = 0; i < s->nnotes; i++)
        if (s->notes[i] == note) {
            memmove(&s->notes[i], &s->notes[i + 1], (size_t)(s->nnotes - i - 1));
            s->nnotes--;
            break;
        }
    set_osc_pitch(s);
    if (s->u->note_off)
        s->u->note_off(note);
    if (!s->nnotes && s->u->gate_off)
        s->u->gate_off();
}

void amyx_logue_all_notes_off(void *mem)
{
    st_t *s = (st_t *)mem;
    s->pend_note = -1;
    s->nnotes = 0;
    if (s->u->all_note_off)
        s->u->all_note_off();
    if (s->u->gate_off)
        s->u->gate_off();
}

void amyx_logue_pitch_bend(void *mem, float semitones)
{
    st_t *s = (st_t *)mem;
    s->bend = semitones;
    set_osc_pitch(s);
}

void amyx_logue_tempo(void *mem, float bpm)
{
    st_t *s = (st_t *)mem;
    if (s->u->set_tempo)
        s->u->set_tempo((uint32_t)lrintf(bpm * 65536.0f));
}
