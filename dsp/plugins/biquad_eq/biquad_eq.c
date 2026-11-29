// biquad_eq -- 4-band parametric EQ (low shelf, 2 peaking, high shelf) for the
// AMYboard DSP slot (amyx_dsp.h). Plain C99, float only.
//
// SPDX-License-Identifier: MIT
// Copyright (c) 2026 the tulipcc authors. Filter formulas: R. Bristow-Johnson,
// "Cookbook formulae for audio EQ biquad filter coefficients" (public).
//
// Routing (param "src"): 0 = insert on the DAC bus (processes out[DAC_L/R] in
// place, i.e. whatever the host's dry routing put there), 1 = USB OUT 3/4 in,
// added to the DAC, 2 = ADC in, added to the DAC.
//
// Block-size independence: parameters are smoothed per sample (one-pole,
// ~20 ms) and the coefficients are recomputed every 16th sample (a uint32
// countdown over all processed samples, i.e. on absolute frame numbers) while
// a smoothed value moves, so the output does not depend on the host's block size n.
// Cost: once every parameter has snapped to its target (relative threshold),
// the per-sample path is the 4 biquads only; no 64-bit math, no libm.
// Denormals: a 1e-18 offset at the filter input keeps the TDF2 states normal.

#include <math.h>
#include <string.h>
#include <stdio.h>
#include "../../amyx_dsp.h"

#define NB 4          // bands
#define COEF_EVERY 16u

enum { P_SRC, P_LF, P_LG, P_M1F, P_M1G, P_M1Q, P_M2F, P_M2G, P_M2Q, P_HF, P_HG, P_OUT, NP };

static const amyx_dsp_param_t params[NP] = {
    { "src",       "",   0.0f, 2.0f, 0.0f, AMYX_DSP_PARAM_STEPPED },
    { "low_freq",  "Hz", 20.0f, 2000.0f, 100.0f, AMYX_DSP_PARAM_LOG },
    { "low_gain",  "dB", -18.0f, 18.0f, 0.0f, 0 },
    { "mid1_freq", "Hz", 40.0f, 16000.0f, 500.0f, AMYX_DSP_PARAM_LOG },
    { "mid1_gain", "dB", -18.0f, 18.0f, 0.0f, 0 },
    { "mid1_q",    "",   0.1f, 10.0f, 0.7f, AMYX_DSP_PARAM_LOG },
    { "mid2_freq", "Hz", 40.0f, 16000.0f, 3000.0f, AMYX_DSP_PARAM_LOG },
    { "mid2_gain", "dB", -18.0f, 18.0f, 0.0f, 0 },
    { "mid2_q",    "",   0.1f, 10.0f, 0.7f, AMYX_DSP_PARAM_LOG },
    { "high_freq", "Hz", 500.0f, 18000.0f, 8000.0f, AMYX_DSP_PARAM_LOG },
    { "high_gain", "dB", -18.0f, 18.0f, 0.0f, 0 },
    { "out_gain",  "dB", -24.0f, 12.0f, 0.0f, 0 },
};

typedef struct { float b0, b1, b2, a1, a2; } coef_t;

typedef struct {
    float sr;
    float target[NP];   // set_param values (clamped)
    float cur[NP];      // smoothed (freq params in log2 domain, others linear)
    float smooth;       // one-pole coefficient
    int moving;         // any cur != target, or coefficients stale
    uint32_t coef_cd;   // samples until the next coefficient update (while moving)
    coef_t c[NB];
    float z[NB][2][2];  // [band][channel][z1,z2]
    float out_lin;      // output gain, linear (from cur[P_OUT])
} st_t;

static amyx_dsp_mem_req_t mem_req(float sr, uint32_t max_block)
{
    (void)sr; (void)max_block;
    amyx_dsp_mem_req_t r = { sizeof(st_t), 0 };
    return r;
}

static int is_freq(uint32_t i) { return i == P_LF || i == P_M1F || i == P_M2F || i == P_HF; }
static int is_q(uint32_t i) { return i == P_M1Q || i == P_M2Q; }

static float clampf(float v, float lo, float hi) { return v < lo ? lo : v > hi ? hi : v; }

// value in the smoothing domain: log2 for frequencies and Q
static float to_dom(uint32_t i, float v) { return (is_freq(i) || is_q(i)) ? log2f(v) : v; }
static float from_dom(uint32_t i, float v) { return (is_freq(i) || is_q(i)) ? exp2f(v) : v; }

// RBJ cookbook. type 0 = low shelf, 1 = peaking, 2 = high shelf (shelf slope S = 1)
static coef_t design(int type, float sr, float f, float gain_db, float q)
{
    float nyq = 0.45f * sr;
    if (f > nyq) f = nyq;
    float A = powf(10.0f, gain_db / 40.0f);
    float w0 = 2.0f * 3.14159265f * f / sr;
    float cw = cosf(w0), sw = sinf(w0);
    float b0, b1, b2, a0, a1, a2;
    if (type == 1) {
        float alpha = sw / (2.0f * q);
        b0 = 1.0f + alpha * A;
        b1 = -2.0f * cw;
        b2 = 1.0f - alpha * A;
        a0 = 1.0f + alpha / A;
        a1 = -2.0f * cw;
        a2 = 1.0f - alpha / A;
    } else {
        float alpha = sw / 2.0f * 1.41421356f;   // S = 1
        float sa = 2.0f * sqrtf(A) * alpha;
        if (type == 0) {
            b0 = A * ((A + 1.0f) - (A - 1.0f) * cw + sa);
            b1 = 2.0f * A * ((A - 1.0f) - (A + 1.0f) * cw);
            b2 = A * ((A + 1.0f) - (A - 1.0f) * cw - sa);
            a0 = (A + 1.0f) + (A - 1.0f) * cw + sa;
            a1 = -2.0f * ((A - 1.0f) + (A + 1.0f) * cw);
            a2 = (A + 1.0f) + (A - 1.0f) * cw - sa;
        } else {
            b0 = A * ((A + 1.0f) + (A - 1.0f) * cw + sa);
            b1 = -2.0f * A * ((A - 1.0f) + (A + 1.0f) * cw);
            b2 = A * ((A + 1.0f) + (A - 1.0f) * cw - sa);
            a0 = (A + 1.0f) - (A - 1.0f) * cw + sa;
            a1 = 2.0f * ((A - 1.0f) - (A + 1.0f) * cw);
            a2 = (A + 1.0f) - (A - 1.0f) * cw - sa;
        }
    }
    coef_t c = { b0 / a0, b1 / a0, b2 / a0, a1 / a0, a2 / a0 };
    return c;
}

static void update_coefs(st_t *s)
{
    float v[NP];
    for (uint32_t i = 0; i < NP; i++)
        v[i] = from_dom(i, s->cur[i]);
    s->c[0] = design(0, s->sr, v[P_LF], v[P_LG], 0.707f);
    s->c[1] = design(1, s->sr, v[P_M1F], v[P_M1G], v[P_M1Q]);
    s->c[2] = design(1, s->sr, v[P_M2F], v[P_M2G], v[P_M2Q]);
    s->c[3] = design(2, s->sr, v[P_HF], v[P_HG], 0.707f);
    s->out_lin = powf(10.0f, v[P_OUT] / 20.0f);
}

static void set_param(void *mem, uint32_t i, float v)
{
    st_t *s = (st_t *)mem;
    if (i >= NP)
        return;
    v = clampf(v, params[i].min, params[i].max);
    if (i == P_SRC) {
        v = floorf(v + 0.5f);
        s->target[i] = s->cur[i] = v;   // routing switches at once
        return;
    }
    float t = to_dom(i, v);
    if (t == s->target[i])
        return;                         // unchanged (hosts may re-send mapped values every block)
    s->target[i] = t;
    s->moving = 1;
}

static int init(void *mem, void *fast_mem, float sr, uint32_t max_block)
{
    (void)fast_mem; (void)max_block;
    st_t *s = (st_t *)mem;
    memset(s, 0, sizeof(*s));
    s->sr = sr;
    s->smooth = 1.0f - expf(-1.0f / (0.02f * sr));
    for (uint32_t i = 0; i < NP; i++)
        s->target[i] = s->cur[i] = to_dom(i, params[i].def);
    update_coefs(s);
    return 0;
}

static void reset(void *mem)
{
    st_t *s = (st_t *)mem;
    memset(s->z, 0, sizeof(s->z));
}

static void process(void *mem, amyx_dsp_io_t *io)
{
    st_t *s = (st_t *)mem;
    int src = (int)s->cur[P_SRC];
    const float *inl = src == 1 ? io->in[AMYX_DSP_IN_USB_3] : src == 2 ? io->in[AMYX_DSP_IN_ADC_L] : io->out[AMYX_DSP_OUT_DAC_L];
    const float *inr = src == 1 ? io->in[AMYX_DSP_IN_USB_4] : src == 2 ? io->in[AMYX_DSP_IN_ADC_R] : io->out[AMYX_DSP_OUT_DAC_R];
    float *ol = io->out[AMYX_DSP_OUT_DAC_L], *orr = io->out[AMYX_DSP_OUT_DAC_R];
    for (uint32_t i = 0; i < io->n; i++) {
        if (s->moving) {
            int still = 0;
            for (uint32_t p = 1; p < NP; p++) {
                float d = s->target[p] - s->cur[p];
                // snap when close (relative threshold: an absolute one is never reached for
                // values with a larger ULP), or when the step no longer changes cur: a one-pole
                // step smooth*d drops below cur's ULP long before d reaches 0
                float nc = s->cur[p] + s->smooth * d;
                if (nc == s->cur[p] || fabsf(d) <= 1e-5f * fmaxf(1.0f, fabsf(s->target[p])))
                    s->cur[p] = s->target[p];
                else {
                    s->cur[p] = nc;
                    still = 1;
                }
            }
            if (s->coef_cd == 0u) {
                update_coefs(s);   // lint-ok: every 16th sample only while a parameter moves
                s->moving = still;   // one last update after settling
                s->coef_cd = COEF_EVERY;
            }
        }
        if (s->coef_cd)
            s->coef_cd--;
        float x[2] = { inl[i] + 1e-18f, inr[i] + 1e-18f };
        for (int ch = 0; ch < 2; ch++) {
            float v = x[ch];
            for (int b = 0; b < NB; b++) {
                const coef_t *c = &s->c[b];
                float *z = s->z[b][ch];
                float y = c->b0 * v + z[0];
                z[0] = c->b1 * v - c->a1 * y + z[1];
                z[1] = c->b2 * v - c->a2 * y;
                v = y;
            }
            x[ch] = v * s->out_lin;
        }
        if (src == 0) {
            ol[i] = x[0];
            orr[i] = x[1];
        } else {
            ol[i] += x[0];
            orr[i] += x[1];
        }
    }
}

static void param_str(void *mem, uint32_t i, float v, char *buf, uint32_t len)
{
    (void)mem;
    if (!buf || !len)
        return;
    if (i == P_SRC) {
        static const char *const names[3] = { "insert DAC", "USB 3/4 -> DAC", "ADC -> DAC" };
        int k = (int)clampf(floorf(v + 0.5f), 0.0f, 2.0f);
        snprintf(buf, len, "%s", names[k]);
    } else if (i < NP && params[i].unit[0]) {
        snprintf(buf, len, "%.1f %s", (double)v, params[i].unit);
    } else {
        snprintf(buf, len, "%.2f", (double)v);
    }
}

static const char *const preset_names[] = { "flat", "smile", "telephone" };
static const float presets[3][NP] = {
    { 0, 100, 0, 500, 0, 0.7f, 3000, 0, 0.7f, 8000, 0, 0 },
    { 0, 120, 4, 500, -2, 0.8f, 3000, 0, 0.7f, 9000, 4, -2 },
    { 0, 300, -18, 1000, 6, 0.5f, 2500, 4, 0.7f, 3500, -18, 0 },
};
static const char *preset_name(uint32_t i) { return i < 3 ? preset_names[i] : ""; }
static void load_preset(void *mem, uint32_t i)
{
    if (i >= 3)
        return;
    for (uint32_t p = 1; p < NP; p++)
        set_param(mem, p, presets[i][p]);
}

const amyx_dsp_plugin_t amyx_dsp_plugin_biquad_eq = {
    .api_version = AMYX_DSP_API_VERSION,
    .name = "biquad_eq",
    .description = "4-band parametric EQ (low/high shelf, 2 peaking), smoothed",
    .license = "MIT",
    .version = (1u << 16) | (0u << 8) | 0u,
    .category = AMYX_DSP_CAT_MASTERFX,
    .num_params = NP,
    .params = params,
    .mem_req = mem_req,
    .init = init,
    .process = process,
    .reset = reset,
    .set_param = set_param,
    .param_str = param_str,
    .num_presets = 3,
    .preset_name = preset_name,
    .load_preset = load_preset,
};
