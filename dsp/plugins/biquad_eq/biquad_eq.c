// biquad_eq -- 4-band parametric EQ for the amyx DSP slot (amyx_dsp.h). Plain C99, float
// only. Each band: type (peak, low shelf, high shelf, low pass, high pass), freq, gain, Q;
// defaults: band 1 low shelf 100 Hz, bands 2/3 peak 500/3000 Hz, band 4 high shelf 8 kHz.
//
// SPDX-License-Identifier: MIT
// Copyright (c) 2026 the tulipcc authors. Filter formulas: R. Bristow-Johnson,
// "Cookbook formulae for audio EQ biquad filter coefficients" (public).
//
// Parameters, in display order (LV2 symbols, 4h): band<N>_type|freq|gain|q for N = 1..4, then
// out_gain, route. Stable forever: new params are appended, enum values too.
//
// Filters (exact, for widgets drawing the response; 4h): RBJ cookbook, w0 = 2 pi f / rate with f
// clamped to 0.45 * rate, A = 10^(gain/40), alpha = sin(w0) / (2 Q), normalized by a0:
//   peak:       b = [1 + alpha A, -2 cos w0, 1 - alpha A],  a = [1 + alpha/A, -2 cos w0, 1 - alpha/A]
//   low shelf:  b = A [(A+1) - (A-1) cos w0 + 2 sqrt(A) alpha, 2 ((A-1) - (A+1) cos w0),
//                      (A+1) - (A-1) cos w0 - 2 sqrt(A) alpha],
//               a = [(A+1) + (A-1) cos w0 + 2 sqrt(A) alpha, -2 ((A-1) + (A+1) cos w0),
//                    (A+1) + (A-1) cos w0 - 2 sqrt(A) alpha]
//   high shelf: b = A [(A+1) + (A-1) cos w0 + 2 sqrt(A) alpha, -2 ((A-1) + (A+1) cos w0),
//                      (A+1) + (A-1) cos w0 - 2 sqrt(A) alpha],
//               a = [(A+1) - (A-1) cos w0 + 2 sqrt(A) alpha, 2 ((A-1) - (A+1) cos w0),
//                    (A+1) - (A-1) cos w0 - 2 sqrt(A) alpha]
//               (shelves: the Q form of the cookbook, alpha = sin(w0) / (2 Q); Q = 0.7071 is
//                the shelf slope S = 1)
//   low pass:   b = [(1 - cos w0)/2, 1 - cos w0, (1 - cos w0)/2], a = [1 + alpha, -2 cos w0, 1 - alpha]
//   high pass:  b = [(1 + cos w0)/2, -(1 + cos w0), (1 + cos w0)/2], a = [1 + alpha, -2 cos w0, 1 - alpha]
//               (gain is ignored for low/high pass)
// Bands run in series (1..4), TDF-II, then the output gain 10^(out_gain/20). Frequencies and Q
// are smoothed in the log2 domain, gains linearly in dB; the coefficients follow the smoothed
// values (updated every 16 samples while they move), so a host drawing the curve from the
// target values sees where the filter ends up ~20 ms later.
//
// Routing (param "route"): 0 = insert on the DAC bus (processes out[DAC_L/R] in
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

// per band: P_T(b) type, P_F(b) freq, P_G(b) gain, P_Q(b) Q; then output gain and routing
#define P_T(b) (4 * (b))
#define P_F(b) (4 * (b) + 1)
#define P_G(b) (4 * (b) + 2)
#define P_Q(b) (4 * (b) + 3)
enum { P_OUT = 16, P_ROUTE, NP };
enum { T_PEAK, T_LOWSHELF, T_HIGHSHELF, T_LOWPASS, T_HIGHPASS, T_N };

#define BAND(n, type, f, q)                                                                          \
    { "band" #n "_type", "", 0.0f, (float)(T_N - 1), (float)(type), AMYX_DSP_PARAM_STEPPED, "Band " #n }, \
    { "band" #n "_freq", "Hz", 20.0f, 20000.0f, (f), AMYX_DSP_PARAM_LOG, "Band " #n },               \
    { "band" #n "_gain", "dB", -18.0f, 18.0f, 0.0f, 0, "Band " #n },                                \
    { "band" #n "_q", "", 0.1f, 10.0f, (q), AMYX_DSP_PARAM_LOG, "Band " #n }

static const amyx_dsp_param_t params[NP] = {
    BAND(1, T_LOWSHELF, 100.0f, 0.7071f),
    BAND(2, T_PEAK, 500.0f, 0.7f),
    BAND(3, T_PEAK, 3000.0f, 0.7f),
    BAND(4, T_HIGHSHELF, 8000.0f, 0.7071f),
    { "out_gain", "dB", -24.0f, 12.0f, 0.0f, 0, "Output" },
    { "route", "", 0.0f, 2.0f, 0.0f, AMYX_DSP_PARAM_STEPPED, "Output" },
};

// API v8 display labels (params order)
#define BAND_INFO(n)                                                              \
    { "Band " #n " Type", "B" #n " Type", NULL, 0 }, { "Band " #n " Freq", "B" #n " Freq", NULL, 0 }, \
    { "Band " #n " Gain", "B" #n " Gain", NULL, 0 }, { "Band " #n " Q", "B" #n " Q", NULL, 0 }

static const amyx_dsp_param_info_t param_info[NP] = {
    BAND_INFO(1), BAND_INFO(2), BAND_INFO(3), BAND_INFO(4),
    { "Output Gain", "Out Gain", NULL, 0 },
    { "Route", NULL, NULL, 0 },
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

static int is_freq(uint32_t i) { return i < P_OUT && i % 4 == 1; }
static int is_q(uint32_t i) { return i < P_OUT && i % 4 == 3; }
static int is_stepped(uint32_t i) { return (i < P_OUT && i % 4 == 0) || i == P_ROUTE; }

static float clampf(float v, float lo, float hi) { return v < lo ? lo : v > hi ? hi : v; }

// value in the smoothing domain: log2 for frequencies and Q
static float to_dom(uint32_t i, float v) { return (is_freq(i) || is_q(i)) ? log2f(v) : v; }
static float from_dom(uint32_t i, float v) { return (is_freq(i) || is_q(i)) ? exp2f(v) : v; }

// RBJ cookbook (see the header comment for the exact formulas)
static coef_t design(int type, float sr, float f, float gain_db, float q)
{
    float nyq = 0.45f * sr;
    if (f > nyq) f = nyq;
    float A = powf(10.0f, gain_db / 40.0f);
    float w0 = 2.0f * 3.14159265f * f / sr;
    float cw = cosf(w0), sw = sinf(w0);
    float alpha = sw / (2.0f * q);
    float b0, b1, b2, a0, a1, a2;
    if (type == T_PEAK) {
        b0 = 1.0f + alpha * A;
        b1 = -2.0f * cw;
        b2 = 1.0f - alpha * A;
        a0 = 1.0f + alpha / A;
        a1 = -2.0f * cw;
        a2 = 1.0f - alpha / A;
    } else if (type == T_LOWSHELF || type == T_HIGHSHELF) {
        float sa = 2.0f * sqrtf(A) * alpha;
        if (type == T_LOWSHELF) {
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
    } else if (type == T_LOWPASS) {
        b0 = (1.0f - cw) * 0.5f;
        b1 = 1.0f - cw;
        b2 = (1.0f - cw) * 0.5f;
        a0 = 1.0f + alpha;
        a1 = -2.0f * cw;
        a2 = 1.0f - alpha;
    } else {   // T_HIGHPASS
        b0 = (1.0f + cw) * 0.5f;
        b1 = -(1.0f + cw);
        b2 = (1.0f + cw) * 0.5f;
        a0 = 1.0f + alpha;
        a1 = -2.0f * cw;
        a2 = 1.0f - alpha;
    }
    coef_t c = { b0 / a0, b1 / a0, b2 / a0, a1 / a0, a2 / a0 };
    return c;
}

static void update_coefs(st_t *s)
{
    float v[NP];
    for (uint32_t i = 0; i < NP; i++)
        v[i] = from_dom(i, s->cur[i]);
    for (int b = 0; b < NB; b++)
        s->c[b] = design((int)v[P_T(b)], s->sr, v[P_F(b)], v[P_G(b)], v[P_Q(b)]);
    s->out_lin = powf(10.0f, v[P_OUT] / 20.0f);
}

static void set_param(void *mem, uint32_t i, float v)
{
    st_t *s = (st_t *)mem;
    if (i >= NP)
        return;
    v = clampf(v, params[i].min, params[i].max);
    if (is_stepped(i)) {
        v = floorf(v + 0.5f);
        if (v == s->target[i])
            return;
        s->target[i] = s->cur[i] = v;   // types and routing switch at once
        s->moving = 1;                  // (a type change: new coefficients)
        return;
    }
    float t = to_dom(i, v);
    if (t == s->target[i])
        return;                         // unchanged (hosts may re-send mapped values every block)
    s->target[i] = t;
    s->moving = 1;
}

static float get_param(void *mem, uint32_t i)
{
    st_t *s = (st_t *)mem;
    return i < NP ? from_dom(i, s->target[i]) : 0.0f;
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
    int src = (int)s->cur[P_ROUTE];
    const float *inl = src == 1 ? io->in[AMYX_DSP_IN_USB_3] : src == 2 ? io->in[AMYX_DSP_IN_ADC_L] : io->out[AMYX_DSP_OUT_DAC_L];
    const float *inr = src == 1 ? io->in[AMYX_DSP_IN_USB_4] : src == 2 ? io->in[AMYX_DSP_IN_ADC_R] : io->out[AMYX_DSP_OUT_DAC_R];
    float *ol = io->out[AMYX_DSP_OUT_DAC_L], *orr = io->out[AMYX_DSP_OUT_DAC_R];
    for (uint32_t i = 0; i < io->n; i++) {
        if (s->moving) {
            int still = 0;
            for (uint32_t p = 0; p < NP; p++) {
                if (is_stepped(p))
                    continue;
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
    if (i == P_ROUTE) {
        static const char *const names[3] = { "Insert", "USB3/4>DAC", "ADC>DAC" };
        int k = (int)clampf(floorf(v + 0.5f), 0.0f, 2.0f);
        snprintf(buf, len, "%s", names[k]);
    } else if (i < P_OUT && i % 4 == 0) {
        static const char *const names[T_N] = { "Peak", "Low Shelf", "High Shelf", "Low Pass", "High Pass" };
        int k = (int)clampf(floorf(v + 0.5f), 0.0f, (float)(T_N - 1));
        snprintf(buf, len, "%s", names[k]);
    } else if (i < NP && params[i].unit[0]) {
        snprintf(buf, len, "%.1f %s", (double)v, params[i].unit);
    } else {
        snprintf(buf, len, "%.2f", (double)v);
    }
}

static const char *const preset_names[] = { "flat", "smile", "telephone" };
// band1 type/freq/gain/q, band2.., band3.., band4.., out_gain (route is left alone)
static const float presets[3][NP - 1] = {
    { T_LOWSHELF, 100, 0, 0.7071f, T_PEAK, 500, 0, 0.7f, T_PEAK, 3000, 0, 0.7f, T_HIGHSHELF, 8000, 0, 0.7071f, 0 },
    { T_LOWSHELF, 120, 4, 0.7071f, T_PEAK, 500, -2, 0.8f, T_PEAK, 3000, 0, 0.7f, T_HIGHSHELF, 9000, 4, 0.7071f, -2 },
    { T_LOWSHELF, 300, -18, 0.7071f, T_PEAK, 1000, 6, 0.5f, T_PEAK, 2500, 4, 0.7f, T_HIGHSHELF, 3500, -18, 0.7071f, 0 },
};
static const char *preset_name(uint32_t i) { return i < 3 ? preset_names[i] : ""; }
static void load_preset(void *mem, uint32_t i)
{
    if (i >= 3)
        return;
    for (uint32_t p = 0; p < NP - 1; p++)
        set_param(mem, p, presets[i][p]);
}

const amyx_dsp_plugin_t amyx_dsp_plugin_biquad_eq = {
    .api_version = AMYX_DSP_API_VERSION,
    .flags = AMYX_DSP_FLAG_NO_CV_IN,   // never reads io->cv_in
    .name = "biquad_eq",
    .description = "4-band parametric EQ (peak/shelf/low-/high-pass per band), smoothed",
    .license = "MIT",
    .version = (2u << 16) | (0u << 8) | 0u,   // 2.0: per-band types, renamed params (4h)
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
    .get_param = get_param,
    // route: insert on the DAC (its dry pre-fill: USB OUT 1/2), USB OUT 3/4, or the ADC
    .bus_in = AMYX_DSP_BUS(AMYX_DSP_IN_USB_1) | AMYX_DSP_BUS(AMYX_DSP_IN_USB_2) | AMYX_DSP_BUS(AMYX_DSP_IN_USB_3) |
              AMYX_DSP_BUS(AMYX_DSP_IN_USB_4) | AMYX_DSP_BUS(AMYX_DSP_IN_ADC_L) | AMYX_DSP_BUS(AMYX_DSP_IN_ADC_R),
    .bus_out = AMYX_DSP_BUS(AMYX_DSP_OUT_DAC_L) | AMYX_DSP_BUS(AMYX_DSP_OUT_DAC_R),
    .param_info = param_info,   // API v8
};
