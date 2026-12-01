// gain -- trivial test plugin for the AMYboard DSP slot API (amyx_dsp.h):
// smoothed gain on one output bus pair, in place. Used to bring up the slot
// host; MIT, no dependencies.
#include <math.h>
#include <stdio.h>
#include "amyx_dsp.h"

enum { P_GAIN_DB = 0, P_BUS, P_NUM };

static const amyx_dsp_param_t params[P_NUM] = {
    { "gain", "dB", -60.0f, 24.0f, 0.0f, 0, "Gain" },
    // 0 = DAC L/R, 1 = USB IN 1/2, 2 = both
    { "route", "", 0.0f, 2.0f, 0.0f, AMYX_DSP_PARAM_STEPPED, "Gain" },
};

typedef struct {
    float target;   // linear
    float cur;
    int bus;
    float k;        // one-pole smoothing coefficient per sample
    float val[P_NUM];   // the set values (get_param)
} gain_t;

static amyx_dsp_mem_req_t gain_mem_req(float sr, uint32_t max_block) {
    (void)sr; (void)max_block;
    amyx_dsp_mem_req_t r = { sizeof(gain_t), 0 };
    return r;
}

static float db_to_lin(float db) {
    return db <= -60.0f ? 0.0f : powf(10.0f, db * 0.05f);
}

static int gain_init(void *mem, void *fast_mem, float sr, uint32_t max_block) {
    (void)fast_mem; (void)max_block;
    gain_t *g = (gain_t *)mem;
    g->target = g->cur = 1.0f;
    g->bus = 0;
    g->val[P_GAIN_DB] = 0.0f;
    g->val[P_BUS] = 0.0f;
    g->k = 1.0f - expf(-1.0f / (0.005f * sr));   // 5 ms
    return 0;
}

static void gain_set_param(void *mem, uint32_t i, float v) {
    gain_t *g = (gain_t *)mem;
    if (i == P_GAIN_DB) g->target = db_to_lin(v);
    else if (i == P_BUS) g->bus = (int)(v + 0.5f);
    if (i < P_NUM) g->val[i] = v;
}

static float gain_get_param(void *mem, uint32_t i) {
    gain_t *g = (gain_t *)mem;
    return i < P_NUM ? g->val[i] : 0.0f;
}

static void gain_param_str(void *mem, uint32_t i, float v, char *buf, uint32_t len) {
    (void)mem;
    static const char *const bus[3] = { "DAC", "USB IN", "both" };
    if (i == P_BUS) snprintf(buf, len, "%s", bus[(int)(v + 0.5f) % 3]);
    else snprintf(buf, len, "%.1f dB", (double)v);
}

static void gain_process(void *mem, amyx_dsp_io_t *io) {
    gain_t *g = (gain_t *)mem;
    float c = g->cur;
    const float t = g->target, k = g->k;
    float *l0 = io->out[AMYX_DSP_OUT_DAC_L], *r0 = io->out[AMYX_DSP_OUT_DAC_R];
    float *l1 = io->out[AMYX_DSP_OUT_USB_IN_1], *r1 = io->out[AMYX_DSP_OUT_USB_IN_2];
    for (uint32_t i = 0; i < io->n; i++) {
        c += k * (t - c);
        if (g->bus != 1) { l0[i] *= c; r0[i] *= c; }
        if (g->bus != 0) { l1[i] *= c; r1[i] *= c; }
    }
    if (fabsf(c - t) < 1e-7f) c = t;   // settle (and no denormal tail)
    g->cur = c;
}

static void gain_reset(void *mem) {
    gain_t *g = (gain_t *)mem;
    g->cur = g->target;
}

// MIDI test hook: CC 7 sets the gain (0..127 -> -60..+24 dB).
static void gain_midi(void *mem, const uint8_t *m, uint32_t len) {
    if (len >= 3 && (m[0] & 0xF0) == 0xB0 && m[1] == 7) {
        gain_set_param(mem, P_GAIN_DB, -60.0f + 84.0f * (float)m[2] / 127.0f);
    }
}

const amyx_dsp_plugin_t amyx_dsp_plugin_gain = {
    .api_version = AMYX_DSP_API_VERSION,
    .flags = AMYX_DSP_FLAG_NO_CV_IN,   // never reads io->cv_in
    .name = "gain",
    .description = "Smoothed gain on DAC and/or USB IN (test plugin)",
    .license = "MIT",
    .version = 0x010000,
    .category = AMYX_DSP_CAT_UTIL,
    .num_params = P_NUM,
    .params = params,
    .mem_req = gain_mem_req,
    .init = gain_init,
    .process = gain_process,
    .reset = gain_reset,
    .set_param = gain_set_param,
    .param_str = gain_param_str,
    .midi = gain_midi,
    .get_param = gain_get_param,
    .bus_in = AMYX_DSP_BUS(AMYX_DSP_IN_USB_1) | AMYX_DSP_BUS(AMYX_DSP_IN_USB_2) | AMYX_DSP_BUS(AMYX_DSP_IN_ADC_L) |
              AMYX_DSP_BUS(AMYX_DSP_IN_ADC_R),   // in place on the dry-routed outputs
    .bus_out = AMYX_DSP_BUS(AMYX_DSP_OUT_DAC_L) | AMYX_DSP_BUS(AMYX_DSP_OUT_DAC_R) | AMYX_DSP_BUS(AMYX_DSP_OUT_USB_IN_1) |
               AMYX_DSP_BUS(AMYX_DSP_OUT_USB_IN_2),
};
