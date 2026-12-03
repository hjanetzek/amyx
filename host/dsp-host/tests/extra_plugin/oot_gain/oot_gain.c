// oot_gain -- the out-of-tree test plugin of AMYX_EXTRA_PLUGIN_DIRS (host/dsp-host/tests/
// extra_plugin, dsp/extra_plugins.cmake): smoothed gain on DAC L/R, in place. The descriptor and
// the glue are C, the kernel C++ (oot_gain_dsp.cpp); oot_gain.cmake adds an include dir and the
// definitions below. MIT.
#include <math.h>
#include <stdio.h>
#include "amyx_dsp.h"
#include "oot_gain_dsp.h"

#ifndef OOT_GAIN_SMOOTH_MS
#error "OOT_GAIN_SMOOTH_MS comes from oot_gain.cmake (AMYX_PLUGIN_DEFINITIONS)"
#endif

enum { P_GAIN_DB = 0, P_NUM };

static const amyx_dsp_param_t params[P_NUM] = {
    { "gain", "dB", -60.0f, 12.0f, 0.0f, 0, "Gain" },
};

// API v8: a label and one mark on the gain control (at most one: Zynthian makes 2+ a selector)
static const amyx_dsp_scale_point_t gain_points[1] = { { -60.0f, "Off" } };
static const amyx_dsp_param_info_t param_info[P_NUM] = {
    { "Gain Level", "Gain", gain_points, 1 },
};

typedef struct {
    float target, cur, k, val;
} oot_gain_t;

static amyx_dsp_mem_req_t oot_mem_req(float sr, uint32_t max_block) {
    (void)sr; (void)max_block;
    amyx_dsp_mem_req_t r = { sizeof(oot_gain_t), 0 };
    return r;
}

static float db_to_lin(float db) {
    return db <= -60.0f ? 0.0f : powf(10.0f, db * 0.05f);
}

static int oot_init(void *mem, void *fast_mem, float sr, uint32_t max_block) {
    (void)fast_mem; (void)max_block;
    oot_gain_t *g = (oot_gain_t *)mem;
    g->target = g->cur = 1.0f;
    g->val = 0.0f;
    g->k = 1.0f - expf(-1.0f / ((float)OOT_GAIN_SMOOTH_MS * 0.001f * sr));
    return 0;
}

static void oot_set_param(void *mem, uint32_t i, float v) {
    oot_gain_t *g = (oot_gain_t *)mem;
    if (i == P_GAIN_DB) {
        g->target = db_to_lin(v);
        g->val = v;
    }
}

static float oot_get_param(void *mem, uint32_t i) {
    return i == P_GAIN_DB ? ((oot_gain_t *)mem)->val : 0.0f;
}

static void oot_param_str(void *mem, uint32_t i, float v, char *buf, uint32_t len) {
    (void)mem; (void)i;
    snprintf(buf, len, "%.1f dB", (double)v);
}

static void oot_process(void *mem, amyx_dsp_io_t *io) {
    oot_gain_t *g = (oot_gain_t *)mem;
    float *b[2] = { io->out[AMYX_DSP_OUT_DAC_L], io->out[AMYX_DSP_OUT_DAC_R] };
    g->cur = oot_gain_run(g->cur, g->target, g->k, b, 2, io->n);
}

static void oot_reset(void *mem) {
    oot_gain_t *g = (oot_gain_t *)mem;
    g->cur = g->target;
}

const amyx_dsp_plugin_t amyx_dsp_plugin_oot_gain = {
    .api_version = AMYX_DSP_API_VERSION,
    .flags = AMYX_DSP_FLAG_NO_CV_IN,
    .name = "oot_gain",
    .description = "Smoothed gain on DAC L/R (out-of-tree plugin test)",
    .license = "MIT",
    .version = 0x010000,
    .category = AMYX_DSP_CAT_UTIL,
    .num_params = P_NUM,
    .params = params,
    .mem_req = oot_mem_req,
    .init = oot_init,
    .process = oot_process,
    .reset = oot_reset,
    .set_param = oot_set_param,
    .param_str = oot_param_str,
    .get_param = oot_get_param,
    .bus_in = AMYX_DSP_BUS(AMYX_DSP_IN_USB_1) | AMYX_DSP_BUS(AMYX_DSP_IN_USB_2) | AMYX_DSP_BUS(AMYX_DSP_IN_ADC_L) |
              AMYX_DSP_BUS(AMYX_DSP_IN_ADC_R),   // in place on the dry-routed outputs
    .bus_out = AMYX_DSP_BUS(AMYX_DSP_OUT_DAC_L) | AMYX_DSP_BUS(AMYX_DSP_OUT_DAC_R),
    .param_info = param_info,   // API v8
};
