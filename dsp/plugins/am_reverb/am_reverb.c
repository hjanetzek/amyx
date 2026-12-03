// am_reverb -- the Clouds/Rings reverb (Griesinger/Dattorro topology) for the
// amyx DSP slot (amyx_dsp.h), ported to plain C99 float and retuned for
// the host sample rate (44.1 kHz on the AMYboard).
//
// SPDX-License-Identifier: MIT
// Port: Copyright (c) 2026 the tulipcc authors.
// Original: clouds/dsp/fx/reverb.h + fx_engine.h, and stmlib/dsp/cosine_oscillator.h
// from https://github.com/pichenettes/eurorack and https://github.com/pichenettes/stmlib
//   Copyright 2014 Emilie Gillet (emilie.o.gillet@gmail.com)
//
//   Permission is hereby granted, free of charge, to any person obtaining a copy
//   of this software and associated documentation files (the "Software"), to deal
//   in the Software without restriction, including without limitation the rights
//   to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
//   copies of the Software, and to permit persons to whom the Software is
//   furnished to do so, subject to the following conditions:
//
//   The above copyright notice and this permission notice shall be included in
//   all copies or substantial portions of the Software.
//
//   THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
//   IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
//   FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
//   AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
//   LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
//   OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
//   THE SOFTWARE.
//
// (Mutable Instruments is a trademark of its owner; this port is not affiliated.)
//
// Changes against the original:
//   - C99, no templates: the delay lines are offsets into two rings.
//   - Sample rate: Clouds runs at 32 kHz; every delay length, LFO depth/offset
//     and the LFO rates are scaled to the actual rate, the lp coefficient is
//     converted so the cutoff in Hz stays the same (the "lowpass" parameter keeps
//     the Clouds 0..1 scale).
//   - Memory: Clouds' 12-bit format (int16, value * 4096, ±8 headroom). The 4
//     input diffusers live in fast_mem (a 2048-sample ring, 4 KiB at 44.1 kHz);
//     the loop (2 x (2 AP + delay), ~21 k samples) in mem (a 32768-sample ring,
//     64 KiB; PSRAM on the ESP, read sequentially).
//   - Parameters are smoothed per sample; the LFOs advance on absolute sample
//     counts, so the output is independent of the host block size.
//   - Routing param "route": 0 = USB OUT 3/4 in, added to the DAC (FX send),
//     1 = insert on the DAC bus, 2 = ADC in, added to the DAC.

#include <math.h>
#include <stdio.h>
#include <string.h>
#include "../../amyx_dsp.h"

#define CLOUDS_SR 32000.0f

enum { P_MIX, P_TIME, P_DIFF, P_LP, P_AMOUNT, P_SRC, NP };

static const amyx_dsp_param_t params[NP] = {
    { "mix",       "",  0.0f, 1.0f, 0.5f, 0, "Reverb" },      // dry/wet
    { "time",      "",  0.0f, 0.98f, 0.7f, 0, "Reverb" },     // loop gain (decay)
    { "diffusion", "",  0.0f, 0.95f, 0.625f, 0, "Reverb" },
    { "lowpass",   "",  0.0f, 1.0f, 0.7f, 0, "Reverb" },      // damping (1 = open)
    { "input",     "",  0.0f, 1.0f, 0.2f, 0, "Input" },       // input gain into the tank
    { "route",     "",  0.0f, 2.0f, 0.0f, AMYX_DSP_PARAM_STEPPED, "Input" },
};

// API v8 display labels (params order) and marks on the mix control
static const amyx_dsp_scale_point_t mix_points[2] = { { 0.0f, "Dry" }, { 1.0f, "Wet" } };
static const amyx_dsp_param_info_t param_info[NP] = {
    { "Mix", NULL, mix_points, 2 },
    { "Decay Time", "Time", NULL, 0 },
    { "Diffusion", NULL, NULL, 0 },
    { "Lowpass", NULL, NULL, 0 },
    { "Input Level", "Input", NULL, 0 },
    { "Route", NULL, NULL, 0 },
};

// Clouds delay lengths at 32 kHz (reverb.h), in order:
// ap1..ap4 (input diffusers), dap1a, dap1b, del1, dap2a, dap2b, del2
static const int clouds_len[10] = { 113, 162, 241, 399, 1653, 2038, 3411, 1913, 1663, 4782 };

#define FAST_N 2048u
#define MAIN_N 32768u

typedef struct {
    int16_t *fast, *main;     // rings (fast_mem / mem tail)
    int32_t wf, wm;           // write pointers
    int32_t base[10], len[10];
    // AP1 smear and del2 modulation (samples, scaled from Clouds)
    float ap1_off, ap1_amp, del2_off, del2_amp;
    int32_t ap1_wr;
    // cosine LFOs (stmlib CosineOscillator, approximate mode), stepped every 32 samples
    float lfo_c[2], lfo_y0[2], lfo_y1[2], lfo_val[2];
    float lp1, lp2;
    float target[NP], cur[NP];
    float smooth;
    float lp_exp;             // CLOUDS_SR / sr: lp coefficient conversion exponent
    float lp_last, klp;       // cache: klp for cur[P_LP] == lp_last
    float sr;
    uint32_t count;           // sample counter (LFO stepping; only the low 5 bits matter)
    int moving;               // a smoothed parameter is still moving
    // reset(): the main tank (64 KiB, PSRAM) is cleared CLEAR_PER_FRAME words per frame instead of
    // one memset (> 2 blocks on the board); until it is clear the tank is not run (wet = 0): no stale
    // tail is heard or recirculated. Per frame, so the output stays independent of the block size.
    uint32_t clear_pos;
    int clearing;
} st_t;

#define CLEAR_PER_FRAME 32u   // 64 B per frame = 2 KiB per 32-frame block: MAIN_N in 1024 frames (21 ms)

static int32_t roundi(float x) { return (int32_t)(x + 0.5f); }

static amyx_dsp_mem_req_t mem_req(float sr, uint32_t max_block)
{
    (void)max_block;
    (void)sr;   // rings are sized for up to 48 kHz (the main loop needs ~23.2 k samples then)
    amyx_dsp_mem_req_t r = { sizeof(st_t) + 16 + MAIN_N * sizeof(int16_t), FAST_N * sizeof(int16_t) };
    return r;
}

static inline float decompress(int16_t v) { return (float)v * (1.0f / 4096.0f); }
static inline int16_t compress(float v)
{
    float x = v * 4096.0f;
    if (x > 32767.0f) x = 32767.0f;
    if (x < -32768.0f) x = -32768.0f;
    return (int16_t)(int32_t)x;   // truncation toward zero, like static_cast<int32_t> in Clips16
}

static void lfo_init(st_t *s, int i, float freq_per_sample)
{
    // stmlib CosineOscillator::InitApproximate(frequency * 32): stepped every 32 samples
    float f = freq_per_sample * 32.0f;
    float sign = 16.0f;
    f -= 0.25f;
    if (f < 0.0f) {
        f = -f;
    } else {
        if (f > 0.5f)
            f -= 0.5f;
        else
            sign = -16.0f;
    }
    s->lfo_c[i] = sign * f * (1.0f - 2.0f * f);
    s->lfo_y1[i] = s->lfo_c[i] * 0.25f;
    s->lfo_y0[i] = 0.5f;
    s->lfo_val[i] = s->lfo_y1[i] + 0.5f;
}

static inline float lfo_next(st_t *s, int i)
{
    float t = s->lfo_y0[i];
    s->lfo_y0[i] = s->lfo_c[i] * s->lfo_y0[i] - s->lfo_y1[i];
    s->lfo_y1[i] = t;
    return t + 0.5f;
}

static int init(void *mem, void *fast_mem, float sr, uint32_t max_block)
{
    (void)max_block;
    if (sr < 8000.0f || sr > 48000.0f)
        return -1;
    st_t *s = (st_t *)mem;
    memset(s, 0, sizeof(*s));
    s->sr = sr;
    s->fast = (int16_t *)fast_mem;
    s->main = (int16_t *)((char *)mem + ((sizeof(st_t) + 15u) & ~(size_t)15u));
    float k = sr / CLOUDS_SR;
    int32_t bf = 0, bm = 0;
    for (int i = 0; i < 10; i++) {
        s->len[i] = roundi((float)clouds_len[i] * k);
        if (i < 4) {
            s->base[i] = bf;
            bf += s->len[i] + 1;
        } else {
            s->base[i] = bm;
            bm += s->len[i] + 1;
        }
    }
    if (bf > (int32_t)FAST_N || bm > (int32_t)MAIN_N)
        return -2;
    s->ap1_off = 10.0f * k;
    s->ap1_amp = 60.0f * k;
    s->ap1_wr = roundi(100.0f * k);
    s->del2_off = 4680.0f * k;
    s->del2_amp = 100.0f * k;
    lfo_init(s, 0, 0.5f / sr);
    lfo_init(s, 1, 0.3f / sr);
    s->lp_exp = CLOUDS_SR / sr;
    s->smooth = 1.0f - expf(-1.0f / (0.01f * sr));
    for (int i = 0; i < NP; i++)
        s->target[i] = s->cur[i] = params[i].def;
    s->lp_last = -1.0f;
    return 0;
}

static void reset(void *mem)
{
    // clear the tails and restart the LFOs, so a reset instance is in a defined state
    // (the host/board compare resets both sides before its test signal)
    st_t *s = (st_t *)mem;
    memset(s->fast, 0, FAST_N * sizeof(int16_t));   // 4 KiB of fast_mem (internal RAM): cheap
    s->clearing = 1;                                  // the main tank: incrementally, in process()
    s->clear_pos = 0;
    s->lp1 = s->lp2 = 0.0f;
    s->wf = s->wm = 0;
    s->count = 0;
    lfo_init(s, 0, 0.5f / s->sr);
    lfo_init(s, 1, 0.3f / s->sr);
}

static float get_param(void *mem, uint32_t i)
{
    st_t *s = (st_t *)mem;
    return i < NP ? s->target[i] : 0.0f;
}

static void set_param(void *mem, uint32_t i, float v)
{
    st_t *s = (st_t *)mem;
    if (i >= NP)
        return;
    if (v < params[i].min) v = params[i].min;
    if (v > params[i].max) v = params[i].max;
    if (i == P_SRC) {
        v = floorf(v + 0.5f);
        s->cur[i] = v;
    }
    if (v != s->target[i]) {
        s->target[i] = v;
        s->moving = 1;
    }
}

// ring access, as fx_engine.h: index = write_ptr + base + offset
#define FR(off) s->fast[(uint32_t)(s->wf + (off)) & (FAST_N - 1u)]
#define MR(off) s->main[(uint32_t)(s->wm + (off)) & (MAIN_N - 1u)]

static void process(void *mem, amyx_dsp_io_t *io)
{
    st_t *s = (st_t *)mem;
    int src = (int)s->cur[P_SRC];
    const float *inl = src == 0 ? io->in[AMYX_DSP_IN_USB_3] : src == 2 ? io->in[AMYX_DSP_IN_ADC_L] : io->out[AMYX_DSP_OUT_DAC_L];
    const float *inr = src == 0 ? io->in[AMYX_DSP_IN_USB_4] : src == 2 ? io->in[AMYX_DSP_IN_ADC_R] : io->out[AMYX_DSP_OUT_DAC_R];
    float *ol = io->out[AMYX_DSP_OUT_DAC_L], *orr = io->out[AMYX_DSP_OUT_DAC_R];
    const int32_t *b = s->base, *L = s->len;
    float lp1 = s->lp1, lp2 = s->lp2;

    for (uint32_t i = 0; i < io->n; i++) {
        // per-sample parameter smoothing, skipped once everything has snapped (relative
        // threshold: values settle exactly, no subnormal differences)
        if (s->moving) {
            int still = 0;
            for (int p = 0; p < P_SRC; p++) {
                float d = s->target[p] - s->cur[p];
                // snap when close (relative), or when the step no longer changes cur: a
                // one-pole step smooth*d drops below cur's ULP long before d reaches 0
                float nc = s->cur[p] + s->smooth * d;
                if (nc == s->cur[p] || fabsf(d) <= 1e-6f * fmaxf(1.0f, fabsf(s->target[p])))
                    s->cur[p] = s->target[p];
                else {
                    s->cur[p] = nc;
                    still = 1;
                }
            }
            s->moving = still;
        }
        const float amount = s->cur[P_MIX], krt = s->cur[P_TIME], kap = s->cur[P_DIFF];
        const float gain = s->cur[P_AMOUNT];
        // Clouds lp is a one-pole coefficient at 32 kHz: same cutoff at sr
        if (s->cur[P_LP] != s->lp_last) {
            s->lp_last = s->cur[P_LP];
            s->klp = 1.0f - powf(1.0f - s->lp_last, s->lp_exp);   // lint-ok: only when lp changed
        }
        const float klp = s->klp;

        if (s->clearing) {   // reset(): one slice of the main tank; the tank is not run meanwhile
            memset(&s->main[s->clear_pos], 0, CLEAR_PER_FRAME * sizeof(int16_t));
            s->clear_pos += CLEAR_PER_FRAME;
            if (s->clear_pos >= MAIN_N)
                s->clearing = 0;
            float dl = inl[i], dr = inr[i];
            float out_l = dl + (0.0f - dl) * amount, out_r = dr + (0.0f - dr) * amount;
            (void)krt;
            (void)kap;
            (void)gain;
            (void)klp;
            if (src == 1) {
                ol[i] = out_l;
                orr[i] = out_r;
            } else {
                ol[i] += out_l;
                orr[i] += out_r;
            }
            continue;
        }

        // engine_.Start(): both rings step; the LFOs every 32 samples
        if (--s->wf < 0) s->wf += (int32_t)FAST_N;
        if (--s->wm < 0) s->wm += (int32_t)MAIN_N;
        if ((s->count & 31u) == 0u) {
            s->lfo_val[0] = lfo_next(s, 0);
            s->lfo_val[1] = lfo_next(s, 1);
        }
        s->count++;

        float dry_l = inl[i], dry_r = inr[i];
        float acc = 0.0f, prev = 0.0f, wet, apout, r;

        // Smear AP1 inside the loop: Interpolate(ap1, 10, LFO_1, 60, 1.0); Write(ap1, 100, 0)
        {
            float off = s->ap1_off + s->ap1_amp * s->lfo_val[0];
            int32_t oi = (int32_t)off;
            float of = off - (float)oi;
            float a = decompress(FR(oi + b[0])), c = decompress(FR(oi + b[0] + 1));
            float x = a + (c - a) * of;
            acc += x;
            FR(b[0] + s->ap1_wr) = compress(acc);
            acc = 0.0f;
        }
        acc += (dry_l + dry_r) * gain;

        // 4 input allpasses (Read TAIL, kap; WriteAllPass 0, -kap)
        for (int k = 0; k < 4; k++) {
            r = decompress(FR(b[k] + L[k] - 1));
            prev = r;
            acc += r * kap;
            FR(b[k]) = compress(acc);
            acc *= -kap;
            acc += prev;
        }
        apout = acc;

        // loop half 1: Interpolate(del2, 4680, LFO_2, 100, krt); Lp; 2 AP; Write(del1, 2.0)
        acc = apout;
        {
            float off = s->del2_off + s->del2_amp * s->lfo_val[1];
            int32_t oi = (int32_t)off;
            float of = off - (float)oi;
            float a = decompress(MR(oi + b[9])), c = decompress(MR(oi + b[9] + 1));
            acc += (a + (c - a) * of) * krt;
        }
        lp1 += klp * (acc - lp1);
        if (fabsf(lp1) < 1e-20f) lp1 = 0.0f;
        acc = lp1;
        r = decompress(MR(b[4] + L[4] - 1)); prev = r; acc += r * -kap; MR(b[4]) = compress(acc); acc *= kap; acc += prev;
        r = decompress(MR(b[5] + L[5] - 1)); prev = r; acc += r * kap; MR(b[5]) = compress(acc); acc *= -kap; acc += prev;
        MR(b[6]) = compress(acc);
        acc *= 2.0f;
        wet = acc;
        float out_l = dry_l + (wet - dry_l) * amount;

        // loop half 2: Read(del1 TAIL, krt); Lp; 2 AP; Write(del2, 2.0)
        acc = apout;
        acc += decompress(MR(b[6] + L[6] - 1)) * krt;
        lp2 += klp * (acc - lp2);
        if (fabsf(lp2) < 1e-20f) lp2 = 0.0f;
        acc = lp2;
        r = decompress(MR(b[7] + L[7] - 1)); prev = r; acc += r * kap; MR(b[7]) = compress(acc); acc *= -kap; acc += prev;
        r = decompress(MR(b[8] + L[8] - 1)); prev = r; acc += r * -kap; MR(b[8]) = compress(acc); acc *= kap; acc += prev;
        MR(b[9]) = compress(acc);
        acc *= 2.0f;
        wet = acc;
        float out_r = dry_r + (wet - dry_r) * amount;

        if (src == 1) {
            ol[i] = out_l;
            orr[i] = out_r;
        } else {
            ol[i] += out_l;
            orr[i] += out_r;
        }
    }
    s->lp1 = lp1;
    s->lp2 = lp2;
}

static void param_str(void *mem, uint32_t i, float v, char *buf, uint32_t len)
{
    st_t *s = (st_t *)mem;
    if (!buf || !len)
        return;
    switch (i) {
    case P_SRC: {
        static const char *const n[3] = { "USB 3/4 -> DAC", "insert DAC", "ADC -> DAC" };
        int k = (int)floorf(v + 0.5f);
        snprintf(buf, len, "%s", n[k < 0 ? 0 : k > 2 ? 2 : k]);
        break;
    }
    case P_TIME: {
        // RT60 estimate: the loop (2 x (2 AP + delay)) is ~0.49 s at any rate and both halves
        // apply krt, so the gain per loop is krt^2: RT60 = -3 loop_s / log10(krt^2). Measured
        // (noise burst, lowpass 1, -5..-25 dB slope): time 0.5 2.40 s (est. 2.41), 0.7 4.35 s
        // (4.68), 0.85 8.9 s (10.3), 0.95 24 s (33) -- longer tails lose more in the int16
        // tanks and the interpolated reads
        float loop_s = 0.0f;
        for (int k = 4; k < 10; k++)
            loop_s += (float)s->len[k];
        loop_s /= s->sr;
        float t = v > 0.001f ? -1.5f * loop_s / log10f(v) : 0.0f;
        snprintf(buf, len, "%.2f (RT60 ~%.1f s)", (double)v, (double)t);
        break;
    }
    case P_LP: {
        float c = 1.0f - powf(1.0f - v, s->lp_exp);
        float fc = -s->sr / (2.0f * 3.14159265f) * logf(1.0f - (c < 0.9999f ? c : 0.9999f));
        snprintf(buf, len, "%.2f (~%.0f Hz)", (double)v, (double)fc);
        break;
    }
    default:
        snprintf(buf, len, "%.0f %%", (double)(v * 100.0f));
        break;
    }
}

static const char *const preset_names[] = { "room", "hall", "cloud" };
static const float presets[3][P_SRC] = {
    { 0.25f, 0.5f, 0.6f, 0.7f, 0.2f },
    { 0.4f, 0.82f, 0.7f, 0.6f, 0.2f },
    { 0.6f, 0.95f, 0.75f, 0.85f, 0.25f },
};
static const char *preset_name(uint32_t i) { return i < 3 ? preset_names[i] : ""; }
static void load_preset(void *mem, uint32_t i)
{
    if (i >= 3)
        return;
    for (uint32_t p = 0; p < P_SRC; p++)
        set_param(mem, p, presets[i][p]);
}

const amyx_dsp_plugin_t amyx_dsp_plugin_am_reverb = {
    .api_version = AMYX_DSP_API_VERSION,
    .flags = AMYX_DSP_FLAG_NO_CV_IN,   // never reads io->cv_in
    .name = "am_reverb",
    .description = "Griesinger/Dattorro plate reverb (after Emilie Gillet's MIT eurorack reverb), rate-correct, int16 tanks",
    .license = "MIT",
    .version = (1u << 16) | (0u << 8) | 0u,
    .category = AMYX_DSP_CAT_REVFX,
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
    // route: USB OUT 3/4 (the FX send), insert on the DAC (its dry pre-fill: USB OUT 1/2), or the ADC
    .bus_in = AMYX_DSP_BUS(AMYX_DSP_IN_USB_1) | AMYX_DSP_BUS(AMYX_DSP_IN_USB_2) | AMYX_DSP_BUS(AMYX_DSP_IN_USB_3) |
              AMYX_DSP_BUS(AMYX_DSP_IN_USB_4) | AMYX_DSP_BUS(AMYX_DSP_IN_ADC_L) | AMYX_DSP_BUS(AMYX_DSP_IN_ADC_R),
    .bus_out = AMYX_DSP_BUS(AMYX_DSP_OUT_DAC_L) | AMYX_DSP_BUS(AMYX_DSP_OUT_DAC_R),
    .param_info = param_info,   // API v8
};
