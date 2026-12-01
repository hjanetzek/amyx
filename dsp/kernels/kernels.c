/* kernels.c -- see kernels.h. SPDX-License-Identifier: MIT */
#include "kernels.h"
#include <math.h>
#include <string.h>

/* 4 cascaded TDF2 biquads (a fixed low-pass, coefficients for ~1 kHz at 44.1 kHz) */
static void k_biquad4(float *x, uint32_t n, void *st)
{
    float *z = (float *)st;
    static const float b0 = 0.0046f, b1 = 0.0092f, b2 = 0.0046f, a1 = -1.7990f, a2 = 0.8175f;
    for (int s = 0; s < 4; s++) {
        float z1 = z[2 * s], z2 = z[2 * s + 1];
        for (uint32_t i = 0; i < n; i++) {
            float v = x[i];
            float y = b0 * v + z1;
            z1 = b1 * v - a1 * y + z2;
            z2 = b2 * v - a2 * y;
            x[i] = y;
        }
        z[2 * s] = z1;
        z[2 * s + 1] = z2;
    }
}

/* 32-tap FIR with a circular history */
static void k_fir32(float *x, uint32_t n, void *st)
{
    float *h = (float *)st;          /* 64 history + taps at h + 64 */
    float *taps = h + 64;
    uint32_t *pos = (uint32_t *)(h + 96);
    if (taps[0] == 0.0f)
        for (int k = 0; k < 32; k++)
            taps[k] = 1.0f / 32.0f;
    uint32_t p = *pos;
    for (uint32_t i = 0; i < n; i++) {
        h[p] = h[p + 32] = x[i];     /* doubled history: no wrap in the inner loop */
        float acc = 0.0f;
        const float *hp = &h[p];
        for (int k = 0; k < 32; k++)
            acc += taps[k] * hp[k];
        x[i] = acc;
        p = (p + 31u) & 31u;
    }
    *pos = p;
}

/* modulated fractional delay-line read/write, 4096-float ring (like a chorus tap) */
static void k_delay_interp(float *x, uint32_t n, void *st)
{
    float *ring = (float *)st;
    uint32_t *w = (uint32_t *)(ring + 4096);
    float *ph = (float *)(ring + 4097);
    uint32_t wp = *w;
    float phase = *ph;
    for (uint32_t i = 0; i < n; i++) {
        ring[wp & 4095u] = x[i];
        phase += 0.0001f;
        if (phase >= 1.0f) phase -= 1.0f;
        float d = 1000.0f + 400.0f * (phase < 0.5f ? phase : 1.0f - phase);
        int32_t di = (int32_t)d;
        float fr = d - (float)di;
        float a = ring[(wp - (uint32_t)di) & 4095u], b = ring[(wp - (uint32_t)di - 1u) & 4095u];
        x[i] = a + (b - a) * fr;
        wp++;
    }
    *w = wp;
    *ph = phase;
}

/* sinf per sample (an oscillator written the slow way) */
static void k_sinf(float *x, uint32_t n, void *st)
{
    float *ph = (float *)st;
    float p = *ph;
    for (uint32_t i = 0; i < n; i++) {
        x[i] += sinf(p);
        p += 0.0627f;
        if (p > 6.2831853f) p -= 6.2831853f;
    }
    *ph = p;
}

/* int16 tank (Clouds format) read-modify-write over a 16384-sample ring, 4 taps */
static void k_int16_tank(float *x, uint32_t n, void *st)
{
    int16_t *ring = (int16_t *)st;
    uint32_t *w = (uint32_t *)((char *)st + 16384 * 2);
    uint32_t wp = *w;
    for (uint32_t i = 0; i < n; i++) {
        float acc = x[i];
        acc += (float)ring[(wp + 1103u) & 16383u] * (1.0f / 4096.0f) * 0.5f;
        acc += (float)ring[(wp + 3011u) & 16383u] * (1.0f / 4096.0f) * -0.3f;
        acc += (float)ring[(wp + 6779u) & 16383u] * (1.0f / 4096.0f) * 0.2f;
        float c = acc * 4096.0f * 0.5f;
        c = c > 32767.0f ? 32767.0f : c < -32768.0f ? -32768.0f : c;
        ring[wp & 16383u] = (int16_t)(int32_t)c;
        x[i] = acc;
        wp--;
    }
    *w = wp;
}

const amyx_kernel_t amyx_kernels[] = {
    { "biquad4", "4 cascaded TDF2 biquads", k_biquad4 },
    { "fir32", "32-tap FIR", k_fir32 },
    { "delay_interp", "modulated fractional delay read (4096-float ring)", k_delay_interp },
    { "sinf", "sinf() per sample", k_sinf },
    { "int16_tank", "int16 (12-bit) tank, 3 reads + 1 write (16k ring)", k_int16_tank },
};
const uint32_t amyx_num_kernels = sizeof(amyx_kernels) / sizeof(amyx_kernels[0]);
