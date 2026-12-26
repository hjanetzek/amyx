// amyx_resample.h -- run a fixed-block engine at its native rate inside an amyx_dsp plugin.
// SPDX-License-Identifier: MIT
//
// Engines (PicoVintageSynthCollection and alike) render exactly N frames per call (e.g. 64) at
// a native rate (32000, 31250, 20000 Hz); amyx calls a plugin with any block size (<= max_block)
// at the host's rate. amyx_rs_t sits in between:
//   - a native-rate FIFO per channel: the engine renders a chunk of N frames whenever the output
//     needs a native frame that isn't there yet (render on demand);
//   - a 4-point, 3rd-order Hermite (Catmull-Rom) interpolator from the native to the host rate;
//     the read position advances by native/host per output frame, kept as an exact integer
//     fraction (acc / host_rate: no drift, no double, no float accumulation), carried across
//     calls, so 128 host frames at 48 kHz are 85.33 native frames at 32 kHz with the 0.33 kept;
//   - same rate (native == host): the fixed-block adapter alone, a plain copy (amyx_fixblock_*).
//
// Timing: the output at host frame j is the engine's signal at native position j * native/host
// (the interpolator is symmetric: no group delay, so the helper adds no latency of its own;
// amyx_rs_latency() is 0, a plugin's latency_now adds what its engine has). Events reach the
// engine between chunks: a control call at host frame f changes the first chunk rendered after
// it, which starts within N + 2 native frames of f's native position (chunk quantization, as on
// the engine's own hardware).
// Bit-stable for any host block size: a chunk is rendered exactly when the first output frame
// that needs it is computed, so given the same control calls at the same frames, n = 1, 32, 128
// or a varying n give identical output (tests: host/dsp-host/tests/rate_tests.cpp).
// The ratio may change (amyx_rs_set_rates, e.g. a program change to another native rate): the
// history stays, the step changes from the next output frame on.
//
// Memory: the plugin never allocates: amyx_rs_mem_size(nch, chunk) bytes (16-byte aligned) from
// its own mem. Plain C99, float only, header-only (static inline).
#ifndef AMYX_RESAMPLE_H
#define AMYX_RESAMPLE_H

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

#define AMYX_RS_MAX_CH 8
#define AMYX_RS_HIST 3   // native frames kept before the next chunk (x[-1], x[0], x[1] of the cubic)

// renders exactly n (= chunk) native frames into out[c][0..n-1], c < nch
typedef void (*amyx_rs_render_fn)(void *ctx, float *const *out, uint32_t n);

typedef struct {
    uint32_t nch, chunk, len;   // len = AMYX_RS_HIST + chunk floats per channel
    uint32_t native, host;      // rates in Hz (any positive integers; only their ratio matters)
    uint32_t acc;               // fraction of the read position: acc / host, 0 <= acc < host
    int64_t pos;                // the read position's integer part (native frame index of x[0])
    int64_t base;               // native frame index of buf[c][0]
    uint32_t fill;              // valid floats per channel in buf (from base)
    float *buf[AMYX_RS_MAX_CH];
} amyx_rs_t;

static inline size_t amyx_rs_mem_size(uint32_t nch, uint32_t chunk)
{
    size_t per = ((size_t)(AMYX_RS_HIST + chunk) * sizeof(float) + 15u) & ~(size_t)15u;
    return per * nch;
}

// mem: amyx_rs_mem_size(nch, chunk) bytes, 16-byte aligned. Starts with silence before frame 0.
// Returns 0, or -1 on bad arguments.
static inline int amyx_rs_init(amyx_rs_t *r, void *mem, uint32_t nch, uint32_t chunk, uint32_t native, uint32_t host)
{
    if (!r || !mem || nch < 1 || nch > AMYX_RS_MAX_CH || chunk < 1 || !native || !host)
        return -1;
    memset(r, 0, sizeof *r);
    r->nch = nch;
    r->chunk = chunk;
    r->len = AMYX_RS_HIST + chunk;
    r->native = native;
    r->host = host;
    size_t per = amyx_rs_mem_size(1, chunk);
    for (uint32_t c = 0; c < nch; c++) {
        r->buf[c] = (float *)((char *)mem + per * c);
        memset(r->buf[c], 0, per);
    }
    r->base = -(int64_t)AMYX_RS_HIST;   // three zeros before frame 0
    r->fill = AMYX_RS_HIST;
    return 0;
}

// a new ratio from the next output frame on (the fraction and the history stay)
static inline void amyx_rs_set_rates(amyx_rs_t *r, uint32_t native, uint32_t host)
{
    if (!native || !host)
        return;
    if (host != r->host)   // keep the fraction's value: acc / host
        r->acc = (uint32_t)((uint64_t)r->acc * host / r->host);
    r->native = native;
    r->host = host;
}

// back to the state after init (silence history, position 0); rates and buffers kept
static inline void amyx_rs_reset(amyx_rs_t *r)
{
    for (uint32_t c = 0; c < r->nch; c++)
        memset(r->buf[c], 0, (size_t)r->len * sizeof(float));
    r->acc = 0;
    r->pos = 0;
    r->base = -(int64_t)AMYX_RS_HIST;
    r->fill = AMYX_RS_HIST;
}

static inline uint32_t amyx_rs_latency(const amyx_rs_t *r)
{
    (void)r;
    return 0;
}

// native frames rendered so far (tests, latency bookkeeping)
static inline int64_t amyx_rs_rendered(const amyx_rs_t *r) { return r->base + (int64_t)r->fill; }

// makes native frame `need` available (renders chunks; keeps the last AMYX_RS_HIST frames)
static inline void amyx_rs_need(amyx_rs_t *r, int64_t need, amyx_rs_render_fn render, void *ctx)
{
    while (need >= r->base + (int64_t)r->fill) {
        if (r->fill + r->chunk > r->len) {   // slide: the last HIST frames to the front
            uint32_t keep = AMYX_RS_HIST, from = r->fill - keep;
            for (uint32_t c = 0; c < r->nch; c++)
                memmove(r->buf[c], r->buf[c] + from, keep * sizeof(float));
            r->base += from;
            r->fill = keep;
        }
        float *out[AMYX_RS_MAX_CH];
        for (uint32_t c = 0; c < r->nch; c++)
            out[c] = r->buf[c] + r->fill;
        render(ctx, out, r->chunk);
        r->fill += r->chunk;
    }
}

// writes n host-rate frames to out[c][0..n-1] (overwrites), rendering chunks as needed
static inline void amyx_rs_process(amyx_rs_t *r, float *const *out, uint32_t n, amyx_rs_render_fn render, void *ctx)
{
    if (r->native == r->host && r->acc == 0) {   // the fixed-block adapter: copies
        uint32_t done = 0;
        while (done < n) {
            amyx_rs_need(r, r->pos, render, ctx);
            uint32_t at = (uint32_t)(r->pos - r->base);
            uint32_t k = r->fill - at;
            if (k > n - done)
                k = n - done;
            for (uint32_t c = 0; c < r->nch; c++)
                memcpy(out[c] + done, r->buf[c] + at, k * sizeof(float));
            done += k;
            r->pos += k;
        }
        return;
    }
    const float inv = 1.0f / (float)r->host;
    for (uint32_t j = 0; j < n; j++) {
        amyx_rs_need(r, r->pos + 2, render, ctx);   // x[-1] .. x[2] around pos
        uint32_t at = (uint32_t)(r->pos - r->base);   // >= 1: HIST frames are always kept
        const float t = (float)r->acc * inv;
        for (uint32_t c = 0; c < r->nch; c++) {
            const float *x = r->buf[c] + at;
            const float xm1 = x[-1], x0 = x[0], x1 = x[1], x2 = x[2];
            const float c1 = 0.5f * (x1 - xm1);
            const float c2 = xm1 - 2.5f * x0 + 2.0f * x1 - 0.5f * x2;
            const float c3 = 0.5f * (x2 - xm1) + 1.5f * (x0 - x1);
            out[c][j] = ((c3 * t + c2) * t + c1) * t + x0;
        }
        // advance by native / host: whole native frames plus the exact remainder
        uint32_t whole = r->native / r->host, rem = r->native % r->host;
        r->pos += whole;
        r->acc += rem;
        if (r->acc >= r->host) {
            r->acc -= r->host;
            r->pos++;
        }
    }
}

// ---- the fixed-block adapter alone: an engine at the host rate that renders exactly N frames
typedef amyx_rs_t amyx_fixblock_t;
static inline size_t amyx_fixblock_mem_size(uint32_t nch, uint32_t chunk) { return amyx_rs_mem_size(nch, chunk); }
static inline int amyx_fixblock_init(amyx_fixblock_t *f, void *mem, uint32_t nch, uint32_t chunk)
{
    return amyx_rs_init(f, mem, nch, chunk, 1, 1);
}
static inline void amyx_fixblock_process(amyx_fixblock_t *f, float *const *out, uint32_t n, amyx_rs_render_fn render,
                                         void *ctx)
{
    amyx_rs_process(f, out, n, render, ctx);
}
static inline void amyx_fixblock_reset(amyx_fixblock_t *f) { amyx_rs_reset(f); }

#ifdef __cplusplus
}
#endif
#endif
