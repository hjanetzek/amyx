// oot_rom -- the API v10 test plugin (host/dsp-host/tests/extra_plugin): a "ROM engine" in
// miniature, as the vintage engines will use the host services and dsp/rate/amyx_resample.h.
// MIT.
//   - data: OOTROM/oot_rom.bin under the host's data root:
//       "OOTR", uint32 LE count (1..16), count x 16-byte program names (NUL-padded),
//       256 int16 LE samples (one wave cycle)
//     loaded in background() (init_ex only requests it) into a shared block (key "oot_rom/rom"),
//     so every instance in the process uses one copy; without it: silence and the status
//     "MISSING: OOTROM/oot_rom.bin" (a bad file: "ERROR: OOTROM/oot_rom.bin: bad format")
//   - program: a stepped param with AMYX_DSP_PARAM_RUNTIME_LABELS, named from the file. The names
//     live in the shared block (filled off to the side); the pointer to it is published with a
//     release store before status(), so param_str on any thread sees no list or the full one.
//   - the engine renders exactly 64 frames per call at a native rate (param `native`: 32000,
//     31250 or 20000 Hz); amyx_rs_t takes it to the host rate (the ratio changes with the param).
//   - a mono wave oscillator: the last held note, gate only; program k plays harmonic k % 4 + 1.
#include <math.h>
// Atomics: the GCC/Clang __atomic builtins, not <stdatomic.h> (MDT's Circle build puts
// libstdc++'s C++-only stdatomic.h first, even for C files). Template for C ROM plugins.
#include <stdio.h>
#include <string.h>

#include "amyx_dsp.h"
#include "rate/amyx_resample.h"

#define OOT_ROM_PATH "OOTROM/oot_rom.bin"
#define OOT_ROM_KEY "oot_rom/rom"
#define OOT_CHUNK 64
#define OOT_MAX_PROG 16
#define OOT_WAVE 256

enum { P_PROGRAM = 0, P_LEVEL, P_NATIVE, P_NUM };

static const amyx_dsp_param_t params[P_NUM] = {
    { "program", "", 0.0f, (float)(OOT_MAX_PROG - 1), 0.0f, AMYX_DSP_PARAM_STEPPED | AMYX_DSP_PARAM_RUNTIME_LABELS, "Voice" },
    { "level", "", 0.0f, 1.0f, 0.5f, 0, "Voice" },
    { "native", "", 0.0f, 2.0f, 0.0f, AMYX_DSP_PARAM_STEPPED, "Engine" },
};
static const uint32_t native_rates[3] = { 32000u, 31250u, 20000u };

typedef struct {
    uint32_t count;
    char names[OOT_MAX_PROG][16];
    float wave[OOT_WAVE];
} oot_rom_data_t;

typedef struct {
    const amyx_dsp_host_t *host;
    const oot_rom_data_t *rom;      // published by background(), read by param_str/process
    int load_req;
    float sr;
    uint32_t host_rate;
    // engine (audio thread)
    float vals[P_NUM];
    int note;
    float vel, phase, freq;   // freq: of the note, set at note_on (no libm per block)
    amyx_rs_t rs;
} oot_rom_t;

static size_t state_size(void) { return (sizeof(oot_rom_t) + 15u) & ~(size_t)15u; }

static amyx_dsp_mem_req_t oot_mem_req(float sr, uint32_t max_block)
{
    (void)sr;
    (void)max_block;
    amyx_dsp_mem_req_t r = { state_size() + amyx_rs_mem_size(2, OOT_CHUNK), 0 };
    return r;
}

// ---- the stub host for v2..v9 hosts (init without services)
static int64_t stub_size(void *c, const char *p) { (void)c; (void)p; return -1; }
static int64_t stub_read(void *c, const char *p, void *d, uint64_t o, size_t n) { (void)c; (void)p; (void)d; (void)o; (void)n; return -1; }
static int stub_list(void *c, const char *d, void (*cb)(void *, const char *, int64_t), void *x) { (void)c; (void)d; (void)cb; (void)x; return -1; }
static const void *stub_get(void *c, const char *k, size_t s, int (*f)(void *, void *), void *x) { (void)c; (void)k; (void)s; (void)f; (void)x; return NULL; }
static void stub_put(void *c, const char *k) { (void)c; (void)k; }
static void stub_status(void *c, const char *t) { (void)c; (void)t; }
static const amyx_dsp_host_t stub_host = { sizeof(amyx_dsp_host_t), NULL, stub_size, stub_read, stub_list, stub_get, stub_put, stub_status };

static int oot_init_ex(void *mem, void *fast, float sr, uint32_t max_block, const amyx_dsp_host_t *host)
{
    (void)fast;
    (void)max_block;
    oot_rom_t *s = (oot_rom_t *)mem;
    s->host = host;
    __atomic_store_n(&s->rom, NULL, __ATOMIC_SEQ_CST);
    s->sr = sr;
    s->host_rate = (uint32_t)lrintf(sr);
    for (int i = 0; i < P_NUM; i++)
        s->vals[i] = params[i].def;
    s->note = -1;
    if (amyx_rs_init(&s->rs, (char *)mem + state_size(), 2, OOT_CHUNK, native_rates[0], s->host_rate))
        return -1;
    __atomic_store_n(&s->load_req, 1, __ATOMIC_SEQ_CST);   // the loading runs in background() (called after init_ex)
    host->status(host->ctx, "loading");
    return 0;
}

static int oot_init(void *mem, void *fast, float sr, uint32_t max_block)
{
    return oot_init_ex(mem, fast, sr, max_block, &stub_host);
}

// ---- loading (background thread)
static uint32_t rd32(const unsigned char *p) { return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24; }

static int fill_rom(void *block, void *ctx)
{
    oot_rom_t *s = (oot_rom_t *)ctx;
    oot_rom_data_t *d = (oot_rom_data_t *)block;
    unsigned char hdr[8], raw[OOT_WAVE * 2];
    if (s->host->read_file(s->host->ctx, OOT_ROM_PATH, hdr, 0, 8) != 8 || memcmp(hdr, "OOTR", 4))
        return -1;
    uint32_t n = rd32(hdr + 4);
    if (n < 1 || n > OOT_MAX_PROG)
        return -1;
    if (s->host->read_file(s->host->ctx, OOT_ROM_PATH, d->names, 8, (size_t)n * 16) != (int64_t)n * 16)
        return -1;
    if (s->host->read_file(s->host->ctx, OOT_ROM_PATH, raw, 8 + (uint64_t)n * 16, sizeof raw) != (int64_t)sizeof raw)
        return -1;
    for (uint32_t k = 0; k < n; k++)
        d->names[k][15] = 0;
    for (int i = 0; i < OOT_WAVE; i++)
        d->wave[i] = (float)(int16_t)(raw[2 * i] | raw[2 * i + 1] << 8) * (1.0f / 32768.0f);
    d->count = n;
    return 0;
}

static int oot_background(void *mem)
{
    oot_rom_t *s = (oot_rom_t *)mem;
    if (!__atomic_exchange_n(&s->load_req, 0, __ATOMIC_SEQ_CST))
        return 0;
    const amyx_dsp_host_t *h = s->host;
    int64_t sz = h->file_size(h->ctx, OOT_ROM_PATH);
    if (sz < 0) {
        h->status(h->ctx, "MISSING: " OOT_ROM_PATH);
        return 0;
    }
    const oot_rom_data_t *d =
        (const oot_rom_data_t *)h->shared_get(h->ctx, OOT_ROM_KEY, sizeof(oot_rom_data_t), fill_rom, s);
    if (!d) {
        h->status(h->ctx, "ERROR: " OOT_ROM_PATH ": bad format");
        return 0;
    }
    __atomic_store_n(&s->rom, d, __ATOMIC_RELEASE);   // names and wave complete: publish
    h->status(h->ctx, "");
    return 0;
}

// ---- the engine (audio thread)
typedef struct {
    oot_rom_t *s;
    const oot_rom_data_t *d;
} render_ctx_t;

static void render_chunk(void *ctx, float *const *out, uint32_t n)
{
    render_ctx_t *rc = (render_ctx_t *)ctx;
    oot_rom_t *s = rc->s;
    uint32_t nat = native_rates[(int)s->vals[P_NATIVE]];
    if (!rc->d || s->note < 0) {
        memset(out[0], 0, n * sizeof(float));
        memset(out[1], 0, n * sizeof(float));
        return;
    }
    float f = s->freq * (float)((int)s->vals[P_PROGRAM] % 4 + 1);
    float inc = f * (float)OOT_WAVE / (float)nat, g = s->vals[P_LEVEL] * s->vel;
    for (uint32_t i = 0; i < n; i++) {
        int k = (int)s->phase;
        float fr = s->phase - (float)k, a = rc->d->wave[k & (OOT_WAVE - 1)], b = rc->d->wave[(k + 1) & (OOT_WAVE - 1)];
        float y = (a + (b - a) * fr) * g;
        out[0][i] = y;
        out[1][i] = y;
        s->phase += inc;
        if (s->phase >= (float)OOT_WAVE)
            s->phase -= (float)OOT_WAVE;
    }
}

static void oot_process(void *mem, amyx_dsp_io_t *io)
{
    oot_rom_t *s = (oot_rom_t *)mem;
    render_ctx_t rc = { s, __atomic_load_n(&s->rom, __ATOMIC_ACQUIRE) };
    float tmp_l[256], tmp_r[256];
    for (uint32_t done = 0; done < io->n;) {
        uint32_t k = io->n - done > 256 ? 256 : io->n - done;
        float *o[2] = { tmp_l, tmp_r };
        amyx_rs_process(&s->rs, o, k, render_chunk, &rc);
        for (uint32_t i = 0; i < k; i++) {
            io->out[AMYX_DSP_OUT_DAC_L][done + i] += tmp_l[i];
            io->out[AMYX_DSP_OUT_DAC_R][done + i] += tmp_r[i];
        }
        done += k;
    }
}

static void oot_set_param(void *mem, uint32_t i, float v)
{
    oot_rom_t *s = (oot_rom_t *)mem;
    if (i >= P_NUM)
        return;
    if (params[i].flags & AMYX_DSP_PARAM_STEPPED)
        v = floorf(v + 0.5f);
    s->vals[i] = v;
    if (i == P_NATIVE)
        amyx_rs_set_rates(&s->rs, native_rates[(int)v], s->host_rate);
}

static float oot_get_param(void *mem, uint32_t i) { return i < P_NUM ? ((oot_rom_t *)mem)->vals[i] : 0.0f; }

// any non-audio thread, also while background() loads
static void oot_param_str(void *mem, uint32_t i, float v, char *buf, uint32_t len)
{
    oot_rom_t *s = (oot_rom_t *)mem;
    int k = (int)floorf(v + 0.5f);
    if (i == P_PROGRAM) {
        const oot_rom_data_t *d = __atomic_load_n(&s->rom, __ATOMIC_ACQUIRE);
        snprintf(buf, len, "%s", d && k >= 0 && (uint32_t)k < d->count ? d->names[k] : "");
    } else if (i == P_NATIVE) {
        snprintf(buf, len, "%u Hz", (unsigned)native_rates[k < 0 ? 0 : k > 2 ? 2 : k]);
    } else {
        snprintf(buf, len, "%.2f", (double)v);
    }
}

static void oot_note_on(void *mem, uint8_t note, float vel)
{
    oot_rom_t *s = (oot_rom_t *)mem;
    s->note = note;
    s->vel = vel;
    s->freq = 440.0f * powf(2.0f, ((float)note - 69.0f) / 12.0f);
}

static void oot_note_off(void *mem, uint8_t note)
{
    oot_rom_t *s = (oot_rom_t *)mem;
    if (s->note == note)
        s->note = -1;
}

static void oot_all_off(void *mem) { ((oot_rom_t *)mem)->note = -1; }

static void oot_reset(void *mem)
{
    oot_rom_t *s = (oot_rom_t *)mem;
    s->note = -1;
    s->phase = 0.0f;
    amyx_rs_reset(&s->rs);
}

const amyx_dsp_plugin_t amyx_dsp_plugin_oot_rom = {
    .api_version = AMYX_DSP_API_VERSION,
    .name = "oot_rom",
    .description = "API v10 test: a wave from a data file, a 64-frame engine at 32/31.25/20 kHz",
    .license = "MIT",
    .version = 0x010000,
    .category = AMYX_DSP_CAT_SYNTH,
    .flags = AMYX_DSP_FLAG_NO_CV_IN,
    .num_params = P_NUM,
    .params = params,
    .mem_req = oot_mem_req,
    .init = oot_init,
    .process = oot_process,
    .reset = oot_reset,
    .set_param = oot_set_param,
    .param_str = oot_param_str,
    .note_on = oot_note_on,
    .note_off = oot_note_off,
    .all_notes_off = oot_all_off,
    .background = oot_background,
    .get_param = oot_get_param,
    .bus_in = AMYX_DSP_BUS_NONE,
    .bus_out = AMYX_DSP_BUS(AMYX_DSP_OUT_DAC_L) | AMYX_DSP_BUS(AMYX_DSP_OUT_DAC_R),
    .init_ex = oot_init_ex,
    .display_name = "ROM Wave",
};
