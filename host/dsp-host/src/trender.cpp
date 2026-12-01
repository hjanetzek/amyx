// trender.cpp -- the host twin of the board's D T test renders (dsp_host_ctl.c test_cmd/test_fp):
// the same scratch instance setup, input, note pattern, synchronous background() and FNV-1a hashes,
// so `amyx-dsp trender P N ...` prints the board's `D T P N ...` reply (minus ms=) and --out writes
// what `amyx-test dsp capture P N ... --out` reads back (float32 DAC L/R), for `amyx-dsp diff`.
// Keep it in step with test_cmd() when that changes.
#include "trender.hpp"

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <stdexcept>
#include <vector>

#include "slot_host.hpp"
#include "wav.hpp"

namespace amyx_dsp {

namespace {

const uint32_t kB = 32;           // the board's DSP_B
const float kSr = 48000.0f;       // DSP_SR
const uint32_t kMaxParts = 8;     // DSP_MAX_PARTS
const uint32_t kMaxPartCh = 4;    // DSP_MAX_PART_CH

uint32_t fnv_word(uint32_t h, uint32_t u)
{
    for (int k = 0; k < 4; k++)
        h = (h ^ ((u >> (8 * k)) & 255u)) * 16777619u;
    return h;
}

uint32_t fbits(float x)
{
    uint32_t u;
    memcpy(&u, &x, 4);
    return u;
}

// T fp [n]: libm/FPU result hashes on n LCG inputs (same inputs as the board)
int trender_fp(uint32_t cnt)
{
    if (!cnt)
        cnt = 100000;
    uint32_t rng = 12345u, h[10];
    for (int k = 0; k < 10; k++)
        h[k] = 2166136261u;
    for (uint32_t i = 0; i < cnt; i++) {
        rng = rng * 1664525u + 1013904223u;
        uint32_t ux = (rng >> 9) | 0x3f800000u;
        rng = rng * 1664525u + 1013904223u;
        uint32_t uy = (rng >> 9) | 0x3f800000u;
        float mx, my;
        memcpy(&mx, &ux, 4);
        memcpy(&my, &uy, 4);
        float x = ldexpf(mx, (int)(i % 40) - 20), y = ldexpf(my, (int)(i % 30) - 15);
        float a = mx * 4.0f - 6.0f;
        h[0] = fnv_word(h[0], fbits(sqrtf(x)));
        h[1] = fnv_word(h[1], fbits(x / y));
        h[2] = fnv_word(h[2], fbits(1.0f / x));
        h[3] = fnv_word(h[3], fbits(1.0f / sqrtf(x)));
        h[4] = fnv_word(h[4], fbits(expf(a * 4.0f)));
        h[5] = fnv_word(h[5], fbits(logf(x)));
        h[6] = fnv_word(h[6], fbits(sinf(a * 3.0f)));
        h[7] = fnv_word(h[7], fbits(cosf(a * 3.0f)));
        h[8] = fnv_word(h[8], fbits(powf(mx, a)));
        h[9] = fnv_word(h[9], fbits(tanhf(a)));
    }
    printf("n=%u;sqrt=%08x;div=%08x;recip=%08x;rsqrt=%08x;exp=%08x;log=%08x;sin=%08x;cos=%08x;pow=%08x;tanh=%08x\n", cnt,
           h[0], h[1], h[2], h[3], h[4], h[5], h[6], h[7], h[8], h[9]);
    return 0;
}

void *alloc16(size_t n)
{
    n = (n + 15u) & ~(size_t)15u;
    void *p = aligned_alloc(16, n ? n : 16);
    if (!p)
        throw std::runtime_error("trender: out of memory");
    memset(p, 0, n ? n : 16);
    return p;
}

} // namespace

int cmd_trender(const std::vector<std::string> &args, const std::string &out)
{
    if (args.empty())
        throw std::runtime_error("trender: PLUGIN [BLOCKS] [split=1] [notes=P] [PARAM=V...] [--out F.wav] | trender fp [N]");
    if (args[0] == "fp")
        return trender_fp(args.size() > 1 ? (uint32_t)strtoul(args[1].c_str(), nullptr, 10) : 0u);
    const amyx_dsp_plugin_t *p = find_plugin(args[0]);
    if (!p)
        throw std::runtime_error("trender: no plugin '" + args[0] + "'");
    uint32_t blocks = args.size() > 1 ? (uint32_t)strtoul(args[1].c_str(), nullptr, 10) : 0u;
    if (!blocks)
        blocks = 2000;
    int split = 0, notes = 0;
    std::vector<std::pair<std::string, std::string>> kvs;
    for (size_t a = 2; a < args.size(); a++) {
        size_t eq = args[a].find('=');
        if (eq == std::string::npos)
            continue;
        std::string k = args[a].substr(0, eq), v = args[a].substr(eq + 1);
        if (k == "split")
            split = atoi(v.c_str());
        else if (k == "notes")
            notes = atoi(v.c_str());
        else   // cap=, dump=, ctx= (board-only) match no param and are ignored, as on the board
            kvs.emplace_back(k, v);
    }
    if (split && (p->api_version < 6 || !p->num_parts))
        throw std::runtime_error(std::string("trender: '") + p->name + "' has no v6 parts");
    amyx_dsp_mem_req_t req = p->mem_req ? p->mem_req(kSr, kB) : amyx_dsp_mem_req_t{0, 0};
    void *mem = alloc16(req.mem);
    void *fast = req.fast_mem ? alloc16(req.fast_mem) : nullptr;
    if (p->init(mem, fast, kSr, kB) != 0)
        throw std::runtime_error(std::string("trender: '") + p->name + "' init failed");
    auto is_out = [&](uint32_t q) { return (p->params[q].flags & AMYX_DSP_PARAM_OUTPUT) != 0; };
    for (uint32_t q = 0; q < p->num_params; q++)
        if (p->set_param && !is_out(q))
            p->set_param(mem, q, p->params[q].def);
    for (auto &kv : kvs) {   // the last param of that name wins (as the board's loop)
        int pi = -1;
        for (uint32_t q = 0; q < p->num_params; q++)
            if (kv.first == p->params[q].name)
                pi = (int)q;
        if (pi < 0 || is_out((uint32_t)pi) || !p->set_param)
            continue;
        const amyx_dsp_param_t &d = p->params[pi];
        float v = strtof(kv.second.c_str(), nullptr);
        v = v < d.min ? d.min : v > d.max ? d.max : v;
        if (d.flags & AMYX_DSP_PARAM_STEPPED)
            v = roundf(v);
        p->set_param(mem, (uint32_t)pi, v);
    }
    static float in[AMYX_DSP_NUM_IN][kB], o[AMYX_DSP_NUM_OUT][kB];
    amyx_dsp_io_t io{};
    io.n = kB;
    for (int b = 0; b < AMYX_DSP_NUM_IN; b++)
        io.in[b] = in[b];
    for (int b = 0; b < AMYX_DSP_NUM_OUT; b++)
        io.out[b] = o[b];
    uint32_t np_max = split ? (p->max_parts > kMaxParts ? kMaxParts : p->max_parts) : 0;
    uint32_t fr = split ? ((kB + p->part_extra_frames + 3u) & ~3u) : 0;
    std::vector<float> scr(split ? (size_t)np_max * p->part_channels * fr : 0, 0.0f);
    float *ch[kMaxParts][kMaxPartCh];
    float *const *sc[kMaxParts];
    for (uint32_t q = 0; q < kMaxParts; q++) {
        for (uint32_t c = 0; c < kMaxPartCh; c++)
            ch[q][c] = split && q < np_max && c < p->part_channels ? scr.data() + (q * p->part_channels + c) * fr : nullptr;
        sc[q] = ch[q];
    }
    uint8_t done[kMaxParts];
    memset(done, 1, sizeof done);
    Wav w;
    w.rate = (unsigned)kSr;
    if (!out.empty())
        w.ch.assign(2, std::vector<float>((size_t)blocks * kB, 0.0f));
    uint32_t rng = 12345u, h = 2166136261u;
    for (uint32_t blk = 0; blk < blocks; blk++) {
        for (uint32_t i = 0; i < kB; i++) {
            uint32_t f = blk * kB + i;
            rng = rng * 1664525u + 1013904223u;
            float x = f % 24000u < 960u ? (float)((int32_t)rng >> 8) * (0.5f / 8388608.0f) : 0.0f;
            x += (i & 1) ? -1e-20f : 1e-20f;
            for (int b = 0; b < AMYX_DSP_NUM_IN; b++)
                in[b][i] = x;
        }
        for (int b = 0; b < AMYX_DSP_NUM_OUT; b++)
            memset(o[b], 0, sizeof o[b]);
        io.cv_in[0] = io.cv_in[1] = 0.0f;
        io.cv_out[0] = io.cv_out[1] = NAN;
        io.frame = (uint64_t)blk * kB;
        if (notes > 0 && p->note_on) {   // note 48 + 7k mod 24 on at k*period, off at k*period + period/2
            uint32_t kq = blk / (uint32_t)notes, ph = blk % (uint32_t)notes;
            uint8_t note = (uint8_t)(48 + (kq * 7) % 24);
            if (ph == 0)
                p->note_on(mem, note, 0.8f);
            else if (ph == (uint32_t)notes / 2 && p->note_off)
                p->note_off(mem, note);
        }
        if (p->background)
            for (int g = 0; g < 100000 && p->background(mem); g++) {
            }
        if (split) {
            uint32_t np = p->num_parts(mem, &io);
            if (np > np_max)
                np = np_max;
            for (uint32_t q = 0; q < np; q++)
                p->process_part(mem, &io, q, sc[q]);
            p->process_mix(mem, &io, sc, done, np);
        } else {
            p->process(mem, &io);
        }
        for (int b = 0; b < AMYX_DSP_NUM_OUT; b++)
            for (uint32_t i = 0; i < kB; i++)
                h = fnv_word(h, fbits(o[b][i]));
        if (!out.empty())
            for (uint32_t i = 0; i < kB; i++) {
                w.ch[0][(size_t)blk * kB + i] = o[AMYX_DSP_OUT_DAC_L][i];
                w.ch[1][(size_t)blk * kB + i] = o[AMYX_DSP_OUT_DAC_R][i];
            }
        if ((blk + 1) % 100 == 0)
            printf("b%u=%08x;", blk + 1, h);
    }
    printf("plugin=%s;blocks=%u;split=%d;hash=%08x\n", p->name, blocks, split, h);
    if (!out.empty()) {
        wav_write(out, w, true);
        printf("  %s: %u frames -> %s\n", p->name, blocks * kB, out.c_str());
    }
    free(mem);
    free(fast);
    return 0;
}

} // namespace amyx_dsp
