// modal_res_variants.cpp -- modal_res built unprefixed (as a small host vendors it, e.g.
// MicroDexed-touch) in its build variants: default, AMYX_MODAL_RES_NO_REVERB,
// AMYX_MODAL_RES_SINGLE_PART and both (one executable per variant, CMake: modal_res_variant_*).
//   - stereo = mono with String+Reverb (model 5) at position 0.5 keeps the string (1.2.1: the
//     mono sum is out - aux there; out + aux cancelled the dry string)
//   - default build: serial process() == the split path (num_parts/process_part/process_mix),
//     bit-exact, in that configuration
//   - NO_REVERB: model 5 plays as String; repeated model/polyphony writes while 5 is selected
//     request no new configuration (no swap; SINGLE_PART: no fade-out) (1.2.1)
// SPDX-License-Identifier: MIT
#include "amyx_dsp.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

extern "C" {
extern const amyx_dsp_plugin_t amyx_dsp_plugin_modal_res;
extern const char amyx_mi_name[];
const char amyx_mi_name[] = "modal_res";   // (mi.cmake generates this per prefixed instance)
}

static const amyx_dsp_plugin_t *P = &amyx_dsp_plugin_modal_res;
static const float kSr = 48000.0f;
static const uint32_t kN = 32;
static int g_fail = 0;

static void check(bool ok, const std::string &what)
{
    printf("  %s  %s\n", ok ? "ok  " : "FAIL", what.c_str());
    if (!ok)
        g_fail = 1;
}

static uint32_t pidx(const char *name)
{
    for (uint32_t i = 0; i < P->num_params; i++)
        if (!strcmp(P->params[i].name, name))
            return i;
    fprintf(stderr, "no param %s\n", name);
    exit(2);
}

struct Inst {
    std::vector<uint8_t> raw;
    void *mem = nullptr;
    float in[AMYX_DSP_NUM_IN][kN] = {}, out[AMYX_DSP_NUM_OUT][kN] = {};
    uint64_t frame = 0;
    // split path scratch: [part][channel][n + extra]
    std::vector<std::vector<std::vector<float>>> scr;
    explicit Inst()
    {
        amyx_dsp_mem_req_t r = P->mem_req(kSr, kN);
        raw.assign(r.mem + 64, 0);
        mem = (void *)(((uintptr_t)raw.data() + 63) & ~(uintptr_t)63);
        if (P->init(mem, nullptr, kSr, kN) != 0) {
            fprintf(stderr, "init failed\n");
            exit(2);
        }
        for (uint32_t k = 0; k < P->num_params; k++)
            if (!(P->params[k].flags & AMYX_DSP_PARAM_OUTPUT))
                P->set_param(mem, k, P->params[k].def);
        scr.assign(P->max_parts ? P->max_parts : 1,
                   std::vector<std::vector<float>>(P->part_channels ? P->part_channels : 1,
                                                   std::vector<float>(kN + P->part_extra_frames, 0.0f)));
    }
    void set(const char *n, float v) { P->set_param(mem, pidx(n), v); }
    float get(const char *n) { return P->get_param(mem, pidx(n)); }
    void bg()
    {
        for (int g = 0; g < 1000 && P->background(mem); g++) {
        }
    }
    // one block; returns the peak of DAC L/R
    float block(bool split = false)
    {
        amyx_dsp_io_t io{};
        for (int k = 0; k < AMYX_DSP_NUM_IN; k++)
            io.in[k] = in[k];
        for (int k = 0; k < AMYX_DSP_NUM_OUT; k++) {
            memset(out[k], 0, sizeof out[k]);
            io.out[k] = out[k];
        }
        io.n = kN;
        io.frame = frame;
        io.cv_out[0] = io.cv_out[1] = NAN;
        bg();
        if (split && P->num_parts) {
            uint32_t np = P->num_parts(mem, &io);
            std::vector<std::vector<float *>> ptrs(np);
            std::vector<float *const *> pp(np);
            uint8_t done[AMYX_DSP_MAX_PARTS];
            for (uint32_t p = 0; p < np; p++) {
                for (auto &c : scr[p])
                    ptrs[p].push_back(c.data());
                pp[p] = ptrs[p].data();
                P->process_part(mem, &io, p, pp[p]);
                done[p] = 1;
            }
            P->process_mix(mem, &io, pp.data(), done, np);
        } else {
            P->process(mem, &io);
        }
        frame += kN;
        float pk = 0;
        for (uint32_t j = 0; j < kN; j++)
            pk = std::fmax(pk, std::fmax(std::fabs(out[0][j]), std::fabs(out[1][j])));
        return pk;
    }
    float run(double sec, bool split = false, std::vector<float> *trace = nullptr)
    {
        float pk = 0;
        for (uint32_t b = 0; b < (uint32_t)(sec * kSr / kN); b++) {
            float x = block(split);
            if (trace)
                trace->insert(trace->end(), out[0], out[0] + kN);
            pk = std::fmax(pk, x);
        }
        return pk;
    }
    // model/stereo settings, then wait for the swap (model_active == want)
    void configure(int model, int stereo, float position)
    {
        set("exciter", 2.0f);   // internal: notes strum
        set("damping", 0.9f);
        set("position", position);
        set("stereo", (float)stereo);
        set("model", (float)model);
        for (int b = 0; b < 2000 && (int)get("model_active") != expect_model(model); b++)
            block();
    }
    static int expect_model(int m)
    {
#ifdef AMYX_MODAL_RES_NO_REVERB
        return m == 5 ? 2 : m;
#else
        return m;
#endif
    }
};

static float play(int model, int stereo, float position, bool split = false, std::vector<float> *trace = nullptr)
{
    Inst x;
    x.configure(model, stereo, position);
    P->note_on(x.mem, 48, 1.0f);
    return x.run(1.0, split, trace);
}

// --hash: an FNV-1a hash of renders at polyphony 1/2/4 (every model, notes, mono/poly note mode,
// serial and split), for comparing builds with different voice capacity (AMYX_RINGS_MAX_POLYPHONY:
// 1/2/4 must not change with it)
static int hash_mode()
{
    uint32_t h = 2166136261u;
    for (int model = 0; model < 6; model++)
        for (int poly = 0; poly < 3; poly++)
            for (int nm = 0; nm < 2; nm++)
                for (int split = 0; split < 2; split++) {
                    Inst x;
                    x.set("exciter", 2.0f);
                    x.set("model", (float)model);
                    x.set("polyphony", (float)poly);
                    x.set("note_mode", (float)nm);
                    x.set("damping", 0.7f);
                    x.run(0.2);
                    std::vector<float> tr;
                    for (int k = 0; k < 6; k++) {
                        P->note_on(x.mem, (uint8_t)(48 + 5 * k), 0.8f);
                        x.run(0.05, split != 0, &tr);
                    }
                    P->pitch_bend(x.mem, 1.5f);
                    x.run(0.2, split != 0, &tr);
                    for (float v : tr) {
                        uint32_t u;
                        memcpy(&u, &v, 4);
                        for (int b = 0; b < 4; b++) {
                            h ^= (u >> (8 * b)) & 255u;
                            h *= 16777619u;
                        }
                    }
                }
    printf("%08x\n", h);
    return 0;
}

int main(int argc, char **argv)
{
    if (argc > 1 && !strcmp(argv[1], "--hash"))
        return hash_mode();
    printf("modal_res variant: %s%s%s\n",
#ifdef AMYX_MODAL_RES_NO_REVERB
           "NO_REVERB ",
#else
           "",
#endif
#ifdef AMYX_MODAL_RES_SINGLE_PART
           "SINGLE_PART ",
#else
           "",
#endif
#if defined(AMYX_MODAL_RES_NO_REVERB) || defined(AMYX_MODAL_RES_SINGLE_PART)
           ""
#else
           "default"
#endif
    );
    // 1. stereo = mono (1) vs odd/even (0), model 5 (String+Reverb) at position 0.5
    float st = play(5, 0, 0.5f), mo = play(5, 1, 0.5f);
    char b[160];
    snprintf(b, sizeof b, "model 5, position 0.5: mono peak %.4f vs odd/even %.4f (mono keeps the string)", mo, st);
    check(mo > 0.02f && mo > 0.5f * st, b);
    float mo_s = play(2, 1, 0.5f);   // String: mono was fine before too
    snprintf(b, sizeof b, "model 2, position 0.5: mono peak %.4f", mo_s);
    check(mo_s > 0.02f, b);
    // auto (2): odd/even for model 5 (unchanged by the fix)
    float au = play(5, 2, 0.5f);
    snprintf(b, sizeof b, "model 5 stereo auto: peak %.4f == odd/even %.4f", au, st);
    check(au == st, b);
#if !defined(AMYX_MODAL_RES_SINGLE_PART)
    // 2. serial == split, bit-exact, in the mono model-5 configuration (the shared mix code)
    std::vector<float> ts, tp;
    play(5, 1, 0.5f, false, &ts);
    play(5, 1, 0.5f, true, &tp);
    check(ts == tp, "mono model 5: serial process() == split path, bit-exact");
#endif
#ifdef AMYX_MODAL_RES_NO_REVERB
    // 3. repeated writes of model 5 (and polyphony) while 5 is selected: no new configuration
    {
        Inst x;
        x.configure(5, 0, 0.3f);
        P->note_on(x.mem, 48, 1.0f);
        x.run(0.3);
        uint32_t late = 0, sw0 = P->swap_stats(x.mem, &late);
        auto energy = [&]() {   // DAC L+R energy of the last block
            double e = 0;
            for (uint32_t j = 0; j < kN; j++)
                e += (double)x.out[0][j] * x.out[0][j] + (double)x.out[1][j] * x.out[1][j];
            return e;
        };
        double before = 0, after = 0;
        for (int b2 = 0; b2 < 32; b2++) {
            x.block();
            before += energy();
        }
        for (int r = 0; r < 32; r++) {   // a UI re-sending its values, one write pair per block
            x.set("model", 5.0f);
            x.set("polyphony", x.get("polyphony"));
            x.block();
            after += energy();
        }
        x.run(0.5);
        uint32_t sw1 = P->swap_stats(x.mem, &late);
        snprintf(b, sizeof b, "NO_REVERB: 32 writes of model 5 / polyphony: swaps %u -> %u (none)", sw0, sw1);
        check(sw1 == sw0, b);
        snprintf(b, sizeof b, "NO_REVERB: no fade-out during the writes (energy %.3g vs %.3g in the 32 blocks before)",
                 after, before);
        check(after > 0.5 * before, b);
        check((int)x.get("model_active") == 2, "NO_REVERB: model 5 plays as String (model_active 2)");
    }
    {   // the same while the request for 5 is still pending: re-writes must not restart it
        auto swap_time = [](int writes) {
            Inst x;
            x.configure(0, 0, 0.3f);
            P->note_on(x.mem, 48, 1.0f);
            x.run(0.1);
            x.set("model", 5.0f);
            for (int b2 = 1; b2 < 4000; b2++) {
                if (b2 < writes) {
                    x.set("model", 5.0f);
                    x.set("polyphony", x.get("polyphony"));
                }
                x.block();
                if ((int)x.get("model_active") == 2)
                    return b2;
            }
            return -1;
        };
        int t0 = swap_time(0), t1 = swap_time(t0 > 2 ? t0 - 1 : 1);
        snprintf(b, sizeof b, "NO_REVERB: model 5 re-written every block while pending: swap after %d blocks (alone %d)", t1,
                 t0);
        check(t0 > 0 && t1 == t0, b);
    }
#endif
    printf("%s\n", g_fail ? "FAILED" : "passed");
    return g_fail;
}
