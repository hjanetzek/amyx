// amyx-dsp-test -- plugin unit tests (ctest): every registered plugin, or one .so (--so PATH,
// --so logue:PATH for a logue unit; --third-party relaxes block-size/subnormal checks to warnings)
//   - the generic checks of `amyx-dsp check` (checks.cpp): descriptor, stability, block-size
//     independence, denormal tail, settle cost profile, worst block
//   - whitebox: biquad_eq / mi_reverb smoothers settle EXACTLY (cur == target, not moving)
//   - plugin-specific: biquad_eq magnitude response, mi_reverb dry/wet and decay
#include "checks.hpp"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

using namespace amyx_dsp;

extern "C" {
const amyx_dsp_plugin_t *wb_biquad_eq(void);
int wb_biquad_eq_settled(const void *mem);
const amyx_dsp_plugin_t *wb_mi_reverb(void);
int wb_mi_reverb_settled(const void *mem);
}

static CheckReport g_rep;
static void check(bool ok, const char *plugin, const char *what, const std::string &detail = "")
{
    g_rep.check(ok, plugin, what, detail);
}
#define run run_plugin
#define f_impulse sig_impulse
#define f_noise sig_noise
#define f_music sig_music

static double gain_at(const amyx_dsp_plugin_t *p, const std::vector<std::pair<uint32_t, float>> &prm, double f)
{
    // sine on all inputs; RMS of DAC L over the last 0.5 s vs the input RMS
    static double ff;
    ff = f;
    Run r = run(p, 32, 44100, [](size_t i, int) { return (float)(0.25 * sin(2 * M_PI * ff * (double)i / 44100.0)); }, prm, false);
    double s = 0;
    for (size_t i = 22050; i < 44100; i++)
        s += (double)r.out[0][i] * r.out[0][i];
    return 20 * log10(sqrt(s / 22050.0) / (0.25 / sqrt(2.0)));
}

static int param_index(const amyx_dsp_plugin_t *p, const char *name)
{
    for (uint32_t i = 0; i < p->num_params; i++)
        if (!strcmp(p->params[i].name, name))
            return (int)i;
    return -1;
}

// median ns/block over `blocks` blocks of noise

// (b) exact settle, whitebox
static void test_exact_settle(const amyx_dsp_plugin_t *wb, int (*settled)(const void *), const char *nm)
{
    for (float pos : {0.37f, 0.91f, 0.05f}) {
        SlotHost h(44100.0f, 32);
        h.add(wb);
        for (uint32_t i = 0; i < wb->num_params; i++) {
            const amyx_dsp_param_t &q = wb->params[i];
            if (!(q.flags & AMYX_DSP_PARAM_STEPPED))
                h.set_param_now(0, i, q.min + pos * (q.max - q.min));
        }
        std::vector<float> z(32, 0.1f);
        const float *ip[AMYX_DSP_NUM_IN];
        for (int i = 0; i < AMYX_DSP_NUM_IN; i++)
            ip[i] = z.data();
        for (int b = 0; b < 2 * 44100 / 32; b++)
            h.process_block(ip, nullptr, 32);
        char d[64];
        snprintf(d, sizeof d, "params at %.0f%% of their range, 2 s", pos * 100.0);
        check(settled(h.slot(0).mem) != 0, nm, "settle (b): every smoothed param exactly at target", d);
    }
}

static void test_plugin(const amyx_dsp_plugin_t *p, bool third_party)
{
    const char *nm = p->name;
    CheckOpts o;
    o.third_party = third_party;
    run_checks(p, g_rep, o);


    // plugin-specific
    if (!strcmp(nm, "biquad_eq"))
        test_exact_settle(wb_biquad_eq(), wb_biquad_eq_settled, nm);
    if (!strcmp(nm, "mi_reverb"))
        test_exact_settle(wb_mi_reverb(), wb_mi_reverb_settled, nm);
    if (!strcmp(nm, "biquad_eq")) {
        int lg = param_index(p, "low_gain"), lf = param_index(p, "low_freq"), m1g = param_index(p, "mid1_gain"),
            m1f = param_index(p, "mid1_freq"), m1q = param_index(p, "mid1_q");
        double flat = gain_at(p, {}, 1000);
        check(fabs(flat) < 0.05, nm, "flat at default params (1 kHz)", std::to_string(flat) + " dB");
        std::vector<std::pair<uint32_t, float>> ls = {{(uint32_t)lf, 200.0f}, {(uint32_t)lg, 6.0f}};
        double g20 = gain_at(p, ls, 30), g10k = gain_at(p, ls, 10000);
        check(fabs(g20 - 6.0) < 0.5 && fabs(g10k) < 0.3, nm, "low shelf +6 dB @200 Hz",
              "30 Hz " + std::to_string(g20) + " dB, 10 kHz " + std::to_string(g10k) + " dB");
        std::vector<std::pair<uint32_t, float>> pk = {{(uint32_t)m1f, 1000.0f}, {(uint32_t)m1g, 12.0f}, {(uint32_t)m1q, 1.0f}};
        double gc = gain_at(p, pk, 1000), go = gain_at(p, pk, 8000);
        check(fabs(gc - 12.0) < 0.3 && fabs(go) < 1.0, nm, "peaking +12 dB Q1 @1 kHz",
              "1 kHz " + std::to_string(gc) + " dB, 8 kHz " + std::to_string(go) + " dB");
    }
    if (!strcmp(nm, "mi_reverb")) {
        int mix = param_index(p, "mix"), src = param_index(p, "src"), tim = param_index(p, "time");
        // mix 0 as an insert: output == input (the dry pre-fill)
        Run r = run(p, 32, 44100, f_music, {{(uint32_t)mix, 0.0f}, {(uint32_t)src, 1.0f}}, false);
        double d = 0;
        for (size_t i = 13230; i < 44100; i++)   // after the 10 ms smoothing has snapped
            d = std::max(d, fabs((double)r.out[0][i] - f_music(i, AMYX_DSP_IN_USB_1)));
        check(d < 1e-6, nm, "mix=0 insert is transparent (after 0.3 s)", std::to_string(d));
        // decay: energy in 0.2-0.4 s vs 1.0-1.2 s with time 0.5 vs 0.9
        auto energy_ratio = [&](float t) {
            Run x = run(p, 32, 2 * 44100, f_impulse, {{(uint32_t)mix, 1.0f}, {(uint32_t)tim, t}}, false);
            double e1 = 0, e2 = 0;
            for (size_t i = 8820; i < 17640; i++) e1 += (double)x.out[0][i] * x.out[0][i];
            for (size_t i = 44100; i < 52920; i++) e2 += (double)x.out[0][i] * x.out[0][i];
            return 10 * log10((e1 + 1e-30) / (e2 + 1e-30));
        };
        double d5 = energy_ratio(0.5f), d9 = energy_ratio(0.9f);
        check(d5 > d9 && d9 > 0.5, nm, "longer time decays slower",
              "drop 0.3 s->1.1 s: time 0.5 " + std::to_string(d5) + " dB, time 0.9 " + std::to_string(d9) + " dB");
    }
}

int main(int argc, char **argv)
{
    std::vector<const amyx_dsp_plugin_t *> list;
    bool third = false;
    if (argc == 4 && (!strcmp(argv[3], "--warn-subnormals") || !strcmp(argv[3], "--third-party"))) {
        third = true;
        argc = 3;
    }
    if (argc == 3 && !strcmp(argv[1], "--so")) {
        std::string err;
        const amyx_dsp_plugin_t *p = nullptr;
        try {
            p = strncmp(argv[2], "logue:", 6) == 0 ? find_plugin(argv[2]) : load_so(argv[2], &err);
        } catch (const std::exception &e) {
            err = e.what();
        }
        if (!p) {
            fprintf(stderr, "%s\n", err.c_str());
            return 2;
        }
        list.push_back(p);
    } else {
        list = registry();
    }
    for (auto *p : list)
        test_plugin(p, third);
    printf("%s: %d pass, %d warn, %d fail\n", g_rep.fail ? "FAILED" : "passed", g_rep.pass, g_rep.warn, g_rep.fail);
    return g_rep.fail ? 1 : 0;
}
