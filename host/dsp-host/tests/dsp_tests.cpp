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
    Run r = run(p, 32, g_sr, [](size_t i, int) { return (float)(0.25 * sin(2 * M_PI * ff * (double)i / (double)g_sr)); }, prm, false);
    double s = 0;
    for (size_t i = g_sr / 2; i < g_sr; i++)
        s += (double)r.out[0][i] * r.out[0][i];
    return 20 * log10(sqrt(s / (double)(g_sr - g_sr / 2)) / (0.25 / sqrt(2.0)));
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
        SlotHost h((float)g_sr, 32);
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
        for (int b = 0; b < (int)(2 * g_sr / 32); b++)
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
        Run r = run(p, 32, g_sr, f_music, {{(uint32_t)mix, 0.0f}, {(uint32_t)src, 1.0f}}, false);
        double d = 0;
        for (size_t i = g_sr * 3 / 10; i < g_sr; i++)   // after the 10 ms smoothing has snapped
            d = std::max(d, fabs((double)r.out[0][i] - f_music(i, AMYX_DSP_IN_USB_1)));
        check(d < 1e-6, nm, "mix=0 insert is transparent (after 0.3 s)", std::to_string(d));
        // decay: energy in 0.2-0.4 s vs 1.0-1.2 s with time 0.5 vs 0.9
        auto energy_ratio = [&](float t) {
            Run x = run(p, 32, 2 * g_sr, f_impulse, {{(uint32_t)mix, 1.0f}, {(uint32_t)tim, t}}, false);
            double e1 = 0, e2 = 0;
            for (size_t i = 8820; i < 17640; i++) e1 += (double)x.out[0][i] * x.out[0][i];
            for (size_t i = g_sr; i < g_sr * 6 / 5; i++) e2 += (double)x.out[0][i] * x.out[0][i];
            return 10 * log10((e1 + 1e-30) / (e2 + 1e-30));
        };
        double d5 = energy_ratio(0.5f), d9 = energy_ratio(0.9f);
        check(d5 > d9 && d9 > 0.5, nm, "longer time decays slower",
              "drop 0.3 s->1.1 s: time 0.5 " + std::to_string(d5) + " dB, time 0.9 " + std::to_string(d9) + " dB");
    }
}

// ---- compiled-in logue units: instances <unit>_0, <unit>_1 (per-instance symbol prefix) must be
//      independent. Runs first, before any other use of the instances (units keep state across
//      unit_init(), e.g. the runtime's noise generator): A = _0 alone, B = _1 alone (first use
//      of each: equal only if _1 doesn't see _0's state), then C0/C1 = both interleaved block by
//      block with the same input (equal only if neither disturbs the other).
struct Inst {
    const amyx_dsp_plugin_t *p;
    std::vector<float> mem, fmem;
};
static bool inst_init(Inst &x, const amyx_dsp_plugin_t *p)
{
    x.p = p;
    amyx_dsp_mem_req_t r = p->mem_req((float)g_sr, 32);
    x.mem.assign(r.mem / sizeof(float) + 16, 0.0f);
    x.fmem.assign(r.fast_mem / sizeof(float) + 16, 0.0f);
    return p->init(x.mem.data(), x.fmem.data(), (float)g_sr, 32) == 0;
}
static void inst_block(Inst &x, uint64_t frame, float seed, std::vector<float> &l, std::vector<float> &r)
{
    static float in[AMYX_DSP_NUM_IN][32];
    for (int b = 0; b < AMYX_DSP_NUM_IN; b++)
        for (int i = 0; i < 32; i++)
            in[b][i] = seed * sig_music((size_t)(frame + (uint64_t)i), b);
    float out[AMYX_DSP_NUM_OUT][32] = {};
    amyx_dsp_io_t io;
    memset(&io, 0, sizeof io);
    for (int b = 0; b < AMYX_DSP_NUM_IN; b++)
        io.in[b] = in[b];
    for (int b = 0; b < AMYX_DSP_NUM_OUT; b++)
        io.out[b] = out[b];
    io.cv_out[0] = io.cv_out[1] = NAN;
    io.n = 32;
    io.frame = frame;
    x.p->process(x.mem.data(), &io);
    l.insert(l.end(), out[0], out[0] + 32);
    r.insert(r.end(), out[1], out[1] + 32);
}
static void test_instances(const std::vector<const amyx_dsp_plugin_t *> &list)
{
    for (auto *a : list) {
        std::string n = a->name;
        if (!a->license || strncmp(a->license, "see logue/", 10) || n.size() < 3 || n.substr(n.size() - 2) != "_0")
            continue;
        std::string base = n.substr(0, n.size() - 2);
        const amyx_dsp_plugin_t *b = nullptr;
        for (auto *q : list)
            if (base + "_1" == q->name)
                b = q;
        if (!b)
            continue;
        const int blocks = g_sr / 32;   // 1 s
        auto drive = [&](Inst &x, int blk) {
            if (x.p->note_on && blk == 0)
                x.p->note_on(x.mem.data(), 60, 1.0f);
            if (x.p->note_off && blk == blocks / 2)
                x.p->note_off(x.mem.data(), 60);
            if (blk == 100 && x.p->num_params > 1)
                x.p->set_param(x.mem.data(), 0, x.p->params[0].max);
        };
        Inst x0, x1;
        std::vector<float> al, ar, bl, br, c0l, c0r, c1l, c1r;
        bool ok = inst_init(x0, a) && inst_init(x1, b);
        for (int k = 0; ok && k < blocks; k++) {
            drive(x0, k);
            inst_block(x0, (uint64_t)k * 32, 1.0f, al, ar);
        }
        for (int k = 0; ok && k < blocks; k++) {
            drive(x1, k);
            inst_block(x1, (uint64_t)k * 32, 1.0f, bl, br);
        }
        ok = ok && inst_init(x0, a) && inst_init(x1, b);
        for (int k = 0; ok && k < blocks; k++) {
            drive(x0, k);
            inst_block(x0, (uint64_t)k * 32, 1.0f, c0l, c0r);
            drive(x1, k);
            inst_block(x1, (uint64_t)k * 32, 1.0f, c1l, c1r);
        }
        double dab = 0, dc = 0, e = 0;
        for (size_t i = 0; ok && i < al.size(); i++) {
            dab = std::max(dab, (double)std::max(std::fabs(al[i] - bl[i]), std::fabs(ar[i] - br[i])));
            dc = std::max(dc, (double)std::max(std::fabs(c0l[i] - c1l[i]), std::fabs(c0r[i] - c1r[i])));
            e += (double)al[i] * al[i];
        }
        check(ok && dab == 0.0 && dc == 0.0 && e > 0, base.c_str(), "instances _0/_1 independent",
              "init " + std::string(ok ? "ok" : "FAILED") + ", first use _0 vs _1: max diff " + std::to_string(dab) +
                  ", interleaved _0 vs _1: max diff " + std::to_string(dc) + ", energy " + std::to_string(e));
    }
}

// compiled-in logue units: init + note + 1 s must render the same after any history (the
// runtime noise generator is reseeded per instance at init). Run 1 = first use, then 1 s of
// other activity, then run 2 from a fresh init: bit-identical.
static void test_reinit(const std::vector<const amyx_dsp_plugin_t *> &list)
{
    for (auto *a : list) {
        // compiled-in only: a run-time loaded logue:x.so keeps its state across re-inits (no
        // state snapshot there; every load is a fresh copy instead)
        if (!a->license || strncmp(a->license, "see logue/", 10) || !strncmp(a->name, "logue_", 6))
            continue;
        const int blocks = g_sr / 32;
        auto runit = [&](std::vector<float> &l, std::vector<float> &r, int note) {
            Inst x;
            bool ok = inst_init(x, a);
            for (int k = 0; ok && k < blocks; k++) {
                if (x.p->note_on && k == 3)
                    x.p->note_on(x.mem.data(), (uint8_t)note, 0.8f);
                inst_block(x, (uint64_t)k * 32, 1.0f, l, r);
            }
            return ok;
        };
        std::vector<float> l1, r1, l2, r2, lx, rx;
        bool ok = runit(l1, r1, 60) && runit(lx, rx, 72) && runit(l2, r2, 60);
        double d = 0, e = 0;
        for (size_t i = 0; ok && i < l1.size(); i++) {
            d = std::max(d, (double)std::max(std::fabs(l1[i] - l2[i]), std::fabs(r1[i] - r2[i])));
            e += (double)l1[i] * l1[i];
        }
        check(ok && d == 0.0 && e > 0, a->name, "reproducible after re-init (runtime noise reseeded)",
              "max diff " + std::to_string(d) + ", energy " + std::to_string(e));
    }
}

// compiled-in logue oscillators: note 69 must sound at the unit's own (48 kHz, native) pitch at
// the harness rate too: at 44100 that is the forced_48k retune through the context pitch, at
// 48000 nothing to do. Units that take their pitch from the note number instead of the context
// (pluck: note_to_hz(note)) can't be retuned: a warning. Pitch: autocorrelation peak, parabolic.
static double osc_pitch(const amyx_dsp_plugin_t *a, unsigned sr)
{
    unsigned keep = g_sr;
    g_sr = sr;
    Inst x;
    std::vector<float> l, r;
    double f = 0;
    if (inst_init(x, a)) {
        const int blocks = (int)sr / 32;
        for (int k = 0; k < blocks; k++) {
            if (k == 0)
                x.p->note_on(x.mem.data(), 69, 0.8f);
            inst_block(x, (uint64_t)k * 32, 0.0f, l, r);
        }
        size_t s0 = sr / 4, N = sr / 2;   // 0.25..0.75 s
        double p0 = sr / 440.0;
        int lo = (int)(p0 * 0.85), hi = (int)(p0 * 1.15) + 1;
        std::vector<double> ac((size_t)hi + 2, 0.0);
        for (int lag = lo - 1; lag <= hi + 1; lag++)
            for (size_t i = s0; i < s0 + N; i++)
                ac[(size_t)lag] += (double)l[i] * l[i + (size_t)lag];
        int best = lo;
        for (int lag = lo; lag <= hi; lag++)
            if (ac[(size_t)lag] > ac[(size_t)best])
                best = lag;
        double y0 = ac[(size_t)best - 1], y1 = ac[(size_t)best], y2 = ac[(size_t)best + 1];
        double d = (y0 - 2 * y1 + y2) != 0 ? 0.5 * (y0 - y2) / (y0 - 2 * y1 + y2) : 0;
        f = sr / (best + d);
    }
    g_sr = keep;
    return f;
}
static void test_logue_pitch(const std::vector<const amyx_dsp_plugin_t *> &list)
{
    for (auto *a : list) {
        if (!a->license || strncmp(a->license, "see logue/", 10) || a->category != AMYX_DSP_CAT_OSC)
            continue;
        double fn = osc_pitch(a, 48000), f = osc_pitch(a, g_sr);
        double c = 1200 * log2(f / fn);
        std::string d = std::to_string(f) + " Hz at " + std::to_string(g_sr) + " Hz, native (48 kHz) " +
                        std::to_string(fn) + " Hz (" + std::to_string(1200 * log2(fn / 440.0)) + " cents vs 440): " +
                        std::to_string(c) + " cents";
        if (fabs(c) < 2.0)
            check(true, a->name, "note 69 at the unit's native pitch (forced_48k retune)", d);
        else
            g_rep.warn++, printf("WARN %-14s note 69 not at the native pitch (pitch from the note number, not the "
                                 "context: can't be retuned at this rate): %s\n", a->name, d.c_str());
    }
}

int main(int argc, char **argv)
{
    std::vector<const amyx_dsp_plugin_t *> list;
    bool third = false;
    if (argc >= 3 && !strcmp(argv[1], "--rate")) {   // --rate HZ [other args]
        g_sr = (unsigned)atoi(argv[2]);
        argv += 2;
        argc -= 2;
        printf("sample rate %u Hz\n", g_sr);
    }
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
    test_instances(list);
    test_reinit(list);
    test_logue_pitch(list);
    for (auto *p : list)   // compiled-in logue units (logue_gen.py) are third-party code
        test_plugin(p, third || (p->license && !strncmp(p->license, "see logue/", 10)));
    printf("%s: %d pass, %d warn, %d fail\n", g_rep.fail ? "FAILED" : "passed", g_rep.pass, g_rep.warn, g_rep.fail);
    return g_rep.fail ? 1 : 0;
}
