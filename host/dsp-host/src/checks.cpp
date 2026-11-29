// checks.cpp -- see checks.hpp
#include "checks.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <map>
#include <random>

#include "kernels.h"

namespace amyx_dsp {

unsigned g_sr = 44100;

void CheckReport::ok(const char *p, const std::string &w, const std::string &d)
{
    pass++;
    if (verbose)
        printf("PASS %-14s %s%s%s\n", p, w.c_str(), d.empty() ? "" : ": ", d.c_str());
}
void CheckReport::warning(const char *p, const std::string &w, const std::string &d)
{
    warn++;
    printf("WARN %-14s %s%s%s\n", p, w.c_str(), d.empty() ? "" : ": ", d.c_str());
}
void CheckReport::failure(const char *p, const std::string &w, const std::string &d)
{
    fail++;
    printf("FAIL %-14s %s%s%s\n", p, w.c_str(), d.empty() ? "" : ": ", d.c_str());
}
void CheckReport::check(bool good, const char *p, const std::string &w, const std::string &d)
{
    if (good)
        ok(p, w, d);
    else
        failure(p, w, d);
}
void CheckReport::info(const char *p, const std::string &w, const std::string &d)
{
    printf("info %-14s %s%s%s\n", p, w.c_str(), d.empty() ? "" : ": ", d.c_str());
}

static std::string fmt(const char *f, ...) __attribute__((format(printf, 1, 2)));
static std::string fmt(const char *f, ...)
{
    char b[512];
    va_list ap;
    va_start(ap, f);
    vsnprintf(b, sizeof b, f, ap);
    va_end(ap);
    return b;
}

float sig_impulse(size_t i, int) { return i == 0 ? 1.0f : 0.0f; }
float sig_noise(size_t i, int b)
{
    uint32_t x = (uint32_t)(i * 2654435761u) ^ (uint32_t)(b * 40503u) ^ 1u;
    x ^= x >> 13;
    x *= 0x5bd1e995u;
    x ^= x >> 15;
    return (float)(x & 0xFFFFu) / 32768.0f - 1.0f;
}
float sig_music(size_t i, int b)
{
    double t = (double)i / (double)g_sr;
    return (float)(0.3 * sin(2 * M_PI * (220.0 + 110.0 * b) * t) + 0.1 * sig_noise(i, b) * (fmod(t, 0.25) < 0.02 ? 1 : 0));
}

Run run_plugin(const amyx_dsp_plugin_t *p, uint32_t n, size_t frames, float (*fn)(size_t, int),
               const std::vector<std::pair<uint32_t, float>> &params, bool note)
{
    SlotHost h((float)g_sr, n);
    int s = h.add(p);
    for (auto &kv : params)
        h.set_param_now(s, kv.first, kv.second);
    if (note) {
        const uint8_t on[3] = {0x90, 60, 100};
        h.post_midi(on, 3);
    }
    std::vector<std::vector<float>> ib(AMYX_DSP_NUM_IN, std::vector<float>(frames));
    for (int b = 0; b < AMYX_DSP_NUM_IN; b++)
        for (size_t i = 0; i < frames; i++)
            ib[(size_t)b][i] = fn(i, b);
    Run r;
    r.out.assign(AMYX_DSP_NUM_OUT, std::vector<float>(frames, 0.0f));
    const float *ip[AMYX_DSP_NUM_IN];
    float *op[AMYX_DSP_NUM_OUT];
    for (int i = 0; i < AMYX_DSP_NUM_IN; i++)
        ip[i] = ib[(size_t)i].data();
    for (int k = 0; k < AMYX_DSP_NUM_OUT; k++)
        op[k] = r.out[(size_t)k].data();
    h.process(ip, op, frames);
    r.nonfinite = h.slot(0).nonfinite;
    r.subnormals = h.slot(0).subnormals;
    r.peak = h.slot(0).peak;
    return r;
}

std::vector<double> esp_ratios_from_file(const std::string &path, bool print)
{
    // host ns per kernel call at n = 32
    std::map<std::string, double> host;
    std::vector<float> buf(AMYX_KERNEL_MAX_N);
    std::mt19937 rng(1);
    std::uniform_real_distribution<float> u(-0.25f, 0.25f);
    for (uint32_t k = 0; k < amyx_num_kernels; k++) {
        void *st = aligned_zalloc(AMYX_KERNEL_STATE_BYTES);
        std::vector<double> t;
        for (int rep = 0; rep < 20000; rep++) {
            for (int i = 0; i < 32; i++)
                buf[(size_t)i] = u(rng);
            auto a = std::chrono::steady_clock::now();
            amyx_kernels[k].run(buf.data(), 32, st);
            t.push_back((double)std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now() - a).count());
        }
        std::sort(t.begin(), t.end());
        host[amyx_kernels[k].name] = std::max(1.0, t[t.size() / 2]);
        aligned_free(st);
    }
    std::vector<double> r;
    std::ifstream f(path);
    if (!f)
        throw std::runtime_error("cannot open " + path);
    std::string line;
    while (std::getline(f, line)) {
        line = line.substr(0, line.find('#'));
        char name[64];
        double cyc;
        if (sscanf(line.c_str(), "%63s %lf", name, &cyc) != 2)
            continue;
        auto it = host.find(name);
        if (it == host.end())
            continue;
        double esp_ns = cyc / 240e6 * 1e9;
        r.push_back(esp_ns / it->second);
        if (print)
            printf("  calib %-14s ESP %8.0f cycles = %7.0f ns, host %6.0f ns -> ratio %.1fx\n", name, cyc, esp_ns,
                   it->second, r.back());
    }
    std::sort(r.begin(), r.end());
    return r;
}

// per-block timer over a SlotHost driven with noise
struct Driver {
    SlotHost h;
    std::vector<float> in, o[AMYX_DSP_NUM_OUT];
    const float *ip[AMYX_DSP_NUM_IN];
    float *op[AMYX_DSP_NUM_OUT];
    size_t pos = 0;
    explicit Driver(const amyx_dsp_plugin_t *p) : h((float)g_sr, 32), in(32)
    {
        h.check_outputs = false;
        h.add(p);
        for (int k = 0; k < AMYX_DSP_NUM_OUT; k++) {
            o[k].assign(32, 0.0f);
            op[k] = o[k].data();
        }
        for (int i = 0; i < AMYX_DSP_NUM_IN; i++)
            ip[i] = in.data();
        const uint8_t on[3] = {0x90, 60, 100};
        h.post_midi(on, 3);
    }
    double block()
    {
        for (int i = 0; i < 32; i++)
            in[(size_t)i] = 0.25f * sig_noise(pos++, 0);
        auto a = std::chrono::steady_clock::now();
        h.process_block(ip, op, 32);
        return (double)std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now() - a).count();
    }
    void run(double sec)
    {
        for (size_t b = 0; b < (size_t)(sec * (double)g_sr / 32.0); b++)
            block();
    }
    double median(int blocks)
    {
        std::vector<double> t;
        for (int b = 0; b < blocks; b++)
            t.push_back(block());
        std::sort(t.begin(), t.end());
        return t[t.size() / 2];
    }
    void change_params(float pos)
    {
        const amyx_dsp_plugin_t *p = h.slot(0).p;
        for (uint32_t i = 0; i < p->num_params; i++) {
            const amyx_dsp_param_t &q = p->params[i];
            if (!(q.flags & AMYX_DSP_PARAM_STEPPED))
                h.set_param_now(0, i, q.min + pos * (q.max - q.min));
        }
    }
};

static unsigned long long cnt_total(unsigned long long *snap)
{
    unsigned long long t = 0;
    for (int i = 0; i < AMYX_CNT_N; i++) {
        t += amyx_cnt[i] - (snap ? snap[i] : 0);
    }
    return t;
}

static std::string cnt_detail(const unsigned long long *before, double blocks)
{
    std::string s;
    for (int i = 0; i < AMYX_CNT_N; i++) {
        unsigned long long d = amyx_cnt[i] - before[i];
        if (d)
            s += fmt("%s %.2f ", amyx_cnt_names[i], (double)d / blocks);
    }
    return s.empty() ? "none" : s + "per block";
}

void run_checks(const amyx_dsp_plugin_t *p, CheckReport &r, const CheckOpts &o)
{
    const char *nm = p->name;
    const double budget_ns = 32.0 / (double)g_sr * 1e9;
    // ---- descriptor
    r.check(p->api_version == AMYX_DSP_API_VERSION, nm, "descriptor: api_version");
    bool params_ok = true;
    for (uint32_t i = 0; i < p->num_params; i++) {
        const amyx_dsp_param_t &q = p->params[i];
        params_ok &= q.name && q.unit && q.min <= q.def && q.def <= q.max;
    }
    r.check(params_ok, nm, "descriptor: parameter table (min <= def <= max)");
    if (p->param_str) {
        SlotHost h((float)g_sr, 32);
        int s = h.add(p);
        bool ok = true;
        for (uint32_t i = 0; i < p->num_params; i++) {
            char buf[32];
            memset(buf, 'x', sizeof buf);
            p->param_str(h.slot((size_t)s).mem, i, p->params[i].max, buf, sizeof buf);
            ok &= memchr(buf, 0, sizeof buf) != nullptr;
        }
        r.check(ok, nm, "descriptor: param_str terminates within len");
    }
    // ---- stability
    Run ir = run_plugin(p, 32, 3 * g_sr, sig_impulse);
    r.check(ir.nonfinite == 0 && ir.subnormals == 0, nm, "impulse response finite, no subnormals",
            fmt("peak %.3f, subnormals %llu", ir.peak, (unsigned long long)ir.subnormals));
    double tail = 0;
    for (size_t i = 3 * g_sr - g_sr / 10; i < 3 * g_sr; i++)
        tail = std::max(tail, (double)fabsf(ir.out[0][i]));
    if (p->category != AMYX_DSP_CAT_OSC && p->category != AMYX_DSP_CAT_SYNTH)
        r.check(tail < 0.05, nm, "impulse response decays (last 0.1 s of 3 s)", fmt("max %.4f", tail));
    static const char *const mn[] = {"extreme params: all at min", "extreme params: all at max",
                                     "extreme params: random #1", "extreme params: random #2"};
    for (int mode = 0; mode < 4; mode++) {
        std::vector<std::pair<uint32_t, float>> prm;
        std::mt19937 rng(42u + (unsigned)mode);
        for (uint32_t i = 0; i < p->num_params; i++) {
            const amyx_dsp_param_t &q = p->params[i];
            float v = mode == 0 ? q.min : mode == 1 ? q.max : q.min + (q.max - q.min) * std::uniform_real_distribution<float>(0, 1)(rng);
            prm.emplace_back(i, v);
        }
        Run x = run_plugin(p, 32, 2 * g_sr, sig_noise, prm);
        // bounded, not unity: all-max gain bands stack (biquad_eq all at max: 90 at 44.1k, 105 at
        // 48k on this noise); a blow-up is orders of magnitude beyond (or non-finite)
        std::string pv;
        if (x.nonfinite || x.peak >= 1000.0)
            for (auto &q : prm)
                pv += fmt(" %s=%g", p->params[q.first].name, (double)q.second);
        r.check(x.nonfinite == 0 && x.peak < 1000.0, nm, mn[mode],
                fmt("peak %.2f, non-finite %llu", x.peak, (unsigned long long)x.nonfinite) + pv);
    }
    // ---- block-size independence
    {
        Run ref = run_plugin(p, 32, g_sr, sig_music);
        double worst = 0;
        uint32_t worst_n = 0;
        for (uint32_t n = 1; n <= 64; n++) {
            if (n == 32 || (o.quick && n % 7 != 1))
                continue;
            Run x = run_plugin(p, n, g_sr, sig_music);
            for (int b = 0; b < AMYX_DSP_NUM_OUT; b++)
                for (size_t i = 0; i < ref.out[(size_t)b].size(); i++) {
                    double d = fabs((double)x.out[(size_t)b][i] - ref.out[(size_t)b][i]);
                    if (d > worst) {
                        worst = d;
                        worst_n = n;
                    }
                }
        }
        std::string d = fmt("max diff %g", worst) + (worst > 0 ? fmt(" at n=%u", worst_n) : "");
        if (worst > 1e-6 && o.third_party)
            r.warning(nm, "block-size independence n=1..64 vs n=32 (control values updated per block)", d);
        else
            r.check(worst <= 1e-6, nm, "block-size independence n=1..64 vs n=32", d);
    }
    // ---- denormal tail
    {
        SlotHost h((float)g_sr, 32);
        h.add(p);
        std::vector<float> imp(32, 0.0f), z(32, 0.0f), ob[AMYX_DSP_NUM_OUT];
        imp[0] = 1.0f;
        const float *ip[AMYX_DSP_NUM_IN];
        float *op[AMYX_DSP_NUM_OUT];
        for (int k = 0; k < AMYX_DSP_NUM_OUT; k++) {
            ob[k].assign(32, 0.0f);
            op[k] = ob[k].data();
        }
        for (int i = 0; i < AMYX_DSP_NUM_IN; i++)
            ip[i] = imp.data();
        h.process_block(ip, op, 32);
        for (int i = 0; i < AMYX_DSP_NUM_IN; i++)
            ip[i] = z.data();
        for (size_t b = 0; b < (size_t)((o.quick ? 10 : 30) * g_sr / 32); b++)
            h.process_block(ip, op, 32);
        uint64_t sn = h.slot(0).subnormals;
        if (sn && o.third_party && !h.slot(0).nonfinite)
            r.warning(nm, "silence tail: subnormal outputs (no denormal protection in the unit)", std::to_string(sn));
        else
            r.check(sn == 0 && h.slot(0).nonfinite == 0, nm, "silence tail: no subnormal outputs", std::to_string(sn));
    }
    // ---- (a) settle: cost-over-time profile after a parameter change
    double steady_ns = 0;
    {
        double best_ratio = 1e9, best_base = 0, best_after = 0;
        std::vector<std::pair<double, double>> prof;
        for (int rep = 0; rep < 3; rep++) {   // best of 3 against host timing noise
            Driver base(p), a(p);
            base.run(1.0);
            double vb = base.median(2000);
            a.run(0.2);
            a.change_params(0.37f);
            std::vector<std::pair<double, double>> pr;
            double t = 0;
            const double win = 0.1;
            while (t < o.settle_s + 2.0) {
                pr.emplace_back(t, a.median((int)(win * g_sr / 32)));
                t += win;
            }
            double va = a.median(2000);
            if (va / vb < best_ratio) {
                best_ratio = va / vb;
                best_base = vb;
                best_after = va;
                prof = pr;
            }
        }
        steady_ns = best_base;
        // time at which the profile is back within 1.5x (+100 ns host jitter) of the never-changed steady cost
        double settled_at = -1;
        for (auto &e : prof)
            if (e.second <= 1.5 * best_base + 100.0) {
                if (settled_at < 0)
                    settled_at = e.first;
            } else {
                settled_at = -1;
            }
        std::string prs;
        for (auto &e : prof)
            if (fabs(e.first - 0.0) < 1e-9 || fabs(e.first - 0.5) < 1e-6 || fabs(e.first - 1.0) < 1e-6 ||
                fabs(e.first - 2.0) < 1e-6 || fabs(e.first - 3.9) < 1e-6)
                prs += fmt("%.1fs %.0f  ", e.first, e.second);
#ifdef AMYX_DSP_SANITIZED
        // ASan/UBSan timings are too noisy for a cost threshold
        r.info(nm,
#else
        r.check(settled_at >= 0 && settled_at <= o.settle_s, nm,
#endif
                fmt("settle (a): steady cost reached within %.1f s of a parameter change", o.settle_s),
                fmt("never-changed %.0f ns/block, after change: %s-> %s", best_base, prs.c_str(),
                    settled_at >= 0 ? fmt("settled at %.1f s", settled_at).c_str() : "NOT settled"));
        (void)best_after;
    }
    // ---- reconfiguration spikes: every stepped param through its values (models, modes); the
    //      worst process() block in the swap window after each change vs the steady median.
    //      With background() (API v4) the preparation runs outside process() (synchronously,
    //      between blocks), so process() must not spike: FAIL; without it: WARN (the spike is
    //      real on the board: a glitch at every mode change)
    {
        // three repetitions, the smallest worst block counts: a reconfiguration spike is in all
        // three, a host preemption is not
        double worst_min = 1e300, steady = 0;
        std::string at;
        int changes = 0;
        uint32_t late = 0, sw = 0;
        uint64_t bgc = 0, bgin = 0;
        for (int rep = 0; rep < 3; rep++) {
            Driver d(p);
            d.run(0.3);
            double st = d.median(500), worst = 0;
            std::string at1;
            uint32_t window = (p->swap_blocks ? p->swap_blocks : 0) + 8;
            changes = 0;
            for (uint32_t i = 0; i < p->num_params; i++) {
                const amyx_dsp_param_t &q = p->params[i];
                if (!(q.flags & AMYX_DSP_PARAM_STEPPED))
                    continue;
                for (int v = (int)ceilf(q.min); v <= (int)floorf(q.max) && changes < 200; v++) {
                    d.h.set_param_now(0, i, (float)v);
                    changes++;
                    for (uint32_t b = 0; b < window; b++) {
                        double t = d.block();
                        if (t > worst) {
                            worst = t;
                            at1 = fmt("%s=%d (+%u blocks)", q.name, v, b);
                        }
                    }
                }
                d.h.set_param_now(0, i, q.def);
                d.run(0.05);
            }
            uint32_t l = 0;
            sw = d.h.swaps(0, &l);
            late += l;
            bgc += d.h.bg_calls.load();
            bgin += d.h.bg_in_process.load();
            if (worst < worst_min) {
                worst_min = worst;
                steady = st;
                at = at1;
            }
        }
        double worst = worst_min;
        if (changes) {
            bool spike = worst > 5.0 * steady + 20000.0;
            std::string det = fmt("%d changes (x3), steady %.0f ns, worst %.0f ns (%.1fx) at %s; swaps %u, late %u", changes,
                                  steady, worst, worst / steady, at.c_str(), sw, late);
#ifdef AMYX_DSP_SANITIZED
            r.info(nm, "reconfiguration: no spike in process() after mode changes", det);
#else
            if (p->background)
                r.check(!spike && late == 0, nm, "reconfiguration: no spike in process() after mode changes "
                                                 "(background preparation)", det);
            else if (spike)
                r.warning(nm, "reconfiguration spike in process() after a mode change (no background preparation)", det);
            else
                r.check(true, nm, "reconfiguration: no spike in process() after mode changes", det);
#endif
        }
        if (p->background)
            r.check(bgin == 0, nm, "background() never runs inside process()",
                    fmt("%llu background calls, %llu inside process()", (unsigned long long)bgc, (unsigned long long)bgin));
    }
    // ---- (b) exact settle
    r.info(nm, "settle (b): exact cur == target", "not observable through the ABI; see the whitebox tests (amyx-dsp-test) "
                                                 "and the steady-state call counts below");
    // ---- (c) call counts (counted build)
    if (o.counted) {
        Driver a(o.counted);
        a.run(1.0);
        unsigned long long snap[AMYX_CNT_N];
        memcpy(snap, amyx_cnt, sizeof snap);
        a.change_params(0.63f);
        const int after_blocks = (int)(0.1 * g_sr / 32);
        for (int b = 0; b < after_blocks; b++)
            a.block();
        std::string after = cnt_detail(snap, after_blocks);
        a.run(o.settle_s + 1.0);
        memcpy(snap, amyx_cnt, sizeof snap);
        const int st_blocks = 2000;
        for (int b = 0; b < st_blocks; b++)
            a.block();
        double per_block = (double)cnt_total(snap) / st_blocks;
        std::string st = cnt_detail(snap, st_blocks);
        std::string d = fmt("steady state: %s; first 0.1 s after a change: %s", st.c_str(), after.c_str());
        if (per_block >= 32.0)
            r.warning(nm, "calls (c): libm calls per SAMPLE at steady state", d);
        else if (per_block > 0.0)
            r.warning(nm, "calls (c): libm calls at steady state (per block, not per sample)", d);
        else
            r.ok(nm, "calls (c): no libm calls at steady state", d);
    } else {
        r.info(nm, "calls (c)", "no counted build (amyx_dsp_cnt_<name>.so) for this plugin");
    }
    // ---- (d) worst-case block: automation sweeps, preset changes, note bursts
    double worst = 0, mean_sweep = 0;
    {
        Driver a(p);
        a.run(0.5);
        std::vector<double> t;
        const amyx_dsp_plugin_t *pp = a.h.slot(0).p;
        // sweep every parameter min -> max over 0.5 s, one at a time
        for (uint32_t i = 0; i < pp->num_params; i++) {
            const amyx_dsp_param_t &q = pp->params[i];
            int nb = (int)(0.5 * g_sr / 32);
            for (int b = 0; b < nb; b++) {
                float v = q.min + (q.max - q.min) * (float)b / (float)(nb - 1);
                a.h.set_param_now(0, i, (q.flags & AMYX_DSP_PARAM_STEPPED) ? floorf(v + 0.5f) : v);
                t.push_back(a.block());
            }
            a.h.set_param_now(0, i, q.def);
        }
        // presets every 0.1 s
        for (uint32_t k = 0; k < pp->num_presets * 3; k++) {
            if (pp->load_preset)
                pp->load_preset(a.h.slot(0).mem, k % pp->num_presets);
            for (int b = 0; b < (int)(0.1 * g_sr / 32); b++)
                t.push_back(a.block());
        }
        // note bursts: 16 notes on in one block, off in the next
        for (int rep = 0; rep < 20; rep++) {
            for (int nn = 0; nn < 16; nn++) {
                const uint8_t on[3] = {0x90, (uint8_t)(48 + nn), 100};
                a.h.post_midi(on, 3);
            }
            t.push_back(a.block());
            for (int nn = 0; nn < 16; nn++) {
                const uint8_t off[3] = {0x80, (uint8_t)(48 + nn), 0};
                a.h.post_midi(off, 3);
            }
            t.push_back(a.block());
            for (int b = 0; b < 10; b++)
                t.push_back(a.block());
        }
        double sum = 0;
        for (double x : t)
            sum += x;
        mean_sweep = t.empty() ? 0 : sum / (double)t.size();
        std::sort(t.begin(), t.end());
        worst = t.empty() ? 0 : t[t.size() - 1 - t.size() / 1000];   // 99.9th percentile (host jitter)
        r.info(nm, "worst block (d): automation sweeps, presets, note bursts",
               fmt("mean %.0f ns, p99.9 %.0f ns (%.2f%% of the block on this host), steady %.0f ns", mean_sweep, worst,
                   100.0 * worst / budget_ns, steady_ns));
    }
    // ---- ESP estimate
    if (!o.esp_ratios.empty()) {
        double med = o.esp_ratios[o.esp_ratios.size() / 2], lo = o.esp_ratios.front(), hi = o.esp_ratios.back();
        double est_steady = 100.0 * steady_ns * med / budget_ns, est_worst = 100.0 * worst * med / budget_ns;
        std::string d = fmt("steady %.1f%% (range %.1f..%.1f%%), worst %.1f%% of the 32-frame block (ratio %.0fx)",
                            est_steady, 100.0 * steady_ns * lo / budget_ns, 100.0 * steady_ns * hi / budget_ns, est_worst, med);
        if (est_worst > 70.0)
            r.warning(nm, "ESP ESTIMATE over 70% of the block", d);
        else
            r.info(nm, "ESP ESTIMATE (estimate only: caches, PSRAM, IRAM placement differ)", d);
    }
}

} // namespace amyx_dsp
