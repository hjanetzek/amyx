// checks.cpp -- see checks.hpp
#include "checks.hpp"

#include <algorithm>
#include <chrono>
#include <functional>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <thread>
#include <map>
#include <set>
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

// ---- API v6 parts: one stimulus (music on every input; notes; every stepped param cycled, so
// e.g. modal_res's models and polyphony swap through the background), rendered by a configured
// SlotHost; DAC L/R out
struct PartsRun {
    std::vector<float> l, r;
    uint64_t canary = 0, out_writes = 0, nonfinite = 0, split_blocks = 0;
    uint32_t parts_max = 0, swaps = 0;
    double part_ns = 0, mix_ns = 0, part_max_ns = 0;
};

static PartsRun run_parts(const amyx_dsp_plugin_t *p, double seconds, const std::function<void(SlotHost &)> &cfg,
                          bool bg_thread)
{
    SlotHost h((float)g_sr, 32);
    cfg(h);
    int si = h.add(p);
    if (bg_thread)
        h.start_background();
    std::vector<uint32_t> stepped;
    for (uint32_t i = 0; i < p->num_params; i++)
        if ((p->params[i].flags & AMYX_DSP_PARAM_STEPPED) && !(p->params[i].flags & AMYX_DSP_PARAM_OUTPUT) &&
            strcmp(p->params[i].name, "route"))
            stepped.push_back(i);
    PartsRun out;
    const size_t blocks = (size_t)(seconds * g_sr / 32.0);
    static float in[AMYX_DSP_NUM_IN][32];
    float ob[AMYX_DSP_NUM_OUT][32];
    for (size_t b = 0; b < blocks; b++) {
        if (b % 25 == 3) {   // a note (and the previous one off)
            Event e{};
            e.type = Event::Midi;
            e.slot = -1;
            e.len = 3;
            e.msg[0] = 0x90;
            e.msg[1] = (uint8_t)(48 + (b / 25 * 5) % 24);
            e.msg[2] = 100;
            h.apply(e);
        }
        if (!stepped.empty() && b % 47 == 11) {   // the next stepped param, its next value
            uint32_t k = (uint32_t)(b / 47);
            uint32_t pi = stepped[k % stepped.size()];
            const amyx_dsp_param_t &q = p->params[pi];
            int range = (int)(q.max - q.min) + 1;
            h.set_param_now(si, pi, q.min + (float)((k / stepped.size() + 1) % (uint32_t)(range > 0 ? range : 1)));
        }
        for (int c = 0; c < AMYX_DSP_NUM_IN; c++)
            for (int i = 0; i < 32; i++)
                in[c][i] = sig_music(b * 32 + (size_t)i, c);
        const float *ip[AMYX_DSP_NUM_IN];
        float *op[AMYX_DSP_NUM_OUT];
        for (int c = 0; c < AMYX_DSP_NUM_IN; c++)
            ip[c] = in[c];
        for (int c = 0; c < AMYX_DSP_NUM_OUT; c++)
            op[c] = ob[c];
        h.process_block(ip, op, 32);
        if (bg_thread && b % 50 == 0)   // give the background thread time to prepare (swaps)
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        out.l.insert(out.l.end(), ob[AMYX_DSP_OUT_DAC_L], ob[AMYX_DSP_OUT_DAC_L] + 32);
        out.r.insert(out.r.end(), ob[AMYX_DSP_OUT_DAC_R], ob[AMYX_DSP_OUT_DAC_R] + 32);
    }
    if (bg_thread)
        h.stop_background();
    Slot &sl = h.slot((size_t)si);
    out.canary = sl.canary_hits;
    out.out_writes = sl.part_out_writes;
    out.nonfinite = sl.nonfinite;
    out.split_blocks = sl.split_blocks;
    out.parts_max = sl.parts_max;
    out.part_ns = sl.part_ns;
    out.mix_ns = sl.mix_ns;
    out.part_max_ns = sl.part_max_ns;
    uint32_t late = 0;
    out.swaps = h.swaps((size_t)si, &late);
    return out;
}

static size_t parts_diff(const PartsRun &a, const PartsRun &b)
{
    size_t d = 0;
    for (size_t i = 0; i < a.l.size() && i < b.l.size(); i++)
        d += memcmp(&a.l[i], &b.l[i], sizeof(float)) != 0 || memcmp(&a.r[i], &b.r[i], sizeof(float)) != 0;
    return d + (a.l.size() != b.l.size());
}

static void check_parts(const amyx_dsp_plugin_t *p, CheckReport &r, const CheckOpts &o)
{
    const char *nm = p->name;
    bool desc_ok = p->num_parts && p->process_part && p->process_mix && p->max_parts <= AMYX_DSP_MAX_PARTS &&
                   p->part_channels >= 1 && p->part_channels <= AMYX_DSP_MAX_PART_CHANNELS;
    r.check(desc_ok, nm, "parts (v6): descriptor (functions, max_parts/part_channels limits)");
    if (!desc_ok)
        return;
    const double sec = o.quick ? 4.0 : 8.0;
    PartsRun ref = run_parts(p, sec, [](SlotHost &h) { h.split = false; }, false);
    PartsRun ser = run_parts(p, sec, [](SlotHost &h) { h.time_parts = true; }, false);
    PartsRun rev = run_parts(p, sec, [](SlotHost &h) { h.parts_reverse = true; }, false);
    PartsRun thr = run_parts(p, sec, [](SlotHost &h) { h.parts_threads = 2; }, false);
    size_t d1 = parts_diff(ref, ser), d2 = parts_diff(ref, rev), d3 = parts_diff(ref, thr);
    r.check(d1 == 0 && d2 == 0 && d3 == 0, nm, "parts (v6): split == process(), any part order, 2 threads (bit-exact)",
            fmt("differing frames: serial %zu, reversed %zu, 2 threads %zu; up to %u parts, %llu split blocks", d1, d2, d3,
                ser.parts_max, (unsigned long long)ser.split_blocks));
    r.check(ser.canary + rev.canary + thr.canary == 0 && ser.out_writes + rev.out_writes + thr.out_writes == 0, nm,
            "parts (v6): parts write only their scratch (guards intact, io->out untouched)",
            fmt("guard hits %llu, io->out writes %llu",
                (unsigned long long)(ser.canary + rev.canary + thr.canary),
                (unsigned long long)(ser.out_writes + rev.out_writes + thr.out_writes)));
    // a part that is always late (mixed as silent): the rest keeps working
    PartsRun sk = run_parts(p, sec, [&](SlotHost &h) { h.skip_part = p->max_parts > 1 ? 1 : 0; }, false);
    double pk = 0;
    for (float x : sk.l)
        pk = std::max(pk, (double)fabsf(x));
    r.check(sk.nonfinite == 0 && sk.canary == 0, nm, "parts (v6): a skipped (late) part every block: output finite",
            fmt("part %u silent: peak %.3f", p->max_parts > 1 ? 1u : 0u, pk));
    // the background thread concurrently with 2 part threads (thread-safety: run under TSan)
    if (p->background) {
        PartsRun bg = run_parts(p, sec, [](SlotHost &h) { h.parts_threads = 2; }, true);
        r.check(bg.nonfinite == 0 && bg.canary == 0, nm,
                "parts (v6): background thread + 2 part threads (swaps, no guard hits; TSan build: no races)",
                fmt("%u swaps", bg.swaps));
    }
    if (ser.split_blocks)
        r.info(nm, "parts (v6): host cost per block (serial, n=32)",
               fmt("parts %.1f us (max part %.1f us), num_parts+mix %.1f us", ser.part_ns / 1e3 / (double)ser.split_blocks,
                   ser.part_max_ns / 1e3, ser.mix_ns / 1e3 / (double)ser.split_blocks));
}

void run_checks(const amyx_dsp_plugin_t *p, CheckReport &r, const CheckOpts &o)
{
    const char *nm = p->name;
    const double budget_ns = 32.0 / (double)g_sr * 1e9;
    const unsigned long svc_v0 = amyx_hsvc_violations();
    // ---- descriptor
    r.check(p->api_version == AMYX_DSP_API_VERSION, nm, "descriptor: api_version");
    bool params_ok = true;
    for (uint32_t i = 0; i < p->num_params; i++) {
        const amyx_dsp_param_t &q = p->params[i];
        params_ok &= q.name && q.unit && q.min <= q.def && q.def <= q.max;
    }
    r.check(params_ok, nm, "descriptor: parameter table (min <= def <= max)");
    if (p->num_params > 128)   // dsp_host_priv.h DSP_MAX_PARAMS (the board's per-slot value mirror)
        r.warning(nm, "descriptor: more than 128 params",
                  fmt("%u: the board's D P / D G show the default for params 128 and up (set_param still works)",
                      (unsigned)p->num_params));
    // API v5 conventions (4h, LV2/Zynthian): output params after all inputs and only with
    // get_param; groups of <= 4 consecutive params; names <= 24 characters, [a-z0-9_] (the board: 32-byte buffers)
    {
        bool seen_out = false, late_in = false, order_ok = true, names_ok = true, groups_ok = true;
        std::string why;
        std::map<std::string, int> gcount;
        std::string last_group = "\x01";
        std::set<std::string> closed;
        for (uint32_t i = 0; i < p->num_params; i++) {
            const amyx_dsp_param_t &q = p->params[i];
            bool out = q.flags & AMYX_DSP_PARAM_OUTPUT;
            // inputs, then the outputs; inputs after the outputs are params appended in a later
            // version (the LV2 layout puts them at the end), but no output after those
            if (out && late_in)
                order_ok = false;
            if (!out && seen_out)
                late_in = true;
            seen_out |= out;
            std::string n = q.name ? q.name : "";
            bool nm_ok = !n.empty() && n.size() <= 24 && strspn(n.c_str(), "abcdefghijklmnopqrstuvwxyz0123456789_") == n.size();
            if (!nm_ok) {
                names_ok = false;
                why += " name '" + n + "'";
            }
            std::string g = q.group ? q.group : "";
            if (!g.empty()) {
                if (g != last_group && closed.count(g)) {
                    groups_ok = false;
                    why += " group '" + g + "' not consecutive";
                }
                if (++gcount[g] > 4) {
                    groups_ok = false;
                    why += " group '" + g + "' > 4 params";
                }
                if (g.size() > 10)
                    why += " (group label '" + g + "' > 10 chars)";
            }
            if (g != last_group && last_group != "\x01")
                closed.insert(last_group);
            last_group = g;
        }
        if (seen_out && !p->get_param) {
            order_ok = false;
            why += " output params without get_param";
        }
        r.check(order_ok && names_ok && groups_ok, nm,
                "descriptor: v5 conventions (outputs after the inputs, appended inputs after them, groups <= 4 consecutive, "
                "names [a-z0-9_] <= 24)", why);
    }
    // API v8 param_info: num_params entries (all of them are read here: a shorter table is an ASan
    // error in the sanitizer build), labels <= 16, short labels <= 10 characters, no '"' or
    // control characters, scale points inside min..max with a label, only on continuous params
    if (const amyx_dsp_param_info_t *tab = p->api_version >= 8 ? p->param_info : nullptr) {
        bool ok = true;
        std::string why;
        auto text_ok = [](const char *t) {
            for (const char *c = t; *c; c++)
                if ((unsigned char)*c < 0x20 || *c == '"' || *c == '\\' || *c == ';' || *c == '=' || *c == ',' ||
                    *c == '|' || *c == ':')
                    return false;
            return true;
        };
        for (uint32_t i = 0; i < p->num_params; i++) {
            const amyx_dsp_param_info_t &e = tab[i];
            const amyx_dsp_param_t &q = p->params[i];
            std::string pn = q.name ? q.name : "?";
            if (e.label && (strlen(e.label) == 0 || strlen(e.label) > AMYX_DSP_LABEL_MAX || !text_ok(e.label))) {
                ok = false;
                why += fmt(" %s: label '%s' (1..%d chars, no \" \\ ; = , | :)", pn.c_str(), e.label, AMYX_DSP_LABEL_MAX);
            }
            if (e.short_label &&
                (strlen(e.short_label) == 0 || strlen(e.short_label) > AMYX_DSP_SHORT_LABEL_MAX || !text_ok(e.short_label))) {
                ok = false;
                why += fmt(" %s: short_label '%s' (1..%d chars)", pn.c_str(), e.short_label, AMYX_DSP_SHORT_LABEL_MAX);
            }
            if ((e.num_points != 0) != (e.points != nullptr)) {
                ok = false;
                why += " " + pn + ": points/num_points mismatch";
                continue;
            }
            if (e.num_points && (q.flags & AMYX_DSP_PARAM_STEPPED)) {
                ok = false;
                why += " " + pn + ": scale points on a stepped param (its labels come from param_str)";
            } else if (e.num_points > 1) {
                ok = false;
                why += fmt(" %s: %u scale points on a continuous param (at most 1: Zynthian turns a control with 2+ "
                           "lv2:scalePoint into a selector of just those points)", pn.c_str(), e.num_points);
            }
            for (uint32_t k = 0; k < e.num_points; k++) {
                const amyx_dsp_scale_point_t &sp = e.points[k];
                if (!(sp.value >= q.min && sp.value <= q.max)) {
                    ok = false;
                    why += fmt(" %s: point %g outside %g..%g", pn.c_str(), (double)sp.value, (double)q.min, (double)q.max);
                }
                if (!sp.label || !*sp.label || strlen(sp.label) > AMYX_DSP_LABEL_MAX || !text_ok(sp.label)) {
                    ok = false;
                    why += fmt(" %s: point %g label", pn.c_str(), (double)sp.value);
                }
            }
        }
        r.check(ok, nm, "descriptor: v8 param_info (labels <= 16, short labels <= 10, <= 1 point within min..max)", why);
    }
    if (p->max_parts)
        check_parts(p, r, o);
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
        // bounded, not unity: resonances stack (biquad_eq all at max = four Q 10 high passes at
        // the same frequency: ~75 dB, peak ~5800 on this noise); an instability is non-finite or
        // grows beyond 100 dB
        std::string pv;
        if (x.nonfinite || x.peak >= 1e5)
            for (auto &q : prm)
                pv += fmt(" %s=%g", p->params[q.first].name, (double)q.second);
        r.check(x.nonfinite == 0 && x.peak < 1e5, nm, mn[mode],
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
    // ---- (a) settle: cost-over-time profile after a parameter change. The reference is a fresh
    // instance with the same settings from the start (never changed): a plugin whose cost depends
    // on its settings (a filter model, a voice count) must not look "not settled" against the
    // cost at its defaults. steady_ns (the estimates below) stays the cost at the defaults.
    double steady_ns = 0;
    {
        double best_ratio = 1e9, best_base = 0, best_after = 0;
        std::vector<std::pair<double, double>> prof;
        for (int rep = 0; rep < 3; rep++) {   // best of 3 against host timing noise
            Driver def(p), base(p), a(p);
            def.run(1.0);
            double vd = def.median(2000);
            if (rep == 0 || vd < steady_ns)
                steady_ns = vd;
            base.change_params(0.37f);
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
        // time at which the profile is back within 1.5x (+100 ns host jitter) of the never-changed steady
        // cost with the same settings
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
        std::string what = fmt("settle (a): steady cost reached within %.1f s of a parameter change", o.settle_s);
        std::string det = fmt("never-changed (same settings) %.0f ns/block, after change: %s-> %s", best_base, prs.c_str(),
                              settled_at >= 0 ? fmt("settled at %.1f s", settled_at).c_str() : "NOT settled");
        bool settled = settled_at >= 0 && settled_at <= o.settle_s;
#ifdef AMYX_DSP_SANITIZED
        r.info(nm, what, det);   // ASan/UBSan timings are too noisy for a cost threshold
#else
        // a cost threshold: a check in amyx-dsp check (strict_timing), a warning on shared machines
        // (ctest, CI containers), where other load makes it flaky
        if (settled || o.strict_timing)
            r.check(settled, nm, what, det);
        else
            r.warning(nm, what, det);
#endif
        (void)best_after;
    }
    // ---- control-event spikes: every kind of control event the stimulus scripts send --
    //      stepped params (models, modes), continuous params jumping min <-> max, presets, notes
    //      (single, chords, fast retriggers, note-off), pitch bend, reset. The cost that counts
    //      is the control call itself (the board's slot host drains events in the audio task,
    //      inside the slot's cycle count) plus the process() blocks in the swap window after
    //      it; background() runs outside the timing (synchronously, between blocks). Three
    //      repetitions (5), the smallest per event counts (a real spike is in all
    //      three, a host preemption is not). With background() (API v4): FAIL on a spike or a
    //      late swap; without: WARN (the spike is real on the board: a glitch at that event).
    {
        struct Kind {
            explicit Kind(const char *n) : name(n) {}
            const char *name;
            double worst = 0;
            std::string at;
            int events = 0;
            std::map<std::string, double> ev;   // per event: the minimum over the repetitions
        };
        std::vector<Kind> kinds = {Kind("stepped params"), Kind("param jumps"), Kind("presets"),
                                   Kind("notes"),          Kind("bend"),        Kind("reset")};
        double steady = 0;
        uint32_t late = 0, sw = 0;
        uint64_t bgc = 0, bgin = 0;
        uint32_t window = swap_wait_blocks(p, 32) + 8;   // the driver runs 32-frame blocks
        for (int rep = 0; rep < 5; rep++) {
            Driver d(p);
            d.h.bg_manual = true;
            d.run(0.3);
            d.h.run_background_sync();
            double st = d.median(500);
            if (rep == 0 || st < steady)
                steady = st;
            // one event: time the control call + the following `window` blocks
            auto event = [&](Kind &k, const std::string &what, const std::function<void()> &fn) {
                auto a0 = std::chrono::steady_clock::now();
                fn();
                double tc = (double)std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now() - a0).count();
                d.h.run_background_sync();   // outside the timing (between blocks)
                double w = 0;
                for (uint32_t b = 0; b < window; b++) {
                    double t = d.block() + (b == 0 ? tc : 0.0);
                    if (t > w)
                        w = t;
                }
                // a configuration that simply costs more (e.g. modal_res at 16 voices) is not a
                // spike: the excess of its settled cost over the steady one is taken off
                d.h.run_background_sync();
                double after = d.median(48);
                if (after > steady)
                    w -= after - steady;
                k.events++;
                return std::make_pair(w, what);
            };
            auto rec = [&](size_t ki, std::pair<double, std::string> r) {
                auto it = kinds[ki].ev.find(r.second);
                if (it == kinds[ki].ev.end() || r.first < it->second)
                    kinds[ki].ev[r.second] = r.first;
            };
            for (uint32_t i = 0; i < p->num_params; i++) {
                const amyx_dsp_param_t &q = p->params[i];
                if (q.flags & AMYX_DSP_PARAM_STEPPED) {
                    // every value of a mode select; a wide stepped range (e.g. a CC number 0..119):
                    // 16 values across it, the last included
                    int lo = (int)ceilf(q.min), hi = (int)floorf(q.max), step = (hi - lo) / 16 + 1;
                    for (int v = lo; v <= hi; v = v < hi && v + step > hi ? hi : v + step)
                        rec(0, event(kinds[0], fmt("%s=%d", q.name, v), [&] { d.h.set_param_now(0, i, (float)v); }));
                } else {
                    for (float v : {q.min, q.max, q.def})
                        rec(1, event(kinds[1], fmt("%s=%g", q.name, (double)v), [&] { d.h.set_param_now(0, i, v); }));
                }
                d.h.set_param_now(0, i, q.def);
                d.h.run_background_sync();
                d.run(0.02 + (double)window * 32.0 / (double)g_sr);   // (back at the default, swapped)
                d.h.run_background_sync();
            }
            for (uint32_t k = 0; k < p->num_presets; k++) {
                Event e{};
                e.type = Event::Preset;
                e.slot = 0;
                e.index = (uint16_t)k;
                rec(2, event(kinds[2], fmt("preset %u", k), [&] { d.h.apply(e); }));
            }
            auto midi = [&](std::initializer_list<int> m) {
                Event e{};
                e.type = Event::Midi;
                e.slot = -1;
                for (int x : m)
                    e.msg[e.len++] = (uint8_t)x;
                d.h.apply(e);
            };
            rec(3, event(kinds[3], "note on", [&] { midi({0x90, 60, 100}); }));
            rec(3, event(kinds[3], "chord (4 notes)", [&] { midi({0x90, 48, 90}); midi({0x90, 55, 80}); midi({0x90, 64, 70}); midi({0x90, 67, 60}); }));
            for (int k = 0; k < 8; k++)
                rec(3, event(kinds[3], fmt("fast retrigger %d", k), [&] { midi({0x90, 60 + k, 30 + 12 * k}); }));
            rec(3, event(kinds[3], "note off (all)", [&] {
                for (int n : {48, 55, 60, 61, 62, 63, 64, 65, 66, 67})
                    midi({0x80, n, 0});
            }));
            rec(4, event(kinds[4], "bend +max", [&] { midi({0xE0, 0x7F, 0x7F}); }));
            rec(4, event(kinds[4], "bend 0", [&] { midi({0xE0, 0x00, 0x40}); }));
            {
                Event e{};
                e.type = Event::Reset;
                e.slot = 0;
                rec(5, event(kinds[5], "reset", [&] { d.h.apply(e); }));
            }

            uint32_t l = 0;
            sw = d.h.swaps(0, &l);
            late += l;
            bgc += d.h.bg_calls.load();
            bgin += d.h.bg_in_process.load();
        }
        // a spike: the event adds more than half a block on the ESP (host ns x the calibration
        // ratio, default 67x, the median of calib/esp32s3_32x4.txt). For plugins with
        // background(): stepped params and presets (what the background preparation covers)
        // FAIL; other kinds (notes, param jumps: per-block work the plugin can't defer) WARN.
        for (auto &k : kinds)   // the worst event (each at its best repetition)
            for (auto &e : k.ev)
                if (e.second > k.worst) {
                    k.worst = e.second;
                    k.at = e.first;
                }
        double ratio = o.esp_ratios.empty() ? 67.0 : o.esp_ratios[o.esp_ratios.size() / 2];
        double block_ns = 32.0 / (double)g_sr * 1e9, lim = steady + 0.5 * block_ns / ratio;
        // the noise floor of this host right now: the same measurement after a trivial event
        // (pitch bend); a spike has to stand out of it (loaded hosts, e.g. VMs, inflate all kinds)
        for (auto &k : kinds)
            if (!strcmp(k.name, "bend") && k.events)
                lim = std::max(lim, 1.5 * k.worst);
        std::string det, bad_bg, bad_other;
        for (auto &k : kinds) {
            if (!k.events)
                continue;
            bool sp = k.worst > lim;
            det += fmt("%s%s %.0f ns (%.1fx, ~%.0f %% ESP, %s)", det.empty() ? "" : "; ", k.name, k.worst, k.worst / steady,
                       100.0 * k.worst * ratio / block_ns, k.at.c_str());
            if (sp) {
                bool covered = !strcmp(k.name, "stepped params") || !strcmp(k.name, "presets");
                std::string &b = covered && p->background ? bad_bg : bad_other;
                b += fmt("%s%s at %s", b.empty() ? "" : ", ", k.name, k.at.c_str());
            }
        }
        det = fmt("steady %.0f ns (~%.0f %% ESP), spike limit %.0f ns; ", steady, 100.0 * steady * ratio / block_ns, lim) + det +
              fmt("; swaps %u, late %u", sw, late);
#ifdef AMYX_DSP_SANITIZED
        r.info(nm, "control events: no spike in the control call + process() after any event", det);
#else
        if (p->background && !o.strict_timing && !bad_bg.empty() && late == 0)
            r.warning(nm, "control events: spike after mode changes/presets (timing; ctest: warning only) -- " + bad_bg, det);
        else if (p->background)
            r.check(bad_bg.empty() && late == 0, nm,
                    "control events: no spike after mode changes/presets (background preparation)" +
                        std::string(bad_bg.empty() ? "" : " -- spikes: " + bad_bg),
                    det);
        if (!bad_other.empty())
            r.warning(nm, "control-event cost burst (> 1/2 ESP block): " + bad_other, det);
        else if (!p->background)
            r.check(true, nm, "control events: no spike in the control call + process() after any event", det);
#endif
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
    // ---- API v10 host services: only from init_ex / background (the harness marks process and parts)
    if (p->init_ex) {
        unsigned long v = amyx_hsvc_violations() - svc_v0;
        r.check(v == 0, nm, "host services (v10): never called from process()/parts",
                fmt("%lu calls from the audio side", v));
    }
}

} // namespace amyx_dsp
