// profile.cpp -- Phase 4g: per-plugin cost profiles under realistic conditions.
//
//   amyx-dsp profile <plugin>... | --all  [--write | --check] [--seconds N] [--out FILE]
//       on the board: for every plugin and configuration (inline; core-0 worker with wdelay 1
//       and 2, where admission allows), load it in slot 0, stream 4-ch USB audio with the
//       category's stimulus, send its stimulus script (params as SysEx, notes/CC/bend as MIDI)
//       in real time, and read the slot's cycle stats (D H: mean/p99/max cycles per block) and
//       misses (D S). Derives the defaults (see derive()) and prints a profile line;
//       --write updates tulip/amyboard/dsp/profiles/esp32s3_<rate>_<block>x<dma>.txt,
//       --check compares against it (warns at > 15 % on mean/max, > 25 % on p99, which has
//       ~9 % bucket resolution).
//   amyx-dsp bench --stimulus -p <plugin>...   the same stimulus on the host: per-block ns,
//       the ESP estimate (--calib) next to the board profile line, and the board/host ratio
//       (for the calibration).
//
// Stimulus: tulip/amyboard/dsp/profiles/stimulus/<fx|osc|util>.txt (script) + stim_audio().
#include "profile.hpp"

#include "checks.hpp"
#include "schedule.hpp"
#include "slot_host.hpp"

#include <amyx/amyx.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <fstream>
#include <map>
#include <mutex>
#include <sstream>
#include <thread>

namespace amyx_dsp {

// ------------------------------------------------------------------- stimulus

const char *stim_kind(uint32_t cat)
{
    switch (cat) {
    case AMYX_DSP_CAT_OSC:
    case AMYX_DSP_CAT_SYNTH: return "osc";
    case AMYX_DSP_CAT_UTIL: return "util";
    default: return "fx";
    }
}

std::string stim_script(const std::string &dsp_dir, uint32_t cat)
{
    return dsp_dir + "/profiles/stimulus/" + stim_kind(cat) + ".txt";
}

static float lcg_noise(uint64_t i, int bus)
{
    uint32_t x = (uint32_t)(i * 2654435761u) ^ (uint32_t)(bus * 0x9E3779B9u);
    x ^= x >> 15;
    x *= 0x2c1b3c6du;
    x ^= x >> 12;
    return (float)(int32_t)x * (1.0f / 2147483648.0f);
}

// program-like material: a chord progression (saw-ish partials, plucked envelope every 0.5 s),
// a bass line and noise "hats" -- deterministic in the frame index
static float program(uint64_t i, int bus, unsigned sr)
{
    double t = (double)i / sr;
    static const int prog[4][3] = {{57, 60, 64}, {53, 57, 60}, {55, 59, 62}, {52, 55, 59}};
    int bar = (int)(t / 2.0) % 4;
    double tb = fmod(t, 0.5);
    double env = exp(-tb * 6.0);
    double v = 0;
    for (int k = 0; k < 3; k++) {
        double f = 440.0 * pow(2.0, (prog[bar][k] - 69) / 12.0);
        double ph = 2 * M_PI * f * t + bus * 0.3;
        v += env * (sin(ph) + 0.3 * sin(2 * ph) + 0.15 * sin(3 * ph));
    }
    double fb = 440.0 * pow(2.0, (prog[bar][0] - 24 - 69) / 12.0);
    v += 0.8 * sin(2 * M_PI * fb * t) * exp(-fmod(t, 1.0) * 3.0);
    double th = fmod(t, 0.125);
    v += 0.3 * lcg_noise(i, bus) * exp(-th * 60.0);
    return (float)(0.12 * v);
}

float stim_audio(uint32_t cat, uint64_t i, int bus, unsigned sr)
{
    const bool fx = strcmp(stim_kind(cat), "fx") == 0;
    if (bus == AMYX_DSP_IN_USB_1 || bus == AMYX_DSP_IN_USB_2)
        return 0.5f * program(i, bus, sr);   // the dry program (-6 dB)
    if (bus != AMYX_DSP_IN_USB_3 && bus != AMYX_DSP_IN_USB_4)
        return 0.0f;   // ADC: the board's real input
    if (!fx && cat != AMYX_DSP_CAT_UTIL)
        return 0.0f;
    // the fx send, in 20 s cycles: 5 s log sweep (-12 dBFS), 5 s noise (-18 dBFS), 10 s program
    double t = fmod((double)i / sr, 20.0);
    if (t < 5.0) {
        double f0 = 40.0, f1 = 16000.0, T = 5.0, k = log(f1 / f0);
        double ph = 2 * M_PI * f0 * T / k * (exp(t / T * k) - 1.0);
        return (float)(0.25 * sin(ph + bus));
    }
    if (t < 10.0)
        return 0.125f * lcg_noise(i, bus);
    return program(i, bus, sr);
}

// ------------------------------------------------------------------- profile file

struct ProfileLine {
    std::string plugin;
    double mean = 0, p99 = 0, max = 0;   // cycles per block
    int core = 1, wdelay = 1;
    bool heavy = false;
    bool spike = false;   // max > 100 % of the block (a reconfiguration spike): "spike=<max> spike"
};

std::string profile_path(const std::string &dsp_dir, unsigned rate, unsigned block, unsigned dma)
{
    char b[128];
    snprintf(b, sizeof b, "/profiles/esp32s3_%u_%ux%u.txt", rate, block, dma);
    return dsp_dir + b;
}

static std::map<std::string, ProfileLine> read_profile(const std::string &path, std::vector<std::string> *header)
{
    std::map<std::string, ProfileLine> m;
    std::ifstream f(path);
    std::string line;
    while (std::getline(f, line)) {
        if (line.empty() || line[0] == '#') {
            if (header && !line.empty())
                header->push_back(line);
            continue;
        }
        std::istringstream s(line);
        ProfileLine p;
        s >> p.plugin;
        std::string kv;
        while (s >> kv) {
            size_t eq = kv.find('=');
            std::string k = kv.substr(0, eq), v = eq == std::string::npos ? "" : kv.substr(eq + 1);
            if (k == "mean") p.mean = atof(v.c_str());
            else if (k == "p99") p.p99 = atof(v.c_str());
            else if (k == "max") p.max = atof(v.c_str());
            else if (k == "core") p.core = atoi(v.c_str());
            else if (k == "wdelay") p.wdelay = atoi(v.c_str());
            else if (k == "heavy") p.heavy = true;
            else if (k == "spike" && v.empty()) p.spike = true;
        }
        if (!p.plugin.empty())
            m[p.plugin] = p;
    }
    return m;
}

static std::string fmt_line(const ProfileLine &p)
{
    char b[256];
    char sp[48] = "";
    if (p.spike)
        snprintf(sp, sizeof sp, " spike=%.0f spike", p.max);
    snprintf(b, sizeof b, "%-16s mean=%.0f p99=%.0f max=%.0f core=%d wdelay=%d%s%s", p.plugin.c_str(), p.mean, p.p99, p.max,
             p.core, p.wdelay, p.heavy ? " heavy" : "", sp);
    return b;
}

// ------------------------------------------------------------------- board side

struct Cycles {
    bool ok = false;
    double mean = 0, p99 = 0, max = 0, budget = 0;
    unsigned long blocks = 0, misses = 0, overruns = 0;
    bool p99_known = false;
};

// D H <slot> via libamyx (dsp_cycles: mean/p99/max cycles, misses since the reset); D S for
// the overruns
static Cycles read_cycles(amyx::Control &ctl, int slot, double budget_fallback)
{
    Cycles c;
    c.budget = budget_fallback;
    amyx::DspCycles dc = ctl.dsp_cycles(slot);
    if (dc.budget)
        c.budget = (double)dc.budget;
    for (auto &s : dc.slots)
        if (s.slot == slot) {
            c.ok = true;
            c.mean = (double)s.mean;
            c.p99 = (double)s.p99;
            c.max = (double)s.max;
            c.p99_known = true;
            c.blocks = s.blocks;
            c.misses = s.misses;
        }
    amyx::DspStatus st = ctl.dsp_status();
    for (auto &s : st.slots)
        if (s.index == slot && s.loaded)
            c.overruns = s.overruns;
    return c;
}

static void reset_cycles(amyx::Control &ctl, int slot)
{
    ctl.dsp_cycles_reset(slot);
    try {
        ctl.dsp_reset_stats();   // the D S counters (overruns)
    } catch (const std::exception &) {
    }
}

struct RunResult {
    std::string config;   // "inline", "worker/1", "worker/2"
    bool admitted = false;
    std::string why;
    Cycles c;
};

// one plugin, one configuration, one stimulus run on the board
static RunResult board_run(amyx::Control &ctl, amyx::MidiPort &synth, const amyx::Board &board, const amyx_dsp_plugin_t *p,
                           int core, int wdelay, const ProfileOpts &o, double budget)
{
    RunResult r;
    r.config = core ? "inline" : "worker/" + std::to_string(wdelay);
    // the schedule, resolved against the host's copy of the plugin (param names, presets)
    SlotHost probe((float)g_sr, o.n);
    probe.add(p, "0");
    Schedule sc;
    sc.add_script_file(o.script.empty() ? stim_script(o.dsp_dir, p->category) : o.script);
    sc.resolve(probe);
    // --seconds shorter than the script: the whole script, time-compressed (every model/preset
    // still visited, just faster)
    double secs = o.seconds > 0 ? o.seconds : std::max(10.0, sc.end_time() + 1.0);
    if (sc.end_time() + 1.0 > secs)
        sc.scale_time((secs - 1.0) / sc.end_time());
    if (!core)
        ctl.dsp_options("wdelay=" + std::to_string(wdelay));
    try {
        // the core explicitly (0 or 1): the profile being measured must not choose it
        std::string rep = ctl.dsp_load(0, p->name, core, false, true, "");
        r.admitted = true;
        r.why = rep;
    } catch (const std::exception &e) {
        r.why = e.what();
        return r;
    }
    ctl.dsp_forward(0, true, 0);
    // stream 4-ch USB audio: program on 1/2, the category stimulus on 3/4
    std::atomic<uint64_t> pos{0};
    amyx::AudioOptions ao;
    ao.rate = g_sr;
    ao.out_channels = 4;
    ao.capture = true;
    amyx::Audio au;
    uint32_t cat = p->category;
    au.open(board, ao,
            [&](int16_t *out, unsigned n, unsigned ch) {
                uint64_t f0 = pos.load();
                for (unsigned i = 0; i < n; i++)
                    for (unsigned c = 0; c < ch; c++) {
                        float v = stim_audio(cat, f0 + i, AMYX_DSP_IN_USB_1 + (int)c, g_sr);
                        v = v > 1.0f ? 1.0f : v < -1.0f ? -1.0f : v;
                        out[i * ch + c] = (int16_t)lrintf(v * 32767.0f);
                    }
                pos = f0 + n;
            },
            [](const int16_t *, unsigned, unsigned) {});
    au.start();
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
    reset_cycles(ctl, 0);
    // real time: the schedule at 20 Hz. MIDI goes out at once; param changes (SysEx, one
    // request/reply each) are coalesced per param and sent at most 4 per tick (80/s), the
    // largest pending change first -- sweeps of all params stay within the SysEx rate.
    std::vector<float> last(p->num_params, NAN), pend(p->num_params, NAN);
    auto t0 = std::chrono::steady_clock::now();
    uint64_t sent = 0, lagged = 0;
    for (;;) {
        double el = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        if (el >= secs)
            break;
        sc.run_until(probe, (uint64_t)(el * g_sr), [&](const Event &e) {
            try {
                if (e.type == Event::SetParam && e.index < p->num_params) {
                    pend[e.index] = e.value;
                } else if (e.type == Event::Midi) {
                    synth.send(e.msg, e.len);
                    sent++;
                } else if (e.type == Event::Preset) {
                    ctl.dsp_preset(0, e.index);
                    sent++;
                } else if (e.type == Event::Reset) {
                    ctl.dsp_reset(0);
                    sent++;
                } else if (e.type == Event::Tempo) {
                    char b[32];
                    snprintf(b, sizeof b, "tempo=%g", (double)e.value);
                    ctl.dsp_options(b);
                    sent++;
                }
            } catch (const std::exception &ex) {
                fprintf(stderr, "  (event at %.1f s: %s)\n", el, ex.what());
            }
        });
        for (int k = 0; k < 4; k++) {
            int best = -1;
            float bd = 0;
            for (uint32_t i = 0; i < p->num_params; i++) {
                if (std::isnan(pend[i]))
                    continue;
                float d = std::isnan(last[i]) ? 1e9f : fabsf(pend[i] - last[i]) / (p->params[i].max - p->params[i].min + 1e-9f);
                if (d < 0.002f) {
                    pend[i] = NAN;
                    continue;
                }
                if (d > bd) {
                    bd = d;
                    best = (int)i;
                }
            }
            if (best < 0)
                break;
            try {
                ctl.dsp_set(0, p->params[best].name, pend[best]);
                sent++;
            } catch (const std::exception &ex) {
                fprintf(stderr, "  (set %s=%g at %.1f s: %s)\n", p->params[best].name, (double)pend[best], el, ex.what());
            }
            last[best] = pend[best];
            pend[best] = NAN;
        }
        double tick_end = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        double next = (floor(el / 0.05) + 1) * 0.05;
        if (tick_end < next)
            std::this_thread::sleep_for(std::chrono::duration<double>(next - tick_end));
        else
            lagged++;
    }
    r.c = read_cycles(ctl, 0, budget);
    au.close();
    for (int ch = 0; ch < 16; ch++)
        synth.send({(uint8_t)(0xB0 | ch), 123, 0});
    try { ctl.dsp_forward(0, false, 0); } catch (...) {}
    try { ctl.dsp_unload(0); } catch (...) {}
    if (o.verbose || lagged > 10)
        printf("    (%llu events sent, %llu late ticks)\n", (unsigned long long)sent, (unsigned long long)lagged);
    return r;
}

// the defaults: max <= 50 % -> inline; else worker, wdelay 1 if max <= 70 % (and no misses),
// else wdelay 2; heavy if the worker's max is > 90 % even with wdelay 2 (or it misses)
static ProfileLine derive(const std::string &name, const std::vector<RunResult> &runs, double budget, std::string *why,
                          const std::string &rule)
{
    ProfileLine L;
    L.plugin = name;
    const RunResult *in = nullptr, *w1 = nullptr, *w2 = nullptr;
    for (auto &r : runs)
        if (r.admitted && r.c.ok) {
            if (r.config == "inline") in = &r;
            else if (r.config == "worker/1") w1 = &r;
            else w2 = &r;
        }
    // the statistic the thresholds apply to: max (default) or p99 (reconfiguration spikes --
    // a model/mode change costing several blocks once -- are then reported, not decisive)
    auto pct = [&](const RunResult *r) { return 100.0 * (rule == "p99" ? r->c.p99 : r->c.max) / budget; };
    auto take = [&](const RunResult *r, int core, int wd) {
        L.mean = r->c.mean;
        L.p99 = r->c.p99;
        L.max = r->c.max;
        L.core = core;
        L.wdelay = wd;
    };
    if (in && pct(in) <= 50.0 && !in->c.overruns) {
        take(in, 1, 1);
        *why = "inline: max " + std::to_string((int)pct(in)) + " % <= 50 %";
    } else if (w1 && pct(w1) <= 70.0 && !w1->c.misses) {
        take(w1, 0, 1);
        *why = "worker wdelay=1: max " + std::to_string((int)pct(w1)) + " % <= 70 %, no misses";
    } else if (w2) {
        take(w2, 0, 2);
        L.heavy = pct(w2) > 90.0 || w2->c.misses > 0;
        *why = "worker wdelay=2: max " + std::to_string((int)pct(w2)) + " %, misses " + std::to_string(w2->c.misses) +
               (L.heavy ? " -> heavy" : "");
    } else if (w1) {
        take(w1, 0, 1);
        L.heavy = true;
        *why = "only worker wdelay=1 admitted -> heavy";
    } else if (in) {
        take(in, 1, 1);
        L.heavy = pct(in) > 90.0;
        *why = "only inline admitted";
    } else {
        L.heavy = true;
        *why = "not admitted anywhere";
    }
    return L;
}

int cmd_profile(const ProfileOpts &o)
{
    auto board = amyx::find_board("");
    if (!board)
        throw std::runtime_error("profile: no AMYboard");
    amyx::MidiPort synth;
    synth.open(*board, amyx::Role::Synth);
    amyx::Control ctl(synth);
    ctl.timeout = std::chrono::milliseconds(3000);
    amyx::BoardInfo bi = ctl.info();
    unsigned rate = bi.rate ? bi.rate : g_sr, block = bi.block ? (unsigned)bi.block : o.n, dma = (unsigned)bi.dma_blocks;
    g_sr = rate;
    double budget = 240e6 * block / rate;
    try {
        amyx::DspCycles dc = ctl.dsp_cycles();
        if (dc.budget)
            budget = (double)dc.budget;
    } catch (const std::exception &e) {
        throw std::runtime_error(std::string("profile: firmware without D H (cycle stats): ") + e.what());
    }
    std::string path = o.out.empty() ? profile_path(o.dsp_dir, rate, block, dma) : o.out;
    // the plugin list: the board's registry, intersected with ours (stimulus needs the descriptor)
    std::vector<std::string> names = o.plugins;
    if (o.all) {
        names.clear();
        for (auto &n : ctl.dsp_plugins())
            names.push_back(n);
    }
    amyx::AudioSettings saved = ctl.audio();
    amyx::KeyValues saved_opts = ctl.dsp_options();
    std::string saved_wdelay = saved_opts.count("wdelay") ? saved_opts["wdelay"] : "1";
    ctl.audio_set("mix=usb_only;ch34=off");
    printf("profile: %s fw %s (%s), %u Hz, block %u x %u DMA, budget %.0f cycles/block -> %s\n", board->id.c_str(),
           bi.firmware.c_str(), bi.date.c_str(), rate, block, dma, budget, path.c_str());
    std::vector<std::string> hdr;
    std::map<std::string, ProfileLine> existing = read_profile(path, &hdr);
    std::map<std::string, ProfileLine> out = existing;
    int regress = 0;
    for (auto &nm : names) {
        const amyx_dsp_plugin_t *p = nullptr;
        for (auto *q : registry())
            if (nm == q->name)
                p = q;
        if (!p) {
            printf("%-16s skipped: not in the host registry (no descriptor for the stimulus)\n", nm.c_str());
            continue;
        }
        printf("%-16s %s, stimulus %s\n", nm.c_str(), stim_kind(p->category), stim_script(o.dsp_dir, p->category).c_str());
        std::vector<RunResult> runs;
        const int cfg[3][2] = {{1, 1}, {0, 1}, {0, 2}};
        for (int ci = 0; ci < 3; ci++) {
            auto &c = cfg[ci];
            if (!o.configs.empty() && std::find(o.configs.begin(), o.configs.end(), ci + 1) == o.configs.end())
                continue;
            RunResult r = board_run(ctl, synth, *board, p, c[0], c[1], o, budget);
            if (!r.admitted)
                printf("  %-9s refused: %s\n", r.config.c_str(), r.why.c_str());
            else
                printf("  %-9s mean %6.1f %%  p99 %6.1f %%%s  max %6.1f %%  (%.0f / %.0f / %.0f cyc)  misses %lu  overruns %lu  "
                       "blocks %lu\n",
                       r.config.c_str(), 100 * r.c.mean / budget, 100 * r.c.p99 / budget, r.c.p99_known ? "" : "?",
                       100 * r.c.max / budget, r.c.mean, r.c.p99, r.c.max, r.c.misses, r.c.overruns, r.c.blocks);
            runs.push_back(r);
        }
        std::string why;
        ProfileLine L = derive(nm, runs, budget, &why, o.rule);
        L.spike = L.max > budget;
        if (L.spike)
            printf("  note: reconfiguration/worst-case spike: max %.0f %% of the block (%.1f blocks)\n", 100 * L.max / budget,
                   L.max / budget);
        printf("  -> %s   (%s)\n", fmt_line(L).c_str(), why.c_str());
        if (o.check) {
            auto it = existing.find(nm);
            if (it == existing.end()) {
                printf("  check: no line in %s\n", path.c_str());
            } else {
                const ProfileLine &E = it->second;
                auto rel = [](double a, double b) { return b > 0 ? (a - b) / b : 0.0; };
                double dm = rel(L.mean, E.mean), dx = rel(L.max, E.max), dp = rel(L.p99, E.p99);
                bool bad = dm > 0.15 || dx > 0.15 || dp > 0.25 || L.core != E.core || L.wdelay != E.wdelay;
                printf("  check: mean %+.0f %%, p99 %+.0f %%, max %+.0f %% vs the profile; defaults %s%s\n", 100 * dm, 100 * dp,
                       100 * dx, (L.core == E.core && L.wdelay == E.wdelay) ? "unchanged" : "CHANGED",
                       bad ? "  -> WARN regression" : "");
                regress += bad;
            }
        }
        out[nm] = L;
    }
    // restore
    try { ctl.dsp_options("wdelay=" + saved_wdelay); } catch (...) {}
    try { ctl.audio_set("mix=" + saved.mix + ";ch34=" + saved.ch34 + ";source=" + saved.source); } catch (...) {}
    if (o.write) {
        time_t now = time(nullptr);
        char date[32];
        strftime(date, sizeof date, "%Y-%m-%d", localtime(&now));
        std::ofstream f(path);
        f << "# AMYboard DSP plugin cost profile (usb-expander-plan.md 4g): " << rate << " Hz, block " << block << " x "
          << dma << " DMA, budget " << (long)budget << " cycles/block (240 MHz)\n";
        f << "# measured " << date << " by amyx-dsp profile, fw " << bi.firmware << " (" << bi.date << "), part "
          << bi.partition << "\n";
        f << "# <plugin> mean=<cyc> p99=<cyc> max=<cyc> core=<0|1> wdelay=<1|2> [heavy] [spike=<cyc> spike]   (cycles "
             "per block; placement on " << o.rule << ": <= 50 % inline, <= 70 % worker wdelay=1, else wdelay=2; heavy: "
             "> 90 % or misses at wdelay=2; spike: max > 100 % of the block, i.e. a reconfiguration spike)\n";
        for (auto &e : out)
            if (e.second.spike)
                f << "# finding: " << e.second.plugin << " reconfiguration spike " << (long)e.second.max << " cycles ("
                  << (int)(100 * e.second.max / budget) << " % of the block) -- see spike notes\n";
        for (auto &n : o.notes)
            f << "# finding: " << n << "\n";
        for (auto &e : out)
            f << fmt_line(e.second) << "\n";
        printf("wrote %s (%zu plugins)\n", path.c_str(), out.size());
    }
    return regress ? 5 : 0;
}

// ------------------------------------------------------------------- host side

int bench_stimulus(const ProfileOpts &o, const std::string &calib)
{
    std::vector<double> ratios;
    if (!calib.empty())
        ratios = esp_ratios_from_file(calib, false);
    double med = ratios.empty() ? 0 : ratios[ratios.size() / 2];
    const double budget_ns = (double)o.n / g_sr * 1e9, budget_cyc = 240e6 * o.n / g_sr;
    // the board profile for this rate/block, if any (any DMA count)
    std::map<std::string, ProfileLine> prof;
    std::string ppath;
    for (unsigned dma : {4u, 3u, 2u, 6u}) {
        std::string pth = profile_path(o.dsp_dir, g_sr, o.n, dma);
        if (std::ifstream(pth)) {
            prof = read_profile(pth, nullptr);
            ppath = pth;
            break;
        }
    }
    printf("host stimulus bench: %u Hz, n=%u, budget %.0f ns = %.0f ESP cycles/block%s%s\n", g_sr, o.n, budget_ns, budget_cyc,
           ppath.empty() ? "" : "; board profile ", ppath.c_str());
    std::vector<std::string> names = o.plugins;
    if (names.empty() || o.all) {
        names.clear();
        for (auto *p : registry())
            names.push_back(p->name);
    }
    for (auto &nm : names) {
        const amyx_dsp_plugin_t *p = find_plugin(nm);
        if (!p)
            continue;
        SlotHost h((float)g_sr, o.n);
        h.check_outputs = false;
        h.add(p, "0");
        Schedule sc;
        sc.add_script_file(stim_script(o.dsp_dir, p->category));
        sc.resolve(h);
        double secs = o.seconds > 0 ? o.seconds : sc.end_time() + 1.0;
        if (sc.end_time() + 1.0 > secs)
            sc.scale_time((secs - 1.0) / sc.end_time());
        size_t blocks = (size_t)(secs * g_sr / o.n);
        std::vector<std::vector<float>> ib(AMYX_DSP_NUM_IN, std::vector<float>(o.n)), ob(AMYX_DSP_NUM_OUT, std::vector<float>(o.n));
        const float *ip[AMYX_DSP_NUM_IN];
        float *op[AMYX_DSP_NUM_OUT];
        for (int i = 0; i < AMYX_DSP_NUM_IN; i++)
            ip[i] = ib[(size_t)i].data();
        for (int k = 0; k < AMYX_DSP_NUM_OUT; k++)
            op[k] = ob[(size_t)k].data();
        std::vector<double> t(blocks);
        for (size_t b = 0; b < blocks; b++) {
            sc.run_until(h, h.frame());
            for (int i = 0; i < AMYX_DSP_NUM_IN; i++)
                for (uint32_t k = 0; k < o.n; k++)
                    ib[(size_t)i][k] = stim_audio(p->category, b * o.n + k, i, g_sr);
            auto a = std::chrono::steady_clock::now();
            h.process_block(ip, op, o.n);
            t[b] = std::chrono::duration<double, std::nano>(std::chrono::steady_clock::now() - a).count();
        }
        std::vector<double> s = t;
        std::sort(s.begin(), s.end());
        double mean = 0;
        for (double x : t)
            mean += x;
        mean /= (double)blocks;
        double p99 = s[(size_t)(0.99 * (double)blocks)], mx = s.back();
        printf("  %-16s host  mean %7.0f ns  p99 %7.0f  max %8.0f  (%4.1f %% of the block)\n", nm.c_str(), mean, p99, mx,
               100 * mean / budget_ns);
        if (med > 0)
            printf("  %-16s ESP est mean %6.0f  p99 %6.0f cyc  (%4.1f / %4.1f %%, ratio %.1fx)\n", "", mean * med * 0.24,
                   p99 * med * 0.24, 100 * mean * med / budget_ns, 100 * p99 * med / budget_ns, med);
        auto it = prof.find(nm);
        if (it != prof.end()) {
            const ProfileLine &L = it->second;
            printf("  %-16s board mean %6.0f  p99 %6.0f  max %6.0f cyc  (%4.1f / %4.1f / %4.1f %%)  core=%d wdelay=%d%s;  "
                   "board/host: %.1fx (mean), the calibration's %.1fx\n",
                   "", L.mean, L.p99, L.max, 100 * L.mean / budget_cyc, 100 * L.p99 / budget_cyc, 100 * L.max / budget_cyc,
                   L.core, L.wdelay, L.heavy ? " heavy" : "", L.mean / 0.24 / mean, med);
        }
    }
    return 0;
}

} // namespace amyx_dsp
