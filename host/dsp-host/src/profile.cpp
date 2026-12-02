// profile.cpp -- Phase 4g: per-plugin cost profiles under realistic conditions.
//
//   amyx-dsp profile <plugin>... | --all  [--write | --check] [--seconds N] [--out FILE]
//       on the board: for every plugin and configuration (inline; core-0 worker with wdelay 1
//       and 2, where admission allows), load it in slot 0, stream 4-ch USB audio with the
//       category's stimulus, send its stimulus script (params as SysEx, notes/CC/bend as MIDI)
//       in real time, and read the slot's cycle stats (D H: mean/p99/max cycles per block) and
//       misses (D S). Derives the defaults (see derive()) and prints a profile line;
//       --write updates dsp/profiles/esp32s3_<rate>_<block>x<dma>.txt,
//       --check compares against it (warns at > 15 % on mean/max, > 25 % on p99, which has
//       ~9 % bucket resolution).
//   amyx-dsp bench --stimulus -p <plugin>...   the same stimulus on the host: per-block ns,
//       the ESP estimate (--calib) next to the board profile line, and the board/host ratio
//       (for the calibration).
//
// Stimulus: dsp/profiles/stimulus/<fx|osc|util>.txt (script) + stim_audio().
#include "profile.hpp"
#include "wav.hpp"

#include <sys/stat.h>

#include "checks.hpp"
#include "schedule.hpp"
#include "slot_host.hpp"

#include <amyx/amyx.hpp>

#include <algorithm>
#include <set>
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

// <plugin> mean=<cyc> p99=<cyc> sp99=<cyc> max=<cyc> core=<0|1> wdelay=<1|2> [heavy] [spike=<cyc> spike]
//          [split parts=<n> c0=<p99> c0_sp99=<p99> part=<p99> part_sp99=<p99> mix=<p99> mix_sp99=<p99>]
//   mean/p99: the "typical" phase (placement), sp99: the "stress" phase p99 (admission), max: overall
//   split (API v6, 4i), profiled inline with split: p99/sp99 are the core-1 critical path (D H
//   h<i> p99: num_parts + core 1's parts + the barrier wait + mix), c0/c0_sp99 the core-0 share
//   (D H c0=<mean>/<p99>/<max>, the parts core 0 ran per block): admission uses these measured
//   values (core 1: max(sp99, noise estimate), core 0: c0_sp99), not a per-part formula.
//   part/mix (D H part=/mix=: the slowest part of any block over the run -- at polyphony 1 the
//   whole voice -- and num_parts + mix) are informational
struct ProfileLine {
    std::string plugin;
    double mean = 0, p99 = 0, sp99 = 0, max = 0;   // cycles per block
    int core = 1, wdelay = 1;
    bool heavy = false;
    bool spike = false;   // max > 100 % of the block
    bool split = false;
    unsigned parts = 0;
    double part = 0, part_sp99 = 0, mix = 0, mix_sp99 = 0;
    double c0 = 0, c0_sp99 = 0;   // the core-0 share (split, measured)
};

// generated registry.c: the out-of-tree plugins (AMYX_EXTRA_PLUGIN_DIRS) and their directory, whose
// profiles/ fragment `profile --write/--check` uses for them (dsp/extra_plugins.cmake)
extern "C" {
typedef struct {
    const char *name, *dir;
} amyx_dsp_extra_dir_t;
extern const amyx_dsp_extra_dir_t amyx_dsp_extra_dirs[];
}

static std::string extra_dir_of(const std::string &name)
{
    for (const amyx_dsp_extra_dir_t *e = amyx_dsp_extra_dirs; e->name; e++)
        if (name == e->name)
            return e->dir;
    return "";
}

std::string profile_path(const std::string &dsp_dir, unsigned rate, unsigned block, unsigned dma)
{
    char b[128];
    snprintf(b, sizeof b, "/profiles/esp32s3_%u_%ux%u.txt", rate, block, dma);
    return dsp_dir + b;
}

static bool parse_line(const std::string &line, ProfileLine *p)
{
    if (line.empty() || line[0] == '#')
        return false;
    std::istringstream s(line);
    s >> p->plugin;
    std::string kv;
    while (s >> kv) {
        size_t eq = kv.find('=');
        std::string k = kv.substr(0, eq), v = eq == std::string::npos ? "" : kv.substr(eq + 1);
        if (k == "mean") p->mean = atof(v.c_str());
        else if (k == "p99") p->p99 = atof(v.c_str());
        else if (k == "sp99") p->sp99 = atof(v.c_str());
        else if (k == "max") p->max = atof(v.c_str());
        else if (k == "core") p->core = atoi(v.c_str());
        else if (k == "wdelay") p->wdelay = atoi(v.c_str());
        else if (k == "heavy") p->heavy = true;
        else if (k == "spike" && v.empty()) p->spike = true;
        else if (k == "split" && v.empty()) p->split = true;
        else if (k == "parts") p->parts = (unsigned)atoi(v.c_str());
        else if (k == "part") p->part = atof(v.c_str());
        else if (k == "part_sp99") p->part_sp99 = atof(v.c_str());
        else if (k == "mix") p->mix = atof(v.c_str());
        else if (k == "mix_sp99") p->mix_sp99 = atof(v.c_str());
        else if (k == "c0") p->c0 = atof(v.c_str());
        else if (k == "c0_sp99") p->c0_sp99 = atof(v.c_str());
    }
    if (p->sp99 == 0)
        p->sp99 = p->p99;
    return !p->plugin.empty();
}

static std::map<std::string, ProfileLine> read_profile(const std::string &path)
{
    std::map<std::string, ProfileLine> m;
    std::ifstream f(path);
    std::string line;
    while (std::getline(f, line)) {
        ProfileLine p;
        if (parse_line(line, &p))
            m[p.plugin] = p;
    }
    return m;
}

static std::string fmt_line(const ProfileLine &p)
{
    char b[400];
    char sp[48] = "", sl[200] = "";
    if (p.spike)
        snprintf(sp, sizeof sp, " spike=%.0f spike", p.max);
    if (p.split)
        snprintf(sl, sizeof sl, " split parts=%u c0=%.0f c0_sp99=%.0f part=%.0f part_sp99=%.0f mix=%.0f mix_sp99=%.0f",
                 p.parts, p.c0, p.c0_sp99, p.part, p.part_sp99, p.mix, p.mix_sp99);
    snprintf(b, sizeof b, "%-16s mean=%.0f p99=%.0f sp99=%.0f max=%.0f core=%d wdelay=%d%s%s%s", p.plugin.c_str(), p.mean,
             p.p99, p.sp99, p.max, p.core, p.wdelay, p.heavy ? " heavy" : "", sp, sl);
    return b;
}

// --write: merge. Every existing line is kept in place (comments, hand-written findings, other
// plugins); the measured plugins' lines are replaced where they are, new ones appended; the
// generated "# measured ..." line is updated (or added after the first header line).
static void write_merged(const std::string &path, const std::map<std::string, ProfileLine> &measured,
                         const std::vector<std::string> &new_header, const std::string &measured_line)
{
    std::vector<std::string> lines;
    {
        std::ifstream f(path);
        std::string l;
        while (std::getline(f, l))
            lines.push_back(l);
    }
    if (lines.empty())
        lines = new_header;
    bool have_measured = false;
    for (auto &l : lines) {
        if (l.rfind("# measured ", 0) == 0) {
            l = measured_line;
            have_measured = true;
        }
        if (l.rfind("# <plugin> mean=", 0) == 0 && new_header.size() > 1)
            l = new_header[1];   // the format line: current
    }
    if (!have_measured)
        lines.insert(lines.begin() + (lines.empty() ? 0 : 1), measured_line);
    std::map<std::string, bool> done;
    for (auto &l : lines) {
        ProfileLine p;
        if (parse_line(l, &p) && measured.count(p.plugin)) {
            l = fmt_line(measured.at(p.plugin));
            done[p.plugin] = true;
        }
    }
    for (auto &e : measured)
        if (!done.count(e.first))
            lines.push_back(fmt_line(e.second));
    std::ofstream f(path);
    for (auto &l : lines)
        f << l << "\n";
}

// ------------------------------------------------------------------- board side

struct Cycles {
    bool ok = false;
    double mean = 0, p99 = 0, max = 0, budget = 0;
    unsigned long blocks = 0, misses = 0, overruns = 0, swaps = 0, late = 0, bg_max = 0;
    // API v6 split slots (D H h<i>=...,split=on,part=<p99>,mix=<p99>,...): per part / num_parts+mix
    bool split = false;
    double part = 0, mix = 0, c0 = 0;   // c0: the core-0 share p99 (D H c0=<mean>/<p99>/<max>)
};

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
            c.blocks = s.blocks;
            c.misses = s.misses;
            c.swaps = s.swaps;
            c.late = s.late_swaps;
            c.bg_max = s.bg_max;
        }
    auto it = dc.raw.find("h" + std::to_string(slot));
    if (it != dc.raw.end()) {   // the split fields (control.hpp keeps them only in raw)
        size_t comma = it->second.find(',');
        amyx::KeyValues kv = amyx::parse_kv(comma == std::string::npos ? "" : it->second.substr(comma + 1), ",");
        auto sp = kv.find("split");
        if (sp != kv.end() && sp->second == "on") {
            c.split = true;
            c.part = atof(kv["part"].c_str());
            c.mix = atof(kv["mix"].c_str());
            std::string c0 = kv["c0"];   // mean/p99/max
            size_t a = c0.find('/');
            c.c0 = a == std::string::npos ? 0.0 : atof(c0.c_str() + a + 1);
        }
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
    Cycles typ, stress;   // per phase (no phases in the script: everything in typ, stress = typ)
    double max() const { return std::max(typ.max, stress.max); }
};

static void print_cycles(const char *phase, const Cycles &c, double budget)
{
    printf("    %-8s mean %6.1f %%  p99 %6.1f %%  max %6.1f %%  (%.0f / %.0f / %.0f cyc)  misses %lu  overruns %lu  "
           "blocks %lu  bg: swaps %lu late %lu bg_max %lu\n",
           phase, 100 * c.mean / budget, 100 * c.p99 / budget, 100 * c.max / budget, c.mean, c.p99, c.max, c.misses,
           c.overruns, c.blocks, c.swaps, c.late, c.bg_max);
}

// CV in via the CV loop cables (CV out 1 -> CV in 1): CV out 1 is the board's pitch CV (src=pitch,
// ref note 60, 1 V/oct, bend range 2 semitones) driven by notes + pitch bend on the CV cable --
// no CV config change needed. A target voltage becomes the nearest note plus a bend for the rest.
struct CvDriver {
    amyx::MidiPort *port = nullptr;
    int note = -1;
    void set(float v)
    {
        if (!port)
            return;
        float semis = std::max(-48.0f, std::min(48.0f, v * 12.0f));
        int n = (int)lrintf(semis) + 60;
        float frac = (semis - (float)(n - 60)) / 2.0f;   // -0.25..0.25 of the +-2 semitone bend
        int b = (int)lrintf(8192.0f + frac * 8191.0f);
        b = b < 0 ? 0 : b > 16383 ? 16383 : b;
        if (n != note) {
            port->note_on(1, n, 100);   // the new note first: gate stays high
            if (note >= 0)
                port->note_off(1, note);
            note = n;
        }
        port->pitch_bend(1, b - 8192);
    }
    void off()
    {
        if (port && note >= 0)
            port->note_off(1, note);
        if (port)
            port->pitch_bend(1, 0);
        note = -1;
    }
};

// before relying on the CV loop: map CV in 1 to a param, drive +-1 V, read the param back
static bool cv_loop_check(amyx::Control &ctl, CvDriver &cv, const amyx_dsp_plugin_t *p, std::string *detail)
{
    int k = -1;
    for (uint32_t i = 0; i < p->num_params && k < 0; i++)
        if (!(p->params[i].flags & AMYX_DSP_PARAM_STEPPED))
            k = (int)i;
    if (k < 0) {
        *detail = "no continuous param to map";
        return false;
    }
    const amyx_dsp_param_t &q = p->params[k];
    char spec[160];
    snprintf(spec, sizeof spec, "src=cv0,slot=0,param=%s,lo=0,hi=1,curve=lin", q.name);
    int mi = ctl.dsp_map(spec);
    double got[2];
    const float vs[2] = {1.0f, -1.0f};
    for (int i = 0; i < 2; i++) {
        cv.set(vs[i]);
        std::this_thread::sleep_for(std::chrono::milliseconds(150));
        amyx::KeyValues kv = ctl.dsp_params(0);
        got[i] = kv.count(q.name) ? atof(kv[q.name].c_str()) : NAN;
    }
    cv.off();
    ctl.dsp_unmap(mi);
    // expected x = (V + 5) / 10: 0.6 and 0.4 (CV in calibration and the pitch CV's own accuracy aside)
    bool ok = fabs(got[0] - 0.6) < 0.05 && fabs(got[1] - 0.4) < 0.05;
    char b[160];
    snprintf(b, sizeof b, "map cv0 -> %s: +1 V -> %.3f (expect 0.600), -1 V -> %.3f (expect 0.400)", q.name, got[0], got[1]);
    *detail = b;
    return ok;
}

// one plugin, one configuration, one stimulus run on the board
static RunResult board_run(amyx::Control &ctl, amyx::MidiPort &synth, const amyx::Board &board, const amyx_dsp_plugin_t *p,
                           int core, int wdelay, const ProfileOpts &o, double budget, CvDriver &cv)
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
    double t_stress = secs + 1.0;   // the "stress" phase start (none: never)
    for (auto &ph : sc.phases())
        if (ph.second == "stress")
            t_stress = ph.first;
    ctl.dsp_options("wdelay=" + std::to_string(core ? 1 : wdelay));
    try {
        // the core explicitly (0 or 1): the profile being measured must not choose it
        std::string rep = ctl.dsp_load(0, p->name, core, false, true, "", /*measure=*/true);   // admission ignores the profile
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
    // CV on its own thread, at the events' own times (up to every 2 ms, the board's CV read rate):
    // the main loop's 20 Hz tick (and its blocking SysEx) would batch them
    std::vector<std::pair<double, Event>> cvev = sc.take(Event::Cv);
    std::atomic<bool> cv_stop{false};
    auto t_cv0 = std::chrono::steady_clock::now();
    std::thread cvth;
    if (cv.port && !cvev.empty())
        cvth = std::thread([&] {
            for (auto &e : cvev) {
                if (cv_stop.load())
                    break;
                std::this_thread::sleep_until(t_cv0 + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                                                          std::chrono::duration<double>(e.first)));
                if (e.second.index == 0)
                    cv.set(e.second.value);
            }
        });
    reset_cycles(ctl, 0);
    // real time: the schedule at 20 Hz. MIDI goes out at once; param changes (SysEx, one
    // request/reply each) are coalesced per param and sent at most 4 per tick (80/s), the
    // largest pending change first -- sweeps of all params stay within the SysEx rate.
    std::vector<float> last(p->num_params, NAN), pend(p->num_params, NAN);
    auto t0 = t_cv0;
    uint64_t sent = 0, lagged = 0;
    bool in_stress = false;
    for (;;) {
        double el = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        if (el >= secs)
            break;
        if (!in_stress && el >= t_stress) {   // phase boundary: the typical phase's stats, then reset
            r.typ = read_cycles(ctl, 0, budget);
            reset_cycles(ctl, 0);
            in_stress = true;
        }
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
                } else if (e.type == Event::Cv) {
                    if (e.index == 0)   // CV in 2 is the gate CV: not drivable independently
                        cv.set(e.value);
                    sent++;
                } else if (e.type == Event::CvMap) {
                    uint32_t k = (uint32_t)(e.msg[0] | e.msg[1] << 8);
                    float lo, hi;
                    memcpy(&lo, &e.msg[2], 4);
                    memcpy(&hi, &e.msg[6], 4);
                    char spec[160];
                    snprintf(spec, sizeof spec, "src=cv%d,slot=0,param=%s,lo=%g,hi=%g,curve=lin", e.index, p->params[k].name,
                             (double)lo, (double)hi);
                    ctl.dsp_map(spec);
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
    Cycles last_phase = read_cycles(ctl, 0, budget);
    if (in_stress)
        r.stress = last_phase;
    else
        r.typ = r.stress = last_phase;   // no stress phase in the script
    cv_stop = true;
    if (cvth.joinable())
        cvth.join();
    amyx::XrunStats xr = au.xruns();
    au.close();
    cv.off();
    try { ctl.dsp_unmap(-1); } catch (...) {}
    for (int ch = 0; ch < 16; ch++)
        synth.send({(uint8_t)(0xB0 | ch), 123, 0});
    try { ctl.dsp_forward(0, false, 0); } catch (...) {}
    try { ctl.dsp_unload(0); } catch (...) {}
    if (o.verbose || lagged > 10 || xr.playback || xr.capture)
        printf("    (%llu events sent, %llu late ticks, host xruns %llu/%llu)\n", (unsigned long long)sent,
               (unsigned long long)lagged, (unsigned long long)xr.playback, (unsigned long long)xr.capture);
    return r;
}

// the defaults (option B): placement from the typical phase's p99 -- <= 50 % inline (no
// overruns; API v6 plugins with split active: <= 70 %, as their sp99), <= 70 % worker wdelay=1
// (no misses), else wdelay=2; admission from the stress
// phase's p99 (sp99, the firmware's budget); heavy: stress p99 > 90 % or misses at wdelay=2;
// spike: the overall max > 100 % of the block
static ProfileLine derive(const std::string &name, const std::vector<RunResult> &runs, double budget, std::string *why,
                          const std::string &rule)
{
    ProfileLine L;
    L.plugin = name;
    const RunResult *in = nullptr, *w1 = nullptr, *w2 = nullptr;
    for (auto &r : runs)
        if (r.admitted && r.typ.ok) {
            if (r.config == "inline") in = &r;
            else if (r.config == "worker/1") w1 = &r;
            else w2 = &r;
        }
    auto pct = [&](const RunResult *r) { return 100.0 * (rule == "max" ? r->max() : r->typ.p99) / budget; };
    auto take = [&](const RunResult *r, int core, int wd) {
        L.mean = r->typ.mean;
        L.p99 = r->typ.p99;
        L.sp99 = r->stress.p99;
        L.max = r->max();
        L.core = core;
        L.wdelay = wd;
        L.split = r->typ.split;
        if (L.split) {
            const amyx_dsp_plugin_t *pl = nullptr;
            for (auto *q : registry())
                if (name == q->name)
                    pl = q;
            L.parts = pl ? pl->max_parts : 0;
            L.part = r->typ.part;
            L.part_sp99 = r->stress.split ? r->stress.part : r->typ.part;
            L.mix = r->typ.mix;
            L.mix_sp99 = r->stress.split ? r->stress.mix : r->typ.mix;
            L.c0 = r->typ.c0;
            L.c0_sp99 = r->stress.split ? r->stress.c0 : r->typ.c0;
        }
    };
    // a placement must also be admissible with its own stress p99 (the firmware's admission
    // uses sp99): inline <= 70 %, worker wdelay=1 <= 85 %, wdelay=2 <= 100 %
    auto sp = [&](const RunResult *r) { return 100.0 * r->stress.p99 / budget; };
    // API v6 plugins with split active on the board (4i): their parts already use core 0 in the
    // same block, so inline is the placement as long as it is admissible: typical p99 and sp99
    // <= 70 % (the inline admission limit), no overruns/misses in the typical phase. Others: 50 %.
    const bool split_in = in && in->typ.split;
    const double in_limit = split_in ? 70.0 : 50.0;
    if (in && pct(in) <= in_limit && !in->typ.overruns && !in->typ.misses && sp(in) <= 70.0) {
        take(in, 1, 1);
        *why = std::string(split_in ? "inline + split" : "inline") + ": typical p99 " + std::to_string((int)pct(in)) +
               " % <= " + std::to_string((int)in_limit) + " %, sp99 " + std::to_string((int)sp(in)) + " % <= 70 %";
    } else if (w1 && pct(w1) <= 70.0 && !w1->typ.misses && sp(w1) <= 85.0) {
        take(w1, 0, 1);
        *why = "worker wdelay=1: typical p99 " + std::to_string((int)pct(w1)) + " % <= 70 %, no misses, sp99 " +
               std::to_string((int)sp(w1)) + " % <= 85 %";
    } else if (w2) {
        take(w2, 0, 2);
        *why = "worker wdelay=2: typical p99 " + std::to_string((int)pct(w2)) + " %, sp99 " + std::to_string((int)sp(w2)) + " %";
        if (sp(w2) > 100.0) {
            L.heavy = true;
            *why += " > 100 %: not admissible without measure=1 -> heavy";
        }
    } else if (w1) {
        take(w1, 0, 1);
        L.heavy = true;
        *why = "only worker wdelay=1 admitted -> heavy";
    } else if (in) {
        take(in, 1, 1);
        *why = "only inline admitted";
    } else {
        L.heavy = true;
        *why = "not admitted anywhere";
        return L;
    }
    const RunResult *chosen = L.core ? in : L.wdelay == 1 ? w1 : w2;
    if (L.core == 0 && L.wdelay == 2 && (L.sp99 > 0.9 * budget || chosen->typ.misses + chosen->stress.misses > 0)) {
        L.heavy = true;
        *why += ", heavy (stress p99 " + std::to_string((int)(100 * L.sp99 / budget)) + " %, misses " +
                std::to_string(chosen->typ.misses + chosen->stress.misses) + ")";
    }
    L.spike = L.max > budget;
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
    amyx::MidiPort cvport;
    CvDriver cv;
    bool cv_checked = false;
    try {
        cvport.open(*board, amyx::Role::Cv, amyx::MidiApi::Auto, false, true);
        cv.port = &cvport;
    } catch (const std::exception &e) {
        printf("  (no CV MIDI port: %s; CV events are skipped)\n", e.what());
    }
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
    std::vector<std::string> names = o.plugins;
    if (o.all) {
        names.clear();
        for (auto &n : ctl.dsp_plugins())
            names.push_back(n);
    }
    // the table: --out FILE, else amyx's dsp/profiles/<cfg>.txt, or for out-of-tree plugins their
    // dir's profiles/<cfg>.txt fragment (all named plugins from one such dir)
    std::string path = o.out;
    if (path.empty()) {
        std::set<std::string> dirs;
        for (auto &n : names)
            dirs.insert(extra_dir_of(n));
        if (dirs.size() == 1 && !dirs.begin()->empty()) {
            std::string pd = *dirs.begin() + "/profiles";
            mkdir(pd.c_str(), 0755);
            path = profile_path(*dirs.begin(), rate, block, dma);
        } else {
            if (dirs.size() > 1 && (o.write || o.check))
                throw std::runtime_error("profile: the plugins belong to different tables (amyx's dsp/profiles and "
                                         "out-of-tree dirs' profiles/): profile them separately or give --out FILE");
            path = profile_path(o.dsp_dir, rate, block, dma);
        }
    }
    // the global settings to restore afterwards
    amyx::AudioSettings saved = ctl.audio();
    amyx::KeyValues so = ctl.dsp_options();
    auto opt = [&](const char *k, const char *d) { return so.count(k) ? so[k] : std::string(d); };
    std::string restore = "cap=" + opt("cap", "src") + " bend=" + opt("bend", "2") + " tempo=" + opt("tempo", "120") +
                          " delay=" + opt("delay", "auto") + " wdelay=" +
                          (opt("wdelay_src", "profile") == "manual" ? opt("wdelay", "1") : std::string("auto"));
    ctl.audio_set("mix=usb_only;ch34=off");
    printf("profile: %s fw %s (%s), %u Hz, block %u x %u DMA, budget %.0f cycles/block -> %s\n", board->id.c_str(),
           bi.firmware.c_str(), bi.date.c_str(), rate, block, dma, budget, path.c_str());
    printf("  (restores afterwards: %s; mix=%s ch34=%s source=%s)\n", restore.c_str(), saved.mix.c_str(), saved.ch34.c_str(),
           saved.source.c_str());
    std::map<std::string, ProfileLine> existing = read_profile(path), measured;
    std::vector<std::string> findings;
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
            if (!cv_checked && cv.port && !strcmp(stim_kind(p->category), "osc")) {   // the CV loop, once
                cv_checked = true;
                try {
                    ctl.dsp_load(0, p->name, 0, false, false, "", true);
                    std::string d;
                    bool ok = cv_loop_check(ctl, cv, p, &d);
                    printf("  CV loop (CV out 1 -> CV in 1): %s -- %s\n", ok ? "OK" : "NOT WORKING", d.c_str());
                    ctl.dsp_unload(0);
                    if (!ok)
                        cv.port = nullptr;   // don't rely on it
                } catch (const std::exception &e) {
                    printf("  CV loop check failed: %s\n", e.what());
                    cv.port = nullptr;
                }
            }
            RunResult r = board_run(ctl, synth, *board, p, c[0], c[1], o, budget, cv);
            if (!r.admitted) {
                printf("  %-9s refused: %s\n", r.config.c_str(), r.why.c_str());
            } else {
                printf("  %s\n", r.config.c_str());
                print_cycles("typical", r.typ, budget);
                print_cycles("stress", r.stress, budget);
            }
            runs.push_back(r);
        }
        std::string why;
        ProfileLine L = derive(nm, runs, budget, &why, o.rule);
        if (L.spike) {
            printf("  note: spike: max %.0f %% of the block (%.1f blocks)\n", 100 * L.max / budget, L.max / budget);
            findings.push_back(nm + " spike " + std::to_string((long)L.max) + " cycles (" +
                               std::to_string((int)(100 * L.max / budget)) + " % of the block)");
        }
        printf("  -> %s   (%s)\n", fmt_line(L).c_str(), why.c_str());
        if (o.check) {
            auto it = existing.find(nm);
            if (it == existing.end()) {
                printf("  check: no line in %s\n", path.c_str());
            } else {
                const ProfileLine &E = it->second;
                auto rel = [](double a, double b) { return b > 0 ? (a - b) / b : 0.0; };
                double dm = rel(L.mean, E.mean), dx = rel(L.max, E.max), dp = rel(L.p99, E.p99), ds = rel(L.sp99, E.sp99);
                bool bad = dm > 0.15 || dx > 0.15 || dp > 0.25 || ds > 0.25 || L.core != E.core || L.wdelay != E.wdelay;
                printf("  check: mean %+.0f %%, p99 %+.0f %%, sp99 %+.0f %%, max %+.0f %% vs the profile; defaults %s%s\n",
                       100 * dm, 100 * dp, 100 * ds, 100 * dx,
                       (L.core == E.core && L.wdelay == E.wdelay) ? "unchanged" : "CHANGED", bad ? "  -> WARN regression" : "");
                regress += bad;
            }
        }
        bool any = false;
        for (auto &r : runs)
            any |= r.admitted && r.typ.ok;
        if (any)
            measured[nm] = L;
        else
            printf("  (not measured: the existing line, if any, is kept)\n");
    }
    // restore the global settings
    try { ctl.dsp_options(restore); } catch (const std::exception &e) { fprintf(stderr, "restore: %s\n", e.what()); }
    try { ctl.audio_set("mix=" + saved.mix + ";ch34=" + saved.ch34 + ";source=" + saved.source); } catch (...) {}
    if (o.write) {
        time_t now = time(nullptr);
        char date[32];
        strftime(date, sizeof date, "%Y-%m-%d", localtime(&now));
        std::vector<std::string> hdr = {
            "# amyx DSP plugin cost profile (AMYboard, ESP32-S3) (docs/plan.md 4g): " + std::to_string(rate) + " Hz, block " +
                std::to_string(block) + " x " + std::to_string(dma) + " DMA, budget " + std::to_string((long)budget) +
                " cycles/block (240 MHz)",
            "# <plugin> mean=<cyc> p99=<cyc> sp99=<cyc> max=<cyc> core=<0|1> wdelay=<1|2> [heavy] [spike=<cyc> spike]   "
            "(cycles per block; mean/p99: the typical phase -> placement: p99 <= 50 % inline (split v6 plugins: p99 and sp99 <= 70 % inline), <= 70 % worker wdelay=1, "
            "else wdelay=2; sp99: the stress phase p99 -> admission; heavy: sp99 > 90 % or misses at wdelay=2; spike: max "
            "> 100 % of the block; split (API v6, profiled inline with split): p99/sp99 = the core-1 critical path, "
            "c0=<p99> c0_sp99=<p99> the measured core-0 share -> admission (core 1: sp99, core 0: c0_sp99); "
            "part=<slowest part of any block> mix=<num_parts+mix>, typical and _sp99: informational)"};
        for (auto &n : o.notes)
            hdr.push_back("# finding: " + n);
        std::string ml = "# measured " + std::string(date) + " by amyx-dsp profile (" + std::to_string(measured.size()) +
                         " plugins this run), fw " + bi.firmware + " (" + bi.date + "), part " + bi.partition;
        write_merged(path, measured, hdr, ml);
        printf("wrote %s (merged: %zu plugins measured)\n", path.c_str(), measured.size());
        for (auto &f : findings)
            printf("  finding (not written automatically; add as '# finding:' if it stays): %s\n", f.c_str());
    }
    return regress ? 5 : 0;
}

// ------------------------------------------------------------------- host side

// the profile stimulus rendered to a WAV (DAC L/R, float32), deterministic: the reference/test
// renders for `amyx-dsp diff` (FP-mode deviation, 2026-11-30). out: a file for one plugin, else a
// directory (<dir>/<plugin>.wav per plugin).
int render_stimulus(const ProfileOpts &o, const std::string &out)
{
    std::vector<std::string> names = o.plugins;
    if (names.empty() || o.all) {
        names.clear();
        for (auto *p : registry())
            if (strcmp(p->name, "burn"))
                names.push_back(p->name);
    }
    bool dir = names.size() > 1 || (!out.empty() && out.back() == '/');
    if (dir)
        mkdir(out.c_str(), 0755);
    for (auto &nm : names) {
        const amyx_dsp_plugin_t *p = nullptr;
        for (auto *q : registry())
            if (nm == q->name)
                p = q;
        if (!p)
            throw std::runtime_error("render: no plugin " + nm);
        SlotHost h((float)g_sr, o.n);
        h.add(p, "0");
        Schedule sc;
        sc.add_script_file(o.script.empty() ? stim_script(o.dsp_dir, p->category) : o.script);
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
        Wav w;
        w.rate = g_sr;
        w.ch.assign(2, std::vector<float>());
        for (size_t b = 0; b < blocks; b++) {
            sc.run_until(h, h.frame());
            for (int i = 0; i < AMYX_DSP_NUM_IN; i++)
                for (uint32_t k = 0; k < o.n; k++)
                    ib[(size_t)i][k] = stim_audio(p->category, b * o.n + k, i, g_sr);
            h.process_block(ip, op, o.n);
            w.ch[0].insert(w.ch[0].end(), ob[AMYX_DSP_OUT_DAC_L].begin(), ob[AMYX_DSP_OUT_DAC_L].end());
            w.ch[1].insert(w.ch[1].end(), ob[AMYX_DSP_OUT_DAC_R].begin(), ob[AMYX_DSP_OUT_DAC_R].end());
        }
        std::string path = dir ? out + "/" + nm + ".wav" : out;
        wav_write(path, w, true);
        printf("  %-16s %.1f s -> %s\n", nm.c_str(), secs, path.c_str());
    }
    return 0;
}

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
            prof = read_profile(pth);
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
        h.bg_manual = true;
        h.time_parts = true;   // API v6: the slowest part and num_parts+mix per block (serial)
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
        std::vector<double> t(blocks), tpart(blocks), tmix(blocks);
        for (size_t b = 0; b < blocks; b++) {
            sc.run_until(h, h.frame());
            for (int i = 0; i < AMYX_DSP_NUM_IN; i++)
                for (uint32_t k = 0; k < o.n; k++)
                    ib[(size_t)i][k] = stim_audio(p->category, b * o.n + k, i, g_sr);
            auto a = std::chrono::steady_clock::now();
            h.process_block(ip, op, o.n);
            t[b] = std::chrono::duration<double, std::nano>(std::chrono::steady_clock::now() - a).count();
            tpart[b] = h.slot(0).last_part_ns;
            tmix[b] = h.slot(0).last_mix_ns;
            h.run_background_sync();   // background preparation between blocks, outside the timing (as on the board)
        }
        double t_stress = secs + 1.0;
        for (auto &ph : sc.phases())
            if (ph.second == "stress")
                t_stress = ph.first;
        size_t bs = std::min(blocks, (size_t)(t_stress * g_sr / o.n));
        struct St3 {
            double mean = 0, p99 = 0, max = 0;
        };
        auto stats_of = [&](const std::vector<double> &tv, size_t b0, size_t b1) {
            St3 r;
            if (b1 <= b0)
                return r;
            std::vector<double> v(tv.begin() + (long)b0, tv.begin() + (long)b1);
            for (double x : v)
                r.mean += x;
            r.mean /= (double)v.size();
            std::sort(v.begin(), v.end());
            r.p99 = v[(size_t)(0.99 * (double)(v.size() - 1))];
            r.max = v.back();
            return r;
        };
        auto stats = [&](size_t b0, size_t b1) { return stats_of(t, b0, b1); };
        St3 ty = stats(0, bs), stz = bs < blocks ? stats(bs, blocks) : ty;
        double mx = std::max(ty.max, stz.max);
        printf("  %-16s host  typical mean %7.0f ns  p99 %7.0f | stress p99 %7.0f | max %8.0f  (%4.1f %% of the block)\n",
               nm.c_str(), ty.mean, ty.p99, stz.p99, mx, 100 * ty.mean / budget_ns);
        if (med > 0)
            printf("  %-16s ESP est mean %6.0f  p99 %6.0f  sp99 %6.0f cyc  (%4.1f / %4.1f / %4.1f %%, ratio %.1fx)\n", "",
                   ty.mean * med * 0.24, ty.p99 * med * 0.24, stz.p99 * med * 0.24, 100 * ty.mean * med / budget_ns,
                   100 * ty.p99 * med / budget_ns, 100 * stz.p99 * med / budget_ns, med);
        if (p->max_parts && h.split) {   // API v6: per part and num_parts+mix (serial; the board splits them)
            St3 pt = stats_of(tpart, 0, bs), ps = bs < blocks ? stats_of(tpart, bs, blocks) : pt;
            St3 mt = stats_of(tmix, 0, bs), ms = bs < blocks ? stats_of(tmix, bs, blocks) : mt;
            printf("  %-16s host  split parts=%u part=%.0f part_sp99=%.0f mix=%.0f mix_sp99=%.0f ns (p99 per block: the "
                   "slowest part; num_parts+mix)\n", "", p->max_parts, pt.p99, ps.p99, mt.p99, ms.p99);
            if (med > 0)
                printf("  %-16s ESP est split part=%.0f part_sp99=%.0f mix=%.0f mix_sp99=%.0f cyc\n", "", pt.p99 * med * 0.24,
                       ps.p99 * med * 0.24, mt.p99 * med * 0.24, ms.p99 * med * 0.24);
        }
        auto it = prof.find(nm);
        if (it != prof.end()) {
            const ProfileLine &L = it->second;
            printf("  %-16s board mean %6.0f  p99 %6.0f  sp99 %6.0f  max %6.0f cyc  (%4.1f / %4.1f / %4.1f / %4.1f %%)  "
                   "core=%d wdelay=%d%s;  board/host: %.1fx (mean), the calibration's %.1fx\n",
                   "", L.mean, L.p99, L.sp99, L.max, 100 * L.mean / budget_cyc, 100 * L.p99 / budget_cyc,
                   100 * L.sp99 / budget_cyc, 100 * L.max / budget_cyc, L.core, L.wdelay, L.heavy ? " heavy" : "",
                   L.mean / 0.24 / ty.mean, med);
        }
    }
    return 0;
}

} // namespace amyx_dsp
