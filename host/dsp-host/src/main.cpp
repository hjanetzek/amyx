// amyx-dsp -- host harness for amyx DSP slot plugins (amyx_dsp.h). See ../README.md.
//
//   amyx-dsp list                                   registered plugins and their parameters
//   amyx-dsp offline  -i in.wav -o out.wav -p PLUGIN... [options]
//   amyx-dsp realtime -p PLUGIN... [--device amyboard|NAME] [--midi-in amyboard|NAME] [options]
//   amyx-dsp bench    [-p PLUGIN...] [--calib esp_cycles.txt] [--denormal]
//   amyx-dsp compare  -p PLUGIN... [--self-test]
#include "checks.hpp"
#include "kernels.h"
#include "profile.hpp"
#include "lv2gen.hpp"
#include "metric.hpp"
#include "trender.hpp"
#include "schedule.hpp"
#include "slot_host.hpp"
#include "wav.hpp"

#include <amyx/amyx.hpp>
#include <RtAudio.h>
#include <RtMidi.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <map>
#include <mutex>
#include <random>
#include <sstream>
#include <thread>
#include <time.h>
#include <unistd.h>

using namespace amyx_dsp;

static volatile sig_atomic_t g_stop;
static void on_sig(int) { g_stop = 1; }

static double now_ns()
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec * 1e9 + (double)ts.tv_nsec;
}

// ------------------------------------------------------------------------------- options

struct Opts {
    std::vector<std::string> plugins;              // name[:preset][@label] or path.so
    std::vector<std::pair<double, std::string>> sets;   // (time, slot.param=value)
    std::vector<std::string> scripts, midi_files, maps, dry;
    std::string in, out, in_map, out_map, device = "amyboard", midi_in, calib, tempo;
    uint32_t n = 32;
    double tail = 0, seconds = 0, warm = 0;
    float bend = 2.0f;
    int mpe = 1;                   // API v9 plugins: MPE zones (1) or plain MIDI (0)
    bool s16 = false, f32 = true, self_test = false, denormal = false, verbose = false;
    unsigned frames = 128, periods = 2, out_channels = 0;
    int rt = 70, midi_ch = 0;
    bool all = false, write = false, check = false, stimulus = false;   // profile / bench --stimulus
    std::string out_profile, dsp_dir;
    bool refine = false;   // compare --refine: search Y +-64 frames (diagnostic)
    int core = 1;        // --core: board core for compare/compare-osc slots (0 = the worker, +1 block)
    unsigned rate = 0;   // --rate (0 = 44100, or the board's rate for compare/compare-osc/realtime)
    std::vector<std::string> pos;
    bool lv2_cv_params = true;
    bool split = true;          // API v6 parts (--split on|off)
    bool metric = false;        // compare --metric: the deviation metrics (amyx-dsp diff) host vs board
    long board_x = -1, board_y = -1;   // compare --board-frames X,Y: the board ran X frames from load to
                                       // the reset, then Y frames to the signal (exact host emulation)
    int parts_threads = 1;      // --parts-threads 2: the parts on two threads (TSan test)
};

static void usage()
{
    fprintf(stderr,
        "amyx-dsp: host harness for amyx DSP slot plugins (amyx_dsp.h API v%u)\n"
        "  list                                   plugins (static registry + .so), params, presets\n"
        "  offline  -i in.wav -o out.wav -p P [-p P...]   WAV -> slot chain -> WAV\n"
        "  realtime -p P... [--device amyboard|<RtAudio name substring>] [--midi-in amyboard|<port>]\n"
        "           [--play in.wav] [--frames N] [--periods N] [--rt PRIO] [--seconds N]\n"
        "  bench    [-p P...] [--seconds S] [--calib esp_cycles.txt] [--denormal]\n"
        "  compare  -p P... [--self-test] [--seconds S] [--board-frames X,Y] [--metric] [--refine]   host vs board output (parity\n"
        "           test; --metric: the diff metrics, e.g. an FP-mode firmware against the host strict render)\n"
        "  compare-osc -p OSC [-p OSC]  [--set I.PARAM=V]  osc parity: notes on ch I+1, k/onset fit\n"
        "  profile  PLUGIN... | --all [--write|--check] [--seconds N] [--out FILE]   board cost profile (4g):\n"
        "           category stimulus, inline + worker wdelay 1/2, defaults -> profiles/esp32s3_<rate>_<block>x<dma>.txt\n"
        "  bench    --stimulus [-p P...] [--calib F]      the profile stimulus on the host, next to the board profile\n"
        "  render   -p P... | --all  --out FILE|DIR [--seconds S]   the profile stimulus rendered to WAV (deterministic)\n"
        "  diff     REF.wav TEST.wav [-v]                  deviation metrics: null residual, 1/3-oct bands, loudness, centroid, sanity\n"
        "  trender  PLUGIN [BLOCKS] [split=1] [notes=P] [PARAM=V...] [--out F.wav] | trender fp [N]   the board's D T\n"
        "           test render on the host (same hashes; --out = what `amyx-test dsp capture` reads back)\n"
        "  lv2      --out DIR [--no-cv-params] [PLUGIN...]  LV2 bundle TTL (4h); binaries: the lv2_<name> targets\n"
        "  check    [PLUGIN...] [--calib esp_cycles.txt]   pass/warn/fail report: stability, block size,\n"
        "           denormals, settle profile, libm calls per block, worst block, ESP estimate\n"
        "options:\n"
        "  -p NAME[:PRESET][@LABEL] | -p path/to/plugin.so     add a slot (in series)\n"
        "  -n N                block size (default 32)\n"
        "  --core 0|1          board core for compare/compare-osc slots (0 = worker)\n"
        "  --rate HZ           sample rate (default 44100; compare/compare-osc/realtime: the board's)\n"
        "  --set SLOT.PARAM=V  (at t=0)   --at T SLOT.PARAM=V   --script FILE   --midi-file FILE.mid\n"
        "  --map ccN[:chC]=SLOT.PARAM[:LO:HI]   (also bend=..., pressure=...)\n"
        "  --in-map BUS,BUS..  WAV channels -> input busses (adc_l adc_r usb1..usb4)\n"
        "  --out-map BUS,..    output busses -> WAV channels (dac_l dac_r usb_in1 usb_in2)\n"
        "  --dry OUT=IN,..     dry pre-fill (default dac_l=usb1,dac_r=usb2,usb_in1=adc_l,usb_in2=adc_r)\n"
        "  --tail S            run S seconds past the input   --s16  quantize I/O to S16 like the board\n"
        "  --split on|off      API v6 parts: split (default) or process()   --parts-threads 2  parts on 2 threads\n"
        "  --pcm16             write PCM16 instead of float32  --bend-range ST  --tempo BPM  --midi-ch C\n"
        "  --mpe 0|1           API v9 plugins: MPE zones (1, default: lower zone, 15 members) or plain MIDI\n"
        "  --data-dir DIR      API v10 plugins' data root (default $AMYX_DATA_DIR, ${XDG_DATA_HOME:-~/.local/share}/amyx)\n",
        AMYX_DSP_API_VERSION);
}

static Opts parse(int argc, char **argv)
{
    Opts o;
    for (int i = 0; i < argc; i++) {
        std::string a = argv[i];
        auto val = [&]() -> std::string {
            if (i + 1 >= argc)
                throw std::runtime_error("option " + a + " needs a value");
            return argv[++i];
        };
        if (a == "-p" || a == "--plugin") o.plugins.push_back(val());
        else if (a == "-n" || a == "--block") o.n = (uint32_t)atoi(val().c_str());
        else if (a == "-i" || a == "--in") o.in = val();
        else if (a == "-o" || a == "--out") o.out = val();
        else if (a == "--set") o.sets.emplace_back(0.0, val());
        else if (a == "--at") { double t = atof(val().c_str()); o.sets.emplace_back(t, val()); }
        else if (a == "--script") o.scripts.push_back(val());
        else if (a == "--midi-file") o.midi_files.push_back(val());
        else if (a == "--map") o.maps.push_back(val());
        else if (a == "--in-map") o.in_map = val();
        else if (a == "--out-map") o.out_map = val();
        else if (a == "--dry") o.dry.push_back(val());
        else if (a == "--tail") o.tail = atof(val().c_str());
        else if (a == "--seconds") o.seconds = atof(val().c_str());
        else if (a == "--s16") o.s16 = true;
        else if (a == "--pcm16") o.f32 = false;
        else if (a == "--bend-range") o.bend = (float)atof(val().c_str());
        else if (a == "--mpe") o.mpe = atoi(val().c_str());
        else if (a == "--tempo") o.tempo = val();
        else if (a == "--midi-ch") o.midi_ch = atoi(val().c_str());
        else if (a == "--device") o.device = val();
        else if (a == "--midi-in") o.midi_in = val();
        else if (a == "--play") o.in = val();
        else if (a == "--frames") o.frames = (unsigned)atoi(val().c_str());
        else if (a == "--periods") o.periods = (unsigned)atoi(val().c_str());
        else if (a == "--out-channels") o.out_channels = (unsigned)atoi(val().c_str());
        else if (a == "--rt") o.rt = atoi(val().c_str());
        else if (a == "--calib") o.calib = val();
        else if (a == "--self-test") o.self_test = true;
        else if (a == "--denormal") o.denormal = true;
        else if (a == "--warm") o.warm = atof(val().c_str());
        else if (a == "--rate") o.rate = (unsigned)atoi(val().c_str());
        else if (a == "--core") o.core = atoi(val().c_str());
        else if (a == "--all") o.all = true;
        else if (a == "--write") o.write = true;
        else if (a == "--check") o.check = true;
        else if (a == "--stimulus") o.stimulus = true;
        else if (a == "--split") {
            std::string v = val();
            if (v != "on" && v != "off")
                throw std::runtime_error("--split on|off");
            o.split = v == "on";
        } else if (a == "--parts-threads") o.parts_threads = std::max(1, atoi(val().c_str()));
        else if (a == "--board-frames") {
            std::string v = val();
            if (sscanf(v.c_str(), "%ld,%ld", &o.board_x, &o.board_y) != 2 || o.board_x < 0 || o.board_y < 0)
                throw std::runtime_error("--board-frames X,Y");
        }
        else if (a == "--metric") o.metric = true;
        else if (a == "--refine") o.refine = true;
        else if (a == "--cv-params") o.lv2_cv_params = true;
        else if (a == "--no-cv-params") o.lv2_cv_params = false;
        else if (a == "--dsp-dir") o.dsp_dir = val();
        else if (a == "--data-dir") SlotHost::default_data_dir = val();   // API v10 host services
        else if (a == "-v" || a == "--verbose") o.verbose = true;
        else if (a.size() > 1 && a[0] == '-') throw std::runtime_error("unknown option " + a);
        else o.pos.push_back(a);
    }
    return o;
}

static std::vector<std::string> split(const std::string &s, char sep)
{
    std::vector<std::string> v;
    std::string cur;
    std::istringstream is(s);
    while (std::getline(is, cur, sep))
        if (!cur.empty())
            v.push_back(cur);
    return v;
}

// -p NAME[:PRESET][@LABEL]
static void add_plugins(SlotHost &h, const Opts &o)
{
    h.split = o.split;
    h.parts_threads = o.parts_threads;
    for (auto spec : o.plugins) {
        std::string label, preset;
        size_t at = spec.find('@');
        if (at != std::string::npos) {
            label = spec.substr(at + 1);
            spec = spec.substr(0, at);
        }
        size_t col = spec.find(':');
        if (col != std::string::npos && spec.find(".so") == std::string::npos) {
            preset = spec.substr(col + 1);
            spec = spec.substr(0, col);
        }
        const amyx_dsp_plugin_t *p = find_plugin(spec);
        if (!p)
            throw std::runtime_error("unknown plugin '" + spec + "' (amyx-dsp list)");
        int s = h.add(p, label);
        h.slot((size_t)s).midi_ch = o.midi_ch;
        if (!preset.empty()) {
            int idx = -1;
            for (uint32_t k = 0; k < p->num_presets; k++)
                if (preset == p->preset_name(k))
                    idx = (int)k;
            if (idx < 0)
                idx = atoi(preset.c_str());
            if (!p->load_preset || idx < 0 || (uint32_t)idx >= p->num_presets)
                throw std::runtime_error(std::string(p->name) + ": no preset '" + preset + "'");
            p->load_preset(h.slot((size_t)s).mem, (uint32_t)idx);
        }
    }
    h.bend_range = o.bend;
    h.mpe = o.mpe;
    for (size_t i = 0; i < h.size(); i++)   // (the slots were added above)
        h.set_mpe((int)i, o.mpe);
    for (auto &d : o.dry)
        for (auto &kv : split(d, ',')) {
            size_t eq = kv.find('=');
            if (eq == std::string::npos)
                throw std::runtime_error("--dry OUT=IN");
            int ob = bus_out_from(kv.substr(0, eq));
            if (ob < 0)
                throw std::runtime_error("--dry: bad output bus");
            h.dry[(size_t)ob] = bus_in_from(kv.substr(eq + 1));
        }
    // --map ccN[:chC]=SLOT.PARAM[:LO:HI]
    for (auto &m : o.maps) {
        size_t eq = m.find('=');
        if (eq == std::string::npos)
            throw std::runtime_error("--map ccN[:chC]=SLOT.PARAM[:LO:HI]");
        CcMap cm{};
        std::vector<std::string> src = split(m.substr(0, eq), ':'), dst = split(m.substr(eq + 1), ':');
        if (src.empty() || dst.empty())
            throw std::runtime_error("--map: bad '" + m + "'");
        if (src[0] == "bend") cm.cc = -1;
        else if (src[0] == "pressure") cm.cc = -2;
        else if (src[0].rfind("cc", 0) == 0) cm.cc = atoi(src[0].c_str() + 2);
        else throw std::runtime_error("--map: source ccN, bend or pressure");
        cm.ch = src.size() > 1 && src[1].rfind("ch", 0) == 0 ? atoi(src[1].c_str() + 2) : 0;
        std::string sl, pa;
        split_slot_param(dst[0], &sl, &pa);
        cm.slot = h.find_slot(sl);
        int pi = h.find_param(cm.slot, pa);
        if (cm.slot < 0 || pi < 0)
            throw std::runtime_error("--map: no " + dst[0]);
        cm.param = (uint32_t)pi;
        const amyx_dsp_param_t &pp = h.slot((size_t)cm.slot).p->params[pi];
        cm.lo = dst.size() > 2 ? (float)atof(dst[1].c_str()) : pp.min;
        cm.hi = dst.size() > 2 ? (float)atof(dst[2].c_str()) : pp.max;
        cm.log = (pp.flags & AMYX_DSP_PARAM_LOG) != 0;
        h.cc_maps.push_back(cm);
    }
}

static void build_schedule(Schedule &sc, SlotHost &h, const Opts &o)
{
    for (auto &s : o.sets)
        sc.add_set(s.first, s.second);
    for (auto &f : o.scripts)
        sc.add_script_file(f);
    for (auto &f : o.midi_files)
        sc.add_midi_file(f);
    if (!o.tempo.empty())
        sc.add_script_line("0 tempo " + o.tempo);
    sc.resolve(h);
}

// default routing by category: an fx plugin (modfx/delfx/revfx) in the chain takes a
// stereo input on USB OUT 3/4 (the board's FX send); everything else on USB OUT 1/2
static std::vector<int> default_in_map(SlotHost &h, size_t chans)
{
    bool fx = false;
    for (size_t i = 0; i < h.size(); i++) {
        uint32_t c = h.slot(i).p->category;
        fx |= c == AMYX_DSP_CAT_MODFX || c == AMYX_DSP_CAT_DELFX || c == AMYX_DSP_CAT_REVFX;
    }
    if (chans == 1) return {fx ? AMYX_DSP_IN_USB_3 : AMYX_DSP_IN_USB_1};
    if (chans == 2) return fx ? std::vector<int>{AMYX_DSP_IN_USB_3, AMYX_DSP_IN_USB_4} : std::vector<int>{AMYX_DSP_IN_USB_1, AMYX_DSP_IN_USB_2};
    if (chans == 4) return {AMYX_DSP_IN_USB_1, AMYX_DSP_IN_USB_2, AMYX_DSP_IN_USB_3, AMYX_DSP_IN_USB_4};
    return {AMYX_DSP_IN_ADC_L, AMYX_DSP_IN_ADC_R, AMYX_DSP_IN_USB_1, AMYX_DSP_IN_USB_2, AMYX_DSP_IN_USB_3, AMYX_DSP_IN_USB_4};
}

static void print_checks(SlotHost &h)
{
    for (size_t i = 0; i < h.size(); i++) {
        Slot &s = h.slot(i);
        printf("  slot %zu %-12s peak %.3f, subnormal outputs %llu, non-finite %llu, |x|>16 %llu%s\n", i,
               s.label.c_str(), s.peak, (unsigned long long)s.subnormals, (unsigned long long)s.nonfinite,
               (unsigned long long)s.overs, s.nonfinite || s.subnormals ? "  <-- CHECK" : "");
    }
}

static float q16(float x)
{
    float s = x * 32768.0f;
    s = s > 32767.0f ? 32767.0f : s < -32768.0f ? -32768.0f : s;
    return (float)lrintf(s) / 32768.0f;
}

// ------------------------------------------------------------------------------- list

static int cmd_list(const Opts &o)
{
    for (auto &spec : o.plugins)
        find_plugin(spec);   // loads .so given with -p
    std::vector<const amyx_dsp_plugin_t *> all = registry();
    for (auto &spec : o.plugins) {
        const amyx_dsp_plugin_t *p = find_plugin(spec);
        if (std::find(all.begin(), all.end(), p) == all.end())
            all.push_back(p);
    }
    for (auto *p : all) {
        amyx_dsp_mem_req_t r = p->mem_req((float)g_sr, 32);
        printf("%-14s v%u.%u.%u  %-8s %-6s mem %zu + fast %zu B  %s\n", p->name, p->version >> 16,
               (p->version >> 8) & 255, p->version & 255, category_name(p->category), p->license, r.mem, r.fast_mem,
               p->description);
        for (uint32_t i = 0; i < p->num_params; i++) {
            const amyx_dsp_param_t &q = p->params[i];
            printf("    %2u %-12s %10g .. %-10g def %-8g %-3s%s%s%s%s  %s\n", i, q.name, (double)q.min, (double)q.max,
                   (double)q.def, q.unit, q.flags & AMYX_DSP_PARAM_LOG ? " log" : "",
                   q.flags & AMYX_DSP_PARAM_STEPPED ? " stepped" : "", q.flags & AMYX_DSP_PARAM_OUTPUT ? " OUTPUT" : "",
                   q.flags & AMYX_DSP_PARAM_CV ? " cv-only" : "",
                   q.group ? q.group : "");
        }
        std::string ev;
        if (p->note_on) ev += " note_on";
        if (p->note_off) ev += " note_off";
        if (p->pitch_bend) ev += " bend";
        if (p->tempo) ev += " tempo";
        if (p->midi) ev += " midi";
        if (!ev.empty())
            printf("    events:%s\n", ev.c_str());
        for (uint32_t k = 0; k < p->num_presets; k++)
            printf("    preset %u: %s\n", k, p->preset_name(k));
    }
    return 0;
}

// ------------------------------------------------------------------------------- offline

static int cmd_offline(const Opts &o)
{
    if (o.in.empty() || o.out.empty() || o.plugins.empty()) {
        usage();
        return 1;
    }
    Wav in = wav_read(o.in);
    if (in.rate != g_sr)
        fprintf(stderr, "warning: %s is %u Hz; processing at %u Hz without resampling\n", o.in.c_str(), in.rate, g_sr);
    SlotHost h((float)g_sr, o.n);
    add_plugins(h, o);
    Schedule sc;
    build_schedule(sc, h, o);
    std::vector<int> imap;
    if (!o.in_map.empty())
        for (auto &b : split(o.in_map, ','))
            imap.push_back(bus_in_from(b));
    else
        imap = default_in_map(h, in.ch.size());
    std::vector<int> omap;
    for (auto &b : split(o.out_map.empty() ? "dac_l,dac_r" : o.out_map, ','))
        omap.push_back(bus_out_from(b));
    size_t frames = in.frames() + (size_t)(o.tail * (double)g_sr);
    double ev_end = sc.end_time();
    if ((double)frames / (double)g_sr < ev_end)
        frames = (size_t)(ev_end * (double)g_sr) + 1;
    std::vector<std::vector<float>> ib(AMYX_DSP_NUM_IN, std::vector<float>(frames, 0.0f));
    for (size_t c = 0; c < in.ch.size() && c < imap.size(); c++)
        if (imap[c] >= 0)
            for (size_t i = 0; i < in.frames(); i++)
                ib[(size_t)imap[c]][i] += o.s16 ? q16(in.ch[c][i]) : in.ch[c][i];
    std::vector<std::vector<float>> ob(AMYX_DSP_NUM_OUT, std::vector<float>(frames, 0.0f));
    const float *ip[AMYX_DSP_NUM_IN];
    float *op[AMYX_DSP_NUM_OUT];
    double t0 = now_ns();
    for (size_t pos = 0; pos < frames; pos += o.n) {
        uint32_t n = (uint32_t)std::min<size_t>(o.n, frames - pos);
        sc.run_until(h, h.frame());
        for (int i = 0; i < AMYX_DSP_NUM_IN; i++)
            ip[i] = ib[(size_t)i].data() + pos;
        for (int k = 0; k < AMYX_DSP_NUM_OUT; k++)
            op[k] = ob[(size_t)k].data() + pos;
        h.process_block(ip, op, n);
    }
    double dt = (now_ns() - t0) / 1e9;
    Wav out;
    out.rate = g_sr;
    for (int b : omap) {
        out.ch.push_back(b >= 0 ? ob[(size_t)b] : std::vector<float>(frames, 0.0f));
        if (o.s16)
            for (auto &x : out.ch.back())
                x = q16(x);
    }
    wav_write(o.out, out, o.f32);
    printf("%s: %zu frames (%.2f s) in %.3f s (%.0fx real time), %zu slots, n=%u, %zu events -> %s\n", o.in.c_str(),
           frames, (double)frames / (double)g_sr, dt, (double)frames / (double)g_sr / dt, h.size(), o.n, sc.size(),
           o.out.c_str());
    print_checks(h);
    for (size_t i = 0; i < h.size(); i++)
        if (h.slot(i).nonfinite)
            return 3;
    return 0;
}

// ------------------------------------------------------------------------------- realtime

// SPSC float ring (capture thread -> output/DSP thread)
struct Ring {
    std::vector<float> d;
    std::atomic<uint64_t> w{0}, r{0};
    unsigned ch;
    Ring(size_t frames, unsigned c) : d(frames * c), ch(c) {}
    size_t cap() const { return d.size() / ch; }
    void push(const int16_t *x, unsigned frames)
    {
        uint64_t wi = w.load(std::memory_order_relaxed), ri = r.load(std::memory_order_acquire);
        for (unsigned i = 0; i < frames; i++) {
            if (wi - ri >= cap())
                break;   // overflow: drop
            for (unsigned c = 0; c < ch; c++)
                d[(wi % cap()) * ch + c] = (float)x[i * ch + c] / 32768.0f;
            wi++;
        }
        w.store(wi, std::memory_order_release);
    }
    unsigned pop(float *const *dst, unsigned frames)   // dst[c] non-interleaved
    {
        uint64_t ri = r.load(std::memory_order_relaxed), wi = w.load(std::memory_order_acquire);
        unsigned got = 0;
        for (; got < frames && ri < wi; got++, ri++)
            for (unsigned c = 0; c < ch; c++)
                dst[c][got] = d[(ri % cap()) * ch + c];
        r.store(ri, std::memory_order_release);
        return got;
    }
};

static int cmd_realtime(const Opts &o)
{
    if (o.plugins.empty()) {
        usage();
        return 1;
    }
    SlotHost h((float)g_sr, o.n);
    add_plugins(h, o);
    h.start_background();   // API v4: background() on its own thread, concurrent with the audio callback
    Schedule sc;
    build_schedule(sc, h, o);
    sc.run_until(h, 0);   // t=0 settings before audio starts
    Wav play;
    std::vector<int> pmap;
    if (!o.in.empty()) {
        play = wav_read(o.in);
        pmap = o.in_map.empty() ? default_in_map(h, play.ch.size()) : std::vector<int>();
        for (auto &b : split(o.in_map, ','))
            pmap.push_back(bus_in_from(b));
    }
    std::vector<int> omap;
    for (auto &b : split(o.out_map.empty() ? "dac_l,dac_r" : o.out_map, ','))
        omap.push_back(bus_out_from(b));
    unsigned out_ch = o.out_channels ? o.out_channels : (unsigned)std::max<size_t>(2, omap.size());

    Ring cap(16384, 2);
    std::vector<std::vector<float>> ib(AMYX_DSP_NUM_IN, std::vector<float>(o.n)), ob(AMYX_DSP_NUM_OUT, std::vector<float>(o.n));
    size_t play_pos = 0;
    std::atomic<uint64_t> underflows{0};
    double max_ns = 0, sum_ns = 0;
    uint64_t blocks = 0;
    std::mutex stat_mtx;
    // the DSP thread = the output callback (single-thread contract)
    auto render = [&](int16_t *out, unsigned frames, unsigned ch) {
        for (unsigned pos = 0; pos < frames; pos += o.n) {
            unsigned n = std::min<unsigned>(o.n, frames - pos);
            float *cdst[2] = {ib[AMYX_DSP_IN_ADC_L].data(), ib[AMYX_DSP_IN_ADC_R].data()};
            unsigned got = cap.pop(cdst, n);
            if (got < n) {
                underflows++;
                for (unsigned i = got; i < n; i++)
                    cdst[0][i] = cdst[1][i] = 0.0f;
            }
            for (int b = AMYX_DSP_IN_USB_1; b <= AMYX_DSP_IN_USB_4; b++)
                std::fill(ib[(size_t)b].begin(), ib[(size_t)b].begin() + n, 0.0f);
            for (size_t c = 0; c < play.ch.size() && c < pmap.size(); c++)
                if (pmap[c] >= 0)
                    for (unsigned i = 0; i < n; i++)
                        ib[(size_t)pmap[c]][i] += play_pos + i < play.frames() ? play.ch[c][play_pos + i] : 0.0f;
            play_pos += n;
            const float *ip[AMYX_DSP_NUM_IN];
            float *op[AMYX_DSP_NUM_OUT];
            for (int i = 0; i < AMYX_DSP_NUM_IN; i++)
                ip[i] = ib[(size_t)i].data();
            for (int k = 0; k < AMYX_DSP_NUM_OUT; k++)
                op[k] = ob[(size_t)k].data();
            sc.run_until(h, h.frame());
            double t0 = now_ns();
            h.process_block(ip, op, n);
            double dt = now_ns() - t0;
            {
                std::lock_guard<std::mutex> l(stat_mtx);
                sum_ns += dt;
                max_ns = std::max(max_ns, dt);
                blocks++;
            }
            for (unsigned i = 0; i < n; i++)
                for (unsigned c = 0; c < ch; c++) {
                    float v = c < omap.size() && omap[c] >= 0 ? ob[(size_t)omap[c]][i] : 0.0f;
                    float s = v * 32768.0f;
                    out[(pos + i) * ch + c] = (int16_t)lrintf(s > 32767.0f ? 32767.0f : s < -32768.0f ? -32768.0f : s);
                }
        }
    };
    auto capture = [&](const int16_t *in, unsigned frames, unsigned ch) {
        if (ch == 2)
            cap.push(in, frames);
    };

    // MIDI in -> the host queue (one producer: the MIDI thread)
    std::unique_ptr<amyx::MidiPort> amidi;
    std::unique_ptr<RtMidiIn> rmidi;
    std::unique_ptr<amyx::Audio> aaudio;
    std::unique_ptr<RtAudio> rout, rin;
    std::optional<amyx::Board> board;
    if (o.device == "amyboard" || !o.midi_in.empty()) {
        if (o.device == "amyboard" || o.midi_in == "amyboard" || o.midi_in.rfind("amyboard:", 0) == 0)
            board = amyx::find_board("");
    }
    if (!o.midi_in.empty()) {
        if (o.midi_in == "amyboard" || o.midi_in.rfind("amyboard:", 0) == 0) {
            if (!board)
                throw std::runtime_error("--midi-in amyboard: no board");
            std::string role = o.midi_in.size() > 9 ? o.midi_in.substr(9) : "synth";
            auto r = amyx::role_from_name(role);
            if (!r)
                throw std::runtime_error("--midi-in amyboard:synth|din|cv");
            amidi = std::make_unique<amyx::MidiPort>();
            amidi->open(*board, *r, amyx::MidiApi::Auto, true, false);
            amidi->add_listener([&h](const uint8_t *m, size_t n) { h.post_midi(m, n); });
            printf("MIDI in: %s\n", amidi->description().c_str());
        } else {
            rmidi = std::make_unique<RtMidiIn>(RtMidi::LINUX_ALSA, "amyx-dsp");
            int idx = -1;
            for (unsigned i = 0; i < rmidi->getPortCount(); i++)
                if (rmidi->getPortName(i).find(o.midi_in) != std::string::npos)
                    idx = (int)i;
            if (idx < 0)
                throw std::runtime_error("no MIDI input port matching '" + o.midi_in + "'");
            rmidi->ignoreTypes(false, false, false);
            rmidi->setCallback([](double, std::vector<unsigned char> *m, void *u) {
                static_cast<SlotHost *>(u)->post_midi(m->data(), m->size());
            }, &h);
            rmidi->openPort((unsigned)idx, "amyx-dsp in");
            printf("MIDI in: %s\n", rmidi->getPortName((unsigned)idx).c_str());
        }
    }
    if (o.device == "amyboard") {
        if (!board)
            throw std::runtime_error("no AMYboard (use --device <RtAudio name> for another card)");
        amyx::AudioOptions ao;
        ao.frames = o.frames;
        ao.periods = o.periods;
        ao.out_channels = out_ch == 4 ? 4 : 2;
        ao.rt_priority = o.rt;
        aaudio = std::make_unique<amyx::Audio>();
        aaudio->open(*board, ao, render, capture);
        aaudio->start();
        amyx::AudioInfo ai = aaudio->info();
        printf("audio: %s via libamyx, %u out ch, %u x %u frames, RT %s/%s; DSP n=%u in the output thread\n",
               ai.device.c_str(), ai.out_channels, ai.frames, ai.periods, ai.rt_output ? "yes" : "no",
               ai.rt_input ? "yes" : "no", o.n);
    } else {
        // any ALSA device: RtAudio split streams (output-only + input-only), never linked duplex
        auto mk = [] { return std::make_unique<RtAudio>(RtAudio::LINUX_ALSA, [](RtAudioErrorType, const std::string &) {}); };
        rout = mk();
        rin = mk();
        unsigned id = 0;
        bool found = false;
        std::string name;
        for (unsigned d : rout->getDeviceIds()) {
            name = rout->getDeviceInfo(d).name;
            if (name.find(o.device) != std::string::npos) {
                id = d;
                found = true;
                break;
            }
        }
        if (!found)
            throw std::runtime_error("no RtAudio ALSA device matching '" + o.device + "' (busy devices are not listed)");
        unsigned id_in = 0;
        for (unsigned d : rin->getDeviceIds())
            if (rin->getDeviceInfo(d).name == name)
                id_in = d;
        RtAudio::StreamOptions so;
        so.numberOfBuffers = o.periods;
        if (o.rt > 0) {
            so.flags |= RTAUDIO_SCHEDULE_REALTIME;
            so.priority = o.rt;
        }
        struct Ctx { decltype(render) *r; decltype(capture) *c; unsigned och; } ctx{&render, &capture, out_ch};
        RtAudio::StreamParameters ip, op;
        ip.deviceId = id_in;
        ip.nChannels = 2;
        op.deviceId = id;
        op.nChannels = out_ch;
        unsigned f = o.frames;
        if (rin->getDeviceInfo(id_in).inputChannels >= 2 &&
            rin->openStream(nullptr, &ip, RTAUDIO_SINT16, g_sr, &f, [](void *, void *in, unsigned n, double, RtAudioStreamStatus, void *u) {
                Ctx *c = static_cast<Ctx *>(u);
                (*c->c)(static_cast<const int16_t *>(in), n, 2);
                return 0;
            }, &ctx, &so) != RTAUDIO_NO_ERROR)
            throw std::runtime_error("capture: " + rin->getErrorText());
        f = o.frames;
        if (rout->openStream(&op, nullptr, RTAUDIO_SINT16, g_sr, &f, [](void *out, void *, unsigned n, double, RtAudioStreamStatus, void *u) {
                Ctx *c = static_cast<Ctx *>(u);
                (*c->r)(static_cast<int16_t *>(out), n, c->och);
                return 0;
            }, &ctx, &so) != RTAUDIO_NO_ERROR)
            throw std::runtime_error("playback: " + rout->getErrorText());
        if (rout->getStreamSampleRate() != g_sr)
            throw std::runtime_error("device runs at " + std::to_string(rout->getStreamSampleRate()) + " Hz, need " + std::to_string(g_sr));
        if (rin->isStreamOpen())
            rin->startStream();
        rout->startStream();
        printf("audio: %s (RtAudio ALSA split streams), %u out ch, %u frames x %u; DSP n=%u\n", name.c_str(), out_ch,
               f, o.periods, o.n);
    }
    signal(SIGINT, on_sig);
    signal(SIGTERM, on_sig);
    double t0 = now_ns();
    double budget = (double)o.n / (double)g_sr * 1e9;
    while (!g_stop && (o.seconds <= 0 || (now_ns() - t0) / 1e9 < o.seconds)) {
        std::this_thread::sleep_for(std::chrono::seconds(1));
        std::lock_guard<std::mutex> l(stat_mtx);
        printf("t=%4.0fs dsp mean %6.0f ns/block (%4.1f%% of %.0f us) max %6.0f ns | capture underflow %llu",
               (now_ns() - t0) / 1e9, blocks ? sum_ns / (double)blocks : 0, blocks ? 100.0 * sum_ns / (double)blocks / budget : 0,
               budget / 1e3, max_ns, (unsigned long long)underflows.load());
        if (aaudio) {
            amyx::XrunStats x = aaudio->xruns();
            printf(" | xruns %llu/%llu", (unsigned long long)x.playback, (unsigned long long)x.capture);
        }
        for (size_t i = 0; i < h.size(); i++) {
            uint32_t late = 0, sw = h.swaps(i, &late);
            if (h.slot(i).p->swap_stats)
                printf(" | %s swaps %u late %u", h.slot(i).label.c_str(), sw, late);
        }
        printf("\n");
        fflush(stdout);
        sum_ns = 0;
        blocks = 0;
        max_ns = 0;
    }
    if (aaudio)
        aaudio->close();
    if (rout && rout->isStreamOpen()) {
        rout->stopStream();
        rout->closeStream();
    }
    if (rin && rin->isStreamOpen()) {
        rin->stopStream();
        rin->closeStream();
    }
    print_checks(h);
    return 0;
}

// ------------------------------------------------------------------------------- bench

struct BenchResult {
    double mean, p99, max;
};

static BenchResult time_blocks(std::function<void()> fn, size_t blocks)
{
    std::vector<double> t(blocks);
    for (size_t i = 0; i < blocks / 10; i++)
        fn();   // warm-up
    for (size_t i = 0; i < blocks; i++) {
        double a = now_ns();
        fn();
        t[i] = now_ns() - a;
    }
    double sum = 0;
    for (double x : t)
        sum += x;
    std::vector<double> s = t;
    std::sort(s.begin(), s.end());
    return {sum / (double)blocks, s[(size_t)((double)blocks * 0.99)], s.back()};
}

static int cmd_bench(const Opts &o)
{
    const double budget = (double)o.n / (double)g_sr * 1e9;
    const size_t blocks = (size_t)((o.seconds > 0 ? o.seconds : 5.0) * (double)g_sr / o.n);
    printf("host bench: n=%u, budget %.1f us/block (%.3f ms), %zu blocks per test\n", o.n, budget / 1e3, budget / 1e6, blocks);
    // reference kernels
    std::vector<float> kb(AMYX_KERNEL_MAX_N, 0.0f);
    std::map<std::string, double> kns;
    printf("reference kernels (ns/block):\n");
    std::mt19937 rng(1);
    std::uniform_real_distribution<float> uni(-0.25f, 0.25f);
    for (uint32_t k = 0; k < amyx_num_kernels; k++) {
        void *st = aligned_zalloc(AMYX_KERNEL_STATE_BYTES);
        const amyx_kernel_t &K = amyx_kernels[k];
        BenchResult r = time_blocks([&] {
            for (uint32_t i = 0; i < o.n; i++)
                kb[i] = uni(rng);
            K.run(kb.data(), o.n, st);
        }, blocks);
        // subtract the input fill cost
        BenchResult fill = time_blocks([&] {
            for (uint32_t i = 0; i < o.n; i++)
                kb[i] = uni(rng);
        }, blocks / 4);
        kns[K.name] = std::max(1.0, r.mean - fill.mean);
        printf("  %-14s %8.0f   %s\n", K.name, kns[K.name], K.what);
        aligned_free(st);
    }
    // ESP calibration: "<kernel> <cycles per block>" lines, measured at the same n on the ESP (240 MHz)
    std::vector<double> ratios;
    if (!o.calib.empty()) {
        printf("ESP calibration (%s, 240 MHz; ratio = ESP ns / host ns per kernel):\n", o.calib.c_str());
        ratios = esp_ratios_from_file(o.calib, true);
        if (ratios.empty())
            throw std::runtime_error(o.calib + ": no known kernel lines");
    }
    // plugins
    std::vector<std::string> names = o.plugins;
    if (names.empty())
        for (auto *p : registry())
            names.push_back(p->name);
    std::vector<std::vector<float>> ib(AMYX_DSP_NUM_IN, std::vector<float>(o.n)), ob(AMYX_DSP_NUM_OUT, std::vector<float>(o.n));
    const float *ip[AMYX_DSP_NUM_IN];
    float *op[AMYX_DSP_NUM_OUT];
    for (int i = 0; i < AMYX_DSP_NUM_IN; i++)
        ip[i] = ib[(size_t)i].data();
    for (int k = 0; k < AMYX_DSP_NUM_OUT; k++)
        op[k] = ob[(size_t)k].data();
    printf("plugins (noise in, default params unless --set):\n");
    for (auto &nm : names) {
        Opts one = o;
        one.plugins = {nm};
        one.maps.clear();
        SlotHost h((float)g_sr, o.n);
        h.check_outputs = false;
        add_plugins(h, one);
        for (auto &s : o.sets) {
            std::string sl, pa;
            size_t eq = s.second.find('=');
            split_slot_param(s.second.substr(0, eq), &sl, &pa);
            int si = h.find_slot(sl), pi = h.find_param(si, pa);
            if (si >= 0 && pi >= 0)
                h.set_param_now(si, (uint32_t)pi, strtof(s.second.c_str() + eq + 1, nullptr));
        }
        // note-driven plugins get a note
        const uint8_t on[3] = {0x90, 60, 100};
        h.post_midi(on, 3);
        // --script / --at events (e.g. preset changes) and --warm seconds before timing
        Schedule sc;
        for (auto &f : o.scripts)
            sc.add_script_file(f);
        sc.resolve(h);
        for (size_t b = 0; b < (size_t)(o.warm * (double)g_sr / o.n); b++) {
            sc.run_until(h, h.frame());
            for (int i = 0; i < AMYX_DSP_NUM_IN; i++)
                for (uint32_t k = 0; k < o.n; k++)
                    ib[(size_t)i][k] = 0.1f * uni(rng);
            h.process_block(ip, op, o.n);
        }
        BenchResult r = time_blocks([&] {
            for (int i = 0; i < AMYX_DSP_NUM_IN; i++)
                for (uint32_t k = 0; k < o.n; k++)
                    ib[(size_t)i][k] = uni(rng);
            h.process_block(ip, op, o.n);
        }, blocks);
        BenchResult fill = time_blocks([&] {
            for (int i = 0; i < AMYX_DSP_NUM_IN; i++)
                for (uint32_t k = 0; k < o.n; k++)
                    ib[(size_t)i][k] = uni(rng);
        }, blocks / 4);
        double mean = std::max(0.0, r.mean - fill.mean);
        printf("  %-14s mean %7.0f ns  p99 %7.0f  max %8.0f  = %5.2f%% of the block on this host", h.slot(0).label.c_str(),
               mean, r.p99, r.max, 100.0 * mean / budget);
        if (!ratios.empty()) {
            double med = ratios[ratios.size() / 2];
            printf("\n  %-14s ESP ESTIMATE: %.0f%% of %.0f cycles/block at n=%u, %u Hz (range %.0f..%.0f%%, "
                   "ratio %.1fx; estimate only: caches/PSRAM/IRAM differ)",
                   "", 100.0 * mean * med / budget, 240e6 * o.n / g_sr, o.n, g_sr, 100.0 * mean * ratios.front() / budget,
                   100.0 * mean * ratios.back() / budget, med);
        }
        printf("\n");
        if (o.denormal) {
            // impulse, then silence: a feedback path drifting into subnormals slows down on x86
            SlotHost d((float)g_sr, o.n);
            add_plugins(d, one);
            d.post_midi(on, 3);
            std::vector<float> z(o.n, 0.0f), imp(o.n, 0.0f);
            imp[0] = 1.0f;
            const float *zi[AMYX_DSP_NUM_IN];
            for (int i = 0; i < AMYX_DSP_NUM_IN; i++)
                zi[i] = imp.data();
            d.process_block(zi, op, o.n);
            for (int i = 0; i < AMYX_DSP_NUM_IN; i++)
                zi[i] = z.data();
            const uint8_t off[3] = {0x80, 60, 0};
            d.post_midi(off, 3);
            size_t silent = (size_t)(60.0 * (double)g_sr / o.n);   // 60 s of silence
            double first = 0, last = 0;
            size_t chunk = silent / 10;
            for (size_t b = 0; b < silent; b++) {
                double a = now_ns();
                d.process_block(zi, op, o.n);
                double dt = now_ns() - a;
                if (b < chunk) first += dt;
                if (b >= silent - chunk) last += dt;
            }
            Slot &s = d.slot(0);
            printf("  %-14s denormal test: 60 s tail, ns/block first 6 s %.0f, last 6 s %.0f (x%.2f), subnormal outputs %llu%s\n",
                   "", first / (double)chunk, last / (double)chunk, last / std::max(1.0, first),
                   (unsigned long long)s.subnormals, s.subnormals || last > 1.5 * first ? "  <-- CHECK" : "");
        }
    }
    if (ratios.empty())
        printf("(no --calib: ESP cost not estimated. The firmware measures the same kernels (dsp/kernels/kernels.c)\n"
               " in cycles per block at n=32; put \"<kernel> <cycles>\" lines in a file and pass --calib.)\n");
    return 0;
}

// ------------------------------------------------------------------------------- compare

static void test_signal(std::vector<float> &x, double seconds)
{
    size_t n = (size_t)(seconds * (double)g_sr);
    x.assign(n, 0.0f);
    if (getenv("AMYX_CMP_SIG") && !strcmp(getenv("AMYX_CMP_SIG"), "dt")) {   // debug: D T's noise bursts
        uint32_t r = 12345u;
        for (size_t i = 0; i < n; i++) {
            r = r * 1664525u + 1013904223u;
            x[i] = i % 24000u < 960u ? (float)((int32_t)r >> 8) * (0.5f / 8388608.0f) : 0.0f;
        }
        return;
    }
    std::mt19937 rng(7);
    std::uniform_real_distribution<float> u(-1.0f, 1.0f);
    double ph = 0;
    for (size_t i = 0; i < n; i++) {
        double t = (double)i / (double)g_sr;
        double f = 40.0 * pow(400.0, t / seconds);   // 40 Hz .. 16 kHz log sweep
        ph += 2 * M_PI * f / (double)g_sr;
        float v = 0.25f * (float)sin(ph);
        if (fmod(t, 1.0) < 0.05)                      // noise bursts: transients for alignment
            v += 0.2f * u(rng);
        x[i] = v;
    }
}

// coarse-to-fine lag search: |x| envelopes decimated by 32, then +-64 frames at full rate
static long best_lag2(const std::vector<float> &a, const std::vector<float> &b)
{
    const size_t D = 32;
    std::vector<float> ea(a.size() / D), eb(b.size() / D);
    for (size_t i = 0; i < ea.size(); i++)
        for (size_t k = 0; k < D; k++)
            ea[i] += fabsf(a[i * D + k]);
    for (size_t i = 0; i < eb.size(); i++)
        for (size_t k = 0; k < D; k++)
            eb[i] += fabsf(b[i * D + k]);
    long maxl = (long)eb.size() - (long)std::min<size_t>(ea.size(), g_sr / D);
    double best = -1;
    long bl = 0;
    for (long l = 0; l < maxl; l++) {
        double sum = 0;
        for (size_t i = 0; i < ea.size() && i + (size_t)l < eb.size(); i++)
            sum += (double)ea[i] * eb[i + (size_t)l];
        if (sum > best) {
            best = sum;
            bl = l;
        }
    }
    long lo = std::max(0L, bl * (long)D - 64), hi = bl * (long)D + 64;
    best = -1e300;
    long fl = lo;
    size_t len = std::min<size_t>(a.size(), g_sr * 2);
    for (long l = lo; l <= hi; l++) {
        double sum = 0;
        for (size_t i = 0; i < len && i + (size_t)l < b.size(); i++)
            sum += (double)a[i] * b[i + (size_t)l];
        if (sum > best) {
            best = sum;
            fl = l;
        }
    }
    return fl;
}

// The board side of compare: load the same plugins into the board's DSP slots (same parameters),
// route the DAC busses to USB IN (D O cap=dac), play the test signal on USB OUT 1/2 (or 3/4 for
// fx plugins: 4-ch alt) with mix=usb_only ch34=off, capture USB IN 1/2. Board settings and slots
// are restored/unloaded afterwards.
// compare: the board's frame counters sampled while the signal streams (D S frames_load/frames_reset
// of slot 0, usb_out_frames): X = load -> reset, Y = reset -> the stream's first frame (USB OUT frame
// 0; the signal starts kCmpPre frames later)
static long g_board_x = -1, g_board_y = -1;
// the stream: kCmpPre frames of silence, then the signal; a one-sample marker (kCmpMarkerAmp) on USB OUT
// 1/2 at stream frame kCmpMarker, which the board's dry route (USB 1/2 -> DAC) puts into the capture:
// its capture index gives the stream -> capture offset exactly (g_marker_lag = the host signal's lag)
static size_t cmp_pre() { return g_sr * 3 / 10; }
static size_t cmp_marker() { return g_sr / 10; }
const float kCmpMarkerAmp = 0.5f;
static long g_marker_lag = -1;
// the marker's response onset in the capture when the chain filters it (-1: plain or not found);
// first sample above kCmpOnsetThr (3 S16 LSB) on either channel
static long g_marker_onset = -1;
const float kCmpOnsetThr = 3.0f / 32768.0f;
const int kCmpPresetSettleMs = 800;   // after a preset: parameter transitions done before the reset

static bool run_device(const Opts &o, const std::vector<float> &sig, std::vector<float> &dl, std::vector<float> &dr)
{
    auto board = amyx::find_board("");
    if (!board) {
        fprintf(stderr, "compare: no AMYboard\n");
        return false;
    }
    amyx::MidiPort synth;
    synth.open(*board, amyx::Role::Synth);
    amyx::Control ctl(synth);
    ctl.timeout = std::chrono::milliseconds(3000);
    // the host-side chain tells us the input busses and the slot labels
    SlotHost probe((float)g_sr, o.n);
    add_plugins(probe, o);
    std::vector<int> im = default_in_map(probe, 2);
    bool use34 = im[0] == AMYX_DSP_IN_USB_3;
    amyx::AudioSettings saved = ctl.audio();
    std::vector<int> loaded;
    bool ok = true, preset_settle = false;
    try {
        ctl.audio_set("mix=usb_only;ch34=off");
        ctl.dsp_options("cap=dac");
        for (size_t i = 0; i < probe.size(); i++) {
            const Slot &sl = probe.slot(i);
            std::string init;
            for (auto &st : o.sets) {
                std::string sn, pa;
                size_t eq = st.second.find('=');
                split_slot_param(st.second.substr(0, eq), &sn, &pa);
                if (probe.find_slot(sn) == (int)i)
                    init += (init.empty() ? "" : " ") + pa + "=" + st.second.substr(eq + 1);
            }
            if (getenv("AMYX_CMP_LOAD_OPTS"))   // debug: extra D A options for the board (e.g. measure=1)
                init += std::string(init.empty() ? "" : " ") + getenv("AMYX_CMP_LOAD_OPTS");
            std::string r = ctl.dsp_load((int)i, sl.p->name, o.core, false, false, init);
            loaded.push_back((int)i);
            // a preset from -p name:preset (as add_plugins() applied it on the host)
            std::string spec = o.plugins[i];
            size_t at = spec.find('@');
            if (at != std::string::npos)
                spec = spec.substr(0, at);
            size_t col = spec.find(':');
            if (col != std::string::npos) {
                std::string pr = spec.substr(col + 1);
                int idx = -1;
                for (uint32_t k = 0; k < sl.p->num_presets; k++)
                    if (pr == sl.p->preset_name(k))
                        idx = (int)k;
                ctl.dsp_preset((int)i, idx >= 0 ? idx : atoi(pr.c_str()));
                // the host applies the preset right after init, then the --set values; the board's
                // D K is an event some blocks after the load (the init options came first): re-send
                // the --set values after it (host order), and let parameter smoothing settle before
                // the reset (preset_settle below), so the state at the reset doesn't depend on when
                // the preset landed
                for (auto &st : o.sets) {
                    std::string sn, pa;
                    size_t eq = st.second.find('=');
                    split_slot_param(st.second.substr(0, eq), &sn, &pa);
                    if (probe.find_slot(sn) == (int)i)
                        ctl.dsp_set((int)i, pa, strtod(st.second.c_str() + eq + 1, nullptr));
                }
                preset_settle = true;
            }
            printf("board slot %zu: %s\n", i, r.c_str());
        }
        long board_block = 32;   // the board's DSP block (D L block=): the marker scan lag, see below
        try {
            amyx::KeyValues L = ctl.dsp_summary();
            if (L.count("block") && atol(L["block"].c_str()) > 0)
                board_block = atol(L["block"].c_str());
            if (L.count("mk_fixed") && L["mk_fixed"] == "1")   // firmware scans the current block: no lag
                board_block = 0;
        } catch (...) {}
        // play: 0.3 s silence (with the marker), the signal, 1 s tail; capture everything
        const size_t pre = cmp_pre(), total = pre + sig.size() + g_sr, mk = cmp_marker();
        std::vector<float> capl, capr;
        capl.reserve(total + 88200);
        capr.reserve(total + 88200);
        std::mutex m;
        size_t pos = 0;
        std::atomic<bool> done{false};
        amyx::AudioOptions ao;
        ao.rate = g_sr;
        ao.out_channels = use34 ? 4 : 2;
        amyx::Audio au;
        au.open(*board, ao,
                [&](int16_t *out, unsigned n, unsigned ch) {
                    for (unsigned i = 0; i < n; i++, pos++) {
                        float v = pos >= pre && pos - pre < sig.size() ? sig[pos - pre] : 0.0f;
                        int16_t s16 = (int16_t)lrintf(std::max(-1.0f, std::min(32767.0f / 32768.0f, v)) * 32768.0f);   // as q16() on the host
                        int16_t m16 = pos == mk ? (int16_t)lrintf(kCmpMarkerAmp * 32768.0f) : 0;
                        for (unsigned c = 0; c < ch; c++)
                            out[i * ch + c] = (int16_t)(((use34 ? (c >= 2) : (c < 2)) ? s16 : 0) + (c < 2 ? m16 : 0));
                    }
                    if (pos > total)
                        done = true;
                },
                [&](const int16_t *in, unsigned n, unsigned) {
                    std::lock_guard<std::mutex> l(m);
                    for (unsigned i = 0; i < n; i++) {
                        capl.push_back((float)in[2 * i] / 32768.0f);
                        capr.push_back((float)in[2 * i + 1] / 32768.0f);
                    }
                });
        if (preset_settle)   // smoothing (e.g. biquad_eq: 20 ms one-pole, snaps after ~0.25 s)
            std::this_thread::sleep_for(std::chrono::milliseconds(kCmpPresetSettleMs));
        for (int sl : loaded)
            ctl.dsp_reset(sl);   // defined state (tails, LFOs) right before the signal, as the host's init
        ctl.dsp_reset_stats();
        au.start();
        bool sampled = false;
        auto t_start = std::chrono::steady_clock::now();
        while (!done) {
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
            if (!sampled && !loaded.empty() && std::chrono::steady_clock::now() - t_start > std::chrono::milliseconds(500)) {
                try {   // frame counters from one audio block (D S); constant differences while streaming
                    amyx::DspStatus fs = ctl.dsp_status();
                    auto g = [](const amyx::KeyValues &kv, const char *k) {
                        auto it = kv.find(k);
                        return it == kv.end() ? -1LL : atoll(it->second.c_str());
                    };
                    long long uo = g(fs.raw, "usb_out_frames");
                    for (auto &s : fs.slots)
                        if (s.loaded && s.index == loaded.front()) {
                            long long fl = g(s.raw, "frames_load"), fr = g(s.raw, "frames_reset");
                            long long y0 = g(s.raw, "stream0_y");   // exact (firmware stream position)
                            if (uo > 0 && fl >= fr && (y0 >= 0 || fr >= uo)) {
                                if (getenv("AMYX_CMP_VERBOSE")) {
                                    printf("D S slot %d:", s.index);
                                    for (const char *k : {"frames_load", "frames_reset", "reset_at", "stream0_y", "marker_y"})
                                        printf(" %s=%lld", k, g(s.raw, k));
                                    for (const char *k : {"usb_out_frames", "s0_idx", "usb_out_marker", "worker_skips"})
                                        printf(" %s=%lld", k, g(fs.raw, k));
                                    printf(" start=%s", fs.raw.count("usb_out_start") ? fs.raw.at("usb_out_start").c_str() : "");
                                    printf(" pads=%s skips=%s\n", fs.raw.count("usb_out_pads") ? fs.raw.at("usb_out_pads").c_str() : "",
                                           fs.raw.count("usb_out_skips") ? fs.raw.at("usb_out_skips").c_str() : "");
                                }
                                long long ra = g(s.raw, "reset_at");   // exact X (no worker race)
                                g_board_x = (long)(ra >= 0 ? ra : fl - fr);
                                g_board_y = (long)(y0 >= 0 ? y0 : fr - uo);   // fallback: anchored on USB ring frame 0
                                // Y from the marker (preferred; independent of any frames the host's USB stream
                                // carries before pos 0): marker_y = the slot's frames_reset when the marker
                                // sample (pos mk) was its input, so Y = marker_y - mk - the scan lag.
                                // Scan lag: the firmware scans for the marker in its bus input before this
                                // block's USB data is copied into it (dsp_host_rt.c, amyx_dsp_host_block: the
                                // scan precedes the bin[] fill), i.e. in the previous block's input, and so
                                // records it one board block late (D L block=). 0 once the firmware scans the
                                // current block; AMYX_CMP_MARKERY_OFF overrides it, AMYX_CMP_NOMARKERY skips it
                                long long my = g(s.raw, "marker_y");
                                long lagf = board_block;
                                if (const char *e = getenv("AMYX_CMP_MARKERY_OFF"))
                                    lagf = atol(e);
                                if (my >= 0 && !getenv("AMYX_CMP_NOMARKERY"))
                                    g_board_y = (long)(my - (long long)cmp_marker() - lagf);
                            }
                        }
                } catch (...) {}
                sampled = true;
            }
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(300));
        au.close();
        if (g_board_x >= 0)
            printf("board frames (D S): X=%ld load->reset, Y=%ld reset->signal\n", g_board_x, g_board_y);
        amyx::DspStatus st = ctl.dsp_status();
        printf("board: worker misses %lu, overrun blocks %lu (this run)\n", st.worker_misses, st.overrun_blocks);
        for (auto &s : st.slots)
            if (s.loaded)
                printf("board slot %d %s: mean %.1f%% max %.1f%% of the block, overruns %lu, swaps %s (late %s)\n", s.index,
                       s.plugin.c_str(), s.mean, s.max, s.overruns, s.raw.count("swaps") ? s.raw.at("swaps").c_str() : "?",
                       s.raw.count("late") ? s.raw.at("late").c_str() : "?");
        std::lock_guard<std::mutex> l(m);
        dl = capl;
        dr = capr;
        // the marker: the first capture sample near kCmpMarkerAmp (the plugin is silent before the
        // signal; the dry route passes the marker unchanged)
        // it must be the capture's first non-silent sample: a plugin on the dry route (an insert EQ)
        // filters it, and a search for ~kCmpMarkerAmp anywhere would then hit the signal. Otherwise
        // its onset is kept (g_marker_onset) and placed against the host's own marker response
        g_marker_lag = -1;
        g_marker_onset = -1;
        for (size_t i = 0; i < dl.size() && i < pre + (size_t)g_sr; i++)
            if (std::max(fabsf(dl[i]), fabsf(dr[i])) > kCmpOnsetThr) {
                if (fabsf(dl[i] - kCmpMarkerAmp) < 0.01f && fabsf(dr[i] - kCmpMarkerAmp) < 0.01f) {
                    g_marker_lag = (long)pre + (long)i - (long)mk;
                    printf("marker at capture frame %zu: stream -> capture offset %ld, signal lag %ld\n", i,
                           (long)i - (long)mk, g_marker_lag);
                } else {
                    g_marker_onset = (long)i;
                    printf("marker filtered by the chain: response onset at capture frame %zu (placed against the host's)\n", i);
                }
                break;
            }
        printf("captured %zu frames from the board (cap=dac)\n", dl.size());
    } catch (const std::exception &e) {
        fprintf(stderr, "compare: %s\n", e.what());
        ok = false;
    }
    for (int s : loaded)
        try { ctl.dsp_unload(s); } catch (...) {}
    try { ctl.dsp_options("cap=src"); } catch (...) {}
    try { ctl.audio_set("mix=" + saved.mix + ";ch34=" + saved.ch34 + ";source=" + saved.source); } catch (...) {}
    return ok;
}

struct Diff {
    double maxd = 0, rms_db = -300, snr = 0;
    size_t n = 0;
};

// host (hl, hr) vs device (dl, dr) with device = host shifted by lag
static Diff diff_at(const std::vector<float> &hl, const std::vector<float> &hr, const std::vector<float> &dl,
                    const std::vector<float> &dr, long lag)
{
    Diff d;
    double sse = 0, ssig = 0;
    for (size_t i = 0; i < hl.size(); i++) {
        long j = (long)i + lag;
        if (j < 0 || (size_t)j >= dl.size())
            continue;
        for (int c = 0; c < 2; c++) {
            double a = c ? hr[i] : hl[i], b = c ? dr[(size_t)j] : dl[(size_t)j];
            double e = fabs(a - b);
            d.maxd = std::max(d.maxd, e);
            sse += e * e;
            ssig += a * a;
            d.n++;
        }
    }
    if (d.n) {
        d.rms_db = 10 * log10(sse / (double)d.n + 1e-30);
        d.snr = 10 * log10(ssig / (sse + 1e-30));
    }
    return d;
}

static long first_nonsilent(const std::vector<float> &x, float thr)
{
    for (size_t i = 0; i < x.size(); i++)
        if (fabsf(x[i]) > thr)
            return (long)i;
    return -1;
}

static int cmd_compare(const Opts &o)
{
    if (o.plugins.empty()) {
        usage();
        return 1;
    }
    double secs = o.seconds > 0 ? o.seconds : 4.0;
    std::vector<float> sig;
    test_signal(sig, secs);
    size_t frames = sig.size();
    // the host run: `preroll` silent frames after init (the board's frames between the slot
    // reset and the signal; output dropped), then the test signal on the plugin's default input
    // busses (USB OUT 1/2, or 3/4 for fx)
    // reset_at >= 0: reset() every slot at that frame (as the board's D Z before the signal), so
    // free-running state (oscillator phases, LFOs, swap timing) matches when X/Y are exact
    // keep: output frames kept before the signal (from preroll - keep)
    auto run_host = [&](uint32_t n, size_t preroll, std::vector<float> &l, std::vector<float> &r, long reset_at = -1,
                        long marker_at = -1, size_t keep = 0) {
        SlotHost h((float)g_sr, n);
        add_plugins(h, o);
        Schedule sc;
        build_schedule(sc, h, o);
        std::vector<int> im = default_in_map(h, 2);
        size_t tot = preroll + frames;
        std::vector<std::vector<float>> ib(AMYX_DSP_NUM_IN, std::vector<float>(tot, 0.0f)), ob(AMYX_DSP_NUM_OUT, std::vector<float>(tot, 0.0f));
        for (int bb : im)
            for (size_t i = 0; i < frames; i++)
                ib[(size_t)bb][preroll + i] = q16(sig[i]);
        if (marker_at >= 0 && (size_t)marker_at < tot)   // the stream's marker on USB OUT 1/2 (as the device run)
            for (int bb : {AMYX_DSP_IN_USB_1, AMYX_DSP_IN_USB_2})
                ib[(size_t)bb][(size_t)marker_at] = q16(ib[(size_t)bb][(size_t)marker_at] + kCmpMarkerAmp);
        const float *ip[AMYX_DSP_NUM_IN];
        float *op[AMYX_DSP_NUM_OUT];
        for (size_t pos = 0; pos < tot; pos += n) {
            if (reset_at >= 0 && pos == (size_t)reset_at)
                h.reset_all();
            sc.run_until(h, h.frame());
            for (int i = 0; i < AMYX_DSP_NUM_IN; i++)
                ip[i] = ib[(size_t)i].data() + pos;
            for (int k = 0; k < AMYX_DSP_NUM_OUT; k++)
                op[k] = ob[(size_t)k].data() + pos;
            h.process_block(ip, op, (uint32_t)std::min<size_t>(n, tot - pos));
        }
        l.assign(ob[AMYX_DSP_OUT_DAC_L].begin() + (long)(preroll - keep), ob[AMYX_DSP_OUT_DAC_L].end());
        r.assign(ob[AMYX_DSP_OUT_DAC_R].begin() + (long)(preroll - keep), ob[AMYX_DSP_OUT_DAC_R].end());
        for (auto &x : l) x = q16(x);
        for (auto &x : r) x = q16(x);
    };
    std::vector<float> hl, hr, dl, dr;
    run_host(o.n, 0, hl, hr);
    size_t known_preroll = 0;
    if (o.self_test) {
        // "device" = the same chain at another block size (8) after 5000 silent frames,
        // S16-quantized, delayed by 23456 frames
        known_preroll = 5000;
        run_host(8, known_preroll, dl, dr);
        std::vector<float> l2(frames + 23456, 0.0f), r2(frames + 23456, 0.0f);
        for (size_t i = 0; i < frames; i++) {
            l2[i + 23456] = dl[i];
            r2[i + 23456] = dr[i];
        }
        dl = l2;
        dr = r2;
        printf("self-test: device = host chain at n=8 after %zu silent frames, S16, delayed 23456 frames\n", known_preroll);
    } else {
        if (!run_device(o, sig, dl, dr))
            return 2;
    }
    const double tol = 4.0 / 32768.0;   // a few S16 LSB
    auto show = [&](const char *what, long lag, const Diff &d) {
        printf("  %-44s lag %6ld: max |diff| %.6f (%5.1f LSB), rms diff %6.1f dBFS, signal/diff %5.1f dB\n", what, lag,
               d.maxd, d.maxd * 32768.0, d.rms_db, d.snr);
    };
    // 1. raw: cross-correlation lag (on L+R: stereo plugins may be silent on one side), host from init
    auto mono = [](const std::vector<float> &a, const std::vector<float> &b) {
        std::vector<float> m(std::min(a.size(), b.size()));
        for (size_t i = 0; i < m.size(); i++)
            m[i] = a[i] + b[i];
        return m;
    };
    long lag = best_lag2(mono(hl, hr), mono(dl, dr));
    Diff raw = diff_at(hl, hr, dl, dr, lag);
    show("raw (xcorr alignment, host from init)", lag, raw);
    // 2. first non-silent sample alignment
    long fh = first_nonsilent(mono(hl, hr), 1e-3f), fd = first_nonsilent(mono(dl, dr), 1e-3f);
    if (fh >= 0 && fd >= 0) {
        Diff ns = diff_at(hl, hr, dl, dr, fd - fh);
        show("first non-silent sample alignment", fd - fh, ns);
    }
    // 3a. exact: the board's frame counts (load -> reset X, reset -> signal Y), when known
    //     (--board-frames, else sampled from D S during the run)
    long bfx = o.board_x >= 0 ? o.board_x : g_board_x, bfy = o.board_x >= 0 ? o.board_y : g_board_y;
    if (bfx >= 0) {
        // host: init + load params, X frames, reset, Y frames to the stream start, its kCmpPre frames
        // (marker included), then the signal; lag from the marker (exact), else cross-correlation
        std::vector<float> l, r;
        const long pre = (long)cmp_pre();
        run_host(o.n, (size_t)(bfx + bfy + pre), l, r, bfx, o.self_test ? -1 : bfx + bfy + (long)cmp_marker());
        if (g_marker_lag < 0 && g_marker_onset >= 0 && !o.self_test) {
            // the filtered marker: the host's response onset from the stream start (same chain, same
            // X/Y; output kept from the stream's frame 0) -> signal lag = pre + board onset - host onset
            std::vector<float> ml, mr;
            run_host(o.n, (size_t)(bfx + bfy + pre), ml, mr, bfx, bfx + bfy + (long)cmp_marker(), (size_t)pre);
            for (size_t i = 0; i < ml.size() && i < (size_t)pre; i++)
                if (std::max(fabsf(ml[i]), fabsf(mr[i])) > kCmpOnsetThr) {
                    g_marker_lag = pre + g_marker_onset - (long)i;
                    printf("  host marker response onset at stream frame %zu: signal lag %ld\n", i, g_marker_lag);
                    break;
                }
        }
        long bl = g_marker_lag >= 0 && !o.self_test ? g_marker_lag : best_lag2(mono(l, r), mono(dl, dr));
        if (getenv("AMYX_CMP_LAG"))   // debug: force the lag
            bl = atol(getenv("AMYX_CMP_LAG"));
        Diff bx = diff_at(l, r, dl, dr, bl);
        // --refine: search Y within +-64 frames (the 16-frame granularity first, then every frame).
        // Needed while Y came from the USB ring's frame 0 (stream0_y: off by the frames the host's
        // stream carried before pos 0); with the marker-anchored Y it should never change anything,
        // so a refinement that helps points at a counter bug
        long ydelta = 0;
        // (a diagnostic since the marker-anchored Y: --refine or AMYX_CMP_REFINE=1)
        if (bx.maxd > 0 && (o.refine || getenv("AMYX_CMP_REFINE"))) {   // until bit-exact, else the best
            std::vector<long> cand;
            for (long k = 1; k <= 4; k++) {
                cand.push_back(16 * k);
                cand.push_back(-16 * k);
            }
            for (long k = 1; k <= 64; k++)
                if (k % 16) {
                    cand.push_back(k);
                    cand.push_back(-k);
                }
            for (long dy : cand) {
                long y2 = bfy + dy;
                if (y2 < 0)
                    continue;
                std::vector<float> l2, r2;
                run_host(o.n, (size_t)(bfx + y2 + pre), l2, r2, bfx, bfx + y2 + (long)cmp_marker());
                Diff d2 = diff_at(l2, r2, dl, dr, bl);
                if (d2.maxd < bx.maxd) {
                    bx = d2;
                    ydelta = dy;
                    l.swap(l2);
                    r.swap(r2);
                }
                if (bx.maxd == 0)
                    break;
            }
            if (ydelta)
                printf("  Y refined by %+ld frames (diagnostic: the board frame counters are off)\n", ydelta);
        }
        show(("board frames X=" + std::to_string(bfx) + " Y=" + std::to_string(bfy + ydelta) +
              (g_marker_lag >= 0 ? (ydelta ? " (refined, marker lag)" : " (exact, marker lag)") : " (xcorr lag)")).c_str(), bl, bx);
        if (const char *dump = getenv("AMYX_COMPARE_DUMP")) {
            Wav hw, bw;
            hw.rate = bw.rate = g_sr;
            hw.ch = {l, r};
            bw.ch = {std::vector<float>(l.size(), 0.0f), std::vector<float>(l.size(), 0.0f)};
            for (size_t i = 0; i < l.size(); i++)
                if ((long)i + bl >= 0 && (size_t)((long)i + bl) < dl.size()) {
                    bw.ch[0][i] = dl[(size_t)((long)i + bl)];
                    bw.ch[1][i] = dr[(size_t)((long)i + bl)];
                }
            wav_write(std::string(dump) + "_host.wav", hw, true);
            wav_write(std::string(dump) + "_board.wav", bw, true);
            Wav cw;   // the whole capture (stream frame f at capture index f + marker offset)
            cw.rate = g_sr;
            cw.ch = {dl, dr};
            wav_write(std::string(dump) + "_capture.wav", cw, true);
        }
        bool match = bx.maxd <= tol;
        printf("-> %s (tolerance %.1f LSB)\n", match ? "MATCH" : "DIFFER", tol * 32768.0);
        if (o.metric) {   // the deviation metrics on the aligned signals (e.g. an FP-mode firmware vs host strict)
            Wav hw, bw;
            hw.rate = bw.rate = g_sr;
            hw.ch = {l, r};
            bw.ch = {std::vector<float>(l.size(), 0.0f), std::vector<float>(l.size(), 0.0f)};
            for (size_t i = 0; i < l.size(); i++)
                if ((long)i + bl >= 0 && (size_t)((long)i + bl) < dl.size()) {
                    bw.ch[0][i] = dl[(size_t)((long)i + bl)];
                    bw.ch[1][i] = dr[(size_t)((long)i + bl)];
                }
            printf("metric (board vs host strict; S16 capture: the null floor is ~ -101 dBFS RMS):\n");
            print_diff(diff_wavs(hw, bw));
        }
        return match ? 0 : 4;
    }
    // 3. host pre-roll search (state that advances without input: LFOs, counters), coarse then fine
    Diff best = raw;
    size_t best_pre = 0;
    long best_lag = lag;
    auto try_pre = [&](size_t pre) {
        std::vector<float> l, r;
        run_host(o.n, pre, l, r);
        long lg0 = best_lag2(mono(l, r), mono(dl, dr));
        for (long lg = lg0 - 4; lg <= lg0 + 4; lg++) {   // refine the lag by the residual itself
            Diff d = diff_at(l, r, dl, dr, lg);
            if (d.rms_db < best.rms_db) {
                best = d;
                best_pre = pre;
                best_lag = lg;
            }
        }
    };
    size_t max_pre = std::min<size_t>((size_t)lag + g_sr, 4 * g_sr);
    for (size_t pre = 1024; pre <= max_pre; pre += 1024)
        try_pre(pre);
    size_t c = best_pre;
    for (long dlt = -1024; dlt <= 1024; dlt += 32)
        if ((long)c + dlt >= 0)
            try_pre((size_t)((long)c + dlt));
    c = best_pre;
    for (long dlt = -32; dlt <= 32; dlt++)   // sample-exact (LFOs step every 32 samples)
        if ((long)c + dlt >= 0)
            try_pre((size_t)((long)c + dlt));
    show(("best host pre-roll " + std::to_string(best_pre) + " frames" +
          (o.self_test ? " (true " + std::to_string(known_preroll) + ")" : "")).c_str(),
         best_lag, best);
    if (const char *dump = getenv("AMYX_COMPARE_DUMP")) {   // <prefix>_host.wav / _board.wav, aligned
        std::vector<float> l, r;
        run_host(o.n, best_pre, l, r);
        Wav hw, bw;
        hw.rate = bw.rate = g_sr;
        hw.ch = {l, r};
        bw.ch = {std::vector<float>(l.size(), 0.0f), std::vector<float>(l.size(), 0.0f)};
        for (size_t i = 0; i < l.size(); i++) {
            long j = (long)i + best_lag;
            if (j >= 0 && (size_t)j < dl.size()) {
                bw.ch[0][i] = dl[(size_t)j];
                bw.ch[1][i] = dr[(size_t)j];
            }
        }
        wav_write(std::string(dump) + "_host.wav", hw, true);
        wav_write(std::string(dump) + "_board.wav", bw, true);
        printf("dumped %s_host.wav / _board.wav (aligned at the best pre-roll)\n", dump);
    }
    bool match = best.maxd <= tol;
    printf("-> %s (tolerance %.1f LSB)\n", match ? "MATCH" : "DIFFER", tol * 32768.0);
    return match ? 0 : 4;
}

// ------------------------------------------------------------------------------- compare-osc
// Oscillator parity (logue osc units): slot i gets MIDI channel i+1 (D F), note 60+7i vel 100 at
// 0.3+0.5i s of the capture, all held to 2.3 s. The board captures the DAC (cap=dac); the host
// renders each plugin alone from init with the note at block k, and the fit searches k (blocks
// from the board's init to the note, which also absorbs load-time cost measurement blocks) and
// the onset offset. Slots are fitted in order on the residual; the final check is
// q16(sum of the host renders) vs the capture over the held window.
struct OscInst {
    const amyx_dsp_plugin_t *p;
    std::vector<std::pair<uint32_t, float>> sets;
};
static std::vector<float> osc_render(const OscInst &x, int note, size_t k, size_t frames, std::vector<float> *right = nullptr)
{
    amyx_dsp_mem_req_t r = x.p->mem_req((float)g_sr, 32);
    void *mem = aligned_zalloc(r.mem + 16), *fm = aligned_zalloc(r.fast_mem + 16);
    std::vector<float> out;
    if (x.p->init(mem, fm, (float)g_sr, 32) == 0) {
        for (auto &s : x.sets)
            x.p->set_param(mem, s.first, s.second);
        if (x.p->background)   // API v4: synchronously, as the harness does offline
            while (x.p->background(mem)) {
            }
        static float zin[AMYX_DSP_NUM_IN][32];
        float ob[AMYX_DSP_NUM_OUT][32];
        amyx_dsp_io_t io;
        memset(&io, 0, sizeof io);
        for (int b = 0; b < AMYX_DSP_NUM_IN; b++) io.in[b] = zin[b];
        for (int b = 0; b < AMYX_DSP_NUM_OUT; b++) io.out[b] = ob[b];
        io.n = 32;
        size_t nb = k + (frames + 31) / 32;
        for (size_t b = 0; b < nb; b++) {
            if (b == k)
                x.p->note_on(mem, (uint8_t)note, 100.0f / 127.0f);
            memset(ob, 0, sizeof ob);
            io.cv_out[0] = io.cv_out[1] = NAN;
            io.frame = b * 32;
            x.p->process(mem, &io);
            if (b >= k) {
                out.insert(out.end(), ob[0], ob[0] + 32);
                if (right)
                    right->insert(right->end(), ob[1], ob[1] + 32);
            }
        }
        out.resize(frames);
        if (right)
            right->resize(frames);
    }
    aligned_free(mem);
    aligned_free(fm);
    return out;
}

static int cmd_compare_osc(const Opts &o)
{
    std::vector<OscInst> insts;
    std::vector<std::string> inits(o.plugins.size());
    for (size_t i = 0; i < o.plugins.size(); i++) {
        const amyx_dsp_plugin_t *p = find_plugin(o.plugins[i]);
        if (!p || !p->note_on) {
            fprintf(stderr, "compare-osc: %s: not a note plugin\n", o.plugins[i].c_str());
            return 1;
        }
        OscInst x{p, {}};
        for (auto &st : o.sets) {   // "<slot>.<param>=<v>"
            size_t dot = st.second.find('.'), eq = st.second.find('=');
            if (dot == std::string::npos || eq == std::string::npos || (size_t)atoi(st.second.c_str()) != i)
                continue;
            std::string pn = st.second.substr(dot + 1, eq - dot - 1);
            float v = (float)atof(st.second.c_str() + eq + 1);
            for (uint32_t k = 0; k < p->num_params; k++)
                if (pn == p->params[k].name)
                    x.sets.push_back({k, v});
            inits[i] += (inits[i].empty() ? "" : " ") + pn + "=" + st.second.substr(eq + 1);
        }
        insts.push_back(x);
    }
    // ---- board
    auto board = amyx::find_board("");
    if (!board) {
        fprintf(stderr, "compare-osc: no AMYboard\n");
        return 2;
    }
    amyx::MidiPort synth;
    synth.open(*board, amyx::Role::Synth);
    amyx::Control ctl(synth);
    ctl.timeout = std::chrono::milliseconds(3000);
    amyx::AudioSettings saved = ctl.audio();
    std::vector<float> cap, capR;   // DAC L/R (stereo plugins: e.g. odd/even strings)
    std::vector<double> t_load(insts.size()), t_note(insts.size());
    std::vector<int> loaded;
    bool ok = true;
    const size_t total = (size_t)(3.0 * g_sr);
    try {
        ctl.audio_set("mix=usb_only;ch34=off");
        ctl.dsp_options("cap=dac");
        std::mutex m;
        std::atomic<size_t> pos{0};
        amyx::AudioOptions ao;
        ao.rate = g_sr;
        ao.out_channels = 2;
        amyx::Audio au;
        au.open(*board, ao, [&](int16_t *out, unsigned n, unsigned ch) { memset(out, 0, sizeof(int16_t) * n * ch); },
                [&](const int16_t *in, unsigned n, unsigned) {
                    std::lock_guard<std::mutex> l(m);
                    for (unsigned i = 0; i < n; i++) {
                        cap.push_back((float)in[2 * i] / 32768.0f);
                        capR.push_back((float)in[2 * i + 1] / 32768.0f);
                    }
                    pos = cap.size();
                });
        au.start();
        std::this_thread::sleep_for(std::chrono::milliseconds(300));
        {
            std::lock_guard<std::mutex> l(m);
            cap.clear();
            capR.clear();
        }
        auto t0 = std::chrono::steady_clock::now();
        auto now = [&] { return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count(); };
        for (size_t i = 0; i < insts.size(); i++) {
            std::string r = ctl.dsp_load((int)i, insts[i].p->name, o.core, false, true, inits[i]);
            t_load[i] = now();
            loaded.push_back((int)i);
            ctl.dsp_forward((int)i, true, (int)i + 1);
            printf("board slot %zu: %s (ch %zu)\n", i, r.c_str(), i + 1);
        }
        ctl.dsp_reset_stats();
        size_t base = pos;
        // AMYX_OSC_EXTRA_NOTE=1: one more note on the next channel, which no slot listens to
        // (checks the channel filter of D F)
        size_t nn = insts.size() + (getenv("AMYX_OSC_EXTRA_NOTE") ? 1 : 0);
        for (size_t i = 0; i < nn; i++) {
            while (pos < base + (size_t)((0.3 + 0.5 * (double)i) * g_sr))
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            const char *only = getenv("AMYX_OSC_ONLY");   // debug: notes only for this slot
            if (!only || atoi(only) == (int)i)
                synth.note_on((int)i + 1, 60 + 7 * (int)i, 100);
            if (i < insts.size())
                t_note[i] = now();
        }
        while (pos < base + (size_t)(2.3 * g_sr))
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        for (size_t i = 0; i < nn; i++)
            synth.note_off((int)i + 1, 60 + 7 * (int)i);
        while (pos < base + total)
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        amyx::DspStatus st = ctl.dsp_status();
        printf("board: worker misses %lu, overrun blocks %lu (this run)\n", st.worker_misses, st.overrun_blocks);
        for (auto &s : st.slots)
            if (s.loaded)
                printf("board slot %d %s: mean %.1f%% max %.1f%% of the block, overruns %lu\n", s.index, s.plugin.c_str(),
                       s.mean, s.max, s.overruns);
        au.close();
    } catch (const std::exception &e) {
        fprintf(stderr, "compare-osc: %s\n", e.what());
        ok = false;
    }
    for (int s : loaded)
        try { ctl.dsp_forward(s, false, 0); ctl.dsp_unload(s); } catch (...) {}
    try { ctl.dsp_options("cap=src"); } catch (...) {}
    try { ctl.audio_set("mix=" + saved.mix + ";ch34=" + saved.ch34 + ";source=" + saved.source); } catch (...) {}
    if (!ok)
        return 2;
    printf("captured %zu frames\n", cap.size());
    // ---- fit
    std::vector<float> resid = cap, residR = capR, model(cap.size(), 0.0f), modelR(cap.size(), 0.0f);
    long prev = 0;
    bool all = true;
    long hold_end = (long)cap.size();
    for (size_t i = 0; i < insts.size(); i++) {
        if (getenv("AMYX_OSC_ONLY") && atoi(getenv("AMYX_OSC_ONLY")) != (int)i)
            continue;
        long on = -1;
        for (size_t j = (size_t)prev; j < resid.size(); j++)
            if (fabsf(resid[j]) > 1.5f / 32768.0f || fabsf(residR[j]) > 1.5f / 32768.0f) { on = (long)j; break; }
        if (on < 0) {
            printf("slot %zu: no onset found in the capture\n", i);
            all = false;
            continue;
        }
        double dt = t_note[i] - t_load[i];
        size_t kest = (size_t)(dt * (double)g_sr / 32.0);
        size_t kmax = kest + 1500;
        const size_t W = 1024;
        double bestE = 1e30;
        size_t bk = 0;
        long bstart = 0;
        for (size_t k = 0; k <= kmax; k++) {
            // align the host's own onset with the board's (the note's effect can be delayed: e.g.
            // a trigger delay line and an envelope attack), then search +-16 frames around it
            std::vector<float> hr;
            std::vector<float> h = osc_render(insts[i], 60 + 7 * (int)i, k, W + 2048, &hr);
            long ho = 0;
            while (ho < (long)h.size() && fabsf(q16(h[(size_t)ho])) <= 1.5f / 32768.0f &&
                   fabsf(q16(hr[(size_t)ho])) <= 1.5f / 32768.0f)
                ho++;
            if (ho + (long)W > (long)h.size())
                continue;
            for (long d = -16; d <= 16; d++) {
                double e = 0;
                for (size_t j = 0; j < W && e < bestE; j++) {
                    long c = on + d + (long)j;
                    if (c < 0 || c >= (long)resid.size()) { e = 1e30; break; }
                    // the board sums the slots in float and saturates once (S16): fit on q16(model + h)
                    e = std::max(e, (double)fabsf(q16(model[(size_t)c] + h[(size_t)ho + j]) - cap[(size_t)c]));
                    e = std::max(e, (double)fabsf(q16(modelR[(size_t)c] + hr[(size_t)ho + j]) - capR[(size_t)c]));
                }
                if (e < bestE) { bestE = e; bk = k; bstart = on + d - ho; }
            }
        }
        long start = bstart;
        if (start < 0) {
            printf("slot %zu: the fit places the note before the capture\n", i);
            all = false;
            continue;
        }
        std::vector<float> hr;
        std::vector<float> h = osc_render(insts[i], 60 + 7 * (int)i, bk, (size_t)(hold_end - start), &hr);
        for (size_t j = 0; j < h.size(); j++) {
            model[(size_t)start + j] += h[j];
            resid[(size_t)start + j] -= q16(h[j]);
            modelR[(size_t)start + j] += hr[j];
            residR[(size_t)start + j] -= q16(hr[j]);
        }
        printf("slot %zu %s: onset %ld, fitted k=%zu blocks after init (load->note %.3f s = ~%zu blocks), first %zu frames max %.1f LSB\n",
               i, insts[i].p->name, start, bk, dt, kest, W, bestE * 32768.0);
        prev = start + 64;
    }
    // final: q16(model) vs capture from the first onset to 2.25 s (before the note-offs)
    long first = -1;
    for (size_t j = 0; j < model.size(); j++)
        if (model[j] != 0.0f || modelR[j] != 0.0f) { first = (long)j; break; }
    long end = std::min<long>((long)cap.size(), (long)(2.25 * g_sr));
    double maxd = 0, sse = 0, ssig = 0;
    long nd = 0, firstbad = -1;
    for (long j = std::max(0L, first); j < end; j++) {
        double e = std::max(fabs(q16(model[(size_t)j]) - cap[(size_t)j]), fabs(q16(modelR[(size_t)j]) - capR[(size_t)j]));
        if (e > 1.5 / 32768.0) { nd++; if (firstbad < 0) firstbad = j; }
        maxd = std::max(maxd, e);
        sse += e * e;
        ssig += (double)cap[(size_t)j] * cap[(size_t)j] + (double)capR[(size_t)j] * capR[(size_t)j];
    }
    if (const char *dp = getenv("AMYX_OSC_DUMP")) {   // debug: capture L/R and model L/R, float32 x4
        if (FILE *f = fopen(dp, "wb")) {
            for (size_t j = 0; j < cap.size(); j++) {
                float m2[4] = {cap[j], capR[j], q16(model[j]), q16(modelR[j])};
                fwrite(m2, sizeof m2, 1, f);
            }
            fclose(f);
        }
    }
    printf("held window %ld..%ld (L and R): max |diff| %.1f LSB, samples > 1 LSB: %ld (first at %ld), signal/diff %.1f dB\n", first, end,
           maxd * 32768.0, nd, firstbad, 10 * log10(ssig / (sse + 1e-30)));
    bool match = all && maxd <= 4.0 / 32768.0;
    printf("-> %s\n", match ? "MATCH" : "DIFFER");
    return match ? 0 : 4;
}

// ------------------------------------------------------------------------------- check

static int cmd_check(const Opts &o)
{
    std::vector<std::string> names = o.pos;
    for (auto &p : o.plugins)
        names.push_back(p);
    if (names.empty())
        for (auto *p : registry())
            names.push_back(p->name);
    CheckOpts co;
    if (!o.calib.empty()) {
        printf("ESP calibration from %s:\n", o.calib.c_str());
        co.esp_ratios = esp_ratios_from_file(o.calib, true);
    }
    char exe[4096];
    ssize_t n = readlink("/proc/self/exe", exe, sizeof exe - 1);
    std::string dir = ".";
    if (n > 0) {
        exe[n] = 0;
        dir = exe;
        dir = dir.substr(0, dir.rfind('/'));
    }
    if (const char *e = getenv("AMYX_DSP_CNT_DIR"))
        dir = e;
    int fails = 0;
    for (auto &nm : names) {
        const amyx_dsp_plugin_t *p = find_plugin(nm);
        if (!p)
            throw std::runtime_error("unknown plugin '" + nm + "'");
        CheckReport r;
        CheckOpts po = co;
        po.third_party = nm.rfind("logue:", 0) == 0;
        std::string cnt = dir + "/amyx_dsp_cnt_" + p->name + ".so";
        if (access(cnt.c_str(), R_OK) == 0) {
            std::string err;
            po.counted = load_so(cnt, &err);
        }
        printf("== %s (%s): %s\n", p->name, category_name(p->category), p->description);
        run_checks(p, r, po);
        printf("== %s: %d pass, %d warn, %d fail -> %s\n\n", p->name, r.pass, r.warn, r.fail,
               r.fail ? "FAIL" : r.warn ? "WARN" : "PASS");
        fails += r.fail;
    }
    return fails ? 1 : 0;
}

// ------------------------------------------------------------------------------- main

int main(int argc, char **argv)
{
    if (argc < 2) {
        usage();
        return 1;
    }
    std::string cmd = argv[1];
    try {
        Opts o = parse(argc - 2, argv + 2);
        if (o.n < 1 || o.n > 1024)
            throw std::runtime_error("-n 1..1024");
        if (o.rate)
            g_sr = o.rate;
        // the board's rate for the commands that run against it (Phase 4e: 44100 or 48000)
        bool on_board = ((cmd == "compare" && !o.self_test) || cmd == "compare-osc" ||
                         ((cmd == "realtime" || cmd == "rt") && o.device == "amyboard"));
        if (on_board) {
            auto b = amyx::find_board("");
            if (b && b->rate) {
                if (o.rate && o.rate != b->rate)
                    throw std::runtime_error("--rate " + std::to_string(o.rate) + ": the board runs at " +
                                             std::to_string(b->rate) + " Hz (no resampling)");
                g_sr = b->rate;
            }
        }
        if (g_sr != 44100)
            fprintf(stderr, "amyx-dsp: %u Hz\n", g_sr);
        if (cmd == "list") return cmd_list(o);
        if (cmd == "offline") return cmd_offline(o);
        if (cmd == "realtime" || cmd == "rt") return cmd_realtime(o);
        if (cmd == "bench" && !o.stimulus) return cmd_bench(o);
        if (cmd == "compare") return cmd_compare(o);
        if (cmd == "compare-osc") return cmd_compare_osc(o);
        if (cmd == "check") return cmd_check(o);
        if (cmd == "lv2") {
            std::vector<std::string> names = o.plugins;
            for (auto &x : o.pos)
                names.push_back(x);
            return cmd_lv2(names, o.out.empty() ? o.out_profile : o.out, o.lv2_cv_params);   // --out
        }
        if (cmd == "diff")
            return cmd_diff(o.pos, o.verbose);
        if (cmd == "trender") {
            std::vector<std::string> a = o.plugins;   // -p PLUGIN also works
            for (auto &x : o.pos)
                a.push_back(x);
            return cmd_trender(a, o.out.empty() ? o.out_profile : o.out);
        }
        if (cmd == "profile" || (cmd == "bench" && o.stimulus) || cmd == "render") {
            ProfileOpts po;
            po.plugins = o.plugins;
            for (auto &x : o.pos)
                po.plugins.push_back(x);
            po.all = o.all;
            po.write = o.write;
            po.check = o.check;
            po.verbose = o.verbose;
            po.seconds = o.seconds;
            po.out = o.out.empty() ? o.out_profile : o.out;   // -o/--out FILE (parsed as the generic --out)
            po.dsp_dir = o.dsp_dir.empty() ? AMYX_DSP_DIR : o.dsp_dir;
            if (!o.scripts.empty())
                po.script = o.scripts[0];
            if (const char *r = getenv("AMYX_PROFILE_RULE"))   // p99 (default) | max
                po.rule = r;
            if (const char *n = getenv("AMYX_PROFILE_NOTE")) {   // "a;b": extra finding lines in the header
                std::string s(n), t;
                std::istringstream ss(s);
                while (std::getline(ss, t, ';'))
                    if (!t.empty())
                        po.notes.push_back(t);
            }
            if (getenv("AMYX_PROFILE_CONFIGS"))   // e.g. "23": the worker configurations only
                for (const char *c = getenv("AMYX_PROFILE_CONFIGS"); *c; c++)
                    po.configs.push_back(*c - '0');
            po.n = o.n;
            if (cmd == "bench")
                return bench_stimulus(po, o.calib);
            if (cmd == "render")
                return render_stimulus(po, o.out.empty() ? o.out_profile : o.out);
            if (po.plugins.empty() && !po.all)
                throw std::runtime_error("profile: PLUGIN... or --all");
            return cmd_profile(po);
        }
    } catch (const std::exception &e) {
        fprintf(stderr, "error: %s\n", e.what());
        return 2;
    }
    usage();
    return 1;
}
