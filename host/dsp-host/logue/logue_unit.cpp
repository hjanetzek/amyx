// logue_unit.cpp -- amyx-dsp adapter that hosts Korg logue SDK v2 units (NTS-1 mkII
// platform: osc/modfx/delfx/revfx) as amyx_dsp plugins on the host.
//
// SPDX-License-Identifier: MIT (this adapter). It compiles against the logue SDK headers
// (BSD-3-Clause, https://github.com/korginc/logue-sdk), which are NOT part of this repository:
// configure with -DAMYX_DSP_LOGUE_SDK=<checkout>.
//
// Mapping (amyx_dsp.h API v2 <-> logue SDK v2):
//   unit_runtime_desc_t   samplerate 44100 (fallback 48000, see below), frames_per_buffer = n,
//                         channels: fx 2 in / 2 out (interleaved), osc 2 in / 1 out;
//                         hooks.sdram_alloc -> a bump arena inside our mem (size probed once
//                         at load time); hooks.runtime_context -> an osc context in our mem.
//   busses                fx: in = USB OUT 3/4 (the FX send), wet/dry result added to the DAC;
//                         osc: in = ADC L/R, mono out x a gate envelope added to DAC L/R.
//                         Param "route": 0 = category default, 1 = insert on the DAC bus,
//                         2 = ADC in, added to the DAC.
//   params                int16 min/max/init with frac/frac_mode -> float natural units
//                         (raw / 10^frac decimal, raw / 2^frac fixed); unit_get_param_str_value()
//                         for param_str; names lowercased to [a-z0-9_].
//   events                note_on/off -> unit_note_on/off (+ osc pitch in the context, a gate
//                         envelope, since the NTS-1 applies its own amp EG outside the unit);
//                         all_notes_off -> unit_all_note_off; pitch_bend -> osc pitch (semitones
//                         baked into context->pitch, as the SDK 2.1 recommends); tempo ->
//                         unit_set_tempo(UQ16.16).
//   singletons            logue units keep global state: each load dlopen()s its own private
//                         copy of the .so (RTLD_LOCAL), so two slots of one unit are independent.
//   48 kHz units          most NTS-1 mkII units check samplerate == 48000. If unit_init() returns
//                         k_unit_err_samplerate at 44100, the adapter retries at 48000 and flags
//                         the unit ("forced_48k"): an osc is retuned (pitch offset
//                         12*log2(48000/44100) = +1.468 semitones), fx times/frequencies run
//                         8.8 % long/low.
#include "logue_unit.hpp"

#include "runtime.h"
#include "unit_osc.h"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <dlfcn.h>
#include <fstream>
#include <memory>
#include <mutex>
#include <string>
#include <unistd.h>
#include <vector>

namespace {

struct Fns {
    unit_init_func init;
    unit_teardown_func teardown;
    unit_reset_func reset;
    unit_resume_func resume;
    unit_render_func render;
    unit_get_param_str_value_func param_str;
    unit_set_param_value_func set_param;
    unit_set_tempo_func set_tempo;
    unit_note_on_func note_on;
    unit_note_off_func note_off;
    void (*all_note_off)();
    void (*gate_on)(uint8_t);
    void (*gate_off)();
};

constexpr int kMaxUnits = 16;

struct Unit;

struct St {
    Unit *u;
    unit_runtime_desc_t desc;
    unit_runtime_osc_context_t ctx;
    uint8_t *arena;
    size_t arena_size, arena_used;
    float *ibuf, *obuf;    // interleaved, 2 * max_block
    uint32_t max_block;
    int route;
    // osc: note stack (last-note priority), gate envelope
    uint8_t notes[16];
    int nnotes;
    float vel, env, env_att, env_rel, bend;
    float tempo;
};

struct Unit {
    int index = -1;
    std::string path, tmp_path, name;
    void *dl = nullptr;
    const unit_header_t *hdr = nullptr;
    Fns f{};
    uint32_t module = 0;
    unsigned in_ch = 2, out_ch = 2;
    uint32_t run_sr = 44100;
    bool forced_48k = false;
    size_t sdram_need = 0;
    std::vector<std::string> pnames, punits;
    std::vector<float> scale;
    std::vector<int> ptype;
    std::vector<amyx_dsp_param_t> params;
    std::string desc_text;
    amyx_dsp_plugin_t plugin{};
};

Unit *g_units[kMaxUnits];
int g_nunits = 0;

// sdram hook: no context argument, so the arena of the unit being initialized is global
// (init runs on one thread with audio stopped, per the amyx_dsp contract)
St *g_init_st = nullptr;
size_t g_probe_bytes = 0;
std::vector<void *> g_probe_allocs;

uint8_t *sdram_alloc(size_t size)
{
    size = (size + 15) & ~(size_t)15;
    if (!g_init_st) {   // probe: count and allocate for real
        g_probe_bytes += size;
        void *p = calloc(1, size);
        g_probe_allocs.push_back(p);
        return static_cast<uint8_t *>(p);
    }
    St *s = g_init_st;
    if (s->arena_used + size > s->arena_size)
        return nullptr;
    uint8_t *p = s->arena + s->arena_used;
    s->arena_used += size;
    return p;
}
void sdram_free(const uint8_t *) {}
size_t sdram_avail() { return g_init_st ? g_init_st->arena_size - g_init_st->arena_used : (size_t)64 << 20; }
void notify_input_usage(uint8_t) {}

uint32_t category_of(uint32_t module)
{
    switch (module) {
    case k_unit_module_modfx: return AMYX_DSP_CAT_MODFX;
    case k_unit_module_delfx: return AMYX_DSP_CAT_DELFX;
    case k_unit_module_revfx: return AMYX_DSP_CAT_REVFX;
    case k_unit_module_osc: return AMYX_DSP_CAT_OSC;
    case k_unit_module_synth: return AMYX_DSP_CAT_SYNTH;
    case k_unit_module_masterfx: return AMYX_DSP_CAT_MASTERFX;
    }
    return AMYX_DSP_CAT_UTIL;
}

const char *unit_suffix(int type)
{
    switch (type) {
    case k_unit_param_type_percent: return "%";
    case k_unit_param_type_db: return "dB";
    case k_unit_param_type_cents: return "c";
    case k_unit_param_type_semi: return "st";
    case k_unit_param_type_oct: return "oct";
    case k_unit_param_type_hertz: return "Hz";
    case k_unit_param_type_khertz: return "kHz";
    case k_unit_param_type_bpm: return "bpm";
    case k_unit_param_type_msec: return "ms";
    case k_unit_param_type_sec: return "s";
    default: return "";
    }
}

std::string sanitize(const char *s)
{
    std::string r;
    for (; *s; s++) {
        char c = *s;
        if (c >= 'A' && c <= 'Z') c = (char)(c - 'A' + 'a');
        if ((c >= 'a' && c <= 'z') || (c >= '0' && c <= '9')) r += c;
        else if (!r.empty() && r.back() != '_') r += '_';
    }
    while (!r.empty() && r.back() == '_')
        r.pop_back();
    return r.empty() ? "p" : r;
}

void fill_desc(St *s, Unit *u, uint32_t max_block)
{
    memset(&s->desc, 0, sizeof s->desc);
    s->desc.target = u->hdr->target;
    s->desc.api = UNIT_API_VERSION;
    s->desc.samplerate = u->run_sr;
    s->desc.frames_per_buffer = (uint16_t)max_block;
    s->desc.input_channels = (uint8_t)u->in_ch;
    s->desc.output_channels = (uint8_t)u->out_ch;
    s->desc.hooks.runtime_context = &s->ctx;
    s->desc.hooks.sdram_alloc = sdram_alloc;
    s->desc.hooks.sdram_free = sdram_free;
    s->desc.hooks.sdram_avail = sdram_avail;
    memset(&s->ctx, 0, sizeof s->ctx);
    s->ctx.pitch = 60 << 8;
    s->ctx.notify_input_usage = notify_input_usage;
}

// ---- amyx_dsp entry points ----

amyx_dsp_mem_req_t mem_req_u(Unit *u, uint32_t max_block)
{
    size_t st = (sizeof(St) + 15) & ~(size_t)15;
    size_t bufs = 2 * 2 * (size_t)max_block * sizeof(float);
    amyx_dsp_mem_req_t r = {st + bufs + u->sdram_need + 64, 0};
    return r;
}

int init_u(Unit *u, void *mem, float sr, uint32_t max_block)
{
    St *s = static_cast<St *>(mem);
    memset(s, 0, sizeof *s);
    s->u = u;
    s->max_block = max_block;
    uint8_t *p = static_cast<uint8_t *>(mem) + ((sizeof(St) + 15) & ~(size_t)15);
    s->ibuf = reinterpret_cast<float *>(p);
    s->obuf = s->ibuf + 2 * max_block;
    s->arena = p + 2 * 2 * (size_t)max_block * sizeof(float);
    s->arena_size = u->sdram_need + 64;
    s->env_att = 1.0f - expf(-1.0f / (0.002f * sr));
    s->env_rel = 1.0f - expf(-1.0f / (0.05f * sr));
    s->tempo = 120.0f;
    fill_desc(s, u, max_block);
    g_init_st = s;
    int8_t e = u->f.init(&s->desc);
    g_init_st = nullptr;
    if (e != k_unit_err_none)
        return e;
    if (u->f.resume)
        u->f.resume();
    // params to their init values
    for (size_t i = 0; i < u->params.size(); i++)
        if (u->f.set_param)
            u->f.set_param((uint8_t)i, u->hdr->params[i].init);
    return 0;
}

template <int I> amyx_dsp_mem_req_t mem_req_t(float, uint32_t max_block) { return mem_req_u(g_units[I], max_block); }
template <int I> int init_t(void *mem, void *, float sr, uint32_t max_block) { return init_u(g_units[I], mem, sr, max_block); }

void set_osc_pitch(St *s)
{
    float note = s->nnotes ? (float)s->notes[s->nnotes - 1] : 60.0f;
    float p = (note + s->bend) * 256.0f;
    if (s->u->forced_48k)
        p += 12.0f * log2f(48000.0f / 44100.0f) * 256.0f;
    p = p < 0.0f ? 0.0f : p > 32767.0f ? 32767.0f : p;
    s->ctx.pitch = (uint16_t)lrintf(p);
}

void process_c(void *mem, amyx_dsp_io_t *io)
{
    St *s = static_cast<St *>(mem);
    Unit *u = s->u;
    uint32_t n = io->n;
    bool osc = u->module == k_unit_module_osc;
    int route = s->route;
    const float *il, *ir;
    if (route == 1) {
        il = io->out[AMYX_DSP_OUT_DAC_L];
        ir = io->out[AMYX_DSP_OUT_DAC_R];
    } else if (route == 2 || osc) {
        il = io->in[AMYX_DSP_IN_ADC_L];
        ir = io->in[AMYX_DSP_IN_ADC_R];
    } else {
        il = io->in[AMYX_DSP_IN_USB_3];
        ir = io->in[AMYX_DSP_IN_USB_4];
    }
    for (uint32_t i = 0; i < n; i++) {
        s->ibuf[2 * i] = il[i];
        s->ibuf[2 * i + 1] = ir[i];
    }
    u->f.render(s->ibuf, s->obuf, n);
    float *ol = io->out[AMYX_DSP_OUT_DAC_L], *orr = io->out[AMYX_DSP_OUT_DAC_R];
    if (osc) {
        float target = s->nnotes ? s->vel : 0.0f;
        for (uint32_t i = 0; i < n; i++) {
            s->env += (target > s->env ? s->env_att : s->env_rel) * (target - s->env);
            if (s->env < 1e-9f && target == 0.0f)
                s->env = 0.0f;
            float v = s->obuf[i] * s->env;
            if (route == 1) {
                ol[i] = v;
                orr[i] = v;
            } else {
                ol[i] += v;
                orr[i] += v;
            }
        }
    } else {
        for (uint32_t i = 0; i < n; i++) {
            if (route == 1) {
                ol[i] = s->obuf[2 * i];
                orr[i] = s->obuf[2 * i + 1];
            } else {
                ol[i] += s->obuf[2 * i];
                orr[i] += s->obuf[2 * i + 1];
            }
        }
    }
}

void reset_c(void *mem)
{
    St *s = static_cast<St *>(mem);
    if (s->u->f.reset)
        s->u->f.reset();
}

void set_param_c(void *mem, uint32_t i, float v)
{
    St *s = static_cast<St *>(mem);
    Unit *u = s->u;
    if (i == u->params.size() - 1) {   // the adapter's "route"
        s->route = (int)lrintf(v);
        return;
    }
    if (i >= u->hdr->num_params || !u->f.set_param)
        return;
    int32_t raw = (int32_t)lrintf(v * u->scale[i]);
    const unit_param_t &p = u->hdr->params[i];
    raw = raw < p.min ? p.min : raw > p.max ? p.max : raw;
    u->f.set_param((uint8_t)i, raw);
}

void param_str_c(void *mem, uint32_t i, float v, char *buf, uint32_t len)
{
    St *s = static_cast<St *>(mem);
    Unit *u = s->u;
    if (!buf || !len)
        return;
    if (i == u->params.size() - 1) {
        static const char *const n[3] = {"default", "insert DAC", "ADC -> DAC"};
        int k = (int)lrintf(v);
        snprintf(buf, len, "%s", n[k < 0 ? 0 : k > 2 ? 2 : k]);
        return;
    }
    if (i >= u->hdr->num_params) {
        buf[0] = 0;
        return;
    }
    int32_t raw = (int32_t)lrintf(v * u->scale[i]);
    const char *str = nullptr;
    int t = u->ptype[i];
    if (u->f.param_str && (t == k_unit_param_type_strings || t == k_unit_param_type_enum))
        str = u->f.param_str((uint8_t)i, raw);
    if (str)
        snprintf(buf, len, "%s", str);
    else
        snprintf(buf, len, "%g %s", (double)v, u->punits[i].c_str());
}

void note_on_c(void *mem, uint8_t note, float vel)
{
    St *s = static_cast<St *>(mem);
    if (s->nnotes < 16)
        s->notes[s->nnotes++] = note;
    s->vel = vel;
    set_osc_pitch(s);
    if (s->u->f.note_on)
        s->u->f.note_on(note, (uint8_t)lrintf(vel * 127.0f));
    if (s->u->f.gate_on)
        s->u->f.gate_on((uint8_t)lrintf(vel * 127.0f));
}

void note_off_c(void *mem, uint8_t note)
{
    St *s = static_cast<St *>(mem);
    for (int i = 0; i < s->nnotes; i++)
        if (s->notes[i] == note) {
            memmove(&s->notes[i], &s->notes[i + 1], (size_t)(s->nnotes - i - 1));
            s->nnotes--;
            break;
        }
    set_osc_pitch(s);
    if (s->u->f.note_off)
        s->u->f.note_off(note);
    if (!s->nnotes && s->u->f.gate_off)
        s->u->f.gate_off();
}

void all_notes_off_c(void *mem)
{
    St *s = static_cast<St *>(mem);
    s->nnotes = 0;
    if (s->u->f.all_note_off)
        s->u->f.all_note_off();
    if (s->u->f.gate_off)
        s->u->f.gate_off();
}

void pitch_bend_c(void *mem, float semitones)
{
    St *s = static_cast<St *>(mem);
    s->bend = semitones;
    set_osc_pitch(s);
}

void tempo_c(void *mem, float bpm)
{
    St *s = static_cast<St *>(mem);
    s->tempo = bpm;
    if (s->u->f.set_tempo)
        s->u->f.set_tempo((uint32_t)lrintf(bpm * 65536.0f));
}

template <int... I> struct Tramp {
    static constexpr amyx_dsp_mem_req_t (*mem_req[])(float, uint32_t) = {&mem_req_t<I>...};
    static constexpr int (*init[])(void *, void *, float, uint32_t) = {&init_t<I>...};
};
using T16 = Tramp<0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15>;

std::mutex g_load_mtx;

} // namespace

namespace amyx_dsp {

const amyx_dsp_plugin_t *logue_load(const std::string &path, std::string *err)
{
    std::lock_guard<std::mutex> l(g_load_mtx);
    auto fail = [&](const std::string &m) -> const amyx_dsp_plugin_t * {
        if (err) *err = path + ": " + m;
        return nullptr;
    };
    if (g_nunits >= kMaxUnits)
        return fail("too many logue units (16)");
    // a private copy per load: units are singletons, and dlopen() of the same path returns
    // the same instance
    auto u = std::make_unique<Unit>();
    u->path = path;
    char tmpl[] = "/tmp/amyx-logue-XXXXXX.so";
    int fd = mkstemps(tmpl, 3);
    if (fd < 0)
        return fail("mkstemps failed");
    {
        std::ifstream in(path, std::ios::binary);
        if (!in) {
            close(fd);
            unlink(tmpl);
            return fail("cannot open");
        }
        std::string data((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
        if (write(fd, data.data(), data.size()) != (ssize_t)data.size()) {
            close(fd);
            unlink(tmpl);
            return fail("cannot copy");
        }
        close(fd);
    }
    u->tmp_path = tmpl;
    u->dl = dlopen(tmpl, RTLD_NOW | RTLD_LOCAL);
    unlink(tmpl);   // the mapping stays
    if (!u->dl)
        return fail(dlerror());
    u->hdr = static_cast<const unit_header_t *>(dlsym(u->dl, "unit_header"));
    auto sym = [&](const char *n) { return dlsym(u->dl, n); };
    u->f.init = (unit_init_func)sym("unit_init");
    u->f.teardown = (unit_teardown_func)sym("unit_teardown");
    u->f.reset = (unit_reset_func)sym("unit_reset");
    u->f.resume = (unit_resume_func)sym("unit_resume");
    u->f.render = (unit_render_func)sym("unit_render");
    u->f.param_str = (unit_get_param_str_value_func)sym("unit_get_param_str_value");
    u->f.set_param = (unit_set_param_value_func)sym("unit_set_param_value");
    u->f.set_tempo = (unit_set_tempo_func)sym("unit_set_tempo");
    u->f.note_on = (unit_note_on_func)sym("unit_note_on");
    u->f.note_off = (unit_note_off_func)sym("unit_note_off");
    u->f.all_note_off = (void (*)())sym("unit_all_note_off");
    u->f.gate_on = (void (*)(uint8_t))sym("unit_gate_on");
    u->f.gate_off = (void (*)())sym("unit_gate_off");
    // (not calling websim's osc_api_init(): it sets the noise seed to 0, and a zero xorshift
    //  state makes osc_white() return a constant)
    if (!u->hdr || !u->f.init || !u->f.render)
        return fail("not a logue SDK v2 unit (unit_header/unit_init/unit_render missing)");
    if ((u->hdr->target & UNIT_TARGET_PLATFORM_MASK) != k_unit_target_nts1_mkii)
        return fail("unit targets platform 0x" + std::to_string(u->hdr->target >> 8) +
                    "; this adapter is built for the NTS-1 mkII headers");
    u->module = u->hdr->target & UNIT_TARGET_MODULE_MASK;
    if (u->module == k_unit_module_osc) {
        u->in_ch = 2;
        u->out_ch = 1;
    } else if (u->module == k_unit_module_modfx || u->module == k_unit_module_delfx || u->module == k_unit_module_revfx) {
        u->in_ch = 2;
        u->out_ch = 2;
    } else {
        return fail("unsupported module type " + std::to_string(u->module));
    }
    u->name = std::string("logue_") + sanitize(u->hdr->name);
    // probe: SDRAM need and the sample rate (44100, else 48000)
    St probe;
    for (uint32_t sr : {44100u, 48000u}) {
        u->run_sr = sr;
        memset(&probe, 0, sizeof probe);
        probe.u = u.get();
        fill_desc(&probe, u.get(), 32);
        g_probe_bytes = 0;
        g_init_st = nullptr;
        int8_t e = u->f.init(&probe.desc);
        if (u->f.teardown && e == k_unit_err_none)
            u->f.teardown();
        for (void *p : g_probe_allocs)
            free(p);
        g_probe_allocs.clear();
        if (e == k_unit_err_none) {
            u->sdram_need = g_probe_bytes;
            u->forced_48k = sr == 48000;
            break;
        }
        if (e != k_unit_err_samplerate || sr == 48000)
            return fail("unit_init() failed: " + std::to_string((int)e));
    }
    // params
    unsigned np = u->hdr->num_params < UNIT_MAX_PARAM_COUNT ? u->hdr->num_params : UNIT_MAX_PARAM_COUNT;
    u->pnames.reserve(np + 1);
    u->punits.reserve(np + 1);
    for (unsigned i = 0; i < np; i++) {
        const unit_param_t &p = u->hdr->params[i];
        float sc = p.frac_mode ? powf(10.0f, (float)p.frac) : (float)(1u << p.frac);
        u->scale.push_back(sc);
        u->ptype.push_back(p.type);
        std::string nm = sanitize(p.name[0] ? p.name : ("param" + std::to_string(i)).c_str());
        for (auto &o : u->pnames)
            if (o == nm)
                nm += "_" + std::to_string(i);
        u->pnames.push_back(nm);
        u->punits.push_back(unit_suffix(p.type));
        uint32_t fl = 0;
        if (p.type == k_unit_param_type_enum || p.type == k_unit_param_type_strings || p.type == k_unit_param_type_onoff ||
            p.type == k_unit_param_type_midi_note)
            fl |= AMYX_DSP_PARAM_STEPPED;
        u->params.push_back({nullptr, nullptr, (float)p.min / sc, (float)p.max / sc, (float)p.init / sc, fl});
    }
    u->pnames.push_back("route");
    u->punits.push_back("");
    u->params.push_back({nullptr, nullptr, 0.0f, 2.0f, 0.0f, AMYX_DSP_PARAM_STEPPED});
    for (size_t i = 0; i < u->params.size(); i++) {
        u->params[i].name = u->pnames[i].c_str();
        u->params[i].unit = u->punits[i].c_str();
    }
    char d[200];
    snprintf(d, sizeof d, "logue SDK v2 unit \"%s\" (%s, %u in/%u out, SDRAM %zu B%s)", u->hdr->name,
             u->module == k_unit_module_osc ? "osc" : u->module == k_unit_module_modfx ? "modfx"
             : u->module == k_unit_module_delfx ? "delfx" : "revfx",
             u->in_ch, u->out_ch, u->sdram_need, u->forced_48k ? ", forced_48k: hard-codes 48 kHz" : "");
    u->desc_text = d;
    u->index = g_nunits;
    amyx_dsp_plugin_t &P = u->plugin;
    P.api_version = AMYX_DSP_API_VERSION;
    P.name = u->name.c_str();
    P.description = u->desc_text.c_str();
    P.license = "see unit";
    P.version = u->hdr->version;
    P.category = category_of(u->module);
    P.num_params = (uint32_t)u->params.size();
    P.params = u->params.data();
    P.mem_req = T16::mem_req[u->index];
    P.init = T16::init[u->index];
    P.process = process_c;
    P.reset = reset_c;
    P.set_param = set_param_c;
    P.param_str = param_str_c;
    if (u->module == k_unit_module_osc || u->f.note_on) {
        P.note_on = note_on_c;
        P.note_off = note_off_c;
        P.all_notes_off = all_notes_off_c;
        P.pitch_bend = pitch_bend_c;
    }
    P.tempo = tempo_c;
    g_units[g_nunits++] = u.get();
    return &u.release()->plugin;
}

bool logue_forced_48k(const amyx_dsp_plugin_t *p)
{
    for (int i = 0; i < g_nunits; i++)
        if (&g_units[i]->plugin == p)
            return g_units[i]->forced_48k;
    return false;
}

} // namespace amyx_dsp
