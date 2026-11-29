// logue_unit.cpp -- host-only front end: loads a Korg logue SDK v2 unit built as a host .so
// (logue_<unit>.so, see ../CMakeLists.txt) at run time and hosts it through the portable
// adapter tulip/amyboard/dsp/logue/logue_adapter.c -- the same glue the firmware and the
// static registry use for compiled-in units (logue.list), so `logue:PATH` and the compiled-in
// <unit>_<k> plugins behave identically.
//
// SPDX-License-Identifier: MIT. Compiles against the logue SDK headers (BSD-3-Clause,
// https://github.com/korginc/logue-sdk), fetched by tulip/amyboard/dsp/logue/fetch.sh.
//
// What this file adds on top of the adapter: dlopen() of a private copy of the .so per load
// (logue units are singletons; dlopen() of one path returns one instance), the probe (sample
// rate, SDRAM need) via amyx_logue_probe(), the parameter table, and 16 mem_req/init
// trampolines (the amyx_dsp entry points carry no descriptor pointer).
#include "logue_unit.hpp"

extern "C" {
#include "logue_adapter.h"
}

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

struct Unit {
    amyx_logue_unit_t u;
    amyx_dsp_plugin_t plugin;
    std::string name, desc_text;
    std::vector<std::string> pnames, punits;
    std::vector<amyx_dsp_param_t> params;
    void *dl = nullptr;
};

constexpr int kMaxUnits = 16;
Unit *g_units[kMaxUnits];
int g_nunits;
std::mutex g_load_mtx;

template <int I> amyx_dsp_mem_req_t mem_req_t(float sr, uint32_t mb) { return amyx_logue_mem_req(&g_units[I]->u, sr, mb); }
template <int I> int init_t(void *m, void *f, float sr, uint32_t mb) { return amyx_logue_init(&g_units[I]->u, m, f, sr, mb); }
template <int... I> struct Tramp {
    static constexpr amyx_dsp_mem_req_t (*mem_req[])(float, uint32_t) = {&mem_req_t<I>...};
    static constexpr int (*init[])(void *, void *, float, uint32_t) = {&init_t<I>...};
};
using T16 = Tramp<0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15>;

uint32_t category_of(uint32_t module)
{
    switch (module) {
    case k_unit_module_modfx: return AMYX_DSP_CAT_MODFX;
    case k_unit_module_delfx: return AMYX_DSP_CAT_DELFX;
    case k_unit_module_revfx: return AMYX_DSP_CAT_REVFX;
    case k_unit_module_osc: return AMYX_DSP_CAT_OSC;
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

std::string sanitize(const char *s)   // as tools/logue_gen.py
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
    // as logue_gen.py's NAME_MAP (stable param names = LV2 symbols)
    static const char *const map[][2] = {{"shpe", "shape"}, {"dpth", "depth"}, {"prm4", "param4"},
                                         {"noise_cutoff", "noise_cut"}, {"pickup_pos", "pickup"}};
    for (auto &m : map)
        if (r == m[0])
            return m[1];
    return r;
}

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
    auto U = std::make_unique<Unit>();
    char tmpl[] = "/tmp/amyx-logue-XXXXXX.so";
    int fd = mkstemps(tmpl, 3);
    if (fd < 0)
        return fail("mkstemps failed");
    {
        std::ifstream in(path, std::ios::binary);
        std::string data((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
        bool ok = in.good() || in.eof();
        ok = ok && !data.empty() && write(fd, data.data(), data.size()) == (ssize_t)data.size();
        close(fd);
        if (!ok) {
            unlink(tmpl);
            return fail("cannot read/copy");
        }
    }
    U->dl = dlopen(tmpl, RTLD_NOW | RTLD_LOCAL);
    unlink(tmpl);   // the mapping stays
    if (!U->dl)
        return fail(dlerror());
    amyx_logue_unit_t &u = U->u;
    auto sym = [&](const char *n) { return dlsym(U->dl, n); };
    u.header = static_cast<const unit_header_t *>(sym("unit_header"));
    u.init = (int8_t(*)(const unit_runtime_desc_t *))sym("unit_init");
    u.teardown = (void (*)())sym("unit_teardown");
    u.reset = (void (*)())sym("unit_reset");
    u.resume = (void (*)())sym("unit_resume");
    u.render = (void (*)(const float *, float *, uint32_t))sym("unit_render");
    u.get_param_str_value = (const char *(*)(uint8_t, int32_t))sym("unit_get_param_str_value");
    u.set_param_value = (void (*)(uint8_t, int32_t))sym("unit_set_param_value");
    u.set_tempo = (void (*)(uint32_t))sym("unit_set_tempo");
    u.note_on = (void (*)(uint8_t, uint8_t))sym("unit_note_on");
    u.note_off = (void (*)(uint8_t))sym("unit_note_off");
    u.gate_on = (void (*)(uint8_t))sym("unit_gate_on");
    u.gate_off = (void (*)())sym("unit_gate_off");
    u.all_note_off = (void (*)())sym("unit_all_note_off");
    u.rt_reset_osc = (void (*)())sym("amyx_logue_rt_reset_osc");   // websim runtime in the .so
    u.rt_reset_fx = (void (*)())sym("amyx_logue_rt_reset_fx");
    // (not calling websim's osc_api_init(): it sets the noise seed to 0)
    if (!u.header || !u.init || !u.render)
        return fail("not a logue SDK v2 unit (unit_header/unit_init/unit_render missing)");
    if ((u.header->target & UNIT_TARGET_PLATFORM_MASK) != k_unit_target_nts1_mkii)
        return fail("unit targets platform 0x" + std::to_string(u.header->target >> 8) +
                    "; this adapter is built for the NTS-1 mkII headers");
    u.module = u.header->target & UNIT_TARGET_MODULE_MASK;
    if (u.module == k_unit_module_osc)
        u.in_ch = 2, u.out_ch = 1;
    else if (u.module == k_unit_module_modfx || u.module == k_unit_module_delfx || u.module == k_unit_module_revfx)
        u.in_ch = 2, u.out_ch = 2;
    else
        return fail("unsupported module type " + std::to_string(u.module));
    // probe: the sample rate (44100, else 48000) and the SDRAM need
    uint32_t bytes = 0;
    int e = amyx_logue_probe(&u, 44100, &bytes);
    u.run_sr = 44100;
    if (e == k_unit_err_samplerate) {
        u.run_sr = 48000;
        e = amyx_logue_probe(&u, 48000, &bytes);
    }
    if (e != k_unit_err_none)
        return fail("unit_init() failed: " + std::to_string(e));
    u.forced_48k = u.run_sr == 48000;
    u.sdram_need = bytes;
    U->name = std::string("logue_") + sanitize(u.header->name);
    unsigned np = u.header->num_params < AMYX_LOGUE_MAX_PARAMS ? u.header->num_params : AMYX_LOGUE_MAX_PARAMS;
    u.nparams = np;
    for (unsigned i = 0; i < np; i++) {
        const unit_param_t &p = u.header->params[i];
        float sc = p.frac_mode ? powf(10.0f, (float)p.frac) : (float)(1u << p.frac);
        u.scale[i] = sc;
        u.ptype[i] = p.type;
        std::string nm = sanitize(p.name);
        if (nm.empty())
            nm = "p" + std::to_string(i);
        for (auto &o : U->pnames)
            if (o == nm)
                nm += "_" + std::to_string(i);
        U->pnames.push_back(nm);
        U->punits.push_back(unit_suffix(p.type));
        uint32_t fl = 0;
        if (p.type == k_unit_param_type_enum || p.type == k_unit_param_type_strings || p.type == k_unit_param_type_onoff ||
            p.type == k_unit_param_type_midi_note)
            fl |= AMYX_DSP_PARAM_STEPPED;
        U->params.push_back({nullptr, nullptr, (float)p.min / sc, (float)p.max / sc, (float)p.init / sc, fl,
                             np <= 4 ? "Unit" : i < 4 ? "Unit 1" : i < 8 ? "Unit 2" : "Unit 3"});
    }
    U->pnames.push_back("route");
    U->punits.push_back("");
    U->params.push_back({nullptr, nullptr, 0.0f, 2.0f, 0.0f, AMYX_DSP_PARAM_STEPPED, "Setup"});
    for (size_t i = 0; i < U->params.size(); i++) {
        U->params[i].name = U->pnames[i].c_str();
        U->params[i].unit = U->punits[i].c_str();
    }
    static const char *const mods[] = {"global", "modfx", "delfx", "revfx", "osc"};
    char d[200];
    snprintf(d, sizeof d, "logue unit \"%s\" (%s, %u in/%u out, SDRAM %u B%s)", u.header->name, mods[u.module],
             (unsigned)u.in_ch, (unsigned)u.out_ch, (unsigned)u.sdram_need,
             u.forced_48k ? ", forced_48k: hard-codes 48 kHz" : "");
    U->desc_text = d;
    u.name = U->name.c_str();
    int idx = g_nunits;
    amyx_dsp_plugin_t &P = U->plugin;
    memset(&P, 0, sizeof P);
    P.api_version = AMYX_DSP_API_VERSION;
    P.name = U->name.c_str();
    P.description = U->desc_text.c_str();
    P.license = "see logue/NOTICE";
    P.version = u.header->version;
    P.category = category_of(u.module);
    P.num_params = (uint32_t)U->params.size();
    P.params = U->params.data();
    P.mem_req = T16::mem_req[idx];
    P.init = T16::init[idx];
    P.process = amyx_logue_process;
    P.reset = amyx_logue_reset;
    P.set_param = amyx_logue_set_param;
    P.param_str = amyx_logue_param_str;
    if (u.module == k_unit_module_osc || u.note_on) {
        P.note_on = amyx_logue_note_on;
        P.note_off = amyx_logue_note_off;
        P.all_notes_off = amyx_logue_all_notes_off;
        P.pitch_bend = amyx_logue_pitch_bend;
    }
    P.tempo = amyx_logue_tempo;
    P.get_param = amyx_logue_get_param;
    g_units[g_nunits++] = U.get();
    return &U.release()->plugin;
}

bool logue_forced_48k(const amyx_dsp_plugin_t *p)
{
    return p && p->description && strstr(p->description, "forced_48k") != nullptr;
}

} // namespace amyx_dsp
