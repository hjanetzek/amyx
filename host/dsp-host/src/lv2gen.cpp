// lv2gen.cpp -- `amyx-dsp lv2 --out DIR [plugin...]`: the TTL of each plugin's LV2 bundle (4h).
// The ports follow tools/amyboard-usbif/lv2/amyx_lv2_layout.h, which the wrapper uses too.
// Writes DIR/<bundle>.lv2/{manifest.ttl,<bundle>.ttl[,presets.ttl][,models.json]}; the binary
// <bundle>.so (the wrapper + the plugin) is built by CMake into the same directory.
// SPDX-License-Identifier: MIT
#include "lv2gen.hpp"

#include "slot_host.hpp"

extern "C" {
#include "amyx_lv2_layout.h"
}

#include <algorithm>
#include <cmath>
#include <vector>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <map>
#include <sstream>
#include <stdexcept>
#include <sys/stat.h>

namespace amyx_dsp {

const char *const kLv2UriBase = "https://github.com/hjanetzek/amyboard/dsp/";

// the bundle/LV2 name: instance suffixes dropped (macro_osc_0 -> macro_osc)
std::string lv2_name(const std::string &n)
{
    size_t u = n.rfind('_');
    if (u != std::string::npos && u + 1 < n.size() && n.find_first_not_of("0123456789", u + 1) == std::string::npos)
        return n.substr(0, u);
    return n;
}

static std::string esc(const std::string &s)
{
    std::string r;
    for (char c : s) {
        if (c == '"' || c == '\\')
            r += '\\';
        r += c;
    }
    return r;
}

static std::string fnum(double v)
{
    char b[48];
    snprintf(b, sizeof b, "%.9g", v);
    std::string s = b;
    if (s.find_first_of(".eEn") == std::string::npos)
        s += ".0";
    return s;
}

// preset values: 6 significant digits (get_param returns the smoothed value round-tripped through
// the plugin's internal domain: 99.9999924 for 100)
static std::string fnum6(double v)
{
    char b[48];
    snprintf(b, sizeof b, "%.6g", v);
    return fnum(atof(b));
}

// display labels <= 10 characters: words of the name, capitalized; a few fixed spellings
static std::string label_of(const std::string &name)
{
    static const std::map<std::string, std::string> fixed = {
        {"lpg_color", "LPG Color"}, {"fm_amount", "FM Amount"}, {"cv1_dest", "CV1 Dest"}, {"cv2_dest", "CV2 Dest"},
        {"model_active", "Act. Model"}, {"out_gain", "Out Gain"}, {"bend_range", "Bend Range"},
        {"input_gain", "Input Gain"}, {"noise_cut", "Noise Cut"}, {"noise_fm", "Noise FM"}};
    auto it = fixed.find(name);
    if (it != fixed.end())
        return it->second;
    if (name.rfind("band", 0) == 0 && name.size() > 6 && name[5] == '_') {   // band1_freq -> "B1 Freq"
        std::string rest = label_of(name.substr(6));
        return std::string("B") + name[4] + " " + rest;
    }
    std::string r;
    bool up = true;
    for (char c : name) {
        if (c == '_') {
            r += ' ';
            up = true;
        } else {
            r += up ? (char)toupper((unsigned char)c) : c;
            up = false;
        }
    }
    if (r == "Q")
        return "Q";
    return r.size() > 10 ? r.substr(0, 10) : r;
}

static std::string pretty(const std::string &n)
{
    static const std::map<std::string, std::string> fixed = {
        {"biquad_eq", "Biquad EQ"}, {"am_reverb", "Plate Reverb"}, {"macro_osc", "Macro Oscillator"},
        {"modal_res", "Modal Resonator"}, {"gain", "Gain"}};
    auto it = fixed.find(n);
    return "AMYboard " + (it != fixed.end() ? it->second : label_of(n));
}

static const char *lv2_class(const amyx_dsp_plugin_t *p, const std::string &n)
{
    if (n == "modal_res")
        return "lv2:InstrumentPlugin";   // a playable resonator (4h conventions)
    switch (p->category) {
    case AMYX_DSP_CAT_OSC:
    case AMYX_DSP_CAT_SYNTH: return "lv2:InstrumentPlugin";
    case AMYX_DSP_CAT_REVFX: return "lv2:ReverbPlugin";
    case AMYX_DSP_CAT_DELFX: return "lv2:DelayPlugin";
    case AMYX_DSP_CAT_MASTERFX: return "lv2:EQPlugin";
    case AMYX_DSP_CAT_MODFX: return "lv2:ModulatorPlugin";
    default: return "lv2:UtilityPlugin";
    }
}

static const char *unit_of(const char *u)
{
    if (!u) return nullptr;
    if (!strcmp(u, "Hz")) return "units:hz";
    if (!strcmp(u, "kHz")) return "units:khz";
    if (!strcmp(u, "dB")) return "units:db";
    if (!strcmp(u, "st")) return "units:semitone12TET";
    if (!strcmp(u, "%")) return "units:pc";
    if (!strcmp(u, "ms")) return "units:ms";
    if (!strcmp(u, "s")) return "units:s";
    if (!strcmp(u, "c")) return "units:cent";
    if (!strcmp(u, "bpm")) return "units:bpm";
    if (!strcmp(u, "oct")) return "units:oct";
    return nullptr;
}

static std::string group_sym(const std::string &g)
{
    std::string r;
    for (char c : g)
        r += isalnum((unsigned char)c) ? (char)tolower((unsigned char)c) : '_';
    return "g_" + r;
}

// models.json (4h): per-model names and macro meanings, for the widgets
static void write_models(const std::string &dir, const std::string &n, const amyx_dsp_plugin_t *p, void *mem)
{
    struct M {
        const char *name, *desc, *h, *t, *m;
    };
    static const M plaits[24] = {
        {"Virtual analog + VCF", "A classic oscillator into a resonant filter.", "Filter resonance and character", "Filter cutoff", "Waveform"},
        {"Phase distortion", "Casio-style phase distortion of a sine.", "Distortion frequency", "Distortion amount", "Distortion asymmetry"},
        {"Six-op FM, bank A", "A six-operator FM voice; patches from bank A.", "Patch (of 32)", "Modulator level", "Envelope time stretch"},
        {"Six-op FM, bank B", "A six-operator FM voice; patches from bank B.", "Patch (of 32)", "Modulator level", "Envelope time stretch"},
        {"Six-op FM, bank C", "A six-operator FM voice; patches from bank C.", "Patch (of 32)", "Modulator level", "Envelope time stretch"},
        {"Wave terrain", "A path traced across a 2D wave surface.", "Terrain", "Path radius", "Path offset"},
        {"String machine", "A divide-down string/organ ensemble with chorus.", "Chord", "Chorus and filter", "Organ/strings blend"},
        {"Chiptune", "Square waves with arpeggios, as old sound chips.", "Chord", "Arpeggio and inversion", "Pulse width and envelope"},
        {"Virtual analog", "Two detuned classic waveforms.", "Detune between the waves", "Pulse width", "Saw shape and sync"},
        {"Waveshaping", "A triangle through a waveshaper and folder.", "Waveshaper curve", "Wavefolding amount", "Waveform asymmetry"},
        {"Two-op FM", "Two sine operators with feedback.", "Frequency ratio", "Modulation index", "Feedback"},
        {"Granular formant", "Formant synthesis from windowed sine grains.", "Formant frequency ratio", "Formant frequency", "Formant width and shape"},
        {"Additive", "A sum of harmonics with a movable spectral bump.", "Number of bumps", "Most prominent harmonic", "Bump shape"},
        {"Wavetable", "8x8 wavetables, smoothly interpolated.", "Bank", "Row", "Column"},
        {"Chords", "Four-note chords of a selectable type.", "Chord type", "Inversion and transposition", "Waveform"},
        {"Speech", "Vowel, phoneme and word synthesis.", "Synthesis mode", "Species (formant shift)", "Phoneme or word segment"},
        {"Swarm", "Eight sawtooth waves, independently drifting.", "Detune", "Grain density", "Grain overlap"},
        {"Filtered noise", "Clocked noise through a resonant filter.", "Filter mode", "Clock and cutoff", "Resonance"},
        {"Particle noise", "Dust through resonant filters.", "Frequency randomness", "Particle density", "Filter type and resonance"},
        {"Inharmonic string", "A plucked string model.", "Inharmonicity and material", "Excitation brightness", "Decay"},
        {"Modal resonator", "A struck object of tuned modes.", "Material and inharmonicity", "Excitation brightness", "Decay"},
        {"Bass drum", "An analog-style kick.", "Attack sharpness and drive", "Brightness", "Decay"},
        {"Snare drum", "An analog-style snare.", "Harmonics vs noise", "Drum mode balance", "Decay"},
        {"Hi-hat", "Metallic noise through a high pass.", "Metallic vs noise", "High-pass cutoff", "Decay"},
    };
    static const M rings[6] = {
        {"Modal", "A bank of tuned resonant modes, excited by the input.", "Structure: material and inharmonicity", "Brightness", "Damping"},
        {"Sympathetic strings", "Strings tuned to a chord, ringing along.", "Structure: chord spread", "Brightness", "Damping"},
        {"String", "An inharmonic string (Karplus-Strong with dispersion).", "Structure: stiffness", "Brightness", "Damping"},
        {"FM voice", "A two-operator FM voice following the input envelope.", "Structure: frequency ratio", "Brightness: modulation index", "Damping: decay"},
        {"Sympathetic, quantized", "Sympathetic strings on quantized chords.", "Structure: chord", "Brightness", "Damping"},
        {"String + reverb", "A string into a reverb.", "Structure: stiffness", "Brightness", "Damping"},
    };
    int k = -1;
    for (uint32_t i = 0; i < p->num_params; i++)
        if (!strcmp(p->params[i].name, "model"))
            k = (int)i;
    if (k < 0)
        return;
    bool pl = n == "macro_osc";
    const M *tab = pl ? plaits : rings;
    int count = pl ? 24 : 6;
    std::ofstream f(dir + "/models.json");
    f << "{\n  \"plugin\": \"" << n << "\",\n  \"port\": \"model\",\n";
    if (pl)
        f << "  \"macros\": [\"harmonics\", \"timbre\", \"morph\"],\n";
    else
        f << "  \"macros\": [\"structure\", \"brightness\", \"damping\"],\n";
    f << "  \"models\": [\n";
    for (int v = 0; v < count; v++) {
        char sh[48] = "";
        p->param_str(mem, (uint32_t)k, (float)v, sh, sizeof sh);
        const M &m = tab[v];
        f << "    {\"value\": " << v << ", \"name\": \"" << esc(m.name) << "\", \"short\": \"" << esc(sh)
          << "\", \"desc\": \"" << esc(m.desc) << "\", \"params\": {";
        if (pl)
            f << "\"harmonics\": \"" << esc(m.h) << "\", \"timbre\": \"" << esc(m.t) << "\", \"morph\": \"" << esc(m.m)
              << "\"";
        else
            f << "\"structure\": \"" << esc(m.h) << "\", \"brightness\": \"" << esc(m.t) << "\", \"damping\": \""
              << esc(m.m) << "\", \"position\": \"Excitation position\"";
        f << "}}" << (v + 1 < count ? "," : "") << "\n";
    }
    f << "  ]\n}\n";
}

static void write_bundle(const amyx_dsp_plugin_t *p, const std::string &out)
{
    std::string n = lv2_name(p->name), dir = out + "/" + n + ".lv2", uri = kLv2UriBase + n;
    mkdir(out.c_str(), 0755);
    mkdir(dir.c_str(), 0755);
    // an instance for param_str/get_param (labels, scale points, presets)
    SlotHost h(48000.0f, 32);
    h.add(p, "0");
    void *mem = h.slot(0).mem;
    amyx_lv2_layout_t L;
    amyx_lv2_layout(p, mem, &L);
    bool presets = p->num_presets && p->load_preset && p->get_param;
    {
        std::ofstream f(dir + "/manifest.ttl");
        f << "@prefix lv2: <http://lv2plug.in/ns/lv2core#> .\n@prefix rdfs: <http://www.w3.org/2000/01/rdf-schema#> .\n"
             "@prefix pset: <http://lv2plug.in/ns/ext/presets#> .\n\n";
        f << "<" << uri << ">\n    a lv2:Plugin ;\n    lv2:binary <" << n << ".so> ;\n    rdfs:seeAlso <" << n << ".ttl> .\n";
        for (uint32_t k = 0; presets && k < p->num_presets; k++)
            f << "\n<" << uri << "#preset_" << k << ">\n    a pset:Preset ;\n    lv2:appliesTo <" << uri
              << "> ;\n    rdfs:seeAlso <presets.ttl> .\n";
    }
    std::ofstream f(dir + "/" + n + ".ttl");
    f << "@prefix atom: <http://lv2plug.in/ns/ext/atom#> .\n"
         "@prefix bufsz: <http://lv2plug.in/ns/ext/buf-size#> .\n"
         "@prefix doap: <http://usefulinc.com/ns/doap#> .\n"
         "@prefix foaf: <http://xmlns.com/foaf/0.1/> .\n"
         "@prefix lv2: <http://lv2plug.in/ns/lv2core#> .\n"
         "@prefix midi: <http://lv2plug.in/ns/ext/midi#> .\n"
         "@prefix opts: <http://lv2plug.in/ns/ext/options#> .\n"
         "@prefix pg: <http://lv2plug.in/ns/ext/port-groups#> .\n"
         "@prefix pprops: <http://lv2plug.in/ns/ext/port-props#> .\n"
         "@prefix rdf: <http://www.w3.org/1999/02/22-rdf-syntax-ns#> .\n"
         "@prefix rdfs: <http://www.w3.org/2000/01/rdf-schema#> .\n"
         "@prefix time: <http://lv2plug.in/ns/ext/time#> .\n"
         "@prefix units: <http://lv2plug.in/ns/extensions/units#> .\n"
         "@prefix urid: <http://lv2plug.in/ns/ext/urid#> .\n"
         "@prefix work: <http://lv2plug.in/ns/ext/worker#> .\n\n";
    // groups (in order of first appearance), the stereo groups, and the meters
    std::vector<std::string> groups;
    for (uint32_t i = 0; i < p->num_params; i++) {
        std::string g = p->params[i].group ? p->params[i].group : "";
        if (!g.empty() && std::find(groups.begin(), groups.end(), g) == groups.end())
            groups.push_back(g);
    }
    for (auto &g : groups)
        f << "<" << uri << "#" << group_sym(g) << ">\n    a pg:Group ;\n    lv2:symbol \"" << group_sym(g)
          << "\" ;\n    rdfs:label \"" << esc(g) << "\" .\n\n";
    if (L.in_l >= 0)
        f << "<" << uri << "#g_in>\n    a pg:StereoGroup, pg:InputGroup ;\n    lv2:symbol \"g_in\" ;\n    rdfs:label \"Audio In\" .\n\n";
    f << "<" << uri << "#g_out>\n    a pg:StereoGroup, pg:OutputGroup ;\n    lv2:symbol \"g_out\" ;\n    rdfs:label \"Audio Out\" .\n\n";
    f << "<" << uri << "#g_meters>\n    a pg:Group ;\n    lv2:symbol \"g_meters\" ;\n    rdfs:label \"Meters\" .\n\n";
    // the plugin
    uint32_t maj = p->version >> 16, mi = (p->version >> 8) & 255, pa = p->version & 255;
    f << "<" << uri << ">\n    a lv2:Plugin, " << lv2_class(p, n) << " ;\n";
    f << "    doap:name \"" << esc(pretty(n)) << "\" ;\n";
    f << "    rdfs:comment \"" << esc(p->description ? p->description : "") << "\" ;\n";
    if (p->license && !strcmp(p->license, "MIT"))
        f << "    doap:license <http://opensource.org/licenses/mit> ;\n";
    f << "    doap:maintainer [ foaf:name \"AMYboard DSP\" ; foaf:homepage <https://github.com/hjanetzek/amyboard> ] ;\n";
    f << "    lv2:minorVersion " << 2 * maj << " ;\n    lv2:microVersion " << mi * 100 + pa << " ;\n";
    f << "    lv2:requiredFeature urid:map ;\n";
    f << "    lv2:optionalFeature lv2:hardRTCapable, opts:options" << (p->background ? ", work:schedule" : "") << " ;\n";
    f << "    opts:supportedOption bufsz:maxBlockLength ;\n";
    if (p->background)
        f << "    lv2:extensionData work:interface ;\n";
    f << "    lv2:port ";
    std::vector<std::string> ports(L.n_ports);
    auto ctl = [&](uint32_t i, bool out) {
        const amyx_dsp_param_t &q = p->params[i];
        std::ostringstream s;
        std::string sym = out ? std::string("mon_") + q.name : q.name;
        s << "[\n        a lv2:" << (out ? "OutputPort" : "InputPort") << ", lv2:ControlPort ;\n";
        s << "        lv2:index " << L.param_port[i] << " ;\n        lv2:symbol \"" << sym << "\" ;\n";
        s << "        lv2:name \"" << esc(label_of(q.name)) << "\" ;\n";
        s << "        lv2:default " << fnum(q.def) << " ;\n        lv2:minimum " << fnum(q.min) << " ;\n        lv2:maximum "
          << fnum(q.max) << " ;\n";
        if (q.group && *q.group)
            s << "        pg:group <" << uri << "#" << group_sym(q.group) << "> ;\n";
        if (const char *u = unit_of(q.unit))
            s << "        units:unit " << u << " ;\n";
        if (q.flags & AMYX_DSP_PARAM_LOG)
            s << "        lv2:portProperty pprops:logarithmic ;\n";
        if (q.flags & AMYX_DSP_PARAM_STEPPED) {
            s << "        lv2:portProperty lv2:integer, lv2:enumeration ;\n";
            for (int v = (int)std::ceil(q.min); v <= (int)std::floor(q.max) && v - (int)q.min < 256; v++) {
                char b[64] = "";
                if (p->param_str)
                    p->param_str(mem, i, (float)v, b, sizeof b);
                if (!*b)
                    snprintf(b, sizeof b, "%d", v);
                s << "        lv2:scalePoint [ rdfs:label \"" << esc(b) << "\" ; rdf:value " << v << " ] ;\n";
            }
        }
        std::string r = s.str();
        r.erase(r.size() - 2);   // the last " ;\n"
        r += "\n    ]";
        return r;
    };
    for (uint32_t i = 0; i < p->num_params; i++)
        if (L.param_port[i] >= 0)
            ports[(size_t)L.param_port[i]] = ctl(i, (p->params[i].flags & AMYX_DSP_PARAM_OUTPUT) != 0);
    auto simple = [&](int idx, const std::string &body) {
        if (idx >= 0)
            ports[(size_t)idx] = "[\n" + body + "\n    ]";
    };
    if (L.midi_in >= 0)
        simple(L.midi_in, "        a lv2:InputPort, atom:AtomPort ;\n        atom:bufferType atom:Sequence ;\n"
                          "        atom:supports midi:MidiEvent, time:Position ;\n        lv2:designation lv2:control ;\n"
                          "        lv2:index " + std::to_string(L.midi_in) +
                              " ;\n        lv2:symbol \"midi_in\" ;\n        lv2:name \"MIDI In\"");
    auto audio = [&](int idx, bool in, bool left) {
        std::string sym = std::string(in ? "in_" : "out_") + (left ? "l" : "r");
        simple(idx, std::string("        a lv2:") + (in ? "InputPort" : "OutputPort") + ", lv2:AudioPort ;\n        lv2:index " +
                        std::to_string(idx) + " ;\n        lv2:symbol \"" + sym + "\" ;\n        lv2:name \"" +
                        (in ? "In " : "Out ") + (left ? "L" : "R") + "\" ;\n        pg:group <" + uri + (in ? "#g_in" : "#g_out") +
                        "> ;\n        lv2:designation pg:" + (left ? "left" : "right"));
    };
    audio(L.in_l, true, true);
    audio(L.in_r, true, false);
    audio(L.out_l, false, true);
    audio(L.out_r, false, false);
    if (L.bend_range >= 0)
        simple(L.bend_range, "        a lv2:InputPort, lv2:ControlPort ;\n        lv2:index " + std::to_string(L.bend_range) +
                                 " ;\n        lv2:symbol \"bend_range\" ;\n        lv2:name \"Bend Range\" ;\n"
                                 "        lv2:default 2.0 ;\n        lv2:minimum 0.0 ;\n        lv2:maximum 24.0 ;\n"
                                 "        units:unit units:semitone12TET ;\n        lv2:portProperty lv2:integer");
    auto meter = [&](int idx, const char *sym, const char *name) {
        simple(idx, std::string("        a lv2:OutputPort, lv2:ControlPort ;\n        lv2:index ") + std::to_string(idx) +
                        " ;\n        lv2:symbol \"" + sym + "\" ;\n        lv2:name \"" + name +
                        "\" ;\n        lv2:default -60.0 ;\n        lv2:minimum -60.0 ;\n        lv2:maximum 6.0 ;\n"
                        "        units:unit units:db ;\n        pg:group <" + uri + "#g_meters>");
    };
    meter(L.mon_in_l, "mon_in_l", "In L");
    meter(L.mon_in_r, "mon_in_r", "In R");
    meter(L.mon_out_l, "mon_out_l", "Out L");
    meter(L.mon_out_r, "mon_out_r", "Out R");
    if (L.latency >= 0)
        simple(L.latency, "        a lv2:OutputPort, lv2:ControlPort ;\n        lv2:index " + std::to_string(L.latency) +
                              " ;\n        lv2:symbol \"latency\" ;\n        lv2:name \"Latency\" ;\n"
                              "        lv2:designation lv2:latency ;\n        lv2:portProperty lv2:reportsLatency, lv2:integer ;\n"
                              "        lv2:minimum 0.0 ;\n        lv2:maximum 4096.0 ;\n        units:unit units:frame");
    for (size_t k = 0; k < ports.size(); k++)
        f << ports[k] << (k + 1 < ports.size() ? ", " : " .\n");
    f.close();
    // presets: the port values after load_preset (get_param), route excluded (not a port)
    if (presets) {
        std::ofstream ps(dir + "/presets.ttl");
        ps << "@prefix lv2: <http://lv2plug.in/ns/lv2core#> .\n@prefix pset: <http://lv2plug.in/ns/ext/presets#> .\n"
              "@prefix rdfs: <http://www.w3.org/2000/01/rdf-schema#> .\n\n";
        for (uint32_t k = 0; k < p->num_presets; k++) {
            SlotHost hp(48000.0f, 32);
            hp.add(p, "0");
            p->load_preset(hp.slot(0).mem, k);
            ps << "<" << uri << "#preset_" << k << ">\n    a pset:Preset ;\n    lv2:appliesTo <" << uri
               << "> ;\n    rdfs:label \"" << esc(p->preset_name ? p->preset_name(k) : std::to_string(k)) << "\"";
            for (uint32_t i = 0; i < p->num_params; i++)
                if (L.param_port[i] >= 0 && !(p->params[i].flags & AMYX_DSP_PARAM_OUTPUT))
                    ps << " ;\n    lv2:port [ lv2:symbol \"" << p->params[i].name << "\" ; pset:value "
                       << fnum6(p->get_param(hp.slot(0).mem, i)) << " ]";
            ps << " .\n\n";
        }
    }
    if (n == "macro_osc" || n == "modal_res")
        write_models(dir, n, p, mem);
    printf("  %-14s -> %s (%u ports%s%s)\n", p->name, dir.c_str(), L.n_ports, presets ? ", presets" : "",
           (n == "macro_osc" || n == "modal_res") ? ", models.json" : "");
}

int cmd_lv2(const std::vector<std::string> &names, const std::string &out)
{
    if (out.empty())
        throw std::runtime_error("lv2: --out <dir>");
    std::vector<const amyx_dsp_plugin_t *> list;
    if (names.empty())
        list = registry();
    for (auto &nm : names) {
        const amyx_dsp_plugin_t *p = nullptr;
        for (auto *q : registry())
            if (nm == q->name || nm == lv2_name(q->name))
                p = q;
        if (!p)
            throw std::runtime_error("lv2: no plugin " + nm);
        list.push_back(p);
    }
    printf("LV2 bundles (URIs %s<name>):\n", kLv2UriBase);
    for (auto *p : list)
        write_bundle(p, out);
    return 0;
}

} // namespace amyx_dsp
