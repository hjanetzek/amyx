// lv2gen.cpp -- `amyx-dsp lv2 --out DIR [plugin...]`: the TTL of each plugin's LV2 bundle (4h).
// The ports follow host/lv2/amyx_lv2_layout.h, which the wrapper uses too.
// Writes DIR/<bundle>.lv2/{manifest.ttl,<bundle>.ttl[,presets.ttl][,models.json]}; the binary
// <bundle>.so (the wrapper + the plugin) is built by CMake into the same directory.
// SPDX-License-Identifier: MIT
#include "lv2gen.hpp"

#include "slot_host.hpp"

extern "C" {
#include "amyx_lv2_layout.h"
// generated registry.c: LV2 URI base / maintainer / homepage of the out-of-tree plugins that set
// their own (AMYX_LV2_URI_BASE ...), "" = the amyx default; ends with plugin == NULL
typedef struct {
    const amyx_dsp_plugin_t *plugin;
    const char *uri_base, *maintainer, *homepage, *name_prefix, *license_uri, *name;
} amyx_dsp_lv2_id_t;
extern const amyx_dsp_lv2_id_t amyx_dsp_lv2_ids[];
// generated registry.c: the LV2 variants (AMYX_LV2_VARIANTS; amyx_lv2_layout.h), plugin NULL ends
typedef struct {
    const amyx_dsp_plugin_t *plugin;
    const char *suffix, *name, *lv2_class;
    int no_audio_in;
    const char *fixed;
} amyx_dsp_lv2_variant_t;
extern const amyx_dsp_lv2_variant_t amyx_dsp_lv2_variants[];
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

const char *const kLv2UriBase = "https://github.com/hjanetzek/amyx/dsp/";

static const amyx_dsp_lv2_id_t *lv2_id(const amyx_dsp_plugin_t *p)
{
    for (const amyx_dsp_lv2_id_t *e = amyx_dsp_lv2_ids; e->plugin; e++)
        if (e->plugin == p)
            return e;
    return nullptr;
}

static std::string pick(const char *s, const char *def)
{
    return s && *s ? s : def;
}

// doap:license from the descriptor's SPDX id: amyx's own MIT URI, else the SPDX page of a common
// id; an explicit URI (AMYX_LV2_LICENSE_URI, e.g. for a LicenseRef-*) wins. "" = no doap:license.
static std::string license_uri(const amyx_dsp_plugin_t *p, const amyx_dsp_lv2_id_t *id)
{
    if (id && id->license_uri && *id->license_uri)
        return id->license_uri;
    if (!p->license)
        return "";
    std::string l = p->license;
    if (l == "MIT")
        return "http://opensource.org/licenses/mit";
    static const char *const spdx[] = {
        "0BSD", "Apache-2.0", "Artistic-2.0", "BSD-2-Clause", "BSD-3-Clause", "BSL-1.0", "CC0-1.0", "CC-BY-4.0",
        "CC-BY-SA-4.0", "GPL-2.0-only", "GPL-2.0-or-later", "GPL-3.0-only", "GPL-3.0-or-later", "ISC",
        "LGPL-2.1-only", "LGPL-2.1-or-later", "LGPL-3.0-only", "LGPL-3.0-or-later", "MIT-0", "MPL-2.0",
        "Unlicense", "Zlib", "AGPL-3.0-only", "AGPL-3.0-or-later"};
    // deprecated short forms: GPL-3.0, GPL-3.0+ ...
    static const std::map<std::string, std::string> old = {
        {"GPL-2.0", "GPL-2.0-only"}, {"GPL-2.0+", "GPL-2.0-or-later"}, {"GPL-3.0", "GPL-3.0-only"},
        {"GPL-3.0+", "GPL-3.0-or-later"}, {"LGPL-2.1", "LGPL-2.1-only"}, {"LGPL-2.1+", "LGPL-2.1-or-later"},
        {"LGPL-3.0", "LGPL-3.0-only"}, {"LGPL-3.0+", "LGPL-3.0-or-later"}};
    auto o = old.find(l);
    if (o != old.end())
        l = o->second;
    for (const char *s : spdx)
        if (l == s)
            return "https://spdx.org/licenses/" + l + ".html";
    return "";
}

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

// the LV2 doap:name: AMYX_LV2_NAME (whole), else "<prefix> <display_name>" (API v10), else
// "<prefix> <words of the id>" (not cut: label_of's 10 characters are for params)
static std::string pretty(const std::string &n, const char *prefix, const amyx_dsp_plugin_t *p = nullptr,
                          const char *whole = nullptr)
{
    if (whole && *whole)
        return whole;
    static const std::map<std::string, std::string> fixed = {
        {"biquad_eq", "Biquad EQ"}, {"am_reverb", "Plate Reverb"}, {"macro_osc", "Macro Oscillator"},
        {"modal_res", "Modal Resonator"}, {"gain", "Gain"}};
    std::string pre = prefix && *prefix ? prefix : "AMYX";
    if (p && p->api_version >= 10 && p->display_name && *p->display_name)
        return pre + " " + p->display_name;
    auto it = fixed.find(n);
    if (it != fixed.end())
        return pre + " " + it->second;
    std::string r;
    bool up = true;
    for (char c : n) {
        if (c == '_') {
            r += ' ';
            up = true;
        } else {
            r += up ? (char)toupper((unsigned char)c) : c;
            up = false;
        }
    }
    return pre + " " + r;
}

// rdfs:comment per param (4h; a generator side table: LV2/UI text, no descriptor field).
// Keys: "<lv2 name>.<param>", '#' in the param matches one digit (band#_q).
static const char *param_comment(const std::string &n, const std::string &param)
{
    static const std::pair<const char *, const char *> tab[] = {
        {"am_reverb.mix", "Dry/wet balance: 0 = dry, 1 = only the reverb."},
        {"am_reverb.time", "Tank feedback gain, applied in both halves of the loop (gain per loop = time^2). "
                           "The value label shows the RT60 estimate; long tails come out somewhat shorter."},
        {"am_reverb.diffusion", "Allpass gain of the input and tank diffusers: higher = denser, smoother onsets."},
        {"am_reverb.lowpass", "Damping: a one-pole low pass inside the tank. 1 = open (no damping); lower = darker, "
                              "with highs decaying faster than lows."},
        {"am_reverb.input", "Input gain into the tank."},
        {"biquad_eq.band#_type", "Filter type of the band: peak, low/high shelf, low/high pass."},
        {"biquad_eq.band#_freq", "Center (peak), corner (shelf) or cutoff (low/high pass) frequency."},
        {"biquad_eq.band#_gain", "Gain of a peak or shelf band; ignored for low/high pass."},
        {"biquad_eq.band#_q", "Peak: bandwidth (higher = narrower). Shelves: the slope (0.7071 = slope 1, higher "
                              "= steeper with overshoot). Low/high pass: resonance (0.7071 = Butterworth)."},
        {"biquad_eq.out_gain", "Output gain after the four bands."},
        {"macro_osc.model", "Synthesis model; harmonics/timbre/morph change meaning per model (models.json)."},
        {"macro_osc.harmonics", "First macro; its meaning depends on the model."},
        {"macro_osc.timbre", "Second macro; its meaning depends on the model. Modulated by the envelope "
                             "(timbre_mod)."},
        {"macro_osc.morph", "Third macro; its meaning depends on the model. Modulated by the envelope (morph_mod)."},
        {"macro_osc.coarse", "Transposition in semitones."},
        {"macro_osc.decay", "Decay of the internal envelope and low-pass gate."},
        {"macro_osc.lpg_color", "Low-pass gate response: 0 = VCA only, 1 = VCA and filter."},
        {"macro_osc.level", "Output level."},
        {"macro_osc.fm_amount", "Frequency modulation by the internal envelope."},
        {"macro_osc.timbre_mod", "Envelope modulation of timbre (bipolar)."},
        {"macro_osc.morph_mod", "Envelope modulation of morph (bipolar)."},
        {"macro_osc.env_mode", "How notes trigger the envelope and low-pass gate."},
        {"macro_osc.cv1_dest", "Destination of cv_in_1: off, timbre, morph, FM (1 V/oct), harmonics or level; "
                               "+-5 V = the full range. Timbre/morph/FM CV replaces the envelope modulation, scaled by "
                               "timbre_mod/morph_mod/fm_amount."},
        {"macro_osc.cv2_dest", "Destination of cv_in_2, as cv1_dest."},
        {"modal_res.structure", "Model-dependent: material and inharmonicity (modal), chord spread (sympathetic), "
                                "stiffness (string), frequency ratio (FM voice); see models.json."},
        {"modal_res.brightness", "Brightness of the resonance: more high partials."},
        {"modal_res.damping", "Damping: how long the resonance rings (0 = short, 1 = long)."},
        {"modal_res.position", "Excitation position along the string/object: changes the spectrum (comb filter)."},
        {"modal_res.model", "Resonator model; structure/brightness/damping change meaning per model (models.json). "
                            "A change is prepared in the background and crossfades in ~64 ms later."},
        {"modal_res.polyphony", "Voices: 1, 2 or 4 (and 8, 16 in the 16-voice host builds). More voices let notes "
                                "ring on; up to 4 they share the module's 64 modes (fewer each), beyond 4 every "
                                "voice has voice_modes modes. Changes like model (background, ~64 ms)."},
        {"modal_res.chord", "Chord of the quantized sympathetic strings (model Symp. Q; no effect on the others). "
                            "With 4 or more voices the entries are two-note intervals (-Oct, M2, m3, M3, 4th, 5th, M6, m7, "
                            "M7, Oct, +-Oct) instead of these chords."},
        {"modal_res.stereo", "The module's two outputs are odd/even partials (one voice) or odd/even voices. "
                             "Odd/Even: odd -> L, even -> R; Mono: their sum on both; Auto: mono for one voice of "
                             "Modal and FM Voice (whose even partials vanish at position 0.5), else odd/even."},
        {"modal_res.coarse", "Transposition in semitones; without notes, the pitch."},
        {"modal_res.note_mode", "Mono: the newest held note sets the pitch (the module). Poly: every note-on strums a "
                                "voice of its own (with polyphony 2 or more), its velocity setting the internal exciter's level."},
        {"modal_res.exciter", "What excites the resonator: In L, the mean of In L and R, or the internal exciter "
                              "(plays from notes alone)."},
        {"modal_res.strum", "What strikes the resonator: note-ons, or onsets detected in the input (no MIDI needed)."},
        {"modal_res.input_gain", "Gain of the exciter input (clipped at full scale)."},
        {"modal_res.level", "Output level."},
    };
    for (auto &e : tab) {
        std::string k = e.first;
        size_t dot = k.find('.');
        if (k.substr(0, dot) != n)
            continue;
        std::string pat = k.substr(dot + 1);
        if (pat.size() != param.size())
            continue;
        bool ok = true;
        for (size_t c = 0; c < pat.size() && ok; c++)
            ok = pat[c] == '#' ? isdigit((unsigned char)param[c]) != 0 : pat[c] == param[c];
        if (ok)
            return e.second;
    }
    return nullptr;
}

// enumeration labels that differ in the LV2 build (the board's labels name board busses)
static const char *scale_label(const std::string &n, const char *param, int v)
{
    if (n == "modal_res" && !strcmp(param, "exciter")) {
        static const char *const l[3] = {"In L", "In L+R", "Internal"};
        return v >= 0 && v < 3 ? l[v] : nullptr;
    }
    return nullptr;
}

static const char *lv2_class(const amyx_dsp_plugin_t *p, const std::string &n)
{
    // modal_res: an effect, not an instrument. Zynthian (zynthian_lv2.get_plugin_type) makes an
    // InstrumentPlugin a "MIDI Synth", and a synth slot never gets the chain's audio input (only
    // "Special" engines do), so the exciter input would stay unconnected. As an audio effect it
    // gets the chain's audio (an audio input chain, or a synth before it, e.g. macro_osc), and
    // with strum = onsets and coarse it plays without MIDI; notes arrive through a MIDI tool in
    // the chain. "Simulator": a physical model of resonating bodies.
    if (n == "modal_res")
        return "lv2:SimulatorPlugin";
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

// models.json (4h): per-model names, banks and macro meanings, for the widgets. Format:
//   {"plugin", "port": "model", "macros": [3 or 4 port symbols],
//    "banks": [{"id", "name", "first", "count"}...],
//    "models": [{"value", "bank" (id), "name", "short" (the scale point label, <= 10), "desc",
//                "params": {<macro>: {"short" (<= 12), "text"}}}...]}
static void write_models(const std::string &dir, const std::string &n, const amyx_dsp_plugin_t *p, void *mem)
{
    struct Mac {
        const char *sh, *text;
    };
    struct M {
        const char *name, *desc;
        Mac mac[3];
    };
    struct Bank {
        const char *id, *name;
        int first, count;
    };
    static const M plaits[24] = {
        {"Virtual analog + VCF", "A classic oscillator into a resonant filter.",
         {{"Resonance", "Filter resonance and character"}, {"Cutoff", "Filter cutoff"}, {"Waveform", "Waveform"}}},
        {"Phase distortion", "Casio-style phase distortion of a sine.",
         {{"Dist Freq", "Distortion frequency"}, {"Dist Amount", "Distortion amount"}, {"Asymmetry", "Distortion asymmetry"}}},
        {"Six-op FM, bank A", "A six-operator FM voice; patches from bank A.",
         {{"Patch", "Patch (of 32)"}, {"Mod Level", "Modulator level"}, {"Env Stretch", "Envelope time stretch"}}},
        {"Six-op FM, bank B", "A six-operator FM voice; patches from bank B.",
         {{"Patch", "Patch (of 32)"}, {"Mod Level", "Modulator level"}, {"Env Stretch", "Envelope time stretch"}}},
        {"Six-op FM, bank C", "A six-operator FM voice; patches from bank C.",
         {{"Patch", "Patch (of 32)"}, {"Mod Level", "Modulator level"}, {"Env Stretch", "Envelope time stretch"}}},
        {"Wave terrain", "A path traced across a 2D wave surface.",
         {{"Terrain", "Terrain"}, {"Path Radius", "Path radius"}, {"Path Offset", "Path offset"}}},
        {"String machine", "A divide-down string/organ ensemble with chorus.",
         {{"Chord", "Chord"}, {"Chorus/Filt", "Chorus and filter"}, {"Organ/String", "Organ/strings blend"}}},
        {"Chiptune", "Square waves with arpeggios, as old sound chips.",
         {{"Chord", "Chord"}, {"Arpeggio", "Arpeggio and inversion"}, {"PW/Envelope", "Pulse width and envelope"}}},
        {"Virtual analog", "Two detuned classic waveforms.",
         {{"Detune", "Detune between the waves"}, {"Pulse Width", "Pulse width"}, {"Saw Shape", "Saw shape and sync"}}},
        {"Waveshaping", "A triangle through a waveshaper and folder.",
         {{"Shaper", "Waveshaper curve"}, {"Fold", "Wavefolding amount"}, {"Asymmetry", "Waveform asymmetry"}}},
        {"Two-op FM", "Two sine operators with feedback.",
         {{"Ratio", "Frequency ratio"}, {"Mod Index", "Modulation index"}, {"Feedback", "Feedback"}}},
        {"Granular formant", "Formant synthesis from windowed sine grains.",
         {{"Ratio", "Formant frequency ratio"}, {"Formant", "Formant frequency"}, {"Width", "Formant width and shape"}}},
        {"Additive", "A sum of harmonics with a movable spectral bump.",
         {{"Bumps", "Number of bumps"}, {"Harmonic", "Most prominent harmonic"}, {"Bump Shape", "Bump shape"}}},
        {"Wavetable", "8x8 wavetables, smoothly interpolated.", {{"Bank", "Bank"}, {"Row", "Row"}, {"Column", "Column"}}},
        {"Chords", "Four-note chords of a selectable type.",
         {{"Chord Type", "Chord type"}, {"Inversion", "Inversion and transposition"}, {"Waveform", "Waveform"}}},
        {"Speech", "Vowel, phoneme and word synthesis.",
         {{"Mode", "Synthesis mode"}, {"Species", "Species (formant shift)"}, {"Segment", "Phoneme or word segment"}}},
        {"Swarm", "Eight sawtooth waves, independently drifting.",
         {{"Detune", "Detune"}, {"Density", "Grain density"}, {"Overlap", "Grain overlap"}}},
        {"Filtered noise", "Clocked noise through a resonant filter.",
         {{"Filter Mode", "Filter mode"}, {"Clock/Cutoff", "Clock and cutoff"}, {"Resonance", "Resonance"}}},
        {"Particle noise", "Dust through resonant filters.",
         {{"Randomness", "Frequency randomness"}, {"Density", "Particle density"}, {"Filter", "Filter type and resonance"}}},
        {"Inharmonic string", "A plucked string model.",
         {{"Inharmonic", "Inharmonicity and material"}, {"Brightness", "Excitation brightness"}, {"Decay", "Decay"}}},
        {"Modal resonator", "A struck object of tuned modes.",
         {{"Material", "Material and inharmonicity"}, {"Brightness", "Excitation brightness"}, {"Decay", "Decay"}}},
        {"Bass drum", "An analog-style kick.",
         {{"Attack/Drive", "Attack sharpness and drive"}, {"Brightness", "Brightness"}, {"Decay", "Decay"}}},
        {"Snare drum", "An analog-style snare.",
         {{"Harm/Noise", "Harmonics vs noise"}, {"Drum Modes", "Drum mode balance"}, {"Decay", "Decay"}}},
        {"Hi-hat", "Metallic noise through a high pass.",
         {{"Metal/Noise", "Metallic vs noise"}, {"High Pass", "High-pass cutoff"}, {"Decay", "Decay"}}},
    };
    static const Bank plaits_banks[3] = {
        {"extended", "Extended", 0, 8}, {"classic", "Classic", 8, 8}, {"noise_drums", "Noise & Drums", 16, 8}};
    static const M rings[6] = {
        {"Modal", "A bank of tuned resonant modes, excited by the input.",
         {{"Material", "Structure: material and inharmonicity"}, {"Brightness", "Brightness"}, {"Damping", "Damping"}}},
        {"Sympathetic strings", "Strings tuned to a chord, ringing along.",
         {{"Chord Spread", "Structure: chord spread (and string stiffness)"}, {"Brightness", "Brightness"}, {"Damping", "Damping"}}},
        {"String", "An inharmonic string (Karplus-Strong with dispersion).",
         {{"Stiffness", "Structure: stiffness"}, {"Brightness", "Brightness"}, {"Damping", "Damping"}}},
        {"FM voice", "A two-operator FM voice following the input envelope.",
         {{"Ratio", "Structure: frequency ratio"}, {"Mod Index", "Brightness: modulation index"}, {"Decay", "Damping: decay"}}},
        {"Sympathetic, quantized", "Sympathetic strings tuned to the chord selected by the chord port.",
         {{"Stiffness", "Structure: string stiffness (inharmonicity); the chord comes from the chord port"},
          {"Brightness", "Brightness"}, {"Damping", "Damping"}}},
        {"String + reverb", "A string into a reverb.",
         {{"Stiffness", "Structure: stiffness"}, {"Brightness", "Brightness"}, {"Damping", "Damping"}}},
    };
    static const Bank rings_banks[2] = {{"basic", "Basic", 0, 3}, {"extended", "Extended", 3, 3}};
    int k = -1;
    for (uint32_t i = 0; i < p->num_params; i++)
        if (!strcmp(p->params[i].name, "model"))
            k = (int)i;
    if (k < 0)
        return;
    bool pl = n == "macro_osc";
    const M *tab = pl ? plaits : rings;
    const Bank *banks = pl ? plaits_banks : rings_banks;
    int count = pl ? 24 : 6, nbanks = pl ? 3 : 2;
    static const char *const pl_mac[3] = {"harmonics", "timbre", "morph"};
    static const char *const ri_mac[3] = {"structure", "brightness", "damping"};
    const char *const *mac = pl ? pl_mac : ri_mac;
    std::ofstream f(dir + "/models.json");
    f << "{\n  \"plugin\": \"" << n << "\",\n  \"port\": \"model\",\n  \"macros\": [\"" << mac[0] << "\", \"" << mac[1]
      << "\", \"" << mac[2] << "\"" << (pl ? "" : ", \"position\"") << "],\n  \"banks\": [\n";
    for (int b = 0; b < nbanks; b++)
        f << "    {\"id\": \"" << banks[b].id << "\", \"name\": \"" << esc(banks[b].name) << "\", \"first\": " << banks[b].first
          << ", \"count\": " << banks[b].count << "}" << (b + 1 < nbanks ? "," : "") << "\n";
    f << "  ],\n  \"models\": [\n";
    for (int v = 0; v < count; v++) {
        char sh[48] = "";
        p->param_str(mem, (uint32_t)k, (float)v, sh, sizeof sh);
        const M &m = tab[v];
        const char *bank = "";
        for (int b = 0; b < nbanks; b++)
            if (v >= banks[b].first && v < banks[b].first + banks[b].count)
                bank = banks[b].id;
        f << "    {\"value\": " << v << ", \"bank\": \"" << bank << "\", \"name\": \"" << esc(m.name) << "\", \"short\": \""
          << esc(sh) << "\", \"desc\": \"" << esc(m.desc) << "\",\n     \"params\": {";
        for (int j = 0; j < 3; j++) {
            if (strlen(m.mac[j].sh) > 12)
                throw std::runtime_error(std::string("models.json: macro label > 12: ") + m.mac[j].sh);
            f << (j ? ", " : "") << "\"" << mac[j] << "\": {\"short\": \"" << esc(m.mac[j].sh) << "\", \"text\": \""
              << esc(m.mac[j].text) << "\"}";
        }
        if (!pl) {
            // position: what part.cc does with patch.position per model
            static const Mac pos[6] = {
                {"Position", "Excitation position (0.5: odd modes only)"},
                {"Position", "Excitation position"},
                {"Position", "Pluck/excitation position"},
                {"Feedback", "Position: FM feedback amount"},
                {"Position", "Excitation position"},
                {"Position", "Excitation position and the stereo crossfade of the reverb"},
            };
            f << ", \"position\": {\"short\": \"" << pos[v].sh << "\", \"text\": \"" << esc(pos[v].text) << "\"}";
        }
        f << "}}" << (v + 1 < count ? "," : "") << "\n";
    }
    f << "  ]\n}\n";
}

static void write_bundle(const amyx_dsp_plugin_t *p, const std::string &out, bool cv_params)
{
    const amyx_dsp_lv2_id_t *id = lv2_id(p);
    std::string n = lv2_name(p->name), dir = out + "/" + n + ".lv2",
                uri = pick(id ? id->uri_base : nullptr, kLv2UriBase) + n;
    mkdir(out.c_str(), 0755);
    mkdir(dir.c_str(), 0755);
    // an instance for param_str/get_param (labels, scale points, presets)
    SlotHost h(48000.0f, 32);
    h.data_dir = "/dev/null/amyx-lv2gen";   // API v10: no user data at generation (RUNTIME_LABELS get no labels)
    h.quiet_status = true;
    h.add(p, "0");
    void *mem = h.slot(0).mem;
    amyx_lv2_layout_t L;
    amyx_lv2_layout(p, mem, cv_params ? 1 : 0, &L);
    bool presets = p->num_presets && p->load_preset && p->get_param;
    std::vector<amyx_lv2_variant_t> vars;   // generated registry.c: AMYX_LV2_VARIANTS
    for (const amyx_dsp_lv2_variant_t *e = amyx_dsp_lv2_variants; e->plugin; e++)
        if (e->plugin == p) {
            vars.push_back({e->suffix, e->name, e->lv2_class, e->no_audio_in, e->fixed});
            std::string fx = e->fixed ? e->fixed : "";   // every fixed param must exist
            for (size_t a = 0; a < fx.size();) {
                size_t eq = fx.find('=', a), cm = fx.find(',', a);
                std::string pn = fx.substr(a, eq - a);
                bool ok = false;
                for (uint32_t i = 0; i < p->num_params; i++)
                    ok |= pn == p->params[i].name && !(p->params[i].flags & AMYX_DSP_PARAM_OUTPUT);
                if (!ok)
                    throw std::runtime_error(std::string("lv2: variant ") + p->name + "_" + e->suffix + ": no input param '" +
                                             pn + "' to fix");
                a = cm == std::string::npos ? fx.size() : cm + 1;
            }
        }
    {
        std::ofstream f(dir + "/manifest.ttl");
        f << "@prefix lv2: <http://lv2plug.in/ns/lv2core#> .\n@prefix rdfs: <http://www.w3.org/2000/01/rdf-schema#> .\n"
             "@prefix pset: <http://lv2plug.in/ns/ext/presets#> .\n\n";
        f << "<" << uri << ">\n    a lv2:Plugin ;\n    lv2:binary <" << n << ".so> ;\n    rdfs:seeAlso <" << n << ".ttl> .\n";
        for (const auto &v : vars)   // variants: the same binary (lv2_descriptor(1..)), their own TTL
            f << "\n<" << uri << "_" << v.suffix << ">\n    a lv2:Plugin ;\n    lv2:binary <" << n << ".so> ;\n    rdfs:seeAlso <"
              << n << "_" << v.suffix << ".ttl> .\n";
        for (uint32_t k = 0; presets && k < p->num_presets; k++)
            f << "\n<" << uri << "#preset_" << k << ">\n    a pset:Preset ;\n    lv2:appliesTo <" << uri
              << "> ;\n    rdfs:seeAlso <presets.ttl> .\n";
    }
    // one plugin's TTL: the base plugin (var NULL) or a variant (amyx_lv2_variant_t: its own URI,
    // class, name, ports), all in this bundle
    auto write_ttl = [&](const std::string &uri, const std::string &tname, const amyx_lv2_layout_t &L,
                         const amyx_lv2_variant_t *var) {
        std::ofstream f(dir + "/" + tname + ".ttl");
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
            if (L.param_port[i] < 0)
                continue;   // no port (route, board-CV-only): no group for it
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
        // the wrapper's own controls (bend_range): a fixed "Setup" group; "Host Setup" (g_host_setup)
        // when the plugin has a "Setup" group itself, so its <= 4 params per group stay its own
        std::string setup_sym = "g_setup", setup_label = "Setup";
        if (std::find_if(groups.begin(), groups.end(), [](const std::string &g) { return group_sym(g) == "g_setup"; }) != groups.end()) {
            setup_sym = "g_host_setup";
            setup_label = "Host Setup";
        }
        if (L.bend_range >= 0 || L.mpe_bend_range >= 0)
            f << "<" << uri << "#" << setup_sym << ">\n    a pg:Group ;\n    lv2:symbol \"" << setup_sym
              << "\" ;\n    rdfs:label \"" << setup_label << "\" .\n\n";
        f << "<" << uri << "#g_meters>\n    a pg:Group ;\n    lv2:symbol \"g_meters\" ;\n    rdfs:label \"Meters\" .\n\n";
        if (L.cv_in[0] >= 0 || L.cv_out[0] >= 0)
            f << "<" << uri << "#g_cv>\n    a pg:Group ;\n    lv2:symbol \"g_cv\" ;\n    rdfs:label \"CV\" .\n\n";
        // the plugin
        uint32_t maj = p->version >> 16, mi = (p->version >> 8) & 255, pa = p->version & 255;
        f << "<" << uri << ">\n    a lv2:Plugin, " << (var && var->lv2_class && *var->lv2_class ? std::string(var->lv2_class) : lv2_class(p, n)) << " ;\n";
        f << "    doap:name \"" << esc(var && var->name && *var->name ? std::string(var->name) : pretty(n, id ? id->name_prefix : nullptr, p, id ? id->name : nullptr)) << "\" ;\n";
        f << "    rdfs:comment \"" << esc(p->description ? p->description : "") << "\" ;\n";
        std::string lic = license_uri(p, id);
        if (!lic.empty())
            f << "    doap:license <" << lic << "> ;\n";
        else
            fprintf(stderr, "amyx-lv2gen: %s: no doap:license for license \"%s\" (an SPDX id, or AMYX_LV2_LICENSE_URI)\n",
                    p->name, p->license ? p->license : "");
        f << "    doap:maintainer [ foaf:name \"" << esc(pick(id ? id->maintainer : nullptr, "AMYX")) << "\" ; foaf:homepage <"
          << pick(id ? id->homepage : nullptr, "https://github.com/hjanetzek/amyx") << "> ] ;\n";
        f << "    lv2:minorVersion " << 2 * maj << " ;\n    lv2:microVersion " << mi * 100 + pa << " ;\n";
        f << "    lv2:requiredFeature urid:map ;\n";
        f << "    lv2:optionalFeature lv2:hardRTCapable, opts:options" << (p->background ? ", work:schedule" : "")
          << (p->init_ex ? ", <http://lv2plug.in/ns/ext/log#log>" : "") << " ;\n";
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
            const amyx_dsp_param_info_t *pi = amyx_dsp_param_info(p, i);   // API v8 labels
            s << "        lv2:name \"" << esc(pi && pi->label ? pi->label : label_of(q.name)) << "\" ;\n";
            if (pi && (pi->short_label || pi->label))
                s << "        lv2:shortName \"" << esc(pi->short_label ? pi->short_label : pi->label) << "\" ;\n";
            if (const char *c = param_comment(n, q.name))
                s << "        rdfs:comment \"" << esc(c) << "\" ;\n";
            // lv2:default only on control inputs: hosts build a plugin's default state from every port's
            // lv2:default (lilv_state_new_from_world on the plugin URI), and jalv then tries to set
            // outputs and CV ports as controls ("Preset control `cv_in_1' doesn't exist")
            if (!out)
                s << "        lv2:default " << fnum(q.def) << " ;\n";
            s << "        lv2:minimum " << fnum(q.min) << " ;\n        lv2:maximum " << fnum(q.max) << " ;\n";
            if (q.group && *q.group)
                s << "        pg:group <" << uri << "#" << group_sym(q.group) << "> ;\n";
            if (const char *u = unit_of(q.unit))
                s << "        units:unit " << u << " ;\n";
            if (q.flags & AMYX_DSP_PARAM_LOG)
                s << "        lv2:portProperty pprops:logarithmic ;\n";
            if ((q.flags & AMYX_DSP_PARAM_STEPPED) && (q.flags & AMYX_DSP_PARAM_RUNTIME_LABELS)) {
                s << "        lv2:portProperty lv2:integer ;\n";   // v10: names from the user's data, not static
            } else if (q.flags & AMYX_DSP_PARAM_STEPPED) {
                s << "        lv2:portProperty lv2:integer, lv2:enumeration ;\n";
                for (int v = (int)std::ceil(q.min); v <= (int)std::floor(q.max) && v - (int)q.min < 256; v++) {
                    char b[64] = "";
                    if (const char *o = scale_label(n, q.name, v))
                        snprintf(b, sizeof b, "%s", o);
                    else if (p->param_str)
                        p->param_str(mem, i, (float)v, b, sizeof b);
                    if (!*b)
                        snprintf(b, sizeof b, "%d", v);
                    s << "        lv2:scalePoint [ rdfs:label \"" << esc(b) << "\" ; rdf:value " << v << " ] ;\n";
                }
            } else if (pi && pi->points) {   // a v8 mark on a continuous port (no lv2:enumeration)
                // at most one: Zynthian makes any control with 2+ lv2:scalePoint a selector of just those
                for (uint32_t k = 0; k < pi->num_points && k < 1; k++)
                    s << "        lv2:scalePoint [ rdfs:label \"" << esc(pi->points[k].label ? pi->points[k].label : "")
                      << "\" ; rdf:value " << fnum(pi->points[k].value) << " ] ;\n";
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
                                     "        units:unit units:semitone12TET ;\n        lv2:portProperty lv2:integer ;\n"
                                     "        pg:group <" + uri + "#" + setup_sym + ">");
        if (L.mpe_bend_range >= 0)
            simple(L.mpe_bend_range, "        a lv2:InputPort, lv2:ControlPort ;\n        lv2:index " + std::to_string(L.mpe_bend_range) +
                                         " ;\n        lv2:symbol \"mpe_bend_range\" ;\n        lv2:name \"MPE Bend Range\" ;\n"
                                         "        rdfs:comment \"The MPE member channels' pitch bend range (an RPN 0 overrides it until this changes).\" ;\n"
                                         "        lv2:default 48.0 ;\n        lv2:minimum 0.0 ;\n        lv2:maximum 96.0 ;\n"
                                         "        units:unit units:semitone12TET ;\n        lv2:portProperty lv2:integer ;\n"
                                         "        pg:group <" + uri + "#" + setup_sym + ">");
        auto meter = [&](int idx, const char *sym, const char *name) {
            simple(idx, std::string("        a lv2:OutputPort, lv2:ControlPort ;\n        lv2:index ") + std::to_string(idx) +
                            " ;\n        lv2:symbol \"" + sym + "\" ;\n        lv2:name \"" + name +
                            "\" ;\n        lv2:minimum -60.0 ;\n        lv2:maximum 6.0 ;\n"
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
        if (L.status >= 0)
            simple(L.status, "        a lv2:OutputPort, lv2:ControlPort ;\n        lv2:index " + std::to_string(L.status) +
                                 " ;\n        lv2:symbol \"status\" ;\n        lv2:name \"Status\" ;\n"
                                 "        rdfs:comment \"1 while the plugin reports a status (e.g. a missing data file; the text is in the "
                                 "host's log)\" ;\n"
                                 "        lv2:minimum 0.0 ;\n        lv2:maximum 1.0 ;\n        lv2:portProperty lv2:integer, lv2:toggled");
        // CV (volts; the board: CV outs +-10 V, CV ins -10..+6.3 V -- declared -10..+10)
        for (int c = 0; c < 2; c++)
            for (int out = 0; out < 2; out++) {
                int idx = out ? L.cv_out[c] : L.cv_in[c];
                std::string sym = std::string(out ? "cv_out_" : "cv_in_") + std::to_string(c + 1);
                simple(idx, std::string("        a lv2:") + (out ? "OutputPort" : "InputPort") + ", lv2:CVPort ;\n        lv2:index " +
                                std::to_string(idx) + " ;\n        lv2:symbol \"" + sym + "\" ;\n        lv2:name \"" +
                                (out ? "CV Out " : "CV In ") + std::to_string(c + 1) +
                                "\" ;\n        rdfs:comment \"" +
                                (out ? std::string("Volts, held per 32-frame block (the board's CV out ") + std::to_string(c + 1) + ")"
                                     : std::string("-1..1 (bipolar, 1.0 = full amount; the board's CV in ") + std::to_string(c + 1) +
                                           ": +-5 V); the plugin sees the mean over each 32-frame block, one block later") +
                                (out ? "\" ;\n        lv2:minimum -10.0 ;\n        lv2:maximum 10.0 ;\n"
                                     : "\" ;\n        lv2:minimum -1.0 ;\n        lv2:maximum 1.0 ;\n") +   // (no default: see ctl())
                                "        pg:group <" + uri + "#g_cv>");
            }
        for (size_t k = 0; k < ports.size(); k++)
            f << ports[k] << (k + 1 < ports.size() ? ", " : " .\n");
        f.close();
    };
    write_ttl(uri, n, L, nullptr);
    for (const auto &v : vars) {
        amyx_lv2_layout_t Lv;
        amyx_lv2_layout_v(p, mem, cv_params ? 1 : 0, &v, &Lv);
        write_ttl(uri + "_" + v.suffix, n + "_" + v.suffix, Lv, &v);
        printf("  %-14s    variant %s_%s (%u ports)\n", "", n.c_str(), v.suffix, Lv.n_ports);
    }
    // presets: the port values after load_preset (get_param), route excluded (not a port)
    if (presets) {
        std::ofstream ps(dir + "/presets.ttl");
        ps << "@prefix lv2: <http://lv2plug.in/ns/lv2core#> .\n@prefix pset: <http://lv2plug.in/ns/ext/presets#> .\n"
              "@prefix rdfs: <http://www.w3.org/2000/01/rdf-schema#> .\n\n";
        for (uint32_t k = 0; k < p->num_presets; k++) {
            SlotHost hp(48000.0f, 32);
            hp.data_dir = h.data_dir;
            hp.quiet_status = true;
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

int cmd_lv2(const std::vector<std::string> &names, const std::string &out, bool cv_params)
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
    for (auto *p : list) {
        const amyx_dsp_lv2_id_t *id = lv2_id(p);
        if (id && id->uri_base && *id->uri_base)
            printf("  %s: URI %s%s\n", p->name, id->uri_base, lv2_name(p->name).c_str());
        write_bundle(p, out, cv_params);
    }
    return 0;
}

} // namespace amyx_dsp
