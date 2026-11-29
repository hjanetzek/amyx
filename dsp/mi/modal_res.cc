// modal_res.cc -- modal/string resonator (6 models, polyphony 1/2/4) as an amyx_dsp plugin, on
// Emilie Gillet's MIT-licensed eurorack code (rings/, fetched by fetch.sh; see NOTICE).
// SPDX-License-Identifier: MIT
//
// I/O: exciter = ADC L, USB OUT 3+4 (mono), or the internal exciter (param "exciter"); strum from
// note-on (or from input onsets, param "strum"); pitch from notes (+ coarse, pitch bend); the
// odd/even outputs -> L/R, added to the DAC, inserted on it, or to USB IN 1/2. The module's input
// noise gate is kept.
// Category modfx: its defining use is resonating an audio input (default exciter: USB OUT 3/4,
// the FX send, like the other fx); with exciter=internal it plays as a note-driven voice.
//
// Rendering: fixed 16-frame chunks (the module uses 24; the strummer is initialized for the
// chunk rate) through a FIFO: +16 frames (0.33 ms) latency, output independent of the host
// block size. Memory: the Part object and the 64 KiB reverb RAM in mem. 48 kHz native; retuned at
// 44.1 kHz (forced_48k: 8.8 % slow otherwise).
#include <new>

#include "amyx_dsp.h"
#include "mi_glue.h"
#include "rings/dsp/part.h"
#include "rings/dsp/strummer.h"

namespace {

using namespace amyx_mi;

// 16 frames: 2 chunks per 32-frame block exactly (constant cost per block; the module's own 24
// would alternate 1 and 2 chunks per block: the worst block 1.5x the mean). <= kMaxBlockSize.
const size_t kChunk = 16;
static_assert(kChunk <= rings::kMaxBlockSize, "chunk");
const size_t kReverbWords = 32768;            // the module's reverb_buffer

enum { P_STRUCTURE, P_BRIGHTNESS, P_DAMPING, P_POSITION, P_COARSE, P_MODEL, P_POLY, P_CHORD, P_EXCITER, P_STRUM,
       P_IN_GAIN, P_LEVEL, P_ROUTE, P_N };

const amyx_dsp_param_t kParams[P_N] = {
    {"structure", "", 0.0f, 1.0f, 0.4f, 0},
    {"brightness", "", 0.0f, 1.0f, 0.5f, 0},
    {"damping", "", 0.0f, 1.0f, 0.5f, 0},
    {"position", "", 0.0f, 1.0f, 0.5f, 0},
    {"coarse", "st", -48.0f, 48.0f, 0.0f, 0},
    {"model", "", 0.0f, 5.0f, 0.0f, AMYX_DSP_PARAM_STEPPED},
    {"polyphony", "", 0.0f, 2.0f, 0.0f, AMYX_DSP_PARAM_STEPPED},   // 1, 2, 4 voices
    {"chord", "", 0.0f, 10.0f, 0.0f, AMYX_DSP_PARAM_STEPPED},
    {"exciter", "", 0.0f, 2.0f, 1.0f, AMYX_DSP_PARAM_STEPPED},     // 0 ADC L, 1 USB OUT 3+4, 2 internal
    {"strum", "", 0.0f, 1.0f, 0.0f, AMYX_DSP_PARAM_STEPPED},       // 0 notes, 1 input onsets
    {"in_gain", "", 0.0f, 4.0f, 1.0f, 0},
    {"level", "", 0.0f, 1.0f, 1.0f, 0},
    {"route", "", 0.0f, 2.0f, 0.0f, AMYX_DSP_PARAM_STEPPED},       // 0 add to DAC, 1 insert on DAC, 2 USB IN 1/2
};

const char *const kModels[6] = {"modal", "sympathetic", "string", "fm_voice", "sympathetic_q", "string_reverb"};
const char *const kExc[3] = {"adc_l", "usb_out_34", "internal"};
const char *const kStrum[2] = {"notes", "onsets"};
const char *const kRoute[3] = {"dac_add", "dac_insert", "usb_in"};

struct St {
    rings::Part part;
    rings::Strummer strummer;
    uint16_t reverb[kReverbWords];
    float p[P_N];
    float retune, in_level;
    uint8_t notes[16];
    int nnotes;
    float bend;
    bool strum_pending;
    float in[kChunk], out[kChunk], aux[kChunk];
    float out_l[kChunk], out_r[kChunk];
    uint32_t pos;
};

St *st(void *mem) { return static_cast<St *>(mem); }

amyx_dsp_mem_req_t mem_req(float, uint32_t)
{
    amyx_dsp_mem_req_t r = {sizeof(St), 0};
    return r;
}

int init(void *mem, void *, float sr, uint32_t)
{
    state_restore();
    St *s = new (mem) St;
    s->strummer.Init(0.01f, rings::kSampleRate / kChunk);
    s->part.Init(s->reverb);
    for (int i = 0; i < P_N; i++)
        s->p[i] = kParams[i].def;
    s->retune = retune_semitones(sr);
    s->in_level = 0.0f;
    s->nnotes = 0;
    s->bend = 0.0f;
    s->strum_pending = false;
    for (size_t i = 0; i < kChunk; i++)
        s->in[i] = s->out_l[i] = s->out_r[i] = 0.0f;
    s->pos = 0;
    return 0;
}

void render_chunk(St *s)
{
    static const int32_t kPoly[3] = {1, 2, 4};
    // only on change: set_polyphony() always marks the resonators dirty (reconfigured = silenced)
    int32_t poly = kPoly[(int)s->p[P_POLY]];
    if (poly != s->part.polyphony())
        s->part.set_polyphony(poly);
    s->part.set_model((rings::ResonatorModel)(int)s->p[P_MODEL]);
    rings::Patch pa;
    pa.structure = s->p[P_STRUCTURE];
    pa.brightness = s->p[P_BRIGHTNESS];
    pa.damping = s->p[P_DAMPING];
    pa.position = s->p[P_POSITION];
    rings::PerformanceState ps;
    int exc = (int)s->p[P_EXCITER];
    bool onsets = (int)s->p[P_STRUM] == 1;
    ps.internal_exciter = exc == 2;
    ps.internal_strum = onsets;   // onsets: the strummer's onset detector on the exciter input
    ps.internal_note = false;     // pitch always from our notes
    ps.strum = !onsets && s->strum_pending;
    s->strum_pending = false;
    ps.tonic = s->p[P_COARSE] + s->retune;
    ps.note = (s->nnotes ? (float)s->notes[s->nnotes - 1] : 60.0f) + s->bend;
    ps.fm = 0.0f;
    ps.chord = (int32_t)s->p[P_CHORD];
    if (exc == 2)
        for (size_t i = 0; i < kChunk; i++)
            s->in[i] = 0.0f;
    // the module's input noise gate
    for (size_t i = 0; i < kChunk; i++) {
        float x = s->in[i];
        float error = x * x - s->in_level;
        s->in_level += error * (error > 0.0f ? 0.1f : 0.0001f);
        float gain = s->in_level <= 0.00003f ? (1.0f / 0.00003f) * s->in_level : 1.0f;
        s->in[i] = gain * x;
    }
    s->strummer.Process(onsets ? s->in : nullptr, kChunk, &ps);
    // anti-denormal: the module runs on a Cortex-M4 with flush-to-zero; we don't (host x86 without
    // DAZ/FTZ, the ESP32-S3), so decaying resonator/reverb states would go subnormal. A +-1e-20
    // alternating offset (-400 dBFS) keeps them normal (after the onset detector)
    for (size_t i = 0; i < kChunk; i++)
        s->in[i] += (i & 1) ? -1e-20f : 1e-20f;
    s->part.Process(ps, pa, s->in, s->out, s->aux, kChunk);
    float g = s->p[P_LEVEL];
    for (size_t i = 0; i < kChunk; i++) {
        s->out_l[i] = s->out[i] * g;
        s->out_r[i] = s->aux[i] * g;
    }
}

void process(void *mem, amyx_dsp_io_t *io)
{
    St *s = st(mem);
    int exc = (int)s->p[P_EXCITER], route = (int)s->p[P_ROUTE];
    float gain = s->p[P_IN_GAIN];
    const float *a = io->in[exc == 0 ? AMYX_DSP_IN_ADC_L : AMYX_DSP_IN_USB_3];
    const float *b = io->in[AMYX_DSP_IN_USB_4];
    float *l = io->out[route == 2 ? AMYX_DSP_OUT_USB_IN_1 : AMYX_DSP_OUT_DAC_L];
    float *r = io->out[route == 2 ? AMYX_DSP_OUT_USB_IN_2 : AMYX_DSP_OUT_DAC_R];
    for (uint32_t i = 0; i < io->n; i++) {
        // clipped to +-1 like the module's codec input: the resonators (FM voice) aren't stable
        // beyond full scale (non-finite output at in_gain 2.4 on full-scale noise)
        s->in[s->pos] = clampf(gain * (exc == 1 ? 0.5f * (a[i] + b[i]) : a[i]), -1.0f, 1.0f);
        float x = s->out_l[s->pos], y = s->out_r[s->pos];
        if (route == 0) {
            l[i] += x;
            r[i] += y;
        } else {
            l[i] = x;
            r[i] = y;
        }
        if (++s->pos == kChunk) {
            render_chunk(s);
            s->pos = 0;
        }
    }
}

void reset(void *mem)
{
    St *s = st(mem);
    s->nnotes = 0;
    s->strum_pending = false;
    for (size_t i = 0; i < kReverbWords; i++)
        s->reverb[i] = 0;
}

void set_param(void *mem, uint32_t i, float v)
{
    if (i < P_N)
        st(mem)->p[i] = clampf(v, kParams[i].min, kParams[i].max);
}

void param_str(void *, uint32_t i, float v, char *buf, uint32_t len)
{
    if (!buf || !len)
        return;
    int k = (int)(v + 0.5f);
    const char *t = nullptr;
    static const char *const kPolyS[3] = {"1", "2", "4"};
    if (i == P_MODEL && k >= 0 && k < 6) t = kModels[k];
    else if (i == P_POLY && k >= 0 && k < 3) t = kPolyS[k];
    else if (i == P_EXCITER && k >= 0 && k < 3) t = kExc[k];
    else if (i == P_STRUM && k >= 0 && k < 2) t = kStrum[k];
    else if (i == P_ROUTE && k >= 0 && k < 3) t = kRoute[k];
    if (t) {
        strncpy(buf, t, len - 1);
        buf[len - 1] = 0;
    } else {
        int x = (int)(v * 1000.0f + (v < 0 ? -0.5f : 0.5f));
        char tmp[24];
        int n = 0;
        bool neg = x < 0;
        if (neg) x = -x;
        do { tmp[n++] = (char)('0' + x % 10); x /= 10; } while (x && n < 20);
        while (n < 4) tmp[n++] = '0';
        uint32_t o = 0;
        if (neg && o + 1 < len) buf[o++] = '-';
        for (int j = n - 1; j >= 0 && o + 1 < len; j--) {
            buf[o++] = tmp[j];
            if (j == 3 && o + 1 < len) buf[o++] = '.';
        }
        buf[o] = 0;
    }
}

void note_on(void *mem, uint8_t note, float)
{
    St *s = st(mem);
    for (int i = 0; i < s->nnotes; i++)
        if (s->notes[i] == note) {
            memmove(&s->notes[i], &s->notes[i + 1], (size_t)(s->nnotes - i - 1));
            s->nnotes--;
            break;
        }
    if (s->nnotes < 16)
        s->notes[s->nnotes++] = note;
    s->strum_pending = true;
}

void note_off(void *mem, uint8_t note)
{
    St *s = st(mem);
    for (int i = 0; i < s->nnotes; i++)
        if (s->notes[i] == note) {
            memmove(&s->notes[i], &s->notes[i + 1], (size_t)(s->nnotes - i - 1));
            s->nnotes--;
            break;
        }
}

void all_notes_off(void *mem) { st(mem)->nnotes = 0; }
void pitch_bend(void *mem, float semitones) { st(mem)->bend = semitones; }

} // namespace

extern "C" const amyx_dsp_plugin_t amyx_dsp_plugin_modal_res = {
    AMYX_DSP_API_VERSION,
    amyx_mi_name,
    "modal/string resonator, 6 models, polyphony 1/2/4 (code by Emilie Gillet, MIT); 48 kHz native, "
    "forced_48k at 44.1 kHz; latency 16 frames",
    "MIT",
    0x010000u,
    AMYX_DSP_CAT_MODFX,
    0,
    P_N,
    kParams,
    mem_req,
    init,
    process,
    reset,
    set_param,
    param_str,
    note_on,
    note_off,
    all_notes_off,
    pitch_bend,
    nullptr,
    nullptr,
    0,
    nullptr,
    nullptr,
};
