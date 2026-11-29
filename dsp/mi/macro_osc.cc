// macro_osc.cc -- macro oscillator (24 synthesis models) as an amyx_dsp plugin, on Emilie
// Gillet's MIT-licensed eurorack code (plaits/, fetched by fetch.sh; see NOTICE).
// SPDX-License-Identifier: MIT
//
// I/O: notes -> pitch (V/oct, last-note priority, pitch bend) and trigger; velocity -> level;
// CV in 1/2 -> an assignable modulation input each (timbre, morph, FM, harmonics, level);
// main/aux outputs -> DAC L/R, or both to DAC, or to USB IN 1/2. MIDI CCs reach any param through
// the host's maps (D M). Category osc.
//
// Rendering: the MI voice renders fixed 16-frame chunks (the module uses 12; any size up to 24
// is supported by the code); a FIFO decouples them from our blocks: +16 frames (0.33 ms)
// latency, and the output depends only on the absolute frame position, not on the host block
// size. Parameters/events take effect
// at the next chunk. Memory: the Voice object in mem, the engines' shared RAM (16 KiB) in
// fast_mem. Runs at 48 kHz natively; at 44.1 kHz retuned (forced_48k: 8.8 % slow otherwise).
#include <new>

#include "amyx_dsp.h"
#include "mi_glue.h"
#include "plaits/dsp/voice.h"
#include "stmlib/utils/buffer_allocator.h"

namespace {

using namespace amyx_mi;

// 16 frames: 2 chunks per 32-frame block exactly (constant cost per block; the module's own
// 12 would alternate 2 and 3 chunks per block, +12 % on the worst block). <= kMaxBlockSize (24).
const size_t kChunk = 16;
static_assert(kChunk <= plaits::kMaxBlockSize, "chunk");
const size_t kSharedRam = 16384;            // the module's shared_buffer

enum { P_MODEL, P_COARSE, P_HARMONICS, P_TIMBRE, P_MORPH, P_FM_AMT, P_TIMBRE_AMT, P_MORPH_AMT, P_DECAY, P_COLOUR,
       P_LEVEL, P_ENV, P_CV1, P_CV2, P_ROUTE, P_N };
enum { CV_OFF, CV_TIMBRE, CV_MORPH, CV_FM, CV_HARMONICS, CV_LEVEL, CV_N };

const amyx_dsp_param_t kParams[P_N] = {
    {"model", "", 0.0f, 23.0f, 8.0f, AMYX_DSP_PARAM_STEPPED},
    {"coarse", "st", -48.0f, 48.0f, 0.0f, 0},
    {"harmonics", "", 0.0f, 1.0f, 0.5f, 0},
    {"timbre", "", 0.0f, 1.0f, 0.5f, 0},
    {"morph", "", 0.0f, 1.0f, 0.5f, 0},
    {"fm_amt", "", -1.0f, 1.0f, 0.0f, 0},
    {"timbre_amt", "", -1.0f, 1.0f, 0.0f, 0},
    {"morph_amt", "", -1.0f, 1.0f, 0.0f, 0},
    {"decay", "", 0.0f, 1.0f, 0.5f, 0},
    {"lpg_colour", "", 0.0f, 1.0f, 0.5f, 0},
    {"level", "", 0.0f, 1.0f, 0.8f, 0},
    {"env", "", 0.0f, 2.0f, 0.0f, AMYX_DSP_PARAM_STEPPED},     // 0 ping (trigger + decay), 1 gate, 2 drone
    {"cv1", "", 0.0f, 5.0f, 0.0f, AMYX_DSP_PARAM_STEPPED},
    {"cv2", "", 0.0f, 5.0f, 0.0f, AMYX_DSP_PARAM_STEPPED},
    {"route", "", 0.0f, 2.0f, 0.0f, AMYX_DSP_PARAM_STEPPED},   // 0 main/aux -> DAC L/R, 1 main -> DAC L+R, 2 -> USB IN 1/2
};

const char *const kModels[24] = {
    "va_vcf", "phase_dist", "six_op_a", "six_op_b", "six_op_c", "wave_terrain", "string_machine", "chiptune",
    "va", "waveshaping", "fm", "grain", "additive", "wavetable", "chords", "speech",
    "swarm", "noise", "particle", "string", "modal", "bass_drum", "snare_drum", "hi_hat"};
const char *const kEnv[3] = {"ping", "gate", "drone"};
const char *const kCv[CV_N] = {"off", "timbre", "morph", "fm", "harmonics", "level"};
const char *const kRoute[3] = {"dac_main_aux", "dac_main", "usb_in"};

struct St {
    plaits::Voice voice;
    float p[P_N];
    float retune;
    float cv[2];
    uint8_t notes[16];
    int nnotes;
    float bend, vel;
    int trig;                // chunks left with the trigger high
    plaits::Voice::Frame fr[kChunk];
    float out_l[kChunk], out_r[kChunk];
    uint32_t pos;
};

St *st(void *mem) { return static_cast<St *>(mem); }

amyx_dsp_mem_req_t mem_req(float, uint32_t)
{
    amyx_dsp_mem_req_t r = {sizeof(St), kSharedRam};
    return r;
}

int init(void *mem, void *fast_mem, float sr, uint32_t)
{
    state_restore();
    St *s = new (mem) St;
    stmlib::BufferAllocator alloc(fast_mem, kSharedRam);
    s->voice.Init(&alloc);
    for (int i = 0; i < P_N; i++)
        s->p[i] = kParams[i].def;
    s->retune = retune_semitones(sr);
    s->cv[0] = s->cv[1] = 0.0f;
    s->nnotes = 0;
    s->bend = 0.0f;
    s->vel = 1.0f;
    s->trig = 0;
    for (size_t i = 0; i < kChunk; i++)
        s->out_l[i] = s->out_r[i] = 0.0f;
    s->pos = 0;
    return 0;
}

float cv_mod(const St *s, int dest)
{
    float m = 0.0f;
    for (int c = 0; c < 2; c++)
        if ((int)s->p[P_CV1 + c] == dest)
            m += s->cv[c];
    return m;
}

void render_chunk(St *s)
{
    plaits::Patch pa;
    plaits::Modulations mo;
    float note = s->nnotes ? (float)s->notes[s->nnotes - 1] : 60.0f;
    pa.note = note + s->p[P_COARSE] + s->bend + s->retune;
    pa.harmonics = s->p[P_HARMONICS];
    pa.timbre = s->p[P_TIMBRE];
    pa.morph = s->p[P_MORPH];
    pa.frequency_modulation_amount = s->p[P_FM_AMT];
    pa.timbre_modulation_amount = s->p[P_TIMBRE_AMT];
    pa.morph_modulation_amount = s->p[P_MORPH_AMT];
    pa.engine = (int)s->p[P_MODEL];
    pa.decay = s->p[P_DECAY];
    pa.lpg_colour = s->p[P_COLOUR];
    // CV: volts; +-5 V -> +-1 (timbre/morph/harmonics/level), 1 V/oct for FM (semitones)
    int env = (int)s->p[P_ENV];
    bool cv_level = (int)s->p[P_CV1] == CV_LEVEL || (int)s->p[P_CV2] == CV_LEVEL;
    mo.engine = 0.0f;
    mo.note = 0.0f;
    mo.frequency = 12.0f * cv_mod(s, CV_FM);
    mo.harmonics = 0.2f * cv_mod(s, CV_HARMONICS);
    mo.timbre = 0.2f * cv_mod(s, CV_TIMBRE);
    mo.morph = 0.2f * cv_mod(s, CV_MORPH);
    mo.trigger = s->trig > 0 ? 1.0f : 0.0f;
    mo.level = env == 1 ? (s->nnotes ? s->vel : 0.0f) : 0.0f;
    if (cv_level)
        mo.level += 0.2f * cv_mod(s, CV_LEVEL);
    mo.frequency_patched = (int)s->p[P_CV1] == CV_FM || (int)s->p[P_CV2] == CV_FM;
    mo.timbre_patched = (int)s->p[P_CV1] == CV_TIMBRE || (int)s->p[P_CV2] == CV_TIMBRE;
    mo.morph_patched = (int)s->p[P_CV1] == CV_MORPH || (int)s->p[P_CV2] == CV_MORPH;
    mo.trigger_patched = env == 0;
    mo.level_patched = env == 1 || cv_level;
    if (s->trig > 0)
        s->trig--;
    s->voice.Render(pa, mo, s->fr, kChunk);
    float g = s->p[P_LEVEL] * (env == 0 ? s->vel : 1.0f) * (1.0f / 32768.0f);
    for (size_t i = 0; i < kChunk; i++) {
        s->out_l[i] = (float)s->fr[i].out * g;
        s->out_r[i] = (float)s->fr[i].aux * g;
    }
}

void process(void *mem, amyx_dsp_io_t *io)
{
    St *s = st(mem);
    s->cv[0] = io->cv_in[0];
    s->cv[1] = io->cv_in[1];
    int route = (int)s->p[P_ROUTE];
    float *l = io->out[route == 2 ? AMYX_DSP_OUT_USB_IN_1 : AMYX_DSP_OUT_DAC_L];
    float *r = io->out[route == 2 ? AMYX_DSP_OUT_USB_IN_2 : AMYX_DSP_OUT_DAC_R];
    for (uint32_t i = 0; i < io->n; i++) {
        float a = s->out_l[s->pos], b = s->out_r[s->pos];
        if (route == 2) {
            l[i] = a;
            r[i] = b;
        } else if (route == 1) {
            l[i] += a;
            r[i] += a;
        } else {
            l[i] += a;
            r[i] += b;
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
    s->trig = 0;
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
    if (i == P_MODEL && k >= 0 && k < 24) t = kModels[k];
    else if (i == P_ENV && k >= 0 && k < 3) t = kEnv[k];
    else if ((i == P_CV1 || i == P_CV2) && k >= 0 && k < CV_N) t = kCv[k];
    else if (i == P_ROUTE && k >= 0 && k < 3) t = kRoute[k];
    if (t) {
        strncpy(buf, t, len - 1);
        buf[len - 1] = 0;
    } else {
        // no printf on the audio side: param_str is a UI path, but keep it libc-light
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

void note_on(void *mem, uint8_t note, float vel)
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
    s->vel = vel;
    s->trig = 3;   // high for 3 chunks (1 ms), then low: a fresh rising edge per note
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

extern "C" const amyx_dsp_plugin_t amyx_dsp_plugin_macro_osc = {
    AMYX_DSP_API_VERSION,
    amyx_mi_name,
    "macro oscillator, 24 models (code by Emilie Gillet, MIT); 48 kHz native, forced_48k at 44.1 kHz; "
    "latency 16 frames",
    "MIT",
    0x010000u,
    AMYX_DSP_CAT_OSC,
    0,         // flags: per-instance copies (mi.cmake), no singleton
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
    nullptr,   // tempo
    nullptr,   // midi
    0,
    nullptr,
    nullptr,
};
