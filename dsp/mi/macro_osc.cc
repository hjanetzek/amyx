// macro_osc.cc -- macro oscillator (24 synthesis models) as an amyx_dsp plugin, on Emilie
// Gillet's MIT-licensed eurorack code (plaits/, fetched by fetch.sh; see NOTICE).
// SPDX-License-Identifier: MIT
//
// I/O: notes -> pitch (V/oct, last-note priority, pitch bend) and trigger; velocity -> level;
// CV in 1/2 -> an assignable modulation input each (cv1_dest/cv2_dest: timbre, morph, FM,
// harmonics, level);
// main/aux outputs -> DAC L/R, or both to DAC, or to USB IN 1/2. MIDI CCs reach any param through
// the host's maps (D M). Category osc.
//
// Rendering: the MI voice renders fixed 16-frame chunks (the module uses 12; any size up to 24
// is supported by the code); a FIFO decouples them from our blocks: +16 frames (0.33 ms)
// latency, and the output depends only on the absolute frame position, not on the host block
// size. Parameters/events take effect
// at the next chunk. Memory: the Voice object in mem, the engines' shared RAM (16 KiB) in
// fast_mem. Runs at 48 kHz natively; at 44.1 kHz retuned (forced_48k: 8.8 % slow otherwise).
#include <atomic>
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
const size_t kSharedRam = 16384;            // the module's shared_buffer; two of them (see below)
// API v4 background preparation: a model change is prepared off the audio thread (the new
// engine's Init + LoadUserData + Reset, ~230k cycles on the ESP) into the shared-RAM half the
// playing engine doesn't use, and swapped in exactly kSwapBlocks blocks after the request.
// kSwapBlocks 32 (21 ms at 48k/32): the preparation costs ~230k cycles on the board (+ the
// warm-up, ~270k in all), and the background task only gets core 0's leftover: with a heavy
// worker slot (~92 %) that is ~13k cycles/block, so 270k needs ~21 blocks; 32 blocks need only
// ~8.4k/block (5 % of core 0). A model switch 21 ms later is not perceptible as a delay.
// (Board, 4g v4 run: 8 blocks gave 1 late swap in 4 with modal_res on the worker.)
const uint32_t kSwapBlocks = 32;
// the same in frames (API v7 swap_frames): the model changes with the first chunk starting at or
// after the request frame + kSwapFrames, the same frame for any host block size (n = 32: the
// first chunk of the 32nd block, as before)
const uint64_t kSwapFrames = 32u * 32u;

// Parameters in display order (= the LV2 port order, 4h; stable forever: append only), in blocks
// of <= 4: Model (model, harmonics, timbre, morph), Voice (coarse, decay, lpg_color, level),
// Modulation (fm_amount, timbre_mod, morph_mod), Setup (env_mode, cv1_dest, cv2_dest, route).
enum { P_MODEL, P_HARMONICS, P_TIMBRE, P_MORPH, P_COARSE, P_DECAY, P_COLOUR, P_LEVEL, P_FM_AMT, P_TIMBRE_AMT,
       P_MORPH_AMT, P_ENV, P_CV1, P_CV2, P_ROUTE, P_MODEL_ACTIVE, P_N };   // P_MODEL_ACTIVE: output (v5)
enum { CV_OFF, CV_TIMBRE, CV_MORPH, CV_FM, CV_HARMONICS, CV_LEVEL, CV_N };

const amyx_dsp_param_t kParams[P_N] = {
    {"model", "", 0.0f, 23.0f, 8.0f, AMYX_DSP_PARAM_STEPPED, "Model"},
    {"harmonics", "", 0.0f, 1.0f, 0.5f, 0, "Model"},
    {"timbre", "", 0.0f, 1.0f, 0.5f, 0, "Model"},
    {"morph", "", 0.0f, 1.0f, 0.5f, 0, "Model"},
    {"coarse", "st", -48.0f, 48.0f, 0.0f, 0, "Voice"},
    {"decay", "", 0.0f, 1.0f, 0.5f, 0, "Voice"},
    {"lpg_color", "", 0.0f, 1.0f, 0.5f, 0, "Voice"},
    {"level", "", 0.0f, 1.0f, 0.8f, 0, "Voice"},
    {"fm_amount", "", -1.0f, 1.0f, 0.0f, 0, "Modulation"},
    {"timbre_mod", "", -1.0f, 1.0f, 0.0f, 0, "Modulation"},
    {"morph_mod", "", -1.0f, 1.0f, 0.0f, 0, "Modulation"},
    {"env_mode", "", 0.0f, 2.0f, 0.0f, AMYX_DSP_PARAM_STEPPED, "Setup"},   // 0 ping (trigger + decay), 1 gate, 2 drone
    {"cv1_dest", "", 0.0f, 5.0f, 0.0f, AMYX_DSP_PARAM_STEPPED | AMYX_DSP_PARAM_CV, "Setup"},
    {"cv2_dest", "", 0.0f, 5.0f, 0.0f, AMYX_DSP_PARAM_STEPPED | AMYX_DSP_PARAM_CV, "Setup"},
    {"route", "", 0.0f, 2.0f, 0.0f, AMYX_DSP_PARAM_STEPPED, "Setup"},      // 0 main/aux -> DAC L/R, 1 main -> DAC L+R, 2 -> USB IN 1/2
    // output (read-only, API v5): the model actually rendering -- it follows `model` kSwapBlocks
    // blocks later (background preparation)
    {"model_active", "", 0.0f, 23.0f, 8.0f, AMYX_DSP_PARAM_STEPPED | AMYX_DSP_PARAM_OUTPUT, "Monitor"},
};

// API v8 display labels (params order; NULL = derived from the name)
const amyx_dsp_param_info_t kParamInfo[P_N] = {
    {"Model", nullptr, nullptr, 0},
    {"Harmonics", nullptr, nullptr, 0},
    {"Timbre", nullptr, nullptr, 0},
    {"Morph", nullptr, nullptr, 0},
    {"Coarse Tune", "Coarse", nullptr, 0},
    {"Decay", nullptr, nullptr, 0},
    {"LPG Color", nullptr, nullptr, 0},
    {"Level", nullptr, nullptr, 0},
    {"FM Amount", nullptr, nullptr, 0},
    {"Timbre Mod", nullptr, nullptr, 0},
    {"Morph Mod", nullptr, nullptr, 0},
    {"Envelope Mode", "Env Mode", nullptr, 0},
    {"CV 1 Destination", "CV1 Dest", nullptr, 0},
    {"CV 2 Destination", "CV2 Dest", nullptr, 0},
    {"Route", nullptr, nullptr, 0},
    {"Active Model", "Act. Model", nullptr, 0},
};

// enumeration labels (<= 10 characters; the values are stable forever)
const char *const kModels[24] = {
    "VA VCF", "Phase Dist", "6-Op A", "6-Op B", "6-Op C", "Terrain", "String Mch", "Chiptune",
    "VA", "Waveshape", "FM", "Grain", "Additive", "Wavetable", "Chords", "Speech",
    "Swarm", "Noise", "Particle", "String", "Modal", "Bass Drum", "Snare", "Hi-Hat"};
const char *const kEnv[3] = {"Ping", "Gate", "Drone"};
const char *const kCv[CV_N] = {"Off", "Timbre", "Morph", "FM", "Harmonics", "Level"};
const char *const kRoute[3] = {"DAC L/R", "DAC Mono", "USB IN"};

struct St {
    plaits::Voice voice;
    // background preparation (API v4): process thread <-> background thread, SPSC
    int active_model;          // the model Render() uses (process thread)
    int target_model;          // last requested (process thread)
    uint64_t frames, req_frame;   // frames processed; the frame of the last request
    bool pending;
    std::atomic<uint32_t> want, ready;   // (gen << 8) | model: requested / prepared
    std::atomic<uint32_t> swaps, late;
    uint8_t buf_of[24];        // which shared-RAM half each engine was last initialized in (background)
    void *ram[2];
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
    amyx_dsp_mem_req_t r = {sizeof(St), 2 * kSharedRam};   // fast_mem: both shared-RAM halves
    return r;
}

int init(void *mem, void *fast_mem, float sr, uint32_t)
{
    state_restore();
    St *s = new (mem) St;
    s->ram[0] = fast_mem;
    s->ram[1] = static_cast<char *>(fast_mem) + kSharedRam;
    stmlib::BufferAllocator alloc(s->ram[0], kSharedRam);
    s->voice.Init(&alloc);
    for (int i = 0; i < P_N; i++)
        s->p[i] = kParams[i].def;
    s->active_model = s->target_model = (int)kParams[P_MODEL].def;
    for (int i = 0; i < 24; i++)
        s->buf_of[i] = 0;
    {
        stmlib::BufferAllocator a0(s->ram[0], kSharedRam);   // the first engine: no reset in process()
        s->voice.PrepareEngine(s->active_model, &a0);
    }
    s->frames = s->req_frame = 0;
    s->pending = false;
    s->want.store((uint32_t)s->active_model);
    s->ready.store((uint32_t)s->active_model);
    s->swaps.store(0);
    s->late.store(0);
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
    pa.engine = s->active_model;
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
        s->frames++;
        if (++s->pos == kChunk) {
            // a prepared model change: with the first chunk starting at or after the request
            // frame + kSwapFrames (late if not ready by then). The chunk rendered now plays from
            // frame s->frames on
            const uint64_t due = s->req_frame + kSwapFrames + kChunk;
            if (s->pending && s->frames >= due &&
                s->ready.load(std::memory_order_acquire) == s->want.load(std::memory_order_relaxed)) {
                s->active_model = s->target_model;
                s->pending = false;
                s->swaps.fetch_add(1, std::memory_order_relaxed);
                if (s->frames >= due + kChunk)
                    s->late.fetch_add(1, std::memory_order_relaxed);
            }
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
    St *s = st(mem);
    if (i >= P_N)
        return;
    s->p[i] = clampf(v, kParams[i].min, kParams[i].max);
    if (i == P_MODEL) {
        int m = (int)s->p[i];
        if (m == s->target_model)
            return;
        s->target_model = m;
        s->req_frame = s->frames;
        s->pending = true;
        uint32_t gen = (s->want.load(std::memory_order_relaxed) >> 8) + 1;
        uint32_t w = (gen << 8) | (uint32_t)m;
        if (m == s->active_model || s->voice.SameEngine(m, s->active_model))
            s->ready.store(w, std::memory_order_relaxed);   // nothing to prepare (or can't: same object)
        s->want.store(w, std::memory_order_release);
    }
}

// background thread: prepare the requested engine in the shared-RAM half the playing one
// doesn't use. Only runs while want != ready; process() only swaps when they are equal, so the
// two never touch the same engine or RAM half.
int background(void *mem)
{
    St *s = st(mem);
    uint32_t w = s->want.load(std::memory_order_acquire);
    if (w == s->ready.load(std::memory_order_acquire))
        return 0;
    int m = (int)(w & 0xFF);
    int half = 1 - s->buf_of[s->active_model];
    stmlib::BufferAllocator a(s->ram[half], kSharedRam);
    s->voice.PrepareEngine(m, &a);
    s->buf_of[m] = (uint8_t)half;
    s->ready.store(w, std::memory_order_release);
    return s->want.load(std::memory_order_acquire) != w;   // a newer request arrived meanwhile
}

float get_param(void *mem, uint32_t i)
{
    St *s = st(mem);
    if (i == P_MODEL_ACTIVE)
        return (float)s->active_model;
    return i < P_N ? s->p[i] : 0.0f;
}

uint32_t swap_stats(void *mem, uint32_t *late)
{
    St *s = st(mem);
    if (late)
        *late = s->late.load(std::memory_order_relaxed);
    return s->swaps.load(std::memory_order_relaxed);
}

void param_str(void *, uint32_t i, float v, char *buf, uint32_t len)
{
    if (!buf || !len)
        return;
    int k = (int)(v + 0.5f);
    const char *t = nullptr;
    if ((i == P_MODEL || i == P_MODEL_ACTIVE) && k >= 0 && k < 24) t = kModels[k];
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
    0x010001u,   // 1.0.1: model swaps by frames (API v7 swap_frames; n = 32 output unchanged)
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
    background,
    kSwapBlocks,
    swap_stats,
    get_param,
    AMYX_DSP_BUS_NONE,   // bus_in: an oscillator
    AMYX_DSP_BUS(AMYX_DSP_OUT_DAC_L) | AMYX_DSP_BUS(AMYX_DSP_OUT_DAC_R) | AMYX_DSP_BUS(AMYX_DSP_OUT_USB_IN_1) |
        AMYX_DSP_BUS(AMYX_DSP_OUT_USB_IN_2),
    (uint32_t)kChunk,    // latency: the chunk FIFO
    0, 0, 0, nullptr, nullptr, nullptr,   // API v6: not split
    (uint32_t)kSwapFrames,   // API v7: swaps by frames (any host block size)
    nullptr,             // is_silent: the engines' oscillators run free (never canonical)
    nullptr,             // bus_in_now
    kParamInfo,          // API v8
};
