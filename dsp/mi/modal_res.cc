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
#include <atomic>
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
const size_t kReverbWords = 32768;            // the module's reverb_buffer (one per Part)
// API v4 background preparation: a model/polyphony change re-initializes the whole resonator
// bank (Part::ConfigureResonators, ~700k cycles = 4.4 blocks on the ESP). A second (shadow)
// Part is configured off the audio thread instead; at the swap block the playing Part fades out
// over kFadeChunks chunks (2 x 16 frames) and the shadow takes over (it starts silent: a
// resonator bank of another structure can't inherit the old one's ringing).
// kSwapBlocks 96 (64 ms at 48k/32): Part::Init (64 KiB reverb RAM clear in PSRAM) + the resonator
// configuration cost ~750k cycles on the board, and the background task only gets core 0's
// leftover -- with modal_res itself on the worker (~92 %) ~13k cycles/block, so ~58 blocks;
// 96 blocks need only ~7.8k/block (5 % of core 0), 1.6x margin at the worst load. 64 ms is the
// price of a glitch-free model/polyphony switch (the module itself re-initializes in place,
// silencing the strings). (Board, 4g v4 run: 32 blocks gave 2 late swaps in 5.)
const uint32_t kSwapBlocks = 96;
const int kFadeChunks = 2;

// Parameters in display order (= the LV2 port order, 4h; stable forever: append only), in blocks
// of <= 4: Resonator (structure, brightness, damping, position), Model (model, polyphony, chord,
// coarse), Input (exciter, strum, input_gain, level), Setup (route, stereo).
enum { P_STRUCTURE, P_BRIGHTNESS, P_DAMPING, P_POSITION, P_MODEL, P_POLY, P_CHORD, P_COARSE, P_EXCITER, P_STRUM,
       P_IN_GAIN, P_LEVEL, P_ROUTE, P_STEREO, P_MODEL_ACTIVE, P_N };   // P_MODEL_ACTIVE: output (v5)

const amyx_dsp_param_t kParams[P_N] = {
    {"structure", "", 0.0f, 1.0f, 0.4f, 0, "Resonator"},
    {"brightness", "", 0.0f, 1.0f, 0.5f, 0, "Resonator"},
    {"damping", "", 0.0f, 1.0f, 0.5f, 0, "Resonator"},
    {"position", "", 0.0f, 1.0f, 0.5f, 0, "Resonator"},
    {"model", "", 0.0f, 5.0f, 0.0f, AMYX_DSP_PARAM_STEPPED, "Model"},
    {"polyphony", "", 0.0f, 2.0f, 0.0f, AMYX_DSP_PARAM_STEPPED, "Model"},   // 1, 2, 4 voices
    {"chord", "", 0.0f, 10.0f, 0.0f, AMYX_DSP_PARAM_STEPPED, "Model"},
    {"coarse", "st", -48.0f, 48.0f, 0.0f, 0, "Model"},
    {"exciter", "", 0.0f, 2.0f, 1.0f, AMYX_DSP_PARAM_STEPPED, "Input"},     // 0 ADC L, 1 USB OUT 3+4, 2 internal
    {"strum", "", 0.0f, 1.0f, 0.0f, AMYX_DSP_PARAM_STEPPED, "Input"},       // 0 notes, 1 input onsets
    {"input_gain", "", 0.0f, 4.0f, 1.0f, 0, "Input"},
    {"level", "", 0.0f, 1.0f, 1.0f, 0, "Input"},
    {"route", "", 0.0f, 2.0f, 0.0f, AMYX_DSP_PARAM_STEPPED, "Setup"},       // 0 add to DAC, 1 insert on DAC, 2 USB IN 1/2
    // the module's two outputs are odd/even partials (one voice) or odd/even voices; the even
    // partials vanish with the excitation at the middle (position 0.5: the modal resonator's
    // weights are exactly 1, 0, 1, 0 there), so one voice of Modal/FM Voice is lopsided as L/R.
    // 0 odd -> L, even -> R (as the module with both outputs patched); 1 mono: their sum on both
    // (as one output patched); 2 auto: mono for polyphony 1 of Modal and FM Voice, else odd/even
    {"stereo", "", 0.0f, 2.0f, 2.0f, AMYX_DSP_PARAM_STEPPED, "Setup"},
    // output (read-only, API v5): the resonator model actually playing (follows `model` and
    // `polyphony` kSwapBlocks blocks later: the shadow Part)
    {"model_active", "", 0.0f, 5.0f, 0.0f, AMYX_DSP_PARAM_STEPPED | AMYX_DSP_PARAM_OUTPUT, "Monitor"},
};

// enumeration labels (<= 10 characters; the values are stable forever)
const char *const kModels[6] = {"Modal", "Sympathet.", "String", "FM Voice", "Symp. Q", "Str+Verb"};
const char *const kExc[3] = {"ADC L", "USB 3+4", "Internal"};
const char *const kStrum[2] = {"Notes", "Onsets"};
const char *const kRoute[3] = {"DAC Add", "DAC Insert", "USB IN"};
const char *const kStereo[3] = {"Odd/Even", "Mono", "Auto"};
// chord names (performance_state.chord -> the BRYAN_CHORDS table of rings/dsp/part.cc, which
// rings/dsp/dsp.h enables): polyphony 1 and 2 play these chords; with 4 voices the table holds
// two-note intervals instead
const char *const kChords[11] = {"Oct", "5th", "sus4", "m", "m7", "m9", "m11", "6/9", "M9", "M7", "M"};
const char *const kIntervals[11] = {"-Oct", "M2", "m3", "M3", "4th", "5th", "M6", "m7", "M7", "Oct", "+-Oct"};

struct St {
    rings::Part part[2];
    uint16_t reverb[2][kReverbWords];
    rings::Strummer strummer;
    // background preparation (API v4): process thread <-> background thread, SPSC
    int active;                          // the playing Part (process thread)
    std::atomic<int> active_a;           // the same, for the background thread
    int active_model, active_poly;       // the playing Part's configuration
    int target_model, target_poly;       // the last request
    uint32_t blk, req_blk;
    bool pending, deferred;
    int fading;                          // chunks left of the fade-out before the swap
    bool fade_late;
    std::atomic<uint32_t> want, ready;   // (gen << 8) | (model << 4) | poly index
    std::atomic<uint32_t> swaps, late;
    float bg_in[kChunk], bg_out[kChunk], bg_aux[kChunk];   // background thread's scratch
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

const int32_t kPoly[3] = {1, 2, 4};

uint32_t pack(uint32_t gen, int model, int poly) { return (gen << 8) | ((uint32_t)model << 4) | (uint32_t)poly; }

// a Part's resonator configuration: set_polyphony/set_model, then one silent chunk so that
// Part::Process runs ConfigureResonators (the expensive part) here, not in the audio thread
void configure(St *s, int k, int model, int poly)
{
    rings::Part &P = s->part[k];
    P.set_polyphony(kPoly[poly]);
    P.set_model((rings::ResonatorModel)model);
    rings::PerformanceState ps;
    ps.strum = ps.internal_exciter = ps.internal_strum = ps.internal_note = false;
    ps.tonic = ps.note = ps.fm = 0.0f;
    ps.chord = 0;
    rings::Patch pa;
    pa.structure = pa.brightness = pa.damping = pa.position = 0.5f;
    for (size_t i = 0; i < kChunk; i++)
        s->bg_in[i] = 0.0f;
    P.Process(ps, pa, s->bg_in, s->bg_out, s->bg_aux, kChunk);
}

// process thread: publish the current target to the background thread
void request(St *s)
{
    s->req_blk = s->blk;
    s->pending = true;
    uint32_t w = pack((s->want.load(std::memory_order_relaxed) >> 8) + 1, s->target_model, s->target_poly);
    s->want.store(w, std::memory_order_release);
}

amyx_dsp_mem_req_t mem_req(float, uint32_t)
{
    amyx_dsp_mem_req_t r = {sizeof(St), 0};   // two Parts + two reverb RAMs: ~354 KiB (PSRAM)
    return r;
}

int init(void *mem, void *, float sr, uint32_t)
{
    state_restore();
    St *s = new (mem) St;
    s->strummer.Init(0.01f, rings::kSampleRate / kChunk);
    for (int i = 0; i < P_N; i++)
        s->p[i] = kParams[i].def;
    s->active = 0;
    s->active_a.store(0);
    s->active_model = s->target_model = (int)kParams[P_MODEL].def;
    s->active_poly = s->target_poly = (int)kParams[P_POLY].def;
    s->part[0].Init(s->reverb[0]);
    configure(s, 0, s->active_model, s->active_poly);   // here, not in the first process()
    s->blk = s->req_blk = 0;
    s->pending = s->deferred = false;
    s->fading = 0;
    s->fade_late = false;
    s->want.store(pack(0, s->active_model, s->active_poly));
    s->ready.store(s->want.load());
    s->swaps.store(0);
    s->late.store(0);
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
    s->part[s->active].Process(ps, pa, s->in, s->out, s->aux, kChunk);
    float g = s->p[P_LEVEL];
    int sm = (int)s->p[P_STEREO];
    if (sm == 1 || (sm == 2 && s->active_poly == 0 &&
                    (s->active_model == rings::RESONATOR_MODEL_MODAL || s->active_model == rings::RESONATOR_MODEL_FM_VOICE)))
        for (size_t i = 0; i < kChunk; i++)
            s->out[i] = s->aux[i] = s->out[i] + s->aux[i];
    if (s->fading) {   // fade-out of the playing Part before the swap
        float g0 = g * (float)s->fading / kFadeChunks, g1 = g * (float)(s->fading - 1) / kFadeChunks;
        for (size_t i = 0; i < kChunk; i++) {
            float gi = g0 + (g1 - g0) * (float)i / (float)kChunk;
            s->out_l[i] = s->out[i] * gi;
            s->out_r[i] = s->aux[i] * gi;
        }
        if (--s->fading == 0) {
            s->active = 1 - s->active;
            s->active_model = s->target_model;
            s->active_poly = s->target_poly;
            s->active_a.store(s->active, std::memory_order_release);
            s->pending = false;
            s->swaps.fetch_add(1, std::memory_order_relaxed);
            if (s->fade_late)
                s->late.fetch_add(1, std::memory_order_relaxed);
            if (s->deferred) {   // a request during the fade: now for the new shadow
                s->deferred = false;
                if (s->target_model != s->active_model || s->target_poly != s->active_poly)
                    request(s);
            }
        }
        return;
    }
    for (size_t i = 0; i < kChunk; i++) {
        s->out_l[i] = s->out[i] * g;
        s->out_r[i] = s->aux[i] * g;
    }
}

void process(void *mem, amyx_dsp_io_t *io)
{
    St *s = st(mem);
    // a prepared Part: the fade-out starts exactly kSwapBlocks blocks after the request (late if
    // the background preparation isn't ready by then)
    if (s->pending && !s->fading && s->blk >= s->req_blk + kSwapBlocks &&
        s->ready.load(std::memory_order_acquire) == s->want.load(std::memory_order_relaxed)) {
        s->fading = kFadeChunks;
        s->fade_late = s->blk > s->req_blk + kSwapBlocks;
    }
    s->blk++;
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
        s->reverb[s->active][i] = 0;
}

void set_param(void *mem, uint32_t i, float v)
{
    St *s = st(mem);
    if (i >= P_N)
        return;
    s->p[i] = clampf(v, kParams[i].min, kParams[i].max);
    if (i != P_MODEL && i != P_POLY)
        return;
    int m = (int)s->p[P_MODEL], po = (int)s->p[P_POLY];
    if (m == s->target_model && po == s->target_poly)
        return;
    s->target_model = m;
    s->target_poly = po;
    if (s->fading)
        s->deferred = true;   // the shadow is being faded to: publish after the swap
    else if (m == s->active_model && po == s->active_poly && s->pending) {
        // back to the playing configuration: cancel (the shadow keeps its stale preparation)
        s->pending = false;
        s->ready.store(s->want.load(std::memory_order_relaxed), std::memory_order_relaxed);
    } else if (m != s->active_model || po != s->active_poly)
        request(s);
}

// background thread: Init + configure the shadow Part. Runs only while want != ready; process()
// swaps only when they are equal and never touches the shadow before the swap.
int background(void *mem)
{
    St *s = st(mem);
    uint32_t w = s->want.load(std::memory_order_acquire);
    if (w == s->ready.load(std::memory_order_acquire))
        return 0;
    int k = 1 - s->active_a.load(std::memory_order_acquire);
    s->part[k].Init(s->reverb[k]);
    configure(s, k, (int)((w >> 4) & 0xF), (int)(w & 0xF));
    s->ready.store(w, std::memory_order_release);
    return s->want.load(std::memory_order_acquire) != w;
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

void param_str(void *mem, uint32_t i, float v, char *buf, uint32_t len)
{
    if (!buf || !len)
        return;
    int k = (int)(v + 0.5f);
    const char *t = nullptr;
    static const char *const kPolyS[3] = {"1", "2", "4"};
    if ((i == P_MODEL || i == P_MODEL_ACTIVE) && k >= 0 && k < 6) t = kModels[k];
    else if (i == P_POLY && k >= 0 && k < 3) t = kPolyS[k];
    else if (i == P_EXCITER && k >= 0 && k < 3) t = kExc[k];
    else if (i == P_STRUM && k >= 0 && k < 2) t = kStrum[k];
    else if (i == P_ROUTE && k >= 0 && k < 3) t = kRoute[k];
    else if (i == P_STEREO && k >= 0 && k < 3) t = kStereo[k];
    else if (i == P_CHORD && k >= 0 && k < 11) t = (mem && (int)st(mem)->p[P_POLY] == 2) ? kIntervals[k] : kChords[k];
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
    background,
    kSwapBlocks,
    swap_stats,
    get_param,
    // the exciter: ADC L or USB OUT 3+4
    AMYX_DSP_BUS(AMYX_DSP_IN_ADC_L) | AMYX_DSP_BUS(AMYX_DSP_IN_USB_3) | AMYX_DSP_BUS(AMYX_DSP_IN_USB_4),
    AMYX_DSP_BUS(AMYX_DSP_OUT_DAC_L) | AMYX_DSP_BUS(AMYX_DSP_OUT_DAC_R) | AMYX_DSP_BUS(AMYX_DSP_OUT_USB_IN_1) |
        AMYX_DSP_BUS(AMYX_DSP_OUT_USB_IN_2),
    (uint32_t)kChunk,    // latency: the chunk FIFO
};
