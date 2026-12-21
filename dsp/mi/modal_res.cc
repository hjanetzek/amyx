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
// Rendering: fixed 16-frame chunks (the module uses 24; the strummer, the note filter and the
// string LFOs are set up for the chunk rate, amyx-mi AMYX_RINGS_CHUNK) through a FIFO: +16
// frames (0.33 ms) latency, output independent of the host block size. Memory: the Part object and
// the 64 KiB reverb RAM in mem. Sample rate: the module's kSampleRate is a runtime value
// (amyx-mi), set to the host's rate at init, so 44.1 kHz runs with the module's own tuning
// and time constants; only the reverb's delay lengths are in samples (8.8 % shorter at 44.1 kHz:
// a slightly smaller room).
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstring>
#include <new>

#include "amyx_dsp.h"
#include "amyx_mpe_route.h"
#include "mi_glue.h"
#include "rings/dsp/part.h"
#include "rings/dsp/strummer.h"
#include "stmlib/dsp/units.h"

namespace rings {
float kSampleRate = 48000.0f;   // the module's rate, at run time (rings/dsp/dsp.h, amyx-mi)
}

namespace {

using namespace amyx_mi;

// 16 frames: 2 chunks per 32-frame block exactly (constant cost per block; the module's own 24
// would alternate 1 and 2 chunks per block: the worst block 1.5x the mean). <= kMaxBlockSize.
const size_t kChunk = 16;
static_assert(kChunk <= rings::kMaxBlockSize, "chunk");
const size_t kReverbWords = 32768;            // the module's reverb_buffer (one per Part)
// Build options for small hosts (MicroDexed-touch: Teensy 4, ~166 KB heap, no PSRAM):
//   AMYX_MODAL_RES_SINGLE_PART: one Part (110 KB) instead of two: no shadow; a model/polyphony
//     change fades the Part out at once, background() reconfigures it in place while the plugin
//     is silent (the module itself re-initializes in place), and it plays again at the first
//     chunk at or after the request + kSwapFrames (late if the preparation isn't done by then)
//   AMYX_MODAL_RES_NO_REVERB: no reverb RAM (64 KiB per Part); String+Reverb plays as String
// The default build (both off) is the board's and the LV2 bundles'.
#ifdef AMYX_MODAL_RES_SINGLE_PART
const int kNumParts = 1;
#else
const int kNumParts = 2;
#endif
#ifdef AMYX_MODAL_RES_NO_REVERB
const int kReverbParts = 0;
#else
const int kReverbParts = kNumParts;
#endif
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
// the same in frames (API v7 swap_frames): the fade starts at the first chunk starting at or after
// request frame + kSwapFrames, the same frame for any host block size (n = 32: the chunk of the
// 96th block, as before)
const uint64_t kSwapFrames = 96u * 32u;
const int kFadeChunks = 2;
const uint32_t kQuietChunks = 64;     // 21 ms at 48 kHz below kQuietPeak before freezing
const float kQuietPeak = 1e-5f;       // -100 dBFS
const uint32_t kRvClearWords = 512;   // per 16-frame chunk: 2 KiB per 32-frame block, all of it in 21 ms

// Parameters in display order (= the LV2 port order, 4h; stable forever: append only), in blocks
// of <= 4: Resonator (structure, brightness, damping, position), Model (model, polyphony, chord,
// coarse), Input (exciter, strum, input_gain, level), Setup (route, stereo).
enum { P_STRUCTURE, P_BRIGHTNESS, P_DAMPING, P_POSITION, P_MODEL, P_POLY, P_CHORD, P_COARSE, P_EXCITER, P_STRUM,
       P_IN_GAIN, P_LEVEL, P_ROUTE, P_STEREO, P_MODEL_ACTIVE, P_NOTE_MODE,
       // 1.5: the per-voice MPE routing (dsp/mpe/amyx_mpe_route.h)
       P_PRESS_DEST, P_PRESS_AMT, P_TIMBRE_DEST, P_TIMBRE_AMT, P_CC1_NUM, P_CC1_DEST, P_CC1_AMT, P_CC2_NUM,
       P_CC2_DEST, P_CC2_AMT, P_CC3_NUM, P_CC3_DEST, P_CC3_AMT,
       // 1.6: the CV inputs (global), the same destinations, and a CV strum trigger
       P_CV1_DEST, P_CV1_AMT, P_CV2_DEST, P_CV2_AMT, P_CV_STRUM,
       P_VOICE_MODES, P_N_ALL };   // P_MODEL_ACTIVE: output (v5); P_VOICE_MODES: the 16-voice builds only

// The polyphony levels (index = the polyphony param): 1/2/4, the module's, and with more voice
// capacity (AMYX_RINGS_MAX_POLYPHONY, amyx-mi: 16 in the host/LV2 builds, 4 on the board) 8 and 16
// with a per-voice budget (1.4): voice_modes modes per modal voice, 2 strings per sympathetic voice,
// the 4-voice chords. The voice_modes param exists only in those builds.
#if AMYX_RINGS_MAX_POLYPHONY >= 16
const int32_t kPoly[] = {1, 2, 4, 8, 16};
#elif AMYX_RINGS_MAX_POLYPHONY >= 8
const int32_t kPoly[] = {1, 2, 4, 8};
#else
const int32_t kPoly[] = {1, 2, 4};
#endif
const int kPolyLevels = (int)(sizeof kPoly / sizeof kPoly[0]);
const int P_N = kPolyLevels > 3 ? P_N_ALL : P_VOICE_MODES;

const amyx_dsp_param_t kParams[P_N] = {
    {"structure", "", 0.0f, 1.0f, 0.4f, 0, "Resonator"},
    {"brightness", "", 0.0f, 1.0f, 0.5f, 0, "Resonator"},
    {"damping", "", 0.0f, 1.0f, 0.5f, 0, "Resonator"},
    {"position", "", 0.0f, 1.0f, 0.5f, 0, "Resonator"},
    {"model", "", 0.0f, 5.0f, 0.0f, AMYX_DSP_PARAM_STEPPED, "Model"},
    {"polyphony", "", 0.0f, (float)(kPolyLevels - 1), 0.0f, AMYX_DSP_PARAM_STEPPED, "Model"},   // 1, 2, 4 (8, 16) voices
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
    // 1.2: how notes strum. 0 mono (the module: the newest held note sets the pitch, one strum per
    // chunk, the strummer's 10 ms inhibit); 1 poly: every note-on strums a voice of its own (Rings'
    // voice rotation), queued one per chunk past the inhibit, its velocity scaling the internal
    // exciter (Modal: the pulse, the string models: the noise burst; FM Voice: not)
    {"note_mode", "", 0.0f, 1.0f, 0.0f, AMYX_DSP_PARAM_STEPPED, "Notes"},
    // 1.5: per-voice MPE routing (amyx_mpe_route.h): a destination (Off, Damping, Brightness,
    // Position, Structure, Volume, Bright+Pos) and an amount (-1..1, the sign inverts) per
    // source; the defaults are 1.3's fixed mapping (pressure -> damping, timbre -> Bright+Pos)
    {"mpe_pressure_dest", "", 0.0f, 6.0f, 1.0f, AMYX_DSP_PARAM_STEPPED, "MPE"},
    {"mpe_pressure_amount", "", -1.0f, 1.0f, 1.0f, 0, "MPE"},
    {"mpe_timbre_dest", "", 0.0f, 6.0f, 6.0f, AMYX_DSP_PARAM_STEPPED, "MPE"},
    {"mpe_timbre_amount", "", -1.0f, 1.0f, 1.0f, 0, "MPE"},
    {"mpe_cc1_number", "", 0.0f, 119.0f, 85.0f, AMYX_DSP_PARAM_STEPPED, "MPE CC1"},
    {"mpe_cc1_dest", "", 0.0f, 6.0f, 0.0f, AMYX_DSP_PARAM_STEPPED, "MPE CC1"},
    {"mpe_cc1_amount", "", -1.0f, 1.0f, 1.0f, 0, "MPE CC1"},
    {"mpe_cc2_number", "", 0.0f, 119.0f, 86.0f, AMYX_DSP_PARAM_STEPPED, "MPE CC2"},
    {"mpe_cc2_dest", "", 0.0f, 6.0f, 0.0f, AMYX_DSP_PARAM_STEPPED, "MPE CC2"},
    {"mpe_cc2_amount", "", -1.0f, 1.0f, 1.0f, 0, "MPE CC2"},
    {"mpe_cc3_number", "", 0.0f, 119.0f, 87.0f, AMYX_DSP_PARAM_STEPPED, "MPE CC3"},
    {"mpe_cc3_dest", "", 0.0f, 6.0f, 0.0f, AMYX_DSP_PARAM_STEPPED, "MPE CC3"},
    {"mpe_cc3_amount", "", -1.0f, 1.0f, 1.0f, 0, "MPE CC3"},
    // 1.6: the CV inputs onto the same destinations, for every voice, per 16-frame chunk: cv_in / 5 V
    // (+-1, the LV2 cv_in ports' -1..1) x amount; cv_strum: a rising edge (0.3 up, 0.15 down, i.e.
    // 1.5 V / 0.75 V) strums like a note-on (poly: a new voice at the last note)
    {"cv_in1_dest", "", 0.0f, 6.0f, 0.0f, AMYX_DSP_PARAM_STEPPED, "CV In"},
    {"cv_in1_amount", "", -1.0f, 1.0f, 1.0f, 0, "CV In"},
    {"cv_in2_dest", "", 0.0f, 6.0f, 0.0f, AMYX_DSP_PARAM_STEPPED, "CV In"},
    {"cv_in2_amount", "", -1.0f, 1.0f, 1.0f, 0, "CV In"},
    {"cv_strum", "", 0.0f, 2.0f, 0.0f, AMYX_DSP_PARAM_STEPPED, "CV Strum"},
#if AMYX_RINGS_MAX_POLYPHONY > 4
    // 1.4 (more than 4 voices only): the modes of each modal voice (the module shares 64 modes:
    // 64 / polyphony - 4 per voice up to 4 voices); even, the cost per voice is about linear in it
    {"voice_modes", "", 8.0f, 60.0f, 24.0f, AMYX_DSP_PARAM_STEPPED, "Voices"},
#endif
};

// API v8 display labels (params order; NULL = derived from the name)
const amyx_dsp_param_info_t kParamInfo[P_N] = {
    {"Structure", nullptr, nullptr, 0},
    {"Brightness", nullptr, nullptr, 0},
    {"Damping", nullptr, nullptr, 0},
    {"Position", nullptr, nullptr, 0},
    {"Model", nullptr, nullptr, 0},
    {"Polyphony", nullptr, nullptr, 0},
    {"Chord", nullptr, nullptr, 0},
    {"Coarse Tune", "Coarse", nullptr, 0},
    {"Exciter", nullptr, nullptr, 0},
    {"Strum", nullptr, nullptr, 0},
    {"Input Gain", nullptr, nullptr, 0},
    {"Level", nullptr, nullptr, 0},
    {"Route", nullptr, nullptr, 0},
    {"Stereo", nullptr, nullptr, 0},
    {"Active Model", "Act. Model", nullptr, 0},
    {"Note Mode", nullptr, nullptr, 0},
    {"Pressure To", nullptr, nullptr, 0},
    {"Pressure Amt", nullptr, nullptr, 0},
    {"Timbre To", nullptr, nullptr, 0},
    {"Timbre Amt", nullptr, nullptr, 0},
    {"CC1 Number", nullptr, nullptr, 0},
    {"CC1 To", nullptr, nullptr, 0},
    {"CC1 Amt", nullptr, nullptr, 0},
    {"CC2 Number", nullptr, nullptr, 0},
    {"CC2 To", nullptr, nullptr, 0},
    {"CC2 Amt", nullptr, nullptr, 0},
    {"CC3 Number", nullptr, nullptr, 0},
    {"CC3 To", nullptr, nullptr, 0},
    {"CC3 Amt", nullptr, nullptr, 0},
    {"CV1 To", nullptr, nullptr, 0},
    {"CV1 Amt", nullptr, nullptr, 0},
    {"CV2 To", nullptr, nullptr, 0},
    {"CV2 Amt", nullptr, nullptr, 0},
    {"CV Strum", nullptr, nullptr, 0},
#if AMYX_RINGS_MAX_POLYPHONY > 4
    {"Voice Modes", nullptr, nullptr, 0},
#endif
};

// enumeration labels (<= 10 characters; the values are stable forever)
const char *const kModels[6] = {"Modal", "Sympathet.", "String", "FM Voice", "Symp. Q", "Str+Verb"};
const char *const kExc[3] = {"ADC L", "USB 3+4", "Internal"};
const char *const kStrum[2] = {"Notes", "Onsets"};
const char *const kRoute[3] = {"DAC Add", "DAC Insert", "USB IN"};
const char *const kStereo[3] = {"Odd/Even", "Mono", "Auto"};
const char *const kNoteMode[2] = {"Mono", "Poly"};
// chord names (performance_state.chord -> the BRYAN_CHORDS table of rings/dsp/part.cc, which
// rings/dsp/dsp.h enables): polyphony 1 and 2 play these chords; with 4 voices the table holds
// two-note intervals instead
const char *const kChords[11] = {"Oct", "5th", "sus4", "m", "m7", "m9", "m11", "6/9", "M9", "M7", "M"};
const char *const kIntervals[11] = {"-Oct", "M2", "m3", "M3", "4th", "5th", "M6", "m7", "M7", "Oct", "+-Oct"};

// API v6 parts: the voices render as parts (one per voice; num_parts = the polyphony). Per call,
// num_parts() plans every 16-frame chunk that completes in it (input FIFO, noise gate, strummer,
// note filter, voice allocation, which Part, fade gains); process_part(v) renders voice v of those
// chunks (rings::Part's voice loop body, verbatim, with per-call buffers); process_mix() sums the
// voices in voice order (the same float operations as Part::Process) and runs the shared stages
// (String+Reverb's reverb, the limiter, stereo/level/fade) and the output FIFO.
const uint32_t kMaxChunks = 64;   // chunks completing in one call: (15 + n) / 16, n <= 1009 (plan[]: after St, sized for max_block)
const uint32_t kParts = rings::kMaxPolyphony;

struct ChunkPlan {
    float in[kChunk];                    // the exciter input, after the gate/strummer/anti-denormal
    rings::PerformanceState ps;
    rings::Patch pa;
    int part;                            // which Part (0/1) renders this chunk
    int poly;                            // its polyphony
    int32_t active_voice;
    float note[rings::kMaxPolyphony];
    float vel[rings::kMaxPolyphony];     // the internal exciter's level per voice (note_mode poly; 1 mono)
    bool mono, fade;
    bool rv_skip;                        // String+Reverb: the reverb buffer is still being cleared (reset)
    bool in_zero;                        // the chunk's raw exciter input was all zero (or unused)
    float g0, g1;                        // the gain ramp (g0 == g1 when not fading)
    // API v9 per-voice expression (1.3): the voices' targets for this chunk, which voices have a
    // non-neutral target, and whether the strummed voice jumps to its new note's values
    float xt[rings::kMaxPolyphony][8];
    uint32_t xon;
    bool xsnap;
    float cv[2];                         // 1.6: the CV inputs (cv_in / 5 V, +-1) for this chunk
    bool cv_on;                          // a CV route is on with a non-zero CV: every voice is patched
};

struct St {
    rings::Part part[kNumParts];
#ifndef AMYX_MODAL_RES_NO_REVERB
    uint16_t reverb[kReverbParts][kReverbWords];
#endif
    rings::Strummer strummer;
    // background preparation (API v4): process thread <-> background thread, SPSC
    int active;                          // the playing Part (process thread)
    std::atomic<int> active_a;           // the same, for the background thread
    int active_model, active_poly;       // the playing Part's configuration
    int target_model, target_poly;       // the last request
    uint64_t frames, req_frame;          // input frames consumed; the frame of the last request
    bool pending, deferred;
    int fading;                          // chunks left of the fade-out before the swap
    bool fade_late;
    std::atomic<uint32_t> want, ready;   // (gen << 8) | (model << 4) | poly index
    std::atomic<uint32_t> swaps, late;
    float bg_in[kChunk], bg_out[kChunk], bg_aux[kChunk];   // background thread's scratch
    float p[P_N];
    float in_level;
    uint8_t notes[16];
    int nnotes;
    float bend;
    float pbend;                         // note_mode poly: the global bend every voice follows (smoothed)
    bool strum_pending;
    // note_mode poly: note-ons waiting for their strum (one per chunk), the newest strummed note,
    // the velocity each voice was strummed with (per Part)
    uint8_t qnote[16];
    float qvel[16];
    uint32_t qh, qt;
    float poly_note;
    float vvel[kNumParts][rings::kMaxPolyphony];
    // API v9 per-note expression (1.3; neutral: the 1.2 sound). Notes carry ids (the host's, or
    // synthesized for plain note_on: -2, -3, ...); a note's expression targets live in its record
    // until it strums a voice, then in the voice's (vx). The voices' current (smoothed) values are
    // owned by process_part(voice) (vxc/vxa: no other thread touches them: split == serial)
    struct NoteRec {
        int32_t id;
        uint8_t key, used, held;
        uint32_t age;
        float x[8];
    } nr[16];
    int32_t note_id[16];                 // the ids of notes[] (the held keys, mono note_mode)
    int32_t qid[16];                     // the ids of the poly queue's notes
    int32_t vid[rings::kMaxPolyphony];   // the note each voice plays (kNoNote: none)
    uint8_t vheld[rings::kMaxPolyphony];
    uint32_t vton[rings::kMaxPolyphony], vtoff[rings::kMaxPolyphony], xclock;
    float vx[rings::kMaxPolyphony][8];   // targets
    float gx[8];                         // note_id -1: every voice, and new notes start from it
    float vxc[rings::kMaxPolyphony][8];  // current values (process_part)
    uint8_t vxa[rings::kMaxPolyphony];   // vxc not neutral (process_part)
    int32_t plain_id;
    std::atomic<int> voice_modes;
    uint8_t cv_gate;                     // 1.6: cv_strum's Schmitt trigger state        // (1.4) the voice_modes param, for the background's configure
    float in[kChunk], out[kChunk], aux[kChunk];
    float out_l[kChunk], out_r[kChunk];
    uint32_t pos;
    // API v6 plan (written by num_parts, read by the parts and the mix)
    uint32_t pos0, nchunks, nparts;
    bool publish_deferred;               // a deferred request, published at the next num_parts
    // reset(): the active Part's reverb RAM (64 KiB in PSRAM) is cleared incrementally, kRvClearWords
    // per planned chunk (num_parts, serial), instead of one memset (> 2 blocks on the board); until it
    // is clear, String+Reverb renders without its reverb (no stale tail is heard or recirculated)
    int rv_clear_part;                   // -1: nothing to clear
    uint32_t rv_clear_pos;
    ChunkPlan *plan;                     // (15 + max_block) / 16 entries, after St and the scratch
    bool parked;                         // AMYX_MODAL_RES_SINGLE_PART: faded out, being reconfigured
    // quiescence (API v7 is_silent): after kQuietChunks chunks below -100 dBFS with zero input, no
    // strum, no fade/swap/reverb clear pending, process() freezes: blocks with zero input and no
    // events then render nothing (state untouched, output zero), so skipping them is exact. Any
    // event, control call or nonzero input thaws it (resuming from the frozen state)
    uint32_t quiet_chunks;
    std::atomic<bool> quiescent;
    bool idle;                           // this block: frozen (num_parts -> process_mix)
    // per-voice RNG streams (voice 0: the global one) per Part, and the background's scratch stream
    uint32_t rng[kNumParts][kParts], rng_cfg[kNumParts];
    uint32_t rng_g;                      // the "global" stream (voice 0, init): in mem, not stmlib's
                                         // Random::rng_state_ (modal_res has no writable globals)
    // process(): its own part scratch, after St in mem (kParts x 2 channels x pframes)
    uint32_t pframes;
    float *scratch;
};

St *st(void *mem) { return static_cast<St *>(mem); }


// API v9 per-voice expression (1.3): the kinds modal_res keeps (index into the x[] arrays) and their
// neutral values; the mapping onto the patch is in process_part (voice_patch)
enum { X_TUN = 0, X_PRESS, X_BRIGHT, X_VOL, X_REL, X_CC1, X_CC2, X_CC3, X_N };   // X_CC*: 1.5, the mpe_cc<n> CCs
const float kXNeutral[X_N] = {0.0f, 0.0f, 0.5f, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f};
const int32_t kNoNote = (int32_t)0x80000000;
const float kXSmooth = 0.15f;   // per 16-frame chunk: ~2 ms at 48 kHz (bend glides, no zipper)

void x_neutral(float *x)
{
    for (int k = 0; k < X_N; k++)
        x[k] = kXNeutral[k];
}

bool x_is_neutral(const float *x)
{
    for (int k = 0; k < X_N; k++)
        if (x[k] != kXNeutral[k])
            return false;
    return true;
}
static_assert(X_N == 8, "ChunkPlan::xt / St: 8 expression kinds");

void x_reset(St *s)   // init, reset: every note and voice neutral
{
    for (auto &r : s->nr)
        r.used = 0;
    for (int v = 0; v < rings::kMaxPolyphony; v++) {
        s->vid[v] = kNoNote;
        s->vheld[v] = 0;
        s->vton[v] = s->vtoff[v] = 0;
        x_neutral(s->vx[v]);
        x_neutral(s->vxc[v]);
        s->vxa[v] = 0;
    }
    x_neutral(s->gx);
    s->xclock = 1;
}

St::NoteRec *rec_find(St *s, int32_t id)
{
    for (auto &r : s->nr)
        if (r.used && r.id == id)
            return &r;
    return nullptr;
}

St::NoteRec *rec_new(St *s, int32_t id, uint8_t key)
{
    St::NoteRec *r = nullptr;
    for (auto &q : s->nr)   // a free record, else the oldest (released ones first)
        if (!q.used) {
            r = &q;
            break;
        }
    for (int pass = 0; !r && pass < 2; pass++)
        for (auto &q : s->nr)
            if ((pass || !q.held) && (!r || q.age < r->age))
                r = &q;
    r->id = id;
    r->key = key;
    r->used = 1;
    r->held = 1;
    r->age = s->xclock++;
    for (int k = 0; k < X_N; k++)
        r->x[k] = k == X_REL ? 0.0f : s->gx[k];
    return r;
}

// note_mode poly: the voice a new note strums. Predictable stealing (1.3): a voice whose note was
// released (the oldest release first; never-used voices count as released at 0), else the oldest
// held one. (1.2: round robin)
int32_t pick_voice(const St *s, int32_t poly)
{
    int32_t best = -1;
    for (int32_t v = 0; v < poly; v++)
        if (!s->vheld[v] && (best < 0 || s->vtoff[v] < s->vtoff[best]))
            best = v;
    if (best >= 0)
        return best;
    best = 0;
    for (int32_t v = 1; v < poly; v++)
        if (s->vton[v] < s->vton[best])
            best = v;
    return best;
}

// a voice starts the note `id` (its expression from the note's record, or the global values)
void voice_start(St *s, int32_t v, int32_t id)
{
    St::NoteRec *r = id == kNoNote ? nullptr : rec_find(s, id);
    s->vid[v] = id;
    s->vheld[v] = r ? r->held : 0;
    s->vton[v] = s->xclock++;
    if (!s->vheld[v])
        s->vtoff[v] = s->vton[v];
    for (int k = 0; k < X_N; k++)
        s->vx[v][k] = r ? r->x[k] : (k == X_REL ? 0.0f : s->gx[k]);
    if (r && !r->held)
        r->used = 0;   // released before its strum: the voice has it all now
}

uint32_t pack(uint32_t gen, int model, int poly) { return (gen << 8) | ((uint32_t)model << 4) | (uint32_t)poly; }

// RNG streams: voice 0 draws from the global stream (as the module: polyphony 1 renders as before);
// voices 1..3 have their own, so voices are independent (parts). String i belongs to voice
// i % polyphony. During the background's configure chunk the Part draws from a scratch stream
// (the global one belongs to the playing Part's voice 0, on another thread)
void set_rngs(St *s, int k, int poly, bool scratch)
{
    rings::Part &P = s->part[k];
    uint32_t *g = &s->rng_g;
    for (int v = 0; v < rings::kMaxPolyphony; v++)
        P.plucker_[v].set_rng(scratch ? &s->rng_cfg[k] : v == 0 ? g : &s->rng[k][v]);
    for (int i = 0; i < rings::kNumStrings; i++) {
        int v = i % kPoly[poly];
        P.string_[i].set_rng(scratch ? &s->rng_cfg[k] : v == 0 ? g : &s->rng[k][v]);
    }
}

// a Part's resonator configuration: set_polyphony/set_model, then one silent chunk so that
// Part::Process runs ConfigureResonators (the expensive part) here, not in the audio thread.
// global_rng: init (serial) draws from the global stream as before; the background doesn't
void configure(St *s, int k, int model, int poly, bool global_rng)
{
    rings::Part &P = s->part[k];
    for (int v = 1; v < rings::kMaxPolyphony; v++)
        s->rng[k][v] = 0x9E3779B9u * (uint32_t)(v + 4 * k);   // reseeded with every configuration
    s->rng_cfg[k] = 0x2545F491u + (uint32_t)k;
    set_rngs(s, k, poly, !global_rng);
    if (global_rng) {   // the configure chunk below: voice 0's objects on the global stream only
        uint32_t *g = &s->rng_g;
        for (int v = 0; v < rings::kMaxPolyphony; v++)
            P.plucker_[v].set_rng(g);
        for (int i = 0; i < rings::kNumStrings; i++)
            P.string_[i].set_rng(g);
    }
    P.set_voice_modes(s->voice_modes.load(std::memory_order_relaxed));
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
    set_rngs(s, k, poly, false);
}

// process thread: publish the current target to the background thread
void publish(St *s)
{
    uint32_t w = pack((s->want.load(std::memory_order_relaxed) >> 8) + 1, s->target_model, s->target_poly);
    s->want.store(w, std::memory_order_release);
}

void request(St *s)
{
    s->req_frame = s->frames;
    s->pending = true;
    if (kNumParts == 1) {   // single Part: fade out first; the background may touch it only when parked
        if (s->parked)
            publish(s);
        else if (!s->fading)
            s->fading = kFadeChunks;
        return;
    }
    publish(s);
}

uint32_t part_frames(uint32_t max_block) { return (max_block + (uint32_t)kChunk - 1u + 3u) & ~3u; }

size_t st_size() { return (sizeof(St) + 15u) & ~(size_t)15u; }

uint32_t plan_entries(uint32_t max_block) { return (15u + max_block) / (uint32_t)kChunk; }

size_t scratch_bytes(uint32_t max_block) { return (size_t)kParts * 2u * part_frames(max_block) * sizeof(float); }

amyx_dsp_mem_req_t mem_req(float, uint32_t max_block)
{
    // two Parts + two reverb RAMs: ~354 KiB (PSRAM) -- one Part (+ none) with the build options --,
    // process()'s own part scratch, and the chunk plans of one call
    amyx_dsp_mem_req_t r = {st_size() + scratch_bytes(max_block) + (size_t)plan_entries(max_block) * sizeof(ChunkPlan), 0};
    return r;
}

uint16_t *reverb_ram(St *s, int k)
{
#ifdef AMYX_MODAL_RES_NO_REVERB
    (void)s;
    (void)k;
    return nullptr;
#else
    return s->reverb[k];
#endif
}

int init(void *mem, void *, float sr, uint32_t max_block)
{
    if ((15u + max_block) / kChunk > kMaxChunks)
        return -1;
    state_restore();
    St *s = new (mem) St;
    s->pframes = part_frames(max_block);
    s->scratch = reinterpret_cast<float *>(static_cast<char *>(mem) + st_size());
    s->plan = reinterpret_cast<ChunkPlan *>(static_cast<char *>(mem) + st_size() + scratch_bytes(max_block));
    s->parked = false;
    s->pos0 = s->nchunks = s->nparts = 0;
    s->publish_deferred = false;
    s->rv_clear_part = -1;
    s->rv_clear_pos = 0;
    // before anything derives from it (strummer, Part, filters). Process-wide (all instances share
    // one rate): write only on a change, so creating another instance doesn't race the reads of
    // instances rendering on other threads (MicroDexed-touch's slots).
    if (rings::kSampleRate != sr) rings::kSampleRate = sr;
    s->rng_g = 0x21;           // stmlib's Random::rng_state_ at boot (random.cc): as before
    s->strummer.Init(0.01f, rings::kSampleRate / kChunk);
    for (int i = 0; i < P_N; i++)
        s->p[i] = kParams[i].def;
    s->active = 0;
    s->active_a.store(0);
    s->voice_modes.store(24, std::memory_order_relaxed);
    s->cv_gate = 0;   // (kParams[P_VOICE_MODES].def where it exists)
    s->active_model = s->target_model = (int)kParams[P_MODEL].def;
    s->active_poly = s->target_poly = (int)kParams[P_POLY].def;
    s->part[0].Init(reverb_ram(s, 0));
    configure(s, 0, s->active_model, s->active_poly, true);   // here, not in the first process()
    s->frames = s->req_frame = 0;
    s->pending = s->deferred = false;
    s->fading = 0;
    s->fade_late = false;
    s->want.store(pack(0, s->active_model, s->active_poly));
    s->ready.store(s->want.load());
    s->swaps.store(0);
    s->late.store(0);
    s->in_level = 0.0f;
    s->nnotes = 0;
    s->bend = 0.0f;
    s->pbend = 0.0f;
    s->strum_pending = false;
    s->qh = s->qt = 0;
    s->poly_note = 60.0f;
    s->quiet_chunks = 0;
    s->quiescent.store(false);
    s->idle = false;
    for (int k = 0; k < kNumParts; k++)
        for (int v = 0; v < rings::kMaxPolyphony; v++)
            s->vvel[k][v] = 1.0f;
    for (size_t i = 0; i < kChunk; i++)
        s->in[i] = s->out_l[i] = s->out_r[i] = 0.0f;
    s->pos = 0;
    x_reset(s);
    s->plain_id = -2;
    return 0;
}

// (1.4) the voice_modes param on Part k's modal voices beyond 4 (cheap: the number of modes each
// resonator computes); process thread, for the playing Part (at a set_param and at a swap: a
// preparation may have used an older value)
void apply_voice_modes(St *s, int k)
{
    rings::Part &P = s->part[k];
    int n = s->voice_modes.load(std::memory_order_relaxed);
    P.set_voice_modes(n);
    if (P.polyphony_ > rings::kModulePolyphony && P.model_ == rings::RESONATOR_MODEL_MODAL)
        for (int v = 0; v < P.polyphony_; v++)
            P.resonator_[v].set_resolution(n);
}

const int32_t kPingPattern[] = {1, 0, 2, 1, 0, 2, 1, 0};   // rings/dsp/part.cc

// one chunk's planning: render_chunk()'s input stage + Part::Process up to the voice loop
void plan_chunk(St *s, ChunkPlan &c)
{
    rings::Patch &pa = c.pa;
    pa.structure = s->p[P_STRUCTURE];
    pa.brightness = s->p[P_BRIGHTNESS];
    pa.damping = s->p[P_DAMPING];
    pa.position = s->p[P_POSITION];
    rings::PerformanceState &ps = c.ps;
    int exc = (int)s->p[P_EXCITER];
    bool onsets = (int)s->p[P_STRUM] == 1;
    ps.internal_exciter = exc == 2;
    ps.internal_strum = onsets;   // onsets: the strummer's onset detector on the exciter input
    ps.internal_note = false;     // pitch always from our notes
    bool poly = !onsets && (int)s->p[P_NOTE_MODE] == 1;
    bool qstrum = false;
    float qvel = 1.0f;
    int32_t sid = kNoNote;   // the note the strum (if any) starts
    if (poly) {   // the next queued note-on (one per chunk), else no strum
        if (s->qh != s->qt) {
            uint32_t k = s->qt++ & 15u;
            s->poly_note = (float)s->qnote[k];
            qvel = s->qvel[k];
            sid = s->qid[k];
            qstrum = true;
        }
        ps.strum = qstrum;
        ps.note = s->poly_note;   // the global bend: every voice, below (1.3.1)
    } else {
        ps.strum = !onsets && s->strum_pending;
        ps.note = (s->nnotes ? (float)s->notes[s->nnotes - 1] : 60.0f) + s->bend;
        if (s->nnotes)
            sid = s->note_id[s->nnotes - 1];
    }
    s->strum_pending = false;
    ps.tonic = s->p[P_COARSE];
    ps.fm = 0.0f;
    ps.chord = (int32_t)s->p[P_CHORD];
    if (exc == 2)
        for (size_t i = 0; i < kChunk; i++)
            c.in[i] = 0.0f;
    // the module's input noise gate
    for (size_t i = 0; i < kChunk; i++) {
        float x = c.in[i];
        float error = x * x - s->in_level;
        s->in_level += error * (error > 0.0f ? 0.1f : 0.0001f);
        float gain = s->in_level <= 0.00003f ? (1.0f / 0.00003f) * s->in_level : 1.0f;
        c.in[i] = gain * x;
    }
    s->strummer.Process(onsets ? c.in : nullptr, kChunk, &ps);
    if (qstrum)
        ps.strum = true;   // a queued poly note strums past the inhibit
    // anti-denormal: the module runs on a Cortex-M4 with flush-to-zero; we don't (host x86 without
    // DAZ/FTZ, the ESP32-S3), so decaying resonator/reverb states would go subnormal. A +-1e-20
    // alternating offset (-400 dBFS) keeps them normal (after the onset detector)
    for (size_t i = 0; i < kChunk; i++)
        c.in[i] += (i & 1) ? -1e-20f : 1e-20f;
    // rings::Part::Process up to the voice loop (bypass is never set)
    c.part = s->active;
    if (s->parked) {   // single Part being reconfigured (background): silence, the Part untouched
        c.part = -1;
        c.poly = 0;
        c.active_voice = 0;
        c.mono = c.fade = false;
        c.rv_skip = true;
        c.g0 = c.g1 = 0.0f;
        c.xon = 0;
        c.xsnap = false;
        return;
    }
    if (s->rv_clear_part >= 0) {   // reset(): one more slice of the reverb RAM per chunk (any block size)
        uint32_t n = (uint32_t)kReverbWords - s->rv_clear_pos < kRvClearWords ? (uint32_t)kReverbWords - s->rv_clear_pos : kRvClearWords;
        memset(reverb_ram(s, s->rv_clear_part) + s->rv_clear_pos, 0, n * sizeof(uint16_t));
        s->rv_clear_pos += n;
        if (s->rv_clear_pos >= kReverbWords)
            s->rv_clear_part = -1;
    }
    c.rv_skip = s->rv_clear_part == c.part;
    rings::Part &P = s->part[c.part];
    P.ConfigureResonators();
    P.note_filter_.Process(ps.note, ps.strum);
    if (ps.strum) {
        // the outgoing voice keeps the filter's delayed stable note (the module: a CV edge must not
        // leak into it); note_mode poly assigns every voice its own note at its strum, so the
        // outgoing one keeps exactly that (the delayed note would be an older note: strums come
        // one chunk apart, the filter's delay is 12 chunks)
        if (!poly)
            P.note_[P.active_voice_] = P.note_filter_.stable_note();
        if (poly && P.polyphony_ > 1) {   // note_mode poly (1.3): predictable stealing
            P.active_voice_ = pick_voice(s, P.polyphony_);
        } else if (P.polyphony_ > 1 && P.polyphony_ & 1) {
            P.active_voice_ = kPingPattern[P.step_counter_ % 8];
            P.step_counter_ = (P.step_counter_ + 1) % 8;
        } else {
            P.active_voice_ = (P.active_voice_ + 1) % P.polyphony_;
        }
        voice_start(s, P.active_voice_, sid);
    }
    c.xsnap = ps.strum;
    c.xon = 0;
    for (int v = 0; v < rings::kMaxPolyphony; v++) {
        memcpy(c.xt[v], s->vx[v], sizeof c.xt[v]);
        if (!x_is_neutral(s->vx[v]))
            c.xon |= 1u << v;
    }
    P.note_[P.active_voice_] = P.note_filter_.note();
    c.poly = P.polyphony_;
    c.active_voice = P.active_voice_;
    if (ps.strum)
        s->vvel[c.part][P.active_voice_] = poly ? qvel : 1.0f;
    for (int v = 0; v < rings::kMaxPolyphony; v++) {
        c.note[v] = P.note_[v];
        c.vel[v] = s->vvel[c.part][v];
    }
    // note_mode poly: the global pitch bend moves every sounding voice (1.2/1.3.0 latched it into
    // the strummed voice only); smoothed per chunk like the per-note expression
    if (poly) {
        float d = s->bend - s->pbend;
        s->pbend = std::fabs(d) < 1e-5f ? s->bend : s->pbend + d * kXSmooth;
        if (s->pbend != 0.0f)
            for (int v = 0; v < rings::kMaxPolyphony; v++)
                c.note[v] += s->pbend;
    }
    // the output stage's decisions (render_chunk after Part::Process)
    float g = s->p[P_LEVEL];
    int sm = (int)s->p[P_STEREO];
    c.mono = sm == 1 || (sm == 2 && s->active_poly == 0 &&
                         (s->active_model == rings::RESONATOR_MODEL_MODAL || s->active_model == rings::RESONATOR_MODEL_FM_VOICE));
    c.fade = s->fading != 0;
    if (c.fade) {   // fade-out of the playing Part before the swap
        c.g0 = g * (float)s->fading / kFadeChunks;
        c.g1 = g * (float)(s->fading - 1) / kFadeChunks;
        if (--s->fading == 0 && kNumParts == 1) {   // single Part: parked; the background may prepare it from
            s->rv_clear_part = -1;                    // the next num_parts on (this block's parts and mix still
            s->parked = true;                         // render this fade chunk with it)
            s->publish_deferred = true;
        } else if (s->fading == 0) {
            if (s->rv_clear_part == s->active)   // retired: its next preparation (Part::Init) clears it
                s->rv_clear_part = -1;
            s->active = 1 - s->active;
            s->active_model = s->target_model;
            s->active_poly = s->target_poly;
            apply_voice_modes(s, s->active);   // (prepared, maybe with an older voice_modes)
            s->active_a.store(s->active, std::memory_order_release);
            s->pending = false;
            s->swaps.fetch_add(1, std::memory_order_relaxed);
            if (s->fade_late)
                s->late.fetch_add(1, std::memory_order_relaxed);
            // a request during the fade: published at the next num_parts, when no part of this
            // block renders the old Part any more
            if (s->deferred)
                s->publish_deferred = true;
        }
    } else {
        c.g0 = c.g1 = g;
    }
}

void thaw(St *s);

uint32_t num_parts(void *mem, const amyx_dsp_io_t *io)
{
    St *s = st(mem);
    if (s->publish_deferred) {   // a request deferred during the last fade: for the new shadow
        s->publish_deferred = false;
        s->deferred = false;
        if (kNumParts == 1)
            publish(s);   // single Part: parked since the last block; now the background may prepare it
        else if (s->target_model != s->active_model || s->target_poly != s->active_poly)
            request(s);
    }
    // the input FIFO: every chunk completing in this call
    int exc = (int)s->p[P_EXCITER];
    float gain = s->p[P_IN_GAIN];
    const float *a = io->in[exc == 0 ? AMYX_DSP_IN_ADC_L : AMYX_DSP_IN_USB_3];
    const float *b = io->in[AMYX_DSP_IN_USB_4];
    s->pos0 = s->pos;
    s->nchunks = 0;
    s->nparts = 0;
    s->idle = false;
    // 1.6: the CV inputs (per block from the host; every chunk of this call), the strum trigger
    float cvn[2] = {0.0f, 0.0f};
    const bool cv_routed = s->p[P_CV1_DEST] != 0.0f || s->p[P_CV2_DEST] != 0.0f;
    const int cv_strum = (int)s->p[P_CV_STRUM];
    if (cv_routed || cv_strum)
        for (int k = 0; k < 2; k++)
            cvn[k] = clampf(io->cv_in[k] * 0.2f, -1.0f, 1.0f);   // +-5 V = full scale
    if (cv_strum == 1 || cv_strum == 2) {   // Schmitt trigger, 0.3 up / 0.15 down
        float v = cvn[cv_strum - 1];
        if (!s->cv_gate && v > 0.3f) {
            s->cv_gate = 1;
            thaw(s);
            s->strum_pending = true;   // mono: the module's strum at the current note
            if ((int)s->p[P_NOTE_MODE] == 1 && s->qh - s->qt < 16u) {   // poly: a voice of its own, the last note
                s->qnote[s->qh & 15u] = (uint8_t)(s->poly_note + 0.5f);
                s->qvel[s->qh & 15u] = 1.0f;
                s->qid[s->qh & 15u] = kNoNote;
                s->qh++;
            }
        } else if (s->cv_gate && v < 0.15f) {
            s->cv_gate = 0;
        }
    }
    const bool cv_on = cv_routed && (cvn[0] != 0.0f || cvn[1] != 0.0f);
    if (s->quiescent.load(std::memory_order_relaxed)) {   // frozen: stays so on zero input
        bool zero = true;
        for (uint32_t i = 0; exc != 2 && i < io->n && zero; i++)
            zero = a[i] == 0.0f && (exc != 1 || b[i] == 0.0f);
        if (zero) {
            s->idle = true;
            s->frames += io->n;
            s->pos = (s->pos + io->n) % kChunk;   // (the input FIFO holds zeros; the output FIFO too)
            return 0;
        }
        s->quiescent.store(false, std::memory_order_relaxed);
        s->quiet_chunks = 0;
    }
    uint32_t pos = s->pos;
    for (uint32_t i = 0; i < io->n; i++) {
        // clipped to +-1 like the module's codec input: the resonators (FM voice) aren't stable
        // beyond full scale (non-finite output at in_gain 2.4 on full-scale noise)
        s->in[pos] = clampf(gain * (exc == 1 ? 0.5f * (a[i] + b[i]) : a[i]), -1.0f, 1.0f);
        s->frames++;
        if (++pos == kChunk) {
            // a prepared Part: the fade-out starts with the first chunk starting at or after the
            // request frame + kSwapFrames (late if the background preparation isn't ready by then)
            const uint64_t due = s->req_frame + kSwapFrames + kChunk;   // this chunk's last frame + 1
            if (kNumParts == 1) {   // single Part: plays again once reconfigured (it faded out at the request)
                uint32_t w = s->want.load(std::memory_order_relaxed);
                if (s->parked && s->frames >= due && s->ready.load(std::memory_order_acquire) == w) {
                    s->parked = false;
                    s->pending = false;
                    apply_voice_modes(s, s->active);
                    s->active_model = (int)((w >> 4) & 0xF);
                    s->active_poly = (int)(w & 0xF);
                    s->swaps.fetch_add(1, std::memory_order_relaxed);
                    if (s->frames >= due + kChunk)
                        s->late.fetch_add(1, std::memory_order_relaxed);
                    if (s->target_model != s->active_model || s->target_poly != s->active_poly)
                        request(s);   // changed again while it was being prepared
                }
            } else if (s->pending && !s->fading && s->frames >= due &&
                       s->ready.load(std::memory_order_acquire) == s->want.load(std::memory_order_relaxed)) {
                s->fading = kFadeChunks;
                s->fade_late = s->frames >= due + kChunk;
            }
            ChunkPlan &c = s->plan[s->nchunks++];
            memcpy(c.in, s->in, sizeof c.in);
            c.in_zero = true;
            for (size_t k = 0; exc != 2 && k < kChunk && c.in_zero; k++)
                c.in_zero = s->in[k] == 0.0f;
            plan_chunk(s, c);
            c.cv[0] = cvn[0];
            c.cv[1] = cvn[1];
            c.cv_on = cv_on;
            if ((uint32_t)c.poly > s->nparts)
                s->nparts = (uint32_t)c.poly;
            pos = 0;
        }
    }
    s->pos = pos;
    return s->nparts;
}

// rings::Part's per-voice renders, verbatim, with the shared buffers (resonator_input_,
// sympathetic_resonator_input_, noise_burst_buffer_, out_buffer_, aux_buffer_) per call and
// active_voice_/note_[] from the chunk's plan
using namespace stmlib;
using rings::kSampleRate;

void render_modal(rings::Part &P, int32_t voice, const ChunkPlan &c, float frequency, float filter_cutoff,
                  float *rin, float *ob, float *ab, size_t size)
{
    const rings::PerformanceState &performance_state = c.ps;
    const rings::Patch &patch = c.pa;
    // Internal exciter is a pulse, pre-filter.
    if (performance_state.internal_exciter && voice == c.active_voice && performance_state.strum) {
        float pulse = 0.25f * SemitonesToRatio(filter_cutoff * filter_cutoff * 24.0f) / filter_cutoff;
        rin[0] += c.vel[voice] == 1.0f ? pulse : pulse * c.vel[voice];   // (note_mode poly: velocity)
    }
    // Process through filter.
    P.excitation_filter_[voice].Process<FILTER_MODE_LOW_PASS>(rin, rin, size);
    rings::Resonator &r = P.resonator_[voice];
    r.set_frequency(frequency);
    r.set_structure(patch.structure);
    r.set_brightness(patch.brightness * patch.brightness);
    r.set_position(patch.position);
    r.set_damping(patch.damping);
    r.Process(rin, ob, ab, size);
}

void render_fm(rings::Part &P, int32_t voice, const ChunkPlan &c, float frequency, float *rin, float *ob,
               float *ab, size_t size)
{
    const rings::PerformanceState &performance_state = c.ps;
    const rings::Patch &patch = c.pa;
    rings::FMVoice &v = P.fm_voice_[voice];
    if (performance_state.internal_exciter && voice == c.active_voice && performance_state.strum) {
        v.TriggerInternalEnvelope();
    }
    v.set_frequency(frequency);
    v.set_ratio(patch.structure);
    v.set_brightness(patch.brightness);
    v.set_feedback_amount(patch.position);
    v.set_position(/*patch.position*/ 0.0f);
    v.set_damping(patch.damping);
    v.Process(rin, ob, ab, size);
}

void render_string(rings::Part &P, int32_t voice, const ChunkPlan &c, float frequency, float filter_cutoff,
                   float *rin, float *sym, float *nb, float *ob, float *ab, size_t size)
{
    const rings::PerformanceState &performance_state = c.ps;
    const rings::Patch &patch = c.pa;
    // Compute number of strings and frequency.
    int32_t num_strings = 1;
    float frequencies[rings::kNumStrings];

    if (P.model_ == rings::RESONATOR_MODEL_SYMPATHETIC_STRING ||
        P.model_ == rings::RESONATOR_MODEL_SYMPATHETIC_STRING_QUANTIZED) {
        num_strings = P.strings_per_voice();   // (2 x 4 / polyphony up to 4 voices; 2 beyond)
        float parameter = P.model_ == rings::RESONATOR_MODEL_SYMPATHETIC_STRING ? patch.structure
                                                                               : 2.0f + performance_state.chord;
        P.ComputeSympatheticStringsNotes(performance_state.tonic + performance_state.fm,
                                         performance_state.tonic + c.note[voice] + performance_state.fm, parameter,
                                         frequencies, num_strings);
        for (int32_t i = 0; i < num_strings; ++i) {
            frequencies[i] = SemitonesToRatio(frequencies[i] - 69.0f) * (440.0f / rings::kSampleRate);
        }
    } else {
        frequencies[0] = frequency;
    }

    if (voice == c.active_voice) {
        const float gain = 1.0f / Sqrt(static_cast<float>(num_strings) * 2.0f);
        for (size_t i = 0; i < size; ++i) {
            rin[i] *= gain;
        }
    }

    // Process external input.
    P.excitation_filter_[voice].Process<FILTER_MODE_LOW_PASS>(rin, rin, size);

    // Add noise burst.
    if (performance_state.internal_exciter) {
        if (voice == c.active_voice && performance_state.strum) {
            P.plucker_[voice].Trigger(frequency, filter_cutoff * 8.0f, patch.position);
        }
        P.plucker_[voice].Process(nb, size);
        if (c.vel[voice] == 1.0f) {
            for (size_t i = 0; i < size; ++i) {
                rin[i] += nb[i];
            }
        } else {   // note_mode poly: the burst scaled by the note's velocity
            for (size_t i = 0; i < size; ++i) {
                rin[i] += nb[i] * c.vel[voice];
            }
        }
    }
    P.dc_blocker_[voice].Process(rin, size);

    std::fill(&ob[0], &ob[size], 0.0f);
    std::fill(&ab[0], &ab[size], 0.0f);

    float structure = patch.structure;
    float dispersion = structure < 0.24f ? (structure - 0.24f) * 4.166f
                                         : (structure > 0.26f ? (structure - 0.26f) * 1.35135f : 0.0f);

    for (int32_t string = 0; string < num_strings; ++string) {
        int32_t i = voice + string * P.polyphony_;
        rings::String &s = P.string_[i];
        float lfo_value = P.lfo_[i].Next();

        float brightness = patch.brightness;
        float damping = patch.damping;
        float position = patch.position;
        float glide = 1.0f;
        float string_index = static_cast<float>(string) / static_cast<float>(num_strings);
        const float *input = rin;

        if (P.model_ == rings::RESONATOR_MODEL_STRING_AND_REVERB) {
            damping *= (2.0f - damping);
        }

        // When the internal exciter is used, string 0 is the main
        // source, the other strings are vibrating by sympathetic resonance.
        // When the internal exciter is not used, all strings are vibrating
        // by sympathetic resonance.
        if (string > 0 && performance_state.internal_exciter) {
            brightness *= (2.0f - brightness);
            brightness *= (2.0f - brightness);
            damping = 0.7f + patch.damping * 0.27f;
            float amount = (0.5f - std::fabs(0.5f - patch.position)) * 0.9f;   // std:: as part.cc (float)
            position = patch.position + lfo_value * amount;
            glide = SemitonesToRatio((brightness - 1.0f) * 36.0f);
            input = sym;
        }

        s.set_dispersion(dispersion);
        s.set_frequency(frequencies[string], glide);
        s.set_brightness(brightness);
        s.set_position(position);
        s.set_damping(damping + string_index * (0.95f - damping));
        s.Process(input, ob, ab, size);

        if (string == 0) {
            // Was 0.1f, Ben Wilson -> 0.2f
            float gain = 0.2f / static_cast<float>(num_strings);
            for (size_t i = 0; i < size; ++i) {
                float sum = ob[i] - ab[i];
                sym[i] = gain * sum;
            }
        }
    }
}

// part = voice: every planned chunk; scratch[0]/[1] at 16 frames per chunk: polyphony 1: the voice's
// out/aux buffers; else out - aux (the voice's contribution to its odd/even output)
// API v9 per-voice expression (1.3) on a copy of the chunk's plan, for this voice only:
//   TUNING      semitones added to the voice's note (smoothed: a glide)
//   PRESSURE    sustain: damping toward 0.995 (0.85 x pressure of the way)
//   BRIGHTNESS  0.5 neutral: brightness +-0.45, position +-0.075
//   release     a note-off's velocity above 0.5 shortens the decay (damping x 1 - 0.6 x amount,
//               amount = (velocity - 0.5) x 2); 0.5 (no release velocity) changes nothing
//   VOLUME      the voice's output gain (in process_part, before the mix)
// The strike velocity scales the internal exciter (note_mode poly, as in 1.2).
// 1.5: pressure, timbre and the three per-note CCs through the routing params (amyx_mpe_route.h;
// the defaults render as 1.3/1.4: pressure -> Damping, timbre -> Bright+Pos, amount 1). Returns the
// voice's gain (VOLUME x the Volume destination).
// the defaults: 1.3/1.4's fixed mapping, verbatim (bit-exact also in the fast-math build: the general
// path below computes the same values, but the compiler may reassociate it differently)
float voice_patch_default(ChunkPlan &c, int32_t voice, const float *x)
{
    rings::Patch &pa = c.pa;
    c.note[voice] += x[X_TUN];
    float d = pa.damping;
    if (x[X_PRESS] != 0.0f)
        d += (0.995f - d) * 0.85f * clampf(x[X_PRESS], 0.0f, 1.0f);
    if (x[X_REL] != 0.0f)
        d *= 1.0f - 0.6f * x[X_REL];
    pa.damping = d;
    if (x[X_BRIGHT] != 0.5f) {
        float b = x[X_BRIGHT] - 0.5f;
        pa.brightness = clampf(pa.brightness + 0.9f * b, 0.0f, 1.0f);
        pa.position = clampf(pa.position + 0.15f * b, 0.0f, 1.0f);
    }
    return x[X_VOL];
}

bool routing_default(const float *p)
{
    return p[P_PRESS_DEST] == 1.0f && p[P_PRESS_AMT] == 1.0f && p[P_TIMBRE_DEST] == 6.0f && p[P_TIMBRE_AMT] == 1.0f &&
           p[P_CC1_DEST] == 0.0f && p[P_CC2_DEST] == 0.0f && p[P_CC3_DEST] == 0.0f && p[P_CV1_DEST] == 0.0f &&
           p[P_CV2_DEST] == 0.0f;
}

float voice_patch(ChunkPlan &c, int32_t voice, const float *x, const float *p)
{
    const float cv0 = c.cv[0], cv1 = c.cv[1];
    if (routing_default(p))
        return voice_patch_default(c, voice, x);
    rings::Patch &pa = c.pa;
    c.note[voice] += x[X_TUN];
    amyx_mpe_mod_t m;
    amyx_mpe_mod_init(&m);
    amyx_mpe_mod_add(&m, (int)p[P_PRESS_DEST], p[P_PRESS_AMT], clampf(x[X_PRESS], 0.0f, 1.0f), 0);
    amyx_mpe_mod_add(&m, (int)p[P_TIMBRE_DEST], p[P_TIMBRE_AMT], x[X_BRIGHT] - 0.5f, 1);
    for (int k = 0; k < 3; k++)
        amyx_mpe_mod_add(&m, (int)p[P_CC1_DEST + 3 * k], p[P_CC1_AMT + 3 * k], x[X_CC1 + k], 0);
    amyx_mpe_mod_add(&m, (int)p[P_CV1_DEST], p[P_CV1_AMT], cv0, AMYX_MPE_SRC_CV);   // 1.6
    amyx_mpe_mod_add(&m, (int)p[P_CV2_DEST], p[P_CV2_AMT], cv1, AMYX_MPE_SRC_CV);
    float d = pa.damping;
    if (m.used & (1u << AMYX_MPE_DEST_DAMPING))
        d = amyx_mpe_damping(d, m.sum[AMYX_MPE_DEST_DAMPING]);
    if (x[X_REL] != 0.0f)
        d *= 1.0f - 0.6f * x[X_REL];
    pa.damping = clampf(d, 0.0f, 1.0f);
    const uint8_t u = m.used;
    if (u & ((1u << AMYX_MPE_DEST_BRIGHT_POS) | (1u << AMYX_MPE_DEST_BRIGHTNESS) | (1u << AMYX_MPE_DEST_POSITION))) {
        float b = pa.brightness, po = pa.position, sbp = m.sum[AMYX_MPE_DEST_BRIGHT_POS];
        if (u & (1u << AMYX_MPE_DEST_BRIGHT_POS)) {
            b = b + AMYX_MPE_DEPTH_BP_BRIGHTNESS * sbp;
            po = po + AMYX_MPE_DEPTH_BP_POSITION * sbp;
        }
        if (u & (1u << AMYX_MPE_DEST_BRIGHTNESS))
            b += AMYX_MPE_DEPTH_PARAM * m.sum[AMYX_MPE_DEST_BRIGHTNESS];
        if (u & (1u << AMYX_MPE_DEST_POSITION))
            po += AMYX_MPE_DEPTH_PARAM * m.sum[AMYX_MPE_DEST_POSITION];
        if (u & ((1u << AMYX_MPE_DEST_BRIGHT_POS) | (1u << AMYX_MPE_DEST_BRIGHTNESS)))
            pa.brightness = clampf(b, 0.0f, 1.0f);
        if (u & ((1u << AMYX_MPE_DEST_BRIGHT_POS) | (1u << AMYX_MPE_DEST_POSITION)))
            pa.position = clampf(po, 0.0f, 1.0f);
    }
    if (u & (1u << AMYX_MPE_DEST_STRUCTURE))
        pa.structure = clampf(pa.structure + AMYX_MPE_DEPTH_PARAM * m.sum[AMYX_MPE_DEST_STRUCTURE], 0.0f, 1.0f);
    return (u & (1u << AMYX_MPE_DEST_VOLUME)) ? x[X_VOL] * m.gain : x[X_VOL];
}

void process_part(void *mem, const amyx_dsp_io_t *, uint32_t voice, float *const *scratch)
{
    St *s = st(mem);
    ChunkPlan cv;   // this voice's copy of a chunk's plan, when its expression isn't neutral
    for (uint32_t j = 0; j < s->nchunks; j++) {
        const ChunkPlan &c0 = s->plan[j];
        float *o0 = scratch[0] + j * kChunk, *o1 = scratch[1] + j * kChunk;
        if ((int)voice >= c0.poly) {   // a fade between polyphonies: this voice doesn't exist here
            std::fill(o0, o0 + kChunk, 0.0f);
            std::fill(o1, o1 + kChunk, 0.0f);
            continue;
        }
        // the voice's expression: snap to its targets when it starts a note, else smooth toward them
        float vol = 1.0f;
        const ChunkPlan *cp = &c0;
        if ((c0.xon >> voice & 1u) || s->vxa[voice]) {
            float *cur = s->vxc[voice];
            const float *t = c0.xt[voice];
            bool snap = c0.xsnap && (int32_t)voice == c0.active_voice;
            for (int k = 0; k < X_N; k++) {
                float d = t[k] - cur[k];
                cur[k] = snap || std::fabs(d) < 1e-5f ? t[k] : cur[k] + d * kXSmooth;
            }
            s->vxa[voice] = !x_is_neutral(cur);
        }
        if (s->vxa[voice] || c0.cv_on) {   // (1.6: a CV route patches every voice)
            cv = c0;
            vol = voice_patch(cv, (int32_t)voice, s->vxc[voice], s->p);
            cp = &cv;
        }
        const ChunkPlan &c = *cp;
        rings::Part &P = s->part[c.part];
        const size_t size = kChunk;
        float rin[kChunk], sym[kChunk], nb[kChunk], ob[kChunk], ab[kChunk];
        // rings::Part::Process, the voice loop body
        float cutoff = c.pa.brightness * (2.0f - c.pa.brightness);
        float note = c.note[voice] + c.ps.tonic + c.ps.fm;
        float frequency = SemitonesToRatio(note - 69.0f) * (440.0f / rings::kSampleRate);
        float filter_cutoff_range = c.ps.internal_exciter ? frequency * SemitonesToRatio((cutoff - 0.5f) * 96.0f)
                                                          : 0.4f * SemitonesToRatio((cutoff - 1.0f) * 108.0f);
        float filter_cutoff = std::min((int32_t)voice == c.active_voice ? filter_cutoff_range : (10.0f / kSampleRate), 0.499f);
        float filter_q = c.ps.internal_exciter ? 1.5f : 0.8f;
        // Process input with excitation filter. Inactive voices receive silence.
        P.excitation_filter_[voice].set_f_q<FREQUENCY_DIRTY>(filter_cutoff, filter_q);
        if ((int32_t)voice == c.active_voice)
            std::copy(&c.in[0], &c.in[size], &rin[0]);
        else
            std::fill(&rin[0], &rin[size], 0.0f);
        if (P.model_ == rings::RESONATOR_MODEL_MODAL)
            render_modal(P, (int32_t)voice, c, frequency, filter_cutoff, rin, ob, ab, size);
        else if (P.model_ == rings::RESONATOR_MODEL_FM_VOICE)
            render_fm(P, (int32_t)voice, c, frequency, rin, ob, ab, size);
        else
            render_string(P, (int32_t)voice, c, frequency, filter_cutoff, rin, sym, nb, ob, ab, size);
        if (vol != 1.0f)   // API v9 VOLUME
            for (size_t i = 0; i < size; ++i) {
                ob[i] *= vol;
                ab[i] *= vol;
            }
        if (P.polyphony_ == 1) {
            std::copy(ob, ob + size, o0);
            std::copy(ab, ab + size, o1);
        } else {
            for (size_t i = 0; i < size; ++i)
                o0[i] = ob[i] - ab[i];
        }
    }
}

// the voice sum (Part::Process's order: out/aux from 0, voice 0..poly-1), String+Reverb, the
// limiter, then stereo/level/fade into the output FIFO and the route
void process_mix(void *mem, amyx_dsp_io_t *io, float *const *const *scratch, const uint8_t *done, uint32_t nparts)
{
    St *s = st(mem);
    int route = (int)s->p[P_ROUTE];
    float *l = io->out[route == 2 ? AMYX_DSP_OUT_USB_IN_1 : AMYX_DSP_OUT_DAC_L];
    float *r = io->out[route == 2 ? AMYX_DSP_OUT_USB_IN_2 : AMYX_DSP_OUT_DAC_R];
    uint32_t pos = s->pos0, j = 0;
    for (uint32_t i = 0; i < io->n; i++) {
        float x = s->out_l[pos], y = s->out_r[pos];
        if (route == 0) {
            l[i] += x;
            r[i] += y;
        } else {
            l[i] = x;
            r[i] = y;
        }
        if (++pos < kChunk)
            continue;
        pos = 0;
        if (s->idle)   // frozen block: nothing rendered (the output FIFO holds zeros)
            continue;
        // chunk j: the rendered voices -> out_l/out_r
        const ChunkPlan &c = s->plan[j];
        if (c.part < 0) {   // parked (single Part): silence
            for (size_t k = 0; k < kChunk; k++)
                s->out_l[k] = s->out_r[k] = 0.0f;
            s->quiet_chunks = 0;
            j++;
            continue;
        }
        rings::Part &P = s->part[c.part];
        const size_t size = kChunk;
        float *out = s->out, *aux = s->aux;
        std::fill(&out[0], &out[size], 0.0f);
        std::fill(&aux[0], &aux[size], 0.0f);
        for (int32_t voice = 0; voice < c.poly && (uint32_t)voice < nparts; ++voice) {
            if (done && !done[voice])
                continue;   // a late part: silent this block
            const float *v0 = scratch[voice][0] + j * kChunk, *v1 = scratch[voice][1] + j * kChunk;
            if (c.poly == 1) {
                for (size_t k = 0; k < size; ++k) {
                    out[k] += v0[k];
                    aux[k] += v1[k];
                }
            } else {
                float *destination = voice & 1 ? aux : out;
                for (size_t k = 0; k < size; ++k)
                    destination[k] += v0[k];
            }
        }
        if (P.model_ == rings::RESONATOR_MODEL_STRING_AND_REVERB) {
            for (size_t k = 0; k < size; ++k) {
                float a = out[k];
                float b = aux[k];
                out[k] = a * c.pa.position + (1.0f - c.pa.position) * b;
                aux[k] = b * c.pa.position + (1.0f - c.pa.position) * a;
            }
            P.reverb_.set_amount(0.1f + c.pa.damping * 0.5f);
            P.reverb_.set_diffusion(0.625f);
            P.reverb_.set_time(0.35f + 0.63f * c.pa.damping);
            P.reverb_.set_input_gain(0.2f);
            P.reverb_.set_lp(0.3f + c.pa.brightness * 0.6f);
            if (!c.rv_skip)
                P.reverb_.Process(out, aux, size);
            for (size_t k = 0; k < size; ++k)
                aux[k] = -aux[k];
        }
        // Apply limiter to string output.
        P.limiter_.Process(out, aux, size, rings::Part::model_gains_[P.model_]);
        if (c.mono) {
            // the sum of the module's two outputs; String+Reverb's aux was inverted above (its EVEN
            // output), so there the sum is out - aux: at position 0.5 the dry string is the same on
            // both sides and out + aux cancelled it, leaving only the reverb's L/R difference (1.2.1)
            if (P.model_ == rings::RESONATOR_MODEL_STRING_AND_REVERB)
                for (size_t k = 0; k < kChunk; k++)
                    out[k] = aux[k] = out[k] - aux[k];
            else
                for (size_t k = 0; k < kChunk; k++)
                    out[k] = aux[k] = out[k] + aux[k];
        }
        if (c.fade) {
            for (size_t k = 0; k < kChunk; k++) {
                float gi = c.g0 + (c.g1 - c.g0) * (float)k / (float)kChunk;
                s->out_l[k] = out[k] * gi;
                s->out_r[k] = aux[k] * gi;
            }
        } else {
            for (size_t k = 0; k < kChunk; k++) {
                s->out_l[k] = out[k] * c.g0;
                s->out_r[k] = aux[k] * c.g0;
            }
        }
        float pk = 0.0f;
        for (size_t k = 0; k < kChunk; k++)
            pk = std::max(pk, std::max(std::fabs(s->out_l[k]), std::fabs(s->out_r[k])));
        s->quiet_chunks = (pk < kQuietPeak && c.in_zero && !c.ps.strum && !c.fade) ? s->quiet_chunks + 1 : 0;
        j++;
    }
    // freeze at a block end (deterministic: process() decides, is_silent() only reads the flag);
    // the output FIFO's last chunk (below -100 dBFS) is dropped, so a frozen block outputs zeros
    if (!s->idle && s->quiet_chunks >= kQuietChunks && !s->pending && !s->fading && s->rv_clear_part < 0 &&
        s->qh == s->qt && !s->strum_pending) {
        for (size_t k = 0; k < kChunk; k++)
            s->out_l[k] = s->out_r[k] = 0.0f;
        s->quiescent.store(true, std::memory_order_relaxed);
    }
}

// API v7: nonzero if skipping a block of n frames with zero input and no events == processing it
int is_silent(void *mem, uint32_t n)
{
    St *s = st(mem);
    return s->quiescent.load(std::memory_order_relaxed) && s->pos == 0 && n % kChunk == 0 &&
           (int)s->p[P_ROUTE] == 0;   // insert / USB IN routes overwrite their bus: never silent
}

// API v7: the busses the current exciter setting reads (bus_in: all three)
uint32_t bus_in_now(void *mem)
{
    const float *p = st(mem)->p;
    int exc = (int)p[P_EXCITER], strum = (int)p[P_CV_STRUM];
    uint32_t m = exc == 0 ? AMYX_DSP_BUS(AMYX_DSP_IN_ADC_L)
                 : exc == 1 ? AMYX_DSP_BUS(AMYX_DSP_IN_USB_3) | AMYX_DSP_BUS(AMYX_DSP_IN_USB_4)
                            : 0u;   // internal exciter: no input
    if (p[P_CV1_DEST] != 0.0f || strum == 1)   // 1.6: the CV inputs in use
        m |= AMYX_DSP_BUS_CV_IN(0);
    if (p[P_CV2_DEST] != 0.0f || strum == 2)
        m |= AMYX_DSP_BUS_CV_IN(1);
    return m;
}

void thaw(St *s)   // any event or control call
{
    s->quiescent.store(false, std::memory_order_relaxed);
    s->quiet_chunks = 0;
}

// the serial path: the same three stages (so split on/off is bit-exact by construction)
void process(void *mem, amyx_dsp_io_t *io)
{
    St *s = st(mem);
    uint32_t k = num_parts(mem, io);
    float *ch[kParts][2];
    float *const *sp[kParts];
    for (uint32_t v = 0; v < k; v++) {
        ch[v][0] = s->scratch + (size_t)(2 * v) * s->pframes;
        ch[v][1] = s->scratch + (size_t)(2 * v + 1) * s->pframes;
        sp[v] = ch[v];
        process_part(mem, io, v, ch[v]);
    }
    process_mix(mem, io, sp, nullptr, k);
}

void reset(void *mem)
{
    St *s = st(mem);
    thaw(s);
    s->nnotes = 0;
    s->strum_pending = false;
    s->qt = s->qh;
    x_reset(s);
    // the reverb RAM, cleared incrementally from the next block on (num_parts); not while a single
    // Part is parked or fading to park (its preparation, Part::Init, clears it)
    s->rv_clear_part = kReverbParts == 0 || s->parked || (kNumParts == 1 && s->fading) ? -1 : s->active;
    s->rv_clear_pos = 0;
}

void set_param(void *mem, uint32_t i, float v)
{
    St *s = st(mem);
    thaw(s);
    if (i >= P_N)
        return;
    s->p[i] = clampf(v, kParams[i].min, kParams[i].max);
    if (i == P_VOICE_MODES) {   // (1.4) the playing Part's modal voices now (cheap), later configurations too
        s->voice_modes.store((int)(s->p[i] + 0.5f), std::memory_order_relaxed);
        if (!s->parked && !(kNumParts == 1 && s->pending))   // (single Part: not while reconfigured)
            apply_voice_modes(s, s->active);
        return;
    }
    if (i != P_MODEL && i != P_POLY)
        return;
    int m = (int)s->p[P_MODEL], po = (int)s->p[P_POLY];
#ifdef AMYX_MODAL_RES_NO_REVERB
    // no reverb RAM: String+Reverb plays as String. Mapped before the compare (target_model holds
    // the mapped model): else every further model/polyphony write while 5 is selected requested a
    // new configuration (single Part: a fade-out each time) (1.2.1)
    if (m == rings::RESONATOR_MODEL_STRING_AND_REVERB)
        m = rings::RESONATOR_MODEL_STRING;
#endif
    if (m == s->target_model && po == s->target_poly)
        return;
    s->target_model = m;
    s->target_poly = po;
    if (kNumParts == 1) {   // single Part: fade out and reconfigure in place (request handles the states)
        if (m != s->active_model || po != s->active_poly || s->pending)
            request(s);
        return;
    }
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
    int k = kNumParts == 1 ? 0 : 1 - s->active_a.load(std::memory_order_acquire);   // single: in place (parked)
    s->part[k].Init(reverb_ram(s, k));
    configure(s, k, (int)((w >> 4) & 0xF), (int)(w & 0xF), false);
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
    static const char *const kPolyS[5] = {"1", "2", "4", "8", "16"};
    if ((i == P_MODEL || i == P_MODEL_ACTIVE) && k >= 0 && k < 6) t = kModels[k];
    else if (i == P_POLY && k >= 0 && k < kPolyLevels) t = kPolyS[k];
    else if (i == P_EXCITER && k >= 0 && k < 3) t = kExc[k];
    else if (i == P_STRUM && k >= 0 && k < 2) t = kStrum[k];
    else if (i == P_ROUTE && k >= 0 && k < 3) t = kRoute[k];
    else if (i == P_STEREO && k >= 0 && k < 3) t = kStereo[k];
    else if (i == P_NOTE_MODE && k >= 0 && k < 2) t = kNoteMode[k];
    else if ((i == P_PRESS_DEST || i == P_TIMBRE_DEST || i == P_CC1_DEST || i == P_CC2_DEST || i == P_CC3_DEST) &&
             k >= 0 && k < AMYX_MPE_DEST_N)
        t = amyx_mpe_dest_label(k);
    else if (i == P_CHORD && k >= 0 && k < 11) t = (mem && (int)st(mem)->p[P_POLY] >= 2) ? kIntervals[k] : kChords[k];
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

// notes (1.3: with ids, API v9). note_on/note_off (plain hosts) are note_on_ex/note_off_ex with a
// synthesized id: the same sound for plain notes either way.
void note_on_ex(void *mem, const amyx_dsp_note_t *n)
{
    St *s = st(mem);
    thaw(s);
    uint8_t note = n->key;
    for (int i = 0; i < s->nnotes; i++)
        if (s->notes[i] == note) {
            memmove(&s->notes[i], &s->notes[i + 1], (size_t)(s->nnotes - i - 1));
            memmove(&s->note_id[i], &s->note_id[i + 1], (size_t)(s->nnotes - i - 1) * sizeof(int32_t));
            s->nnotes--;
            break;
        }
    if (s->nnotes < 16) {
        s->note_id[s->nnotes] = n->note_id;
        s->notes[s->nnotes++] = note;
    }
    rec_new(s, n->note_id, note);
    s->strum_pending = true;
    if ((int)s->p[P_NOTE_MODE] == 1 && s->qh - s->qt < 16u) {   // note_mode poly: queued for its strum
        s->qnote[s->qh & 15u] = note;
        s->qvel[s->qh & 15u] = n->velocity;
        s->qid[s->qh & 15u] = n->note_id;
        s->qh++;
    }
}

void note_off_ex(void *mem, const amyx_dsp_note_t *n)
{
    St *s = st(mem);
    thaw(s);
    for (int i = 0; i < s->nnotes; i++)
        if (s->note_id[i] == n->note_id) {
            memmove(&s->notes[i], &s->notes[i + 1], (size_t)(s->nnotes - i - 1));
            memmove(&s->note_id[i], &s->note_id[i + 1], (size_t)(s->nnotes - i - 1) * sizeof(int32_t));
            s->nnotes--;
            break;
        }
    float rel = n->velocity > 0.5f ? (clampf(n->velocity, 0.0f, 1.0f) - 0.5f) * 2.0f : 0.0f;
    if (St::NoteRec *r = rec_find(s, n->note_id)) {   // not strummed yet
        r->held = 0;
        r->x[X_REL] = rel;
    }
    for (int v = 0; v < rings::kMaxPolyphony; v++)
        if (s->vid[v] == n->note_id && s->vheld[v]) {
            s->vheld[v] = 0;
            s->vtoff[v] = s->xclock++;
            s->vx[v][X_REL] = rel;
            if (St::NoteRec *r = rec_find(s, n->note_id))
                r->used = 0;   // (the voice has it)
        }
}

void note_expr_set(St *s, int32_t id, int k, float value)
{
    if (id == -1)
        s->gx[k] = value;
    for (auto &r : s->nr)
        if (r.used && (id == -1 || r.id == id))
            r.x[k] = value;
    for (int v = 0; v < rings::kMaxPolyphony; v++)
        if (id == -1 || (s->vid[v] == id && id != kNoNote))
            s->vx[v][k] = value;
}

void note_expr(void *mem, int32_t id, uint32_t expr, float value)
{
    St *s = st(mem);
    int k;
    switch (expr) {
        case AMYX_DSP_NOTE_EXPR_TUNING: k = X_TUN; value = clampf(value, -120.0f, 120.0f); break;
        case AMYX_DSP_NOTE_EXPR_PRESSURE: k = X_PRESS; value = clampf(value, 0.0f, 1.0f); break;
        case AMYX_DSP_NOTE_EXPR_BRIGHTNESS: k = X_BRIGHT; value = clampf(value, 0.0f, 1.0f); break;
        case AMYX_DSP_NOTE_EXPR_VOLUME: k = X_VOL; value = clampf(value, 0.0f, 4.0f); break;
        default: {   // 1.5: the per-note CCs (AMYX_DSP_FLAG_NOTE_CC) mpe_cc1..3_number listen to
            if (expr < AMYX_DSP_NOTE_EXPR_CC_BASE || expr >= AMYX_DSP_NOTE_EXPR_CC_BASE + 128u)
                return;   // PAN, VIBRATO, EXPRESSION: not used (1.3)
            int cc = (int)(expr - AMYX_DSP_NOTE_EXPR_CC_BASE);
            bool hit = false;
            for (int j = 0; j < 3; j++)
                if ((int)(s->p[P_CC1_NUM + 3 * j] + 0.5f) == cc) {
                    note_expr_set(s, id, X_CC1 + j, clampf(value, 0.0f, 1.0f));
                    hit = true;
                }
            if (hit)
                thaw(s);
            return;
        }
    }
    thaw(s);
    note_expr_set(s, id, k, value);
}

int32_t plain_id(St *s)
{
    int32_t id = s->plain_id;
    s->plain_id = id <= -0x7FFFFFFF ? -2 : id - 1;
    return id;
}

void note_on(void *mem, uint8_t note, float vel)
{
    amyx_dsp_note_t n = {plain_id(st(mem)), note, 0, vel};
    note_on_ex(mem, &n);
}

void note_off(void *mem, uint8_t note)
{
    St *s = st(mem);
    for (int i = s->nnotes - 1; i >= 0; i--)   // the held note with this key
        if (s->notes[i] == note) {
            amyx_dsp_note_t n = {s->note_id[i], note, 0, 0.5f};
            note_off_ex(mem, &n);
            return;
        }
    thaw(s);
}

void all_notes_off(void *mem)
{
    St *s = st(mem);
    thaw(s);
    s->nnotes = 0;
    s->qt = s->qh;
    for (auto &r : s->nr)
        r.used = 0;
    for (int v = 0; v < rings::kMaxPolyphony; v++)
        if (s->vheld[v]) {
            s->vheld[v] = 0;
            s->vtoff[v] = s->xclock++;
        }
}
void pitch_bend(void *mem, float semitones)
{
    thaw(st(mem));
    st(mem)->bend = semitones;
}

} // namespace

extern "C" const amyx_dsp_plugin_t amyx_dsp_plugin_modal_res = {
    AMYX_DSP_API_VERSION,
    amyx_mi_name,
    "modal/string resonator, 6 models, polyphony 1/2/4"
#if AMYX_RINGS_MAX_POLYPHONY >= 16
    "/8/16"
#endif
    " (code by Emilie Gillet, MIT); runs at the host's "
    "rate (48 or 44.1 kHz); latency 16 frames",
    "MIT",
    0x010600u,   // 1.6: CV routing (cv_in1/2_dest/_amount, the MPE destinations, global) and cv_strum.
                 // 1.5: per-voice MPE routing (mpe_* params: pressure, timbre, 3 per-note CCs ->
                 // damping/brightness/position/structure/volume/bright+pos; defaults = 1.4).
                 // 1.4: up to 16 voices in the host/LV2 builds (AMYX_RINGS_MAX_POLYPHONY, amyx-mi),
                 // voice_modes; 1/2/4 unchanged. 1.3.1: note_mode poly: the global pitch bend moves every voice (was: the strummed one).
                 // 1.3: API v9 per-note events (MPE through the hosts): per-voice tuning, pressure,
                 // brightness, release, volume; note_mode poly steals predictably (oldest released,
                 // then oldest held). 1.2.1: stereo=mono no longer cancels String+Reverb (out - aux); NO_REVERB: model 5
                 // writes compare the mapped model (no repeated swaps/fades). 1.2: note filter / string LFOs at the chunk rate (were 1.5x fast), the host's
                 // sample rate (44.1 kHz no longer retuned), swaps by frames; 1.1: API v6 parts,
                 // per-voice RNG streams
    AMYX_DSP_CAT_MODFX,
    AMYX_DSP_FLAG_NOTE_CC,   // 1.5: the per-note CCs (mpe_cc*). 1.6: reads cv_in (cv_in*_dest, cv_strum; while
                             // they're off, bus_in_now says so: still skippable with CV noise)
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
    // API v6: one part per voice (polyphony 1/2/4), 2 scratch channels, up to 15 frames of a
    // chunk past io->n (the FIFO)
    kParts,
    2,
    (uint32_t)kChunk - 1u,
    num_parts,
    process_part,
    process_mix,
    (uint32_t)kSwapFrames,   // API v7: swaps by frames (any host block size)
    is_silent,
    bus_in_now,
    kParamInfo,   // API v8
    note_on_ex,   // API v9: per-note expression (1.3)
    note_off_ex,
    note_expr,
};
