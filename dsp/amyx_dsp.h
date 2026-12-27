// amyx_dsp.h -- the amyx "DSP slot" plugin API (plan Phase 4c); hosts: the amyx firmware on the
// AMYboard, amyx-dsp, the LV2 wrapper.
//
// ONE contract, compiled unchanged by
//   - the native expander firmware (firmware/, ESP32-S3), and
//   - the host harness (host/, Linux x86_64/aarch64),
// so a plugin is developed and measured on the host, then built into the
// firmware without source changes. Plain C99, no platform headers, no
// allocation, no globals with mutable state, float only.
//
// Changes to this file go through the plan owner (keep both sides in sync).

#ifndef AMYX_DSP_H
#define AMYX_DSP_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define AMYX_DSP_API_VERSION 10u  // 2: categories, events, param_str, presets (logue-style); 3: flags;
                                  // 4: background; 5: get_param, bus masks, param groups, latency;
                                  // 6: voice-parallel parts (num_parts, process_part, process_mix)
                                  // 7: swap_frames, is_silent, bus_in_now
                                  // 8: param_info (labels, short labels, scale points)
                                  // 9: per-note events (note_on_ex, note_off_ex, note_expr; CLAP-shaped)
                                  // 10: host services (init_ex: files, shared data, status), latency_now,
                                  //     display_name
// Hosts must accept api_version 2..10 for plugins they did not build themselves (the dlopen
// front end of the host harness may meet older .so files; the static registries rebuild):
//   2 -> 3: `flags` was inserted after `category` (the v2 layout differs from there on)
//   3 -> 4: `background`, `swap_blocks`, `swap_stats` appended
//   4 -> 5: `group` appended to amyx_dsp_param_t (the param table stride changed!) and
//           `get_param`, `bus_in`, `bus_out`, `latency` appended to the descriptor
//   5 -> 6: `max_parts`, `part_channels`, `part_extra_frames`, `num_parts`, `process_part`,
//           `process_mix` appended to the descriptor
//   6 -> 7: `swap_frames`, `is_silent`, `bus_in_now` appended to the descriptor
//   7 -> 8: `param_info` appended to the descriptor (amyx_dsp_param_t unchanged)
//   8 -> 9: `note_on_ex`, `note_off_ex`, `note_expr` appended to the descriptor
//   9 -> 10: `init_ex`, `latency_now`, `display_name` appended to the descriptor;
//            AMYX_DSP_PARAM_RUNTIME_LABELS
// A host translates an older descriptor into the current layout (missing fields = 0/NULL).

// ---- Audio busses -----------------------------------------------------------
// All audio is float, nominally -1..+1, non-interleaved, io->n frames.
// The host converts from/to the board's S16 once per block.

enum amyx_dsp_in {
    AMYX_DSP_IN_ADC_L = 0,   // line in (PCM9211 ADC)
    AMYX_DSP_IN_ADC_R,
    AMYX_DSP_IN_USB_1,       // USB OUT (host -> board) channels 1..4
    AMYX_DSP_IN_USB_2,
    AMYX_DSP_IN_USB_3,
    AMYX_DSP_IN_USB_4,
    AMYX_DSP_NUM_IN
};

enum amyx_dsp_out {
    AMYX_DSP_OUT_DAC_L = 0,  // line out (PCM5101A)
    AMYX_DSP_OUT_DAC_R,
    AMYX_DSP_OUT_USB_IN_1,   // USB IN (board -> host) channels 1..2
    AMYX_DSP_OUT_USB_IN_2,
    AMYX_DSP_NUM_OUT
};

typedef struct {
    // Inputs: never NULL (an unavailable bus reads as silence).
    const float *in[AMYX_DSP_NUM_IN];
    // Outputs: pre-filled by the host with the dry routing of the current
    // config (e.g. USB 1/2 -> DAC). A plugin adds to or overwrites them.
    float *out[AMYX_DSP_NUM_OUT];
    // Control-rate values, updated by the host once per block.
    float cv_in[2];          // volts, calibrated. Convention: +-5 V is full scale for a CV
                             // modulation (a plugin maps cv / 5, clamped to +-1); the LV2 wrapper's
                             // cv_in ports are -1..1 and reach the plugin x 5 (volts)
    float cv_out[2];         // volts to write; NaN (default) = leave CV out alone
    uint32_t n;              // frames in this block (<= max_block given to init)
    uint64_t frame;          // running frame counter at the start of the block
} amyx_dsp_io_t;

// ---- Parameters -------------------------------------------------------------
// Values are always in the parameter's natural units (min..max). Mapping
// MIDI CC/NRPN/CV/pitchbend -> parameter is done by the host, not the plugin.

typedef struct {
    const char *name;        // short identifier, [a-z0-9_]
    const char *unit;        // "", "Hz", "dB", "s", "%", ...
    float min, max, def;
    uint32_t flags;          // AMYX_DSP_PARAM_*
    const char *group;       // API v5, optional: display group/page ("Band 1", "Model"), <= 10 chars,
                             // <= 4 params per group, params of a group consecutive; NULL = none
} amyx_dsp_param_t;

// API v8, optional: display information per param, in a table parallel to params[] (the
// amyx_dsp_param_t stride stays as in v5). Hosts show `label` where they have room (LV2 lv2:name,
// the board's D P, widget UIs), `short_label` on small displays (LV2 lv2:shortName, Zynthian).
typedef struct {
    float value;             // within the param's min..max
    const char *label;       // <= 16 chars
} amyx_dsp_scale_point_t;

typedef struct {
    const char *label;       // <= 16 chars; NULL = derived from the name. Labels (all three kinds)
                             // avoid '"' '\\' ';' '=' ',' '|' ':' (the board's text protocol)
    const char *short_label; // <= 10 chars; NULL = label
    const amyx_dsp_scale_point_t *points;   // optional mark on a continuous param (e.g.
    uint32_t num_points;                    //   {0.015f, "Gate"}); NULL/0 = none. AT MOST ONE:
                                            //   Zynthian turns a control with 2+ lv2:scalePoint
                                            //   into a selector of just those points (amyx-dsp
                                            //   check fails, lv2gen emits only the first).
                                            //   Stepped params keep their param_str labels
                                            //   (points not allowed)
} amyx_dsp_param_info_t;

#define AMYX_DSP_LABEL_MAX       16
#define AMYX_DSP_DISPLAY_NAME_MAX 33   // display_name (API v10): <= 32 chars
#define AMYX_DSP_SHORT_LABEL_MAX 10

#define AMYX_DSP_PARAM_LOG      (1u << 0)   // host UIs/mappings use a log curve
#define AMYX_DSP_PARAM_STEPPED  (1u << 1)   // integer steps (e.g. mode selects)
#define AMYX_DSP_PARAM_OUTPUT   (1u << 2)   // API v5: read-only monitor value the plugin reports
                                            // via get_param() (hosts never set_param it; not saved
                                            // in presets/state). Requires get_param. Output params
                                            // come after all input params, in their own group
                                            // ("Monitor").
#define AMYX_DSP_PARAM_CV       (1u << 3)   // only meaningful with the board's CV inputs (e.g. a
                                            // CV destination); hosts without CV (LV2) give it no
                                            // control and leave it at its default
#define AMYX_DSP_PARAM_RUNTIME_LABELS (1u << 4)  // API v10, stepped params: param_str's labels come
                                            // from data the instance loads (a Program param named
                                            // from the user's ROM / .syx files), so they may change
                                            // after init (hosts re-read them when status() is
                                            // called). Static generators (lv2gen's scale points,
                                            // presets TTL) emit no labels for it, only the number.
                                            // Runtime program lists use this, not presets: see
                                            // "Programs" below.

// ---- Per-note events (API v9) -------------------------------------------------
// Shaped like CLAP's note events (clap_event_note_t, clap_event_note_expression_t), so a CLAP front
// end maps them 1:1. Hosts translate MPE (and plain MIDI) into these; a plugin never sees MPE.
//   - note_id: unique per sounding note, from note_on_ex until note_off_ex (and the plugin's
//     release tail; a host never reuses an id while the note may still sound). A host without
//     its own ids (plain MIDI) synthesizes them. -1 in note_expr = every voice (global).
//   - key 0..127, channel 0..15 (the MIDI channel the note came from; informational: per-note
//     expression arrives through note_expr, never as channel messages).
//   - velocity 0..1: the strike velocity in note_on_ex, the release velocity in note_off_ex
//     (0.5 when the source has none).
// Events apply at block boundaries, like every other event and control call. The plugin owns
// voice allocation and stealing (note_ids say which voice an event belongs to; a note_expr or
// note_off_ex for an id it no longer has is ignored).
typedef struct {
    int32_t note_id;
    uint8_t key, channel;
    float velocity;
} amyx_dsp_note_t;

// note_expr kinds = CLAP_NOTE_EXPRESSION_* (same order and value ranges)
enum amyx_dsp_note_expr {
    AMYX_DSP_NOTE_EXPR_VOLUME = 0,     // linear gain, 0..4 (1 = unchanged)
    AMYX_DSP_NOTE_EXPR_PAN,            // 0 (left) .. 1 (right), 0.5 = center
    AMYX_DSP_NOTE_EXPR_TUNING,         // semitones, -120..120 (MPE pitch bend lands here)
    AMYX_DSP_NOTE_EXPR_VIBRATO,        // 0..1
    AMYX_DSP_NOTE_EXPR_EXPRESSION,     // 0..1
    AMYX_DSP_NOTE_EXPR_BRIGHTNESS,     // 0..1 (MPE CC74), 0.5 = neutral before the first value
    AMYX_DSP_NOTE_EXPR_PRESSURE,       // 0..1 (MPE channel pressure, poly aftertouch)
    AMYX_DSP_NOTE_EXPR_N
};
// amyx's own kinds beyond CLAP's: per-note MIDI CCs. AMYX_DSP_NOTE_EXPR_CC_BASE + cc (cc 0..127),
// value 0..1 (cc value / 127), for plugins with AMYX_DSP_FLAG_NOTE_CC: an MPE member channel's CCs
// go to that channel's notes, the other channels' CCs to every voice (note_id -1). The CCs the
// hosts keep for themselves never come this way: 0/32 (bank), 6/38/96..101 (data entry,
// RPN/NRPN), 64 (sustain), 74 on a member channel (BRIGHTNESS), 120..127 (channel mode). A CLAP
// front end would map them to per-note parameter modulation.
#define AMYX_DSP_NOTE_EXPR_CC_BASE 0x100u

// ---- Memory -----------------------------------------------------------------
// A plugin never allocates. The host asks for sizes, then provides two zeroed,
// 16-byte aligned blocks:
//   mem      : bulk state, may live in PSRAM on the ESP (delay lines, tables)
//   fast_mem : hot state, internal SRAM on the ESP (filter states, small taps)
// Keep fast_mem small (guideline <= 16 KiB per slot).

typedef struct {
    size_t mem;
    size_t fast_mem;
} amyx_dsp_mem_req_t;

// ---- Host services (API v10) ----------------------------------------------------
// A table the host passes to init_ex. The plugin keeps the pointer (in mem); it stays valid, with
// the same ctx, until the instance is freed. Every function is set (a host without files has
// stubs that fail: file_size -1, list_dir -1, shared_get may still work, status logs).
//
// Threads: every call below is for init_ex() and background() only, never process(), the
// events, set_param or the v6 part calls (they may block for seconds: a 4 MB ROM read). Hosts
// may check this (amyx-dsp check fails a call from the audio side). init_ex itself runs off the
// audio thread in every v10 host (LV2 instantiate, the board's control task, the harness).
//
// Files: read-only, paths relative to the host's data root, '/'-separated, no "..", no leading
// '/'. A plugin keeps its files in a folder of its own, by convention its data name in capitals
// (JV880/jv880_rom2.bin, the folder names PicoVintageSynthCollection uses), and may share a
// folder with another plugin. Roots: LV2 $AMYX_DATA_DIR, else ${XDG_DATA_HOME:-~/.local/share}/amyx;
// amyx-dsp --data-dir; MDT its SD card's /VINTAGE; the board none (stubs).
//   file_size: bytes, or -1 (missing, unreadable, a directory)
//   read_file: reads n bytes at offset into dst; returns the bytes read, or -1 (an error). It
//              returns fewer than n only at the end of the file (a host loops over short device
//              reads itself, so plugins needn't loop); a read starting at or past the end returns 0
//   list_dir:  calls cb once per entry of dir ("" = the root; no "." / ".."; any order), size -1
//              for a subdirectory; returns the number of entries, or -1 (no such directory)
//
// Shared read-only data: one block per key per host process (LV2: per .so loaded into the host
// process; board/MDT: per image), refcounted, so two instances of a ROM engine cost one ROM.
//   shared_get(ctx, key, size, fill, fill_ctx): the block for key. The first caller's host
//     allocates size bytes (16-byte aligned, zeroed; board/MDT: PSRAM) and calls fill(mem,
//     fill_ctx) on the calling thread; fill returns 0 when the block is complete, nonzero on
//     failure (then shared_get frees it and returns NULL, and a later call tries again). Later
//     callers get the same block without fill (a concurrent caller waits for the fill to finish);
//     a different size for an existing key returns NULL. The block is read-only after fill, for
//     every thread (process() reads it freely). NULL also when out of memory.
//   shared_put(ctx, key): drops this instance's reference (e.g. a program change to another
//     ROM); the last one frees the block. A plugin must not read it after its put. There is no
//     deinit call: the host drops whatever references an instance still holds when it frees it.
//   Keys: "<plugin name>/<what>" (e.g. "jv880/rom2"), <= AMYX_DSP_KEY_MAX - 1 chars; a key
//     names the same contents for every caller (two plugins may share a key on purpose).
//
// status(ctx, text): one line for the user, <= AMYX_DSP_STATUS_MAX - 1 chars (the host copies
//   it; longer is cut), e.g. "MISSING: JV880/jv880_rom2.bin" or "loading 40%"; NULL or "" clears.
//   Hosts show the last one (LV2: the log, and on the bundles of init_ex plugins a `status`
//   output port, 1 while a status is set; board: D L / D A replies; amyx-dsp: stderr).
//   A status() call also tells hosts that RUNTIME_LABELS labels may have changed.
//   A plugin without its files still inits (init_ex returns 0), renders silence and says why.
//
// Programs from data: a stepped `program` param with AMYX_DSP_PARAM_RUNTIME_LABELS, its max the
//   largest count the plugin can have (JV: 191), param_str giving the loaded names ("" for an
//   index with nothing loaded; hosts may hide those), get_param the current one. It is state,
//   automation and CC like any param, and maps 1:1 onto MDT's value_name. num_presets /
//   preset_name stay for static, plugin-defined sets.
//   param_str of a RUNTIME_LABELS param may be called at any time from any non-audio thread,
//   also while background() is loading (a host's UI redraws while its background thread runs).
//   The plugin publishes its names consistently without locks: it builds a new list off to the
//   side, then swaps a pointer to it (an atomic / release store) before its status() call, so a
//   reader sees either the old or the new complete list (and never frees a list a reader may
//   still use: keep two, or keep the old one until the next init).
#define AMYX_DSP_KEY_MAX    48
#define AMYX_DSP_STATUS_MAX 64

typedef struct amyx_dsp_host {
    uint32_t size;           // sizeof(amyx_dsp_host_t) of the host: fields appended later are
                             // present only if size covers them
    void *ctx;               // the host's, per instance; first argument of every call
    int64_t (*file_size)(void *ctx, const char *path);
    int64_t (*read_file)(void *ctx, const char *path, void *dst, uint64_t offset, size_t n);
    int (*list_dir)(void *ctx, const char *dir,
                    void (*cb)(void *cb_ctx, const char *name, int64_t size), void *cb_ctx);
    const void *(*shared_get)(void *ctx, const char *key, size_t size,
                              int (*fill)(void *mem, void *fill_ctx), void *fill_ctx);
    void (*shared_put)(void *ctx, const char *key);
    void (*status)(void *ctx, const char *text);
} amyx_dsp_host_t;

// ---- Plugin descriptor ------------------------------------------------------
// Threading/ordering contract (both hosts guarantee this):
//   - init() runs before any other call, on the audio thread or with audio stopped.
//   - set_param(), midi() and process() are called from ONE thread and never
//     concurrently; the host queues control changes and applies them between
//     blocks. Plugins smooth parameter changes themselves where zipper noise
//     matters.
//   - process() must be real-time safe: no blocking, no allocation, no I/O,
//     bounded time. Use float math (no double: it is soft-float on the ESP32-S3).
//   - Denormals: plugins must not rely on flush-to-zero; add an anti-denormal
//     offset or flush in feedback paths.

// Module category, modelled on the Korg logue SDK v2 unit modules
// (osc/modfx/delfx/revfx/synth/masterfx), so logue units map 1:1 and hosts can
// offer sensible default routings per category.
enum amyx_dsp_category {
    AMYX_DSP_CAT_UTIL = 0,   // gain, router, meter, ...
    AMYX_DSP_CAT_OSC,        // sound source driven by notes (mono/para)
    AMYX_DSP_CAT_SYNTH,      // complete (poly) instrument
    AMYX_DSP_CAT_MODFX,      // chorus/flanger/phaser/filter/...
    AMYX_DSP_CAT_DELFX,      // delays
    AMYX_DSP_CAT_REVFX,      // reverbs
    AMYX_DSP_CAT_MASTERFX,   // EQ/dynamics/saturation on the main out
};

// Plugin flags (amyx_dsp_plugin_t.flags).
// SINGLETON: the plugin keeps state outside mem/fast_mem (e.g. a logue unit's
// globals, one compiled copy per instance), so one descriptor may be loaded into
// at most one slot at a time. Hosts refuse a second concurrent load.
#define AMYX_DSP_FLAG_SINGLETON  (1u << 0)
// NO_CV_IN: the plugin never reads io->cv_in. A host may then skip it (is_silent, API v7) while
// its CV inputs carry signal or noise, and needn't compute cv_in for it (the LV2 wrapper skips its
// CV-in averaging). Host-side CV maps onto the plugin's params are control calls as before (they
// thaw/process it). Absent (older plugins, 0): the plugin may read io->cv_in.
#define AMYX_DSP_FLAG_NO_CV_IN   (1u << 1)
// NOTE_CC (with the v9 per-note events): the plugin takes MIDI CCs as note_expr kinds
// (AMYX_DSP_NOTE_EXPR_CC_BASE + cc): per note from MPE member channels, note_id -1 from the
// others; they then don't also reach midi() (the host's CC -> param maps still come first).
// Without it, CCs reach midi() as before.
#define AMYX_DSP_FLAG_NOTE_CC    (1u << 2)
// CV_OUT: the plugin writes io->cv_out (opt-in): hosts that offer CV outputs per plugin (the LV2
// bundles' cv_out_1/2 ports) give them only to these. The board's CV outs take io->cv_out of any
// plugin (NaN = untouched) regardless.
#define AMYX_DSP_FLAG_CV_OUT     (1u << 3)

typedef struct amyx_dsp_plugin {
    uint32_t api_version;                    // AMYX_DSP_API_VERSION
    const char *name;                        // unique id, [a-z0-9_], e.g. "am_reverb"
    const char *description;                 // one line
    const char *license;                     // SPDX id of the plugin code, e.g. "MIT"
    uint32_t version;                        // plugin version, (major<<16)|(minor<<8)|patch
    uint32_t category;                       // enum amyx_dsp_category
    uint32_t flags;                          // AMYX_DSP_FLAG_* (0 for normal plugins)
    uint32_t num_params;
    const amyx_dsp_param_t *params;

    amyx_dsp_mem_req_t (*mem_req)(float sample_rate, uint32_t max_block);
    // Returns 0 on success. state = mem (the host passes the same pointer back).
    // Plugins must honour sample_rate (48000 or 44100 on the AMYboard) -- don't assume 48k.
    int  (*init)(void *mem, void *fast_mem, float sample_rate, uint32_t max_block);
    void (*process)(void *mem, amyx_dsp_io_t *io);

    // ---- Everything below is optional (NULL = not supported) ----
    void (*reset)(void *mem);                                    // clear tails/state
    void (*set_param)(void *mem, uint32_t index, float value);
    // Human-readable value for UIs ("12.0 dB", "Hall"); writes <= len bytes incl. NUL.
    void (*param_str)(void *mem, uint32_t index, float value, char *buf, uint32_t len);

    // Musical events, already parsed by the host from the mapped MIDI port
    // (logue-style). note: MIDI note number, vel: 0..1 (note_on with vel 0 is never sent).
    void (*note_on)(void *mem, uint8_t note, float velocity);
    void (*note_off)(void *mem, uint8_t note);
    void (*all_notes_off)(void *mem);
    void (*pitch_bend)(void *mem, float semitones);             // after the host's bend range
    void (*tempo)(void *mem, float bpm);                         // from MIDI clock or host setting
    // Raw MIDI for anything else (CC not mapped to params, SysEx, aftertouch).
    void (*midi)(void *mem, const uint8_t *msg, uint32_t len);

    // Presets (plugin-defined parameter sets).
    uint32_t num_presets;
    const char *(*preset_name)(uint32_t index);
    void (*load_preset)(void *mem, uint32_t index);

    // ---- Background preparation (API v4, optional) ----
    // Expensive reconfiguration (e.g. an engine Reset(), re-initialising a resonator
    // bank) must not run in process(): it would overrun the audio block. Instead the
    // plugin prepares the new state here and process() swaps to it at a block boundary.
    //
    // Contract:
    //  - The host calls background() from ONE low-priority thread/task, never the audio
    //    thread and never concurrently with itself. It MAY run concurrently with
    //    process(), set_param(), midi() and the event callbacks, so the plugin must hand
    //    work over with lock-free single-producer/single-consumer flags or atomics
    //    (GCC/Clang __atomic builtins in C, std::atomic in C++; avoid C11 <stdatomic.h>: MDT's
    //    Circle build resolves it to libstdc++'s C++-only header), and must not touch state that
    //    process() is using.
    //  - The host calls it after any control call (set_param, events, load_preset,
    //    reset) and then again for as long as it returns nonzero ("more work pending").
    //    It returns 0 when idle. Each call should do a bounded chunk of work.
    //  - The host stops calling it before reset/unload of the slot.
    //  - Determinism (host/board parity): apply a prepared change exactly
    //    swap_blocks blocks after the request, not "as soon as ready". If
    //    preparation is not finished by then, process() keeps the old state and
    //    swaps at the first block after it is (hosts count this as a late swap). The
    //    host harness runs background() synchronously in offline/compare modes, so
    //    a board that finishes within swap_blocks renders identically.
    //    API v7 plugins with swap_frames != 0 count frames instead (see swap_frames),
    //    so the swap lands on the same frame for any host block size.
    int (*background)(void *mem);
    uint32_t swap_blocks;   // blocks between a request and its swap (0 = plugin has no background work)
    // Optional swap statistics: returns the number of swaps done so far and stores the
    // number of late ones in *late (both cumulative since init). Read-only; may be called
    // from any thread (the plugin keeps the counters in atomics). NULL = not reported.
    uint32_t (*swap_stats)(void *mem, uint32_t *late);

    // ---- API v5 (optional; 0/NULL = not provided) ----
    // Current value of a parameter (after load_preset/state changes; output params: the monitor
    // value), so hosts (LV2 presets and state, D P) can show what the plugin actually uses.
    // NULL = hosts track the values they set (and the plugin has no output params).
    float (*get_param)(void *mem, uint32_t index);
    // The busses the plugin reads/writes: bit k = AMYX_DSP_IN_k / AMYX_DSP_OUT_k
    // (AMYX_DSP_BUS(k) = 1u << k). 0 = not declared (hosts assume all). LV2: decides the ports
    // (osc: no audio in) and Zynthian's engine type.
    uint32_t bus_in, bus_out;
    // Algorithmic latency in frames (e.g. 16 for the MI plugins' chunk FIFO); reported, not
    // compensated by the board's slot host.
    uint32_t latency;

    // ---- API v6: voice-parallel rendering (optional; max_parts = 0 / NULL = not split) ----
    // A plugin whose block splits into independent parts (e.g. voices) can have them rendered on
    // both cores in the same block (board: core 1 + the worker on core 0, a barrier, then the mix
    // on core 1) instead of one process(). process() stays required and must produce exactly the
    // output of the split path run serially; a host may use either for any block (board
    // `D O split=off`, amyx-dsp `--split off` force process()).
    // Per block, instead of process():
    //   1. events and control calls as usual (serial, between blocks)
    //   2. k = num_parts(mem, io): serial, once, after the events, before any part. May read
    //      io->in[], io->cv_in, io->n, io->frame and write any plugin state (voice allocation,
    //      strum/onset detection, planning). Returns 0..max_parts (0: nothing to render).
    //   3. process_part(mem, io, p, scratch[p]) for every p < k: any order, any core, concurrently
    //      with each other.
    //   4. process_mix(mem, io, scratch, done, k): serial; writes io->out[] / io->cv_out like
    //      process(). Sums the parts in part order 0..k-1 (whatever core ran them), so the output
    //      does not depend on the split.
    // process_part reads only io->in[] (the raw ADC/USB OUT inputs, which no plugin modifies),
    //   io->cv_in, io->n, io->frame, state num_parts() wrote for this block, and part p's own state;
    //   it writes only part p's own state and scratch[p]. Never io->out[]: the chain's signal at the
    //   slot (dry pre-fill, upstream plugins) exists only in process_mix, so a plugin that needs it
    //   as a part input cannot split. No allocation, no locks.
    // scratch[p][c], c < part_channels: host-owned, 16-byte aligned, max_block + part_extra_frames
    //   floats each (the part uses io->n + part_extra_frames at most), uninitialized at entry; the
    //   part writes every frame the mix reads. Board: internal SRAM.
    // Late parts: the host may stop waiting for a part (a counted miss) and call process_mix with
    //   done[p] = 0; the mix then treats part p as silent. That part may still be running during
    //   process_mix, so process_mix must not write state any part reads or writes, nor read part
    //   p's state while !done[p]. A part rendered late (or not at all) leaves its state consistent;
    //   the next block renders normally.
    // Ordering: the host calls nothing else (events, set_param, num_parts, the next block's parts,
    //   reset, init) until every process_part of the block has returned; only process_mix may
    //   overlap a late part, and two calls for the same part never overlap. Hosts must wait for any
    //   running part before the next block's control calls (board: a late part still running at
    //   the next block start is a counted hard miss, which feeds the split_off leaky bucket).
    //   background() keeps its v4 rule (may run concurrently with any of these); the plugin keeps
    //   it off state the parts of the current block use.
    // Cost reporting: hosts time num_parts + process_mix as the serial cost (core 1; profile
    //   `mix=`) and each process_part separately (per-part profile lines).
    uint32_t max_parts;          // upper bound of num_parts(), <= AMYX_DSP_MAX_PARTS
    uint32_t part_channels;      // scratch channels per part, <= AMYX_DSP_MAX_PART_CHANNELS
    uint32_t part_extra_frames;  // scratch frames per channel beyond max_block (a chunked plugin
                                 // may complete chunks past io->n; modal_res: 15)
    uint32_t (*num_parts)(void *mem, const amyx_dsp_io_t *io);
    void (*process_part)(void *mem, const amyx_dsp_io_t *io, uint32_t part, float *const *scratch);
    void (*process_mix)(void *mem, amyx_dsp_io_t *io, float *const *const *scratch, const uint8_t *done,
                        uint32_t nparts);

    // ---- API v7 (optional; 0/NULL = not provided) ----
    // swap_frames: the v4 swap delay in frames. The plugin counts the frames it processed and
    //   applies a prepared change at its first internal boundary (chunk) at or after the request's
    //   frame + swap_frames (a request between process() calls has the frame count at that
    //   moment), so the output doesn't depend on the host block size (n = 32 and n = 128 render
    //   identically for the same event times). swap_blocks stays set (swap_frames / 32, rounded
    //   up) for v4..v6 hosts; hosts that know swap_frames use it for their warm-up loops
    //   (ceil(swap_frames / n) + a few blocks). 0 = block-counting plugin (swap_blocks).
    uint32_t swap_frames;
    // is_silent(mem, n): nonzero only if process() on a block of n frames with all-zero inputs
    //   (io->in[] and cv_in) and no events would leave io->out[] unchanged (add exact zeros; a
    //   plugin in a mode that overwrites a bus, e.g. an insert route, is never silent) and leave its
    //   own state exactly as it is (its frame counter aside): it reached a canonical quiescent state on its own, inside
    //   process(). n matters for plugins with internal chunks: skipping must not shift their chunk
    //   phase (modal_res: n a multiple of 16 at a chunk boundary). A pure query (no state change).
    //   A host that skips calls it on the thread that runs process(), right before the block (the
    //   answer depends on the plugin's chunk phase, which only that thread sees consistently);
    //   calls from other threads are informational only. The host
    //   checks its own side: the busses the plugin reads (bus_in) and cv_in (not for plugins with
    //   AMYX_DSP_FLAG_NO_CV_IN) are all zero for the block and no event or control call is pending;
    //   then it may skip process() for that block.
    //   Any event, control call or nonzero input requires process(). A plugin with a pending
    //   background swap is never silent, so skipped frames don't affect swap timing.
    //   NULL = never skipped.
    int (*is_silent)(void *mem, uint32_t n);
    // bus_in_now(mem): the busses the plugin reads with its current settings (the bus_in bit
    //   layout; a subset of bus_in), e.g. modal_res: only the exciter it is set to (ADC L, USB OUT
    //   3+4, or none for the internal exciter). A pure query on the process() thread, called by hosts
    //   that skip (is_silent) to decide which inputs must be zero, right before the block. Busses
    //   outside it must not affect the output. NULL = bus_in.
    //   For a plugin without AMYX_DSP_FLAG_NO_CV_IN, AMYX_DSP_BUS_CV_IN(k) in the answer says it
    //   reads cv_in[k] with its current settings: hosts check only those CV inputs for zero (a
    //   plugin whose CV use is a setting, e.g. modal_res's cv_in*_dest, stays skippable while it
    //   is off). (Since modal_res 1.6; before, a bus_in_now plugin reading CV had NO_CV_IN unset
    //   and every CV input was checked.)
    uint32_t (*bus_in_now)(void *mem);

    // ---- API v8 (optional; NULL = not provided) ----
    // param_info: NULL, or num_params entries in params[] order (amyx_dsp_param_info_t above);
    //   an entry may leave any field NULL/0.
    const amyx_dsp_param_info_t *param_info;

    // ---- API v9 (optional; NULL = not provided): per-note events, see amyx_dsp_note_t ----
    // A host calls the _ex events when the plugin has them, else note_on/note_off (the per-note
    // expression is then dropped, or folded into pitch_bend/midi for a global note_id -1).
    // A plugin with the _ex events still keeps note_on/note_off for v2..v8 hosts.
    void (*note_on_ex)(void *mem, const amyx_dsp_note_t *note);
    void (*note_off_ex)(void *mem, const amyx_dsp_note_t *note);
    // value in the kind's range (enum amyx_dsp_note_expr); note_id -1 = every voice. Unknown kinds
    // are ignored. Plugins smooth the values themselves, as parameters.
    void (*note_expr)(void *mem, int32_t note_id, uint32_t expr, float value);

    // ---- API v10 (optional; NULL = not provided) ----
    // init_ex: init with the host services (see amyx_dsp_host_t). A v10 host calls init_ex
    //   instead of init when it is set. init stays required for v2..v9 hosts (a ROM plugin's init
    //   may call its init_ex with a table of stubs: it inits, renders silence). host is never
    //   NULL. Runs off the audio thread and may block (file reads, shared_get fills), but should
    //   return quickly: LV2 hosts instantiate on their UI/main thread. Where it can, a plugin
    //   loads its data in background() (v10 hosts call background() after init_ex, as after any
    //   control call), renders silence meanwhile and reports progress through
    //   status ("loading 40%").
    int (*init_ex)(void *mem, void *fast_mem, float sample_rate, uint32_t max_block,
                   const amyx_dsp_host_t *host);
    // latency_now: the current algorithmic latency in frames at the host rate, for plugins whose
    //   latency follows a setting (a resampled engine whose native rate changes with the program:
    //   dsp/rate/amyx_resample.h). A pure query on the process() thread; hosts report it after
    //   control calls (LV2: the latency port each block). NULL = the latency field.
    uint32_t (*latency_now)(void *mem);
    // display_name: the plugin's name for people, <= AMYX_DSP_DISPLAY_NAME_MAX - 1 chars, without
    //   a host's prefix ("Juno Pad", "ROM Wave"; avoid '"' '\\' ';' '=' ',' '|' ':'). Hosts show it
    //   where they show a plugin (LV2 doap:name "<prefix> <display_name>", unless the build sets
    //   AMYX_LV2_NAME; the board's D L). NULL = derived from name.
    const char *display_name;
    // Reserved for a later version (per-note parameter modulation, CLAP's param_mod with a
    // note_id):
    //   void (*param_mod)(void *mem, int32_t note_id, uint32_t param, float amount);
} amyx_dsp_plugin_t;

// the v8 info of param k, or NULL (older descriptors, no table)
static inline const amyx_dsp_param_info_t *amyx_dsp_param_info(const amyx_dsp_plugin_t *p, uint32_t k)
{
    return p->api_version >= 8 && p->param_info && k < p->num_params ? &p->param_info[k] : NULL;
}

// the v10 latency of a plugin (latency_now, else the latency field)
static inline uint32_t amyx_dsp_latency(const amyx_dsp_plugin_t *p, void *mem)
{
    return p->api_version >= 10 && p->latency_now ? p->latency_now(mem) : p->latency;
}

#define AMYX_DSP_MAX_PARTS 16   // (was 8 before modal_res 1.4; the board hosts at most 8: DSP_MAX_PARTS)
#define AMYX_DSP_MAX_PART_CHANNELS 4

#define AMYX_DSP_BUS(k) (1u << (k))
#define AMYX_DSP_BUS_CV_IN(k) (1u << (16 + (k)))   // bus_in_now only: reads cv_in[k] now (k = 0, 1)
#define AMYX_DSP_BUS_NONE (1u << 31)   // bus_in/bus_out declared empty (e.g. an oscillator's
                                       // bus_in), as opposed to 0 = not declared

// A logue SDK v2 unit (BSD-3-Clause SDK, https://github.com/korginc/logue-sdk) is
// hosted through an adapter plugin that fills unit_runtime_desc_t (samplerate,
// frames_per_buffer, channels, hooks -> host mem), maps the busses to
// unit_render(), int16 unit params to float params, and these events to
// unit_note_on/off, unit_all_note_off, unit_set_tempo. logue units are global
// singletons: the ESP build prefixes each unit's symbols; the host dlopen()s them.

// ---- Registration -------------------------------------------------------------
// Each plugin source defines exactly one descriptor:
//   const amyx_dsp_plugin_t amyx_dsp_plugin_am_reverb = { ... };
// and is listed in dsp/plugins.list. Both hosts build a static
// registry from that list (the host harness may additionally dlopen()
// plugins that export the symbol `amyx_dsp_plugin`).

#ifdef __cplusplus
}
#endif

#endif // AMYX_DSP_H
