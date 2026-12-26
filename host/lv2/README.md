# amyx DSP plugins as LV2 (4h)

The same plugin code that runs in the amyx DSP slots on the AMYboard (`dsp/`, API
`amyx_dsp.h` v5), as LV2 plugins for desktop hosts and Zynthian (jalv).

- `amyx_lv2.c`: the wrapper, compiled once per plugin together with the plugin's objects.
- `amyx_lv2_layout.h`: the port layout, shared by the wrapper and the TTL generator.
- `amyx-lv2gen --out DIR [PLUGIN...]` (`dsp-host/src/lv2gen.cpp`; also `amyx-dsp lv2`): writes
  each bundle's `manifest.ttl`, `<name>.ttl`, `presets.ttl` (if the plugin has presets) and
  `models.json` (macro_osc, modal_res). The `rdfs:comment` texts per param, the plugin names and
  the models.json tables are side tables in `lv2gen.cpp`.
- `lv2_offline.cpp`: a minimal lilv offline host, used for testing.
- `test_bitexact.sh`: the ctest `lv2_bitexact`.

## Build

The bundles are part of the dsp-host build (`host/`). They need the `lv2`
pkg-config package; `lv2_offline` and the test also need `lilv-0` and `sndfile`.

```
cmake -B build host/ && cmake --build build
ls build/lv2/            # biquad_eq.lv2  am_reverb.lv2  macro_osc.lv2  modal_res.lv2
LV2_PATH=$PWD/build/lv2:/usr/lib/lv2 lv2lint https://github.com/hjanetzek/amyx/dsp/biquad_eq
```

For packaging the plugins alone, `-DAMYX_LV2_ONLY=ON` builds only the generator and the
bundles against the core DSP library. It needs nothing but the lv2 headers: no RtAudio,
RtMidi, ALSA or libamyx, and no tests. It works on the top-level or on `dsp-host/` directly.
`cmake --install` puts the bundles in `<prefix>/<libdir>/lv2` (`AMYX_LV2_INSTALL_DIR`):

```
cmake -S host/ -B build-lv2 -DAMYX_LV2_ONLY=ON && cmake --build build-lv2
DESTDIR=$pkgdir cmake --install build-lv2 --prefix /usr
```

FP flags: each plugin builds in its mode from `dsp/fp_modes.txt` (fast or
contract), as on the board, and the packager's CFLAGS can't override it. On x86_64 an
`AMYX_LV2_ONLY` build doesn't add `-mfma` (`AMYX_DSP_FP_HOST_FMA=OFF`), so the bundles run on
the x86_64 baseline. aarch64 contracts without a flag. `-DAMYX_DSP_FP_MODE=strict` gives the
bit-exact strict build. Details: dsp-host/README.md, "FP modes".

`-DAMYX_DSP_LV2_PLUGINS="biquad_eq;am_reverb;macro_osc_0;modal_res_0"` selects the plugins. Use registry
names; an instance suffix such as `_0` is dropped from the bundle name. The default is
`biquad_eq;am_reverb`, `macro_osc_0;modal_res_0` when the MI sources are fetched, and every plugin
of `AMYX_EXTRA_PLUGIN_DIRS` (README.md, "Out-of-tree plugins"). `lv2_bitexact` (test_bitexact.sh)
skips the cases of bundles that weren't built; `AMYX_LV2_BITEXACT=OFF` drops it,
`AMYX_LV2_BITEXACT_CASES` adds case scripts.

## URIs

`https://github.com/hjanetzek/amyx/dsp/<name>`; an out-of-tree plugin dir can set its own base
(`AMYX_LV2_URI_BASE` in its `plugins.cmake`), and the doap:maintainer, the name prefix and the
license URI (`AMYX_LV2_LICENSE_URI`, for `LicenseRef-*` ids; MIT and common SPDX ids are mapped)
with it. Port groups are `<uri>#g_<group>` and
presets are `<uri>#preset_<k>`. Port symbols are the param names, which never change.

**A released URI's ports never change** (indices, symbols, kinds, directions). `check_ports.py`
(ctest `lv2_ports`, CI) compares the bundles with the lists in `host/lv2/ports/`; a different
arrangement of the same plugin is a new URI: a variant.

## Variants

One amyx plugin can appear as several LV2 plugins: the same bundle and binary
(`lv2_descriptor(0)` = the plugin, `1..` = its variants), each with its own TTL and URI
`<uri>_<suffix>`, its own lv2 class and name, optionally no audio inputs, and params fixed to a
value (set at instantiate, no port, like `route`; amyx_lv2_layout.h numbers the rest by the same
rules). A variant is an entry `<plugin>|<suffix>|<lv2 class>|<name>|in|none|<param=value,...>`:
built in (dsp-host/CMakeLists.txt), `-DAMYX_LV2_VARIANTS=...`, or `AMYX_LV2_VARIANTS` in an
out-of-tree `plugins.cmake` / `<name>.cmake` (there the plugin field may be empty: that plugin;
the URI uses that dir's `AMYX_LV2_URI_BASE`). Variants have no presets.

- **modal_res_synth** (`https://github.com/hjanetzek/amyx/dsp/modal_res_synth`, "AMYX Modal
  Synth", `lv2:InstrumentPlugin`): modal_res as a MIDI/MPE instrument, so zynthian offers it as a
  synth. No audio inputs; `exciter` = Internal, `strum` = Notes and `input_gain` = 1 fixed (they
  only mean something with an audio exciter). Room is left for an audio-excited instrument
  variant (e.g. `modal_res_excited`: `in`, exciter In L+R).
- the test plugin's `oot_gain_fixed` (gain fixed at -6 dB) exercises the out-of-tree route.

## Ports (in index order)

1. One control input per input param, in param order, with two exceptions:
   - `route`: the wrapper always runs a plugin as an insert, so `route` is fixed to its insert
     value and has no port.
   - Board-CV-only params, such as macro_osc's `cv1_dest`/`cv2_dest`: these are appended
     after the CV ports instead (item 10), or have no port when built without them. The rule is
     `amyx_lv2_board_only()`: params named flagged `AMYX_DSP_PARAM_CV` (API v5, flags bit 8; set on
     macro_osc's `cv1_dest`/`cv2_dest`), or, for older plugins, named `cv<digit>_*`.
2. `midi_in`: an atom sequence carrying MIDI and `time:Position` (for bpm). It exists if the
   plugin takes notes, MIDI, bend or tempo.
3. `in_l`, `in_r`: present unless the plugin has no audio input (oscillators).
4. `out_l`, `out_r`.
5. `bend_range` (semitones, default 2): present if the plugin handles pitch bend. Wrapper
   controls like this one sit in the wrapper's own group "Setup" (`<uri>#g_setup`), or "Host
   Setup" (`#g_host_setup`) when the plugin has a "Setup" group itself (macro_osc, modal_res):
   never merged into the plugin's group, so its <= 4 controls per group stay as declared.
   Plugins with the API v9 per-note events also get `mpe_bend_range` ("MPE Bend Range",
   semitones 0..96, default 48, the last port, in the same group): the MPE member channels' bend
   range; an RPN 0 on a member overrides it until the port changes.
6. `mon_<name>`: one control output per output param, for example `mon_model_active`.
7. Meters computed by the wrapper: `mon_in_l`, `mon_in_r` (when there is audio in),
   `mon_out_l`, `mon_out_r`. Peak dBFS over -60..+6, held for 300 ms, then falling at 60 dB/s.
8. `latency` (`lv2:reportsLatency`): present if the plugin reports a latency; macro_osc
   reports 16. With the API v10 `latency_now` the port follows it (e.g. a native-rate engine
   whose rate changes with the program).
9. `cv_in_1`, `cv_in_2`, `cv_out_1`, `cv_out_2`: `lv2:CVPort`s in group "CV": the ins only for
   plugins that read CV (no `AMYX_DSP_FLAG_NO_CV_IN`: macro_osc, modal_res), the outs only for
   plugins that declare `AMYX_DSP_FLAG_CV_OUT` (none so far, so no bundle has them). The ins are declared -1..1 (symmetric: hosts such as zynthian's zynmod treat them as
   bipolar; 1.0 = full amount) and reach the plugin x 5, in volts (`amyx_dsp.h`: +-5 V is full
   scale; the board's CV ins read -10..+6.3 V); the outs are volts, -10..+10 (the board's +-10 V).
   (Before modal_res 1.6 the ins were volts, -10..+10.) The plugin's `io->cv_in` for a block is the mean of
   the CV input over the previous 32-frame block. That costs one block of latency (0.67 ms),
   but it aliases less than a single sample, and it is the same at any host period (a block's
   own mean would be split across two periods). Unconnected CV inputs read 0 V. `io->cv_out`
   is written to the CV outputs and held per block; NaN keeps the last value, and the start
   is 0 V. (Until amyx 1.6 every bundle had all four ports.)
10. Input params appended in a later plugin version (after its output params, e.g. modal_res
    1.2's `note_mode`): their control ports come here, so every older port keeps its index.
11. The CV-only params (`AMYX_DSP_PARAM_CV`, for example macro_osc's `cv1_dest`/`cv2_dest`)
    get control ports here, after the CV ports, when the build has `AMYX_LV2_CV_PARAMS=ON`
    (the default; `amyx-lv2gen --cv-params`). Hosts without CV routing, such as Zynthian,
    build with `-DAMYX_LV2_CV_PARAMS=OFF` (`--no-cv-params`): the params then have no port
    and keep their default (off). Every other index is the same either way.
12. `mpe_bend_range` (see 5).
13. `status` (API v10, only plugins with `init_ex`): a control output, 1 while the plugin reports
    a status (a missing data file, "loading 40%"); the text goes to the host's log (LV2 log
    feature, else stderr).

Each param group (at most 4 controls) becomes a `pg:Group`. Stepped params become
`lv2:enumeration` with the plugin's labels as scale points. Log params get `pprops:logarithmic`.
Names: a plugin's API v8 `param_info` gives `lv2:name` (its label) and `lv2:shortName` (its short
label, else the label) and, on continuous params, at most one `lv2:scalePoint` mark (e.g. a
"Gate" position on an envelope time): Zynthian turns any control port with two or more scale
points into a selector of just those points, even without `lv2:enumeration`, so `amyx-dsp check`
fails a continuous param with more than one point and the generator writes only the first;
without it `lv2:name` is derived from the param name (`band1_q` -> "B1 Q").
Stepped params with `AMYX_DSP_PARAM_RUNTIME_LABELS` (API v10: a program list named from the
user's data files) get `lv2:integer` only, no enumeration (their names exist only at run time).

The plugin's `doap:name`: `AMYX_LV2_NAME` from an out-of-tree plugin's `<name>.cmake` (the whole
name), else "<prefix> <display_name>" (API v10 descriptor field; the prefix is the dir's
`AMYX_LV2_NAME_PREFIX`, default "AMYX"), else "<prefix> <the id's words>" ("AMYX Biquad EQ" etc.
for the built-in plugins, unchanged).

## Data files (API v10 host services)

Plugins with `init_ex` read their data (ROMs, banks) through the host table: the wrapper's data
root is `$AMYX_DATA_DIR`, else `${XDG_DATA_HOME:-~/.local/share}/amyx`; a plugin's files are in
its own folder there (e.g. `JV880/jv880_rom2.bin`). Shared read-only blocks (a ROM two instances
use) exist once per bundle binary in the host process. Without its files a plugin instantiates,
plays silence and says why (`status` port, log). The data is loaded in `background()` (the LV2
worker, or synchronously at the first `run()` without one).

## Host model (and why the output is bit-exact)

The wrapper behaves like the board's slot host:

- The plugin always processes blocks of 32 frames, the board's block size (smaller if the
  host's `bufsz:maxBlockLength` is smaller). The blocks lie on a 32-frame grid that runs
  across `run()` calls.
- MIDI: plugins with the API v9 per-note events (modal_res 1.3) get it through the MPE translator
  (`dsp/mpe/amyx_mpe.h`, the same as the board's `mpe=1` forwarding): MPE zones from the MPE
  Configuration Message, before it a lower zone with 15 members, so a plain keyboard on channel
  1 plays as before; member channels 2..16: bend -> the note's tuning (+-48 semitones), pressure,
  CC 74 -> brightness; poly aftertouch -> the key's pressure. The master channel's bend uses
  the `bend_range` port.
- MIDI and time events apply at the start of the first block at or after their frame. That
  is the board's MIDI timing: at most 0.67 ms late at 48 kHz. Control port changes apply at
  the first block start in the period. Events after a period's last block start are queued
  for the next block start, in the next `run()`.
- Things that count in blocks therefore mean the same time as on the board: `swap_blocks`
  for macro_osc's model changes, and per-block smoothing.
- `background()` runs on the host's LV2 worker if there is one, concurrent with `run()`.
  Without a worker it runs synchronously in `run()`, which is deterministic.
- API v10 host services are refused from `run()` (the audio side: a failing call, logged),
  except the synchronous `background()` pass without a worker.
- Inputs are copied before processing, so in-place buffers are safe. The input feeds every
  input bus. The DAC busses, which become the outputs, are pre-filled with the input (the
  board's dry insert route), or with silence for oscillators.

## Future work

- CV → param maps, like the board's `D M src=cv0`: a CV input driving any param, scaled.
  Today only plugins that read `io->cv_in` themselves use CV (macro_osc via `cv1_dest`/`cv2_dest`).

## modal_res

(Its synth variant, `modal_res_synth`: see "Variants" above.)

- **Plugin class.** It is `lv2:SimulatorPlugin`, which zynthian lists as Audio Effect >
  Simulator. It is not an instrument, because zynthian makes an `InstrumentPlugin` a
  "MIDI Synth", and a synth slot never gets the chain's audio input.
- **Use in zynthian.** As an audio effect it resonates the chain's audio: an audio input
  chain, or a synth placed before it. With `strum` = onsets and `coarse` setting the pitch,
  it plays without MIDI. Notes reach an audio effect only through a MIDI tool in the chain.
- **Ports and labels.** In L and R feed the exciter. The `exciter` labels are "In L",
  "In L+R" and "Internal".
- **Output.** `route` is fixed to the board's "DAC Insert", so the output is the resonator
  only, with no dry signal.
- **Model and polyphony changes** are prepared in the background and crossfade in after
  3072 frames (64 ms at 48 kHz).
- **1.2:** a `note_mode` port (poly strums every note on its own voice) at index 29, after
  every older port. Output changes: the sympathetic-string models (LFOs at the right rate),
  the host's sample rate (44.1 kHz no longer retuned), and long silences now freeze to exact
  zeros. Model and polyphony swaps land on the same frame at any host period.
- **Output change in 1.1.** modal_res 1.1 (API v6 parts) renders its voices with their own
  random streams. The released 1.0 package and the next one therefore render the string
  models at polyphony 2/4 (internal exciter or dispersion) with a different noise
  realization: the same sound, not the same samples. Ports and presets are unchanged. The
  wrapper calls the parts serially.

As a result, the output is bit-identical with `amyx-dsp offline -n 32` at any host period
(fixed, variable, 7 frames, 4096 frames) and at both 48 kHz and 44.1 kHz. The one condition
is that control-port changes land on period starts, because LV2 control ports only change
per period. `test_bitexact.sh` checks this.

## biquad_eq response (for widgets)

The band filters are RBJ cookbook biquads in series. The header of
`dsp/plugins/biquad_eq/biquad_eq.c` states every coefficient exactly. In short:

- w0 = 2π·f/rate, with f clamped to 0.45·rate.
- A = 10^(gain/40) and alpha = sin(w0)/(2Q) for every type.
- Shelves use the Q form; Q = 0.7071 is a shelf slope of 1.
- Low pass and high pass ignore gain.
- After the four bands comes the output gain, 10^(out_gain/20).
- The plugin smooths its params over about 20 ms. A curve drawn from the port values shows
  where the filter settles.

## models.json (macro_osc, modal_res)

```
{"plugin": "macro_osc", "port": "model", "macros": ["harmonics", "timbre", "morph"],
 "banks": [{"id": "extended", "name": "Extended", "first": 0, "count": 8}, ...],
 "models": [{"value": 0, "bank": "extended", "name": "...",
             "short": "<= 10 chars, the scale point label", "desc": "...",
             "params": {"harmonics": {"short": "<= 12 chars", "text": "..."}, ...}}, ...]}
```

The macro_osc banks are `extended` (0-7), `classic` (8-15) and `noise_drums` (16-23).
modal_res uses `basic` (0-2) and `extended` (3-5), and its macros are `structure`, `brightness`,
`damping` and `position`.

The model in use is `mon_model_active`. It follows `model` after the prepared swap, 32 blocks
(about 21 ms) later.
