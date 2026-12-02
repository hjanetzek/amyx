# Foreign plugins: routes into amyx, LV2 and QML

Options for bringing plugins from other ecosystems (Akai MPC / "Open MPC", and similar) into amyx.
Researched 2026-12-02. The plugins in question come from `~/bastel/github/plugins/mpc-vst-plugins`
(a build toolchain plus a catalog of about 370 plugin repos) and `~/bastel/github/plugins/LXRXXL-BAZZLINE`.

Ground rules:
- An amyx port (`dsp/amyx_dsp.h`) gets the board, the Linux host harness, **LV2** (through
  `host/lv2/amyx_lv2.c` + `lv2gen.cpp`) and the **zynwidgets/QML UI** (`host/ui/amyx_ui`) at once.
- Code that can be bundled as GPL-3 is fine; such bundles are built as GPL-3. Only non-commercial
  licences (PolyForm-Noncommercial, the LXR02 Open licence) can't be bundled that way.
- ESP32-S3 budget: 160k cycles per 32-frame block per core (48 kHz). For comparison, macro_osc
  averages about 45k and modal_res 98k (p99).

## The two MPC plugin APIs

| | Open MPC `mpc_engine_t` | Akai MPC Plugin SDK (`mpc::Plugin`) |
|---|---|---|
| Used by | most catalog ports, incl. LXRXXL-BAZZLINE and LXR02XXL | about 12 plugins (the official route since MPC OS 3.10.1) |
| Interface | `create(data_dir)`, `midi(raw)`, `set_param(key, value)` as strings, `render(int16*, frames)` / `process` | `prepare(rate, max_block)`, `process(ProcessContext&)` |
| Audio | **int16 interleaved stereo, fixed 44.1 kHz, ≤ 128 frames** | **planar float, any rate and block size** |
| Events | raw MIDI per call | MIDI sorted by sample offset; a transport struct |
| Parameters | static metadata in `params.json` (key, name, range or options, default) | built at runtime with `addParam(...)` |
| Memory | `create()` allocates; engines may use threads, file I/O, ALSA, network | no allocation in `process()`; `prepare()` allocates (`std::vector`) |
| UI description | `layout.conf` (Force Shadow format) | `ui.json` (pages of knob/fader/switch) |
| Framework licence | MIT | MIT |

Neither targets LV2. The MPC host loads VST2 only; there is also a desktop VST3 wrapper. Many of
the upstream engines (Surge, Helm, Dexed, dragonfly, setBfree, sfizz, Geonkick, airwindows) already
exist as LV2; for those an MPC port adds only a skin.

## Generic routes

### A. Akai SDK → amyx adapter (`dsp/akai/`)
- **Fit:** the best of all the APIs. Float, planar, any rate or block size, events with offsets, an
  explicit prepare step.
- **Work:**
  - route `operator new` to an arena during construction and `prepare()`;
  - a host-side probe that instantiates each plugin class, calls `prepare(48000, 32)` and dumps its
    params into a static amyx descriptor (like `logue_gen.py` does for logue units);
  - map amyx `process(io)` to `ProcessContext` (planar buffers, the MIDI list, tempo from `tempo()`).
- **Effort:** about 1 week.
- **Targets:** board and Linux at once. Plugins small enough for the ESP run there.
- **First test:** the SDK's own `examples/StereoDelay`.

### B. `mpc_engine_t` → amyx adapter (`dsp/mpc/`)
- **Work:**
  - a generator from `params.json` (options → stepped params with `param_str` labels) and
    `presets.json` to a static descriptor;
  - floats formatted as strings for `set_param`;
  - int16 conversion at the boundary (16-bit quantisation);
  - 44.1 kHz: the MIT resampler `wrapper/resample.h`, or running at 48 kHz and accepting the pitch
    drift;
  - a 128→32-frame FIFO (128 frames of latency unless the engine is `SAMPLE_ACCURATE`);
  - a `malloc` arena shim (`--wrap=malloc` or logue-style symbol prefixing), with the size probed on
    the host;
  - per-instance prefixing for globals.
- **Gaps:** the per-instance "state" chunk has no amyx equivalent. Threads, file I/O and network
  engines stay Linux-only.
- **Effort:** about 1.5–2 weeks.
- **Targets:** in practice the Linux host and LV2; the ESP only for engines with no allocation,
  threads or I/O.
- **Worth it** only when a specific catalog engine needs it.

### C. Per-plugin port into `amyx_dsp`
- **Work:** take the DSP core, make it float (not double: double is soft-float on the S3), remove
  allocation (memory via `mem_req`), parameterise the sample rate, and move coefficient computation
  out of the audio path.
- **Effort:** 1–5 days per small effect or voice.
- **Targets:** everything (board, Linux, LV2, QML).
- **Needed anyway** for anything that should run on the ESP.
- **Where the code lives:** a port does not have to be in amyx. A separate repository (amyx as a
  submodule) keeps its plugins in a directory passed as `AMYX_EXTRA_PLUGIN_DIRS` and gets the host
  harness, the tests, LV2 bundles under its own URI base and the firmware build from it (README.md,
  "Out-of-tree plugins"). `amyx-bazzline` is the first one.

### D. `mpc_engine_t` → LV2 directly (bypassing amyx)
- **Work:** a new wrapper modelled on `wrapper/vst2_wrap.c`, plus TTL generated from `params.json`.
- **Effort:** about 1 week.
- **Result:** every source-available port on desktop and Zynthian; nothing on the board, and no amyx
  integration.

## UI routes

| Route | Effort | Keeps the look | Notes |
|---|---|---|---|
| `layout.conf` / `ui.json` → **zynwidgets declarations** | 2–3 days (converter) | no | tab → page; `qlinks` 4-key column → group of 4 (zynwidgets uses 4 too); knob/slider/toggle/enum/stepper/readout map directly; `when=` → conditional build; order from position clustering. `ui.json` maps even more directly. |
| **Generic QML "image panel" renderer** reading `layout.conf` | 3–5 days | yes | absolute positions scaled from 1280×628, background `Image` plus filmstrip frames, keys bound to LV2 symbols through the zynwidgets `ParamModel`. Reusable for other image skins (BAZZLINE's `tools/panel.py` tables fit too). |

Reusable from the descriptions: positions, labels, groupings, Q-Link pages, `when=` mode logic, theme
colours, and parameter ranges and options. The graphics licence is per plugin.

## ESP32-S3 suitability

| Realistic | Not realistic |
|---|---|
| small float effects: saturators, EQs, bitcrushers, choruses, delays (buffers in PSRAM); simple voices; BAZZLINE voices (about 15–25 % of a core each, extrapolated, so 2–4 voices) | Surge, Helm, Dexed with many voices, sfizz (streams from disk), JV-880/Virus emulation, big reverbs, anything with threads, files or network |

airwindows needs a double → float conversion first, which changes its sound slightly.

## Recommendation
1. **Route A** (Akai SDK adapter), tested with StereoDelay.
2. **Route C** for a small catalog effect (e.g. Poli-Saturator, Poli-Q or a bitcrusher), plus the
   `layout.conf` → zynwidgets converter.
3. **BAZZLINE `bazz_voice`** (route C) as the first instrument.
4. Route B or D only for a specific engine that justifies it. Skip whatever already exists as LV2 or
   natively in amyx (MI, logue).

## Licence notes (only where GPL-3 bundling doesn't work)
- **LXR02XXL** (drums) builds the Erica Synths LXR firmware engine: GPL-3, bundle as GPL-3.
- **LXRXXL-BAZZLINE** declares itself a derivative of "LXR02 Open-Source" (Brendan Clarke, 2026), a
  non-commercial licence. It only uses LXR02 Open's band-limited wavetables, which are generic and
  easy to regenerate; the 8 bass voices are L'Cronx's own code. A GPL-3 bundle needs L'Cronx to
  relicense the bass code (they publish LXR02XXL under GPL-3); otherwise it stays an optional,
  user-built plugin fetched out of tree.
- 13 catalog plugins use PolyForm-Noncommercial/Shield: optional and user-built only.
