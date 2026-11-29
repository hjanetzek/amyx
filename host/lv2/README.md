# AMYboard DSP plugins as LV2 (4h)

The same plugin code that runs in the AMYboard DSP slots (`tulip/amyboard/dsp/`, API
`amyx_dsp.h` v5), as LV2 plugins for desktop hosts and Zynthian (jalv).

- `amyx_lv2.c`: the wrapper, compiled once per plugin together with the plugin's objects.
- `amyx_lv2_layout.h`: the port layout, shared by the wrapper and the TTL generator.
- `amyx-dsp lv2 --out DIR [PLUGIN...]` (in `dsp-host/src/lv2gen.cpp`): writes each bundle's
  `manifest.ttl`, `<name>.ttl`, `presets.ttl` (if the plugin has presets) and `models.json`
  (macro_osc, modal_res).
- `lv2_offline.cpp`: a minimal lilv offline host, used for testing.
- `test_bitexact.sh`: the ctest `lv2_bitexact`.

## Build

The bundles are part of the dsp-host build (`tools/amyboard-usbif`). They need the `lv2`
pkg-config package; `lv2_offline` and the test also need `lilv-0` and `sndfile`.

```
cmake -B build tools/amyboard-usbif && cmake --build build
ls build/lv2/            # biquad_eq.lv2  am_reverb.lv2  macro_osc.lv2
LV2_PATH=$PWD/build/lv2:/usr/lib/lv2 lv2lint https://github.com/hjanetzek/amyboard/dsp/biquad_eq
```

`-DAMYX_DSP_LV2_PLUGINS="biquad_eq;am_reverb;macro_osc_0"` selects the plugins. Use registry
names; an instance suffix such as `_0` is dropped from the bundle name.

## URIs

`https://github.com/hjanetzek/amyboard/dsp/<name>`. Port groups are `<uri>#g_<group>` and
presets are `<uri>#preset_<k>`. Port symbols are the param names, which never change.

## Ports (in index order)

1. One control input per input param, in param order. `route` is the exception: the wrapper
   always runs a plugin as an insert, so `route` is fixed to its insert value and has no port.
2. `midi_in`: an atom sequence carrying MIDI and `time:Position` (for bpm). It exists if the
   plugin takes notes, MIDI, bend or tempo.
3. `in_l`, `in_r`: present unless the plugin has no audio input (oscillators).
4. `out_l`, `out_r`.
5. `bend_range` (semitones, default 2): present if the plugin handles pitch bend.
6. `mon_<name>`: one control output per output param, for example `mon_model_active`.
7. Meters computed by the wrapper: `mon_in_l`, `mon_in_r` (when there is audio in),
   `mon_out_l`, `mon_out_r`. Peak dBFS over -60..+6, held for 300 ms, then falling at 60 dB/s.
8. `latency` (`lv2:reportsLatency`): present if the plugin reports a latency; macro_osc
   reports 16.

Each param group (at most 4 controls) becomes a `pg:Group`. Stepped params become
`lv2:enumeration` with the plugin's labels as scale points. Log params get `pprops:logarithmic`.

## Host model (and why the output is bit-exact)

The wrapper behaves like the board's slot host:

- The plugin always processes blocks of 32 frames, the board's block size (smaller if the
  host's `bufsz:maxBlockLength` is smaller). The blocks lie on a 32-frame grid that runs
  across `run()` calls.
- MIDI and time events apply at the start of the first block at or after their frame. That
  is the board's MIDI timing: at most 0.67 ms late at 48 kHz.
- Things that count in blocks therefore mean the same time as on the board: `swap_blocks`
  for macro_osc's model changes, and per-block smoothing.
- `background()` runs on the host's LV2 worker if there is one, concurrent with `run()`.
  Without a worker it runs synchronously in `run()`, which is deterministic.
- Inputs are copied before processing, so in-place buffers are safe. The input feeds every
  input bus. The DAC busses, which become the outputs, are pre-filled with the input (the
  board's dry insert route), or with silence for oscillators.

As a result, the output is bit-identical with `amyx-dsp offline -n 32` at any host period
(fixed, variable, 7 frames, 4096 frames) and at both 48 kHz and 44.1 kHz. The one condition
is that control-port changes land on period starts, because LV2 control ports only change
per period. `test_bitexact.sh` checks this.

## biquad_eq response (for widgets)

The band filters are RBJ cookbook biquads in series. The header of
`tulip/amyboard/dsp/plugins/biquad_eq/biquad_eq.c` states every coefficient exactly. In short:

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
 "models": [{"value": 0, "name": "...", "short": "<= 10 chars, the scale point label",
             "desc": "...", "params": {"harmonics": "...", "timbre": "...", "morph": "..."}}, ...]}
```

The model in use is `mon_model_active`. It follows `model` after the prepared swap, 32 blocks
(about 21 ms) later.
