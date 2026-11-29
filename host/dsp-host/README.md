# amyx-dsp: host harness for AMYboard DSP slot plugins

A DSP slot plugin is plain C99 (or C++) written against
[`tulip/amyboard/dsp/amyx_dsp.h`](../../../tulip/amyboard/dsp/amyx_dsp.h) (API v2). The same
source builds into the native AMYboard firmware (ESP32-S3) and into this harness on Linux.
Plugins are written, tested and measured here first.

```
cmake -S tools/amyboard-usbif -B build && cmake --build build      # builds dsp-host/ too
ctest --test-dir build                                             # plugin tests (and lints)
build/dsp-host/amyx-dsp list                                       # registry, params, presets
build/dsp-host/amyx-dsp check mi_reverb                            # pass/warn/fail report
make -C tools/amyboard-usbif esp-lint                              # ESP32-S3 cross-check (docker)
```

## Writing a plugin

1. Make a directory `tulip/amyboard/dsp/plugins/<name>/`. All `*.c/*.cpp/*.cc` files in it are
   compiled, with the directory on the include path. Append `<name>` to
   `tulip/amyboard/dsp/plugins.list` (append only; `#` starts a comment).
2. Define exactly one descriptor, `const amyx_dsp_plugin_t amyx_dsp_plugin_<name> = {...}`.
   In C++ it must be `extern "C" const amyx_dsp_plugin_t amyx_dsp_plugin_<name> = {...};`:
   a namespace-scope `const` has internal linkage in C++, and the generated registry would not
   link.
3. Required functions:
   - `mem_req(sr, max_block)`: how much `mem` (bulk, may be PSRAM on the ESP) and `fast_mem`
     (internal SRAM, keep it at 16 KiB or less) you need.
   - `init(mem, fast_mem, sr, max_block)`: both blocks are zeroed and 16-byte aligned. Honour
     `sr` (44100 on the board).
   - `process(mem, io)`: real time. The inputs are `io->in[ADC_L..USB_4]`. The outputs
     `io->out[DAC_L, DAC_R, USB_IN_1, USB_IN_2]` arrive pre-filled with the dry routing; add to
     them or overwrite them.
4. Optional functions: `reset`, `set_param` (values in natural units, min..max), `param_str`,
   `note_on/off`, `all_notes_off`, `pitch_bend` (semitones, after the host's bend range),
   `tempo`, raw `midi`, and presets. The host parses MIDI into these events; `note_on` with
   velocity 0 arrives as `note_off`.
5. Set `category` (util/osc/synth/modfx/delfx/revfx/masterfx), `version` and `license` (SPDX).
6. Routing convention used by our plugins: a stepped `src` parameter. For fx: USB OUT 3/4 is
   the FX send (added to the DAC), or an insert on the DAC bus, or ADC → DAC. The harness's
   default input mapping follows the category: fx categories read USB 3/4, everything else
   reads USB 1/2.
7. Single-thread contract: `set_param`, the events and `process` never run concurrently. The
   host applies queued changes between blocks. Smooth parameters yourself.

Examples: `biquad_eq` (4-band EQ, smoothed, presets), `mi_reverb` (Clouds/Rings reverb, int16
tanks, `mem` and `fast_mem`), `gain` (the firmware agent's test plugin).

## ESP cost rules (checklist)

Each of these has cost real time on the board. `amyx-dsp check` and `esp-lint` catch them.

- [ ] **No `double`.** It is soft-float on the S3: `-Wdouble-promotion -Wfloat-conversion` are
      errors in the plugin build, write `1.0f` and call `sinf()` not `sin()`. `(double)` for
      `snprintf` in `param_str` is fine.
- [ ] **No 64-bit division or modulo per sample.** `__udivdi3`/`__umoddi3` are libgcc
      calls in flash. Use a `uint32_t` countdown; `io->frame` is `uint64_t`.
- [ ] **No transcendentals per sample at steady state** (`powf`, `expf`, `sinf`, `cosf`, `logf`,
      `tanhf`, ...: 50–200 cycles each on the S3). Float `/` is a libgcc call too
      (`__divsf3`), so multiply by a precomputed reciprocal.
- [ ] **Smoothers must settle exactly.** Use a relative threshold, then snap to the target:
      `d = target - cur; nc = cur + k*d; if (nc == cur || fabsf(d) <= 1e-5f*fmaxf(1, fabsf(target))) cur = target;`.
      A plain one-pole stalls: once `k*d` drops below cur's ULP, `cur` never reaches `target`
      (that was the `biquad_eq` bug: 18–21 % of the block on the board, forever).
- [ ] **Recompute coefficients only on change**, never every block or sample once settled. Make
      `set_param` with an unchanged value a no-op, because hosts may re-send mapped values.
- [ ] **Keep `fast_mem` small and put the hot state in it.** Long, sequentially read buffers go
      in `mem` (PSRAM, behind the cache).
- [ ] **No mutable globals** and no `malloc`, `printf` or locks in `process()`.
- [ ] **Denormals:** don't rely on flush-to-zero. Snap smoothers, flush or offset feedback
      states (`if (fabsf(x) < 1e-20f) x = 0`).
- [ ] **Block-size independence:** keep state per sample, so output doesn't depend on `n`.
      For example, step LFOs on sample counts, not once per block.
- [ ] **C++:** the descriptor must be `extern "C"` (see above).
- [ ] **Bit-exact host/board parity needs `-ffp-contract=off`** on both sides. GCC's default
      for gnu17 contracts `a*b + c` into Xtensa `madd.s` (one rounding), where the host uses
      `mul` + `add`. In a quantized feedback loop such as `mi_reverb` that grows to −53 dBFS
      rms (812 LSB) within seconds. The host plugin build uses `-ffp-contract=off`; `esp-lint`
      reports the `madd.s`/`msub.s` count as `fma-contract`.

## amyx-dsp

| mode | |
|---|---|
| `list [-p x.so]` | plugins (static registry, `.so` files, logue units), parameters, events, presets |
| `offline -i in.wav -o out.wav -p P [-p P...]` | WAV → slot chain → WAV. Options: `--set slot.param=v`, `--at T slot.param=v`, `--script FILE`, `--midi-file F.mid`, `--map cc74=slot.param[:lo:hi]` (also `bend=`, `pressure=`), `--in-map`/`--out-map` (busses), `--dry`, `--tail`, `--s16` (quantize like the board), `--pcm16`, `--bend-range`, `--tempo` |
| `realtime -p P...` | RtAudio split streams. `--device amyboard` (libamyx, host-side processing: capture → ADC busses, `--play wav` → USB busses, DAC → playback) or `--device <RtAudio name>`; `--midi-in amyboard[:synth\|din\|cv]` or `<port>`; `--frames/--periods/--rt` |
| `bench [-p P...] [--calib FILE] [--denormal]` | ns/block and % of the 0.726 ms budget; reference kernels; with `--calib`, an **estimated** ESP cost |
| `check [P...] [--calib FILE]` | pass/warn/fail report (below) |
| `compare -p P... [--self-test]` | host vs board parity (4c exit criterion). The board loads the same plugins with the same params and presets into its slots (`D A`), routes its DAC busses to USB IN (`D O cap=dac`, `mix=usb_only ch34=off`) and resets the slots just before the stream. The test signal (a log sweep plus noise bursts) goes to USB OUT 1/2, or 3/4 for fx. Then compare unloads and restores everything and reports the residual three ways: raw (xcorr lag, host from init), aligned on the first non-silent sample, and after a host pre-roll search. The pre-roll search finds the frames the board processed between the reset and the signal, which matters for state that advances without input, such as LFOs. MATCH within 4 S16 LSB. `--self-test` checks the analysis |

Plugin specs: `-p name[:preset][@label]`, `-p path/to/plugin.so` (it exports `amyx_dsp_plugin`),
`-p logue:path/to/unit.so`.

Script file, one event per line (times in seconds):
`0 set slot.param v`, `1 ramp slot.param from to dur`, `0.5 midi 90 3c 64`,
`2 note 60 100 0.5 [ch]`, `1 cc 74 100`, `1 bend -4096`, `0 tempo 120`, `0 preset slot 1`,
`3 reset`.

The slot host semantics are the same as on the board:

- float busses, with the dry pre-fill (default `dac=usb1/2`, `usb_in=adc`);
- block size `-n` (default 32) at 44.1 kHz;
- slots run in series;
- events are applied between blocks (`note_on` vel 0 → `note_off`, CC 120/123 →
  `all_notes_off`, bend × range, tempo from MIDI clock or `--tempo`);
- `mem`/`fast_mem` are zeroed and 16-byte aligned.

### `amyx-dsp check` and the tests

| check | fails on |
|---|---|
| descriptor | api version, a parameter table with def outside min..max, `param_str` without a NUL |
| stability | non-finite or subnormal impulse response, no decay (fx), extreme parameters (all min/max/random) on full-scale noise |
| block size | n = 1..64 not bit-identical to n = 32 (a warning for third-party/logue units) |
| denormal | subnormal outputs in a 30 s silence tail |
| settle (a) | cost-over-time profile after a parameter change: the never-changed steady cost (x1.5) isn't reached within 2 s (never-settling smoother) |
| settle (b) | whitebox (amyx-dsp-test, own plugins): every smoothed parameter exactly at its target |
| calls (c) | counted build `amyx_dsp_cnt_<name>.so` (`-include count_shim.h`): libm calls per block at steady state (warns if any) and right after a change |
| worst (d) | info: p99.9 block over automation sweeps, preset changes and note bursts |
| ESP estimate | warns if the estimated worst case is above 70 % (needs `--calib`) |

Static lints:

- `tools/lint_plugins.py` (ctest `dsp_lint`): flags libm calls, doubles and 64-bit div/mod in
  `process()` loops, following static helpers. A `// lint-ok: reason` comment accepts a guarded
  call.
- `tools/esp_lint.sh` (`make esp-lint`, CMake target `esp-lint`): compiles every plugin with the
  firmware's `xtensa-esp32s3-elf-gcc` flags in the `espressif/idf:v5.4.1` image. `nm`/`objdump`
  then classify every referenced helper per function and whether it is in `process()`'s call
  graph (from the descriptor's relocation):
  - **FAIL:** soft-double or `malloc`/`printf` in `process()`, or any mutable global;
  - **WARN:** libm, `__divsf3`, 64-bit div/mod, and soft-double outside `process()`.

  It also reports code and `.rodata` sizes. Extra directories: `esp_lint.sh --extra DIR`.

### ESP estimate

`src/kernels.c` (biquad4, fir32, delay_interp, sinf, int16_tank) is compiled into the firmware
too (`host_esp/kernels_iram.c`, SysEx `D Q`). Its cycles per call at n=32 go into a file of
`<kernel> <cycles>` lines. `bench`/`check --calib FILE` turn host timings into ESP estimates
with the median ESP/host ratio, and also print the min..max range. They are estimates: the
cache, PSRAM and IRAM placement of the plugin differ from the kernels.

## Hosting Korg logue SDK v2 units (`logue_unit` adapter)

`logue/logue_unit.cpp` hosts NTS-1 mkII units (osc, modfx, delfx, revfx; logue SDK v2) as
amyx_dsp plugins. The SDK (BSD-3-Clause) is **not** vendored. Point the build at a checkout:

```
git clone https://github.com/korginc/logue-sdk ~/src/logue-sdk
cmake -B build -DAMYX_DSP_LOGUE_SDK=~/src/logue-sdk \
  "-DAMYX_DSP_LOGUE_UNITS=~/src/logue-sdk/platform/nts-1_mkii/waves;/path/to/unit/user"
build/dsp-host/amyx-dsp offline -i in.wav -o out.wav -p logue:build/dsp-host/logue_waves.so ...
```

Mapping:

- `unit_runtime_desc_t`: 44100 Hz (48000 if the unit refuses; see below), `frames_per_buffer`
  = n, fx 2/2 channels and osc 2/1 (interleaved). `sdram_alloc` is a bump arena inside our
  `mem`, sized by probing `unit_init()` once at load. `runtime_context` is an osc context
  (pitch, shape LFO).
- Busses: fx read USB 3/4 and add their output to the DAC. An osc reads the ADC, and its mono
  output × a gate envelope is added to DAC L/R (the NTS-1 applies its amp EG outside the unit).
  The extra param `route` selects the insert or ADC routing.
- Params: int16 `min/max/init` with `frac` (`frac_mode` decimal: /10^frac, fixed: /2^frac) map
  to floats, and `unit_get_param_str_value` backs `param_str`.
- Events: `unit_note_on/off`, `unit_gate_on/off` (if exported), `unit_all_note_off`, and
  `unit_set_tempo` (UQ16.16). Pitch bend is baked into the osc context pitch.
- Singletons: each load `dlopen()`s a private copy of the `.so` with `RTLD_LOCAL`, so two slots
  of one unit are independent.

Porting recipe (the shims needed for the proof units):

1. Build with the SDK's **websim** host implementations (`websim/dsp/*.c,*.cpp`: the
   `osc_api`/`fx_api` LUTs, wavetables and noise) instead of the hardware runtime. Link them
   first, so their static objects are constructed before the unit's.
2. **CMSIS**: `logue/shim/arm_math.h` replaces CMSIS for `utils/cortexm.h`, with portable C
   for the Cortex-M scalar and SIMD intrinsics (`__SSAT`, `__QADD16`, `__SMMUL`, `__SMLAD`, ...).
   Barriers and exclusive access are no-ops.
3. `-include stddef.h`: SDK `utils/buffer_ops.h` uses `size_t` without including it.
4. websim's `osc_white()` indexes its LUT out of range for r < 0.005: `(uint32_t)` of a
   negative float saturates on ARM but not on x86. The build compiles a patched copy that
   clamps the argument. In general, watch for float→unsigned conversions of negative values in
   unit code.
5. SDK samples `waves` and `pluck` (at e78b16c) never call `Processor::init()` from
   `unit_init()`, so they render silence (only `wasm.cc` calls it). The build injects the call
   into a copy.
6. **48 kHz:** the NTS-1 mkII runs at 48 kHz, and most units check `samplerate == 48000`
   (`Processor::getSampleRate()` is `constexpr 48000`). The adapter retries at 48000 and marks
   the unit `forced_48k`:
   - an osc is retuned through the context pitch (+1.468 semitones; measured 440.08 Hz for
     note 69);
   - fx run 8.8 % slow (delay times, LFO rates, cutoffs).
7. logue units have no denormal protection (the Cortex-M FPU is run with flush-to-zero). On the
   ESP, which has no FTZ, check the silence tail (`check` warns).

Proof units, built and checked:

| unit | source, license | type | helper APIs and shims | notes |
|---|---|---|---|---|
| `waves` | logue-sdk nts-1_mkii (Korg), BSD-3 | osc | osc_api wavetables, LUTs, `osc_white`, cortexm/CMSIS (shim 2), BiQuad; shims 1, 2, 4, 5 | hard-codes 48 kHz (retuned); block-size dependent (per-block LFO interpolation) |
| `pluck` | logue-sdk nts-1_mkii (Korg), BSD-3 | osc | osc_api, its own dsp/ (delay line, FIR, allpass); shims 1, 2, 5 | 48 kHz; worst block ~63 µs on a note burst (excitation) |
| `delfx-simple` | techno-cat/nts-1_mkii-my-templates, MIT | delfx | `utils/buffer_ops.h`, `float_math.h`, `sdram_alloc` (2 MB); shims 1–3 | 48 kHz; subnormal tail |
| `delfx-filter` | techno-cat/nts-1_mkii-my-templates, MIT | delfx | as above + filters, SDRAM 514 KiB | 48 kHz; subnormal tail |
| `revfx-tmpl` | techno-cat/nts-1_mkii-my-templates, MIT | revfx | template (pass-through) | 48 kHz |
