# amyx-dsp: host harness for amyx DSP slot plugins

A DSP slot plugin is plain C99 (or C++) written against
[`dsp/amyx_dsp.h`](../../dsp/amyx_dsp.h) (API v8). The same
source builds into the amyx firmware (ESP32-S3) and into this harness on Linux.
Plugins are written, tested and measured here first.

```
cmake -S host/ -B build && cmake --build build      # builds dsp-host/ too
ctest --test-dir build                                             # plugin tests (and lints)
build/dsp-host/amyx-dsp list                                       # registry, params, presets
build/dsp-host/amyx-dsp check am_reverb                          # pass/warn/fail report
make -C host/ esp-lint                              # ESP32-S3 cross-check (docker)
```

## Writing a plugin

1. Make a directory `dsp/plugins/<name>/`. All `*.c/*.cpp/*.cc` files in it are
   compiled, with the directory on the include path. Append `<name>` to
   `dsp/plugins.list` (append only; `#` starts a comment). A plugin in another repository goes
   into a directory of its own that the build gets as `AMYX_EXTRA_PLUGIN_DIRS` (README.md,
   "Out-of-tree plugins"); the rest of this section applies unchanged.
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
   Optional (API v9): `note_on_ex`/`note_off_ex`/`note_expr`, per-note events shaped like
   CLAP's (note ids, strike/release velocity, VOLUME/PAN/TUNING/VIBRATO/EXPRESSION/BRIGHTNESS/
   PRESSURE per note, note_id -1 = every voice). The hosts translate MIDI and MPE into them
   (`dsp/mpe/amyx_mpe.h`; the board with `mpe=1`, LV2 always, `amyx-dsp --mpe 0|1`, default 1);
   a plugin never sees MPE. It still keeps plain `note_on`/`note_off` for older hosts.
   Optional (API v10): `init_ex(mem, fast, sr, max_block, host)`, the host services
   (`amyx_dsp_host_t`): read-only files under the host's data root (`file_size`, `read_file`,
   `list_dir`; LV2 `$AMYX_DATA_DIR` or `~/.local/share/amyx`, `amyx-dsp --data-dir`, the board
   none), refcounted shared read-only blocks (`shared_get`/`shared_put`: two instances, one ROM),
   a `status` line ("MISSING: JV880/jv880_rom2.bin"). Only from `init_ex`/`background()`; load in
   `background()` (init_ex returns quickly). Program lists from the data: a stepped param with
   `AMYX_DSP_PARAM_RUNTIME_LABELS` (names via `param_str`, published by a pointer swap). Also
   `latency_now` and `display_name`. Example: `tests/extra_plugin/oot_rom`. Engines at their own
   rate or block size: `dsp/rate/amyx_resample.h` (a native-rate FIFO with a 4-point Hermite
   interpolator, exact fraction; the fixed-block adapter; bit-identical for any host block size,
   no added latency; tests `dsp_rate`).
   Optional (API v8): `param_info`, a table parallel to `params[]` with display labels
   (`label` <= 16 chars, `short_label` <= 10, NULL = derived from the name) and scale points
   (at most one mark on a continuous param, e.g. `{0.015f, "Gate"}`: Zynthian turns 2+ scale points
   into a selector). Labels avoid `" \ ; = , | :`.
   LV2 shows them as lv2:name/lv2:shortName/lv2:scalePoint, the board in `D I`, `amyx-dsp check`
   enforces the limits. Example: `am_reverb`, `biquad_eq`.
6. Routing convention used by our plugins: a stepped `src` parameter. For fx: USB OUT 3/4 is
   the FX send (added to the DAC), or an insert on the DAC bus, or ADC → DAC. The harness's
   default input mapping follows the category: fx categories read USB 3/4, everything else
   reads USB 1/2.
7. Single-thread contract: `set_param`, the events and `process` never run concurrently. The
   host applies queued changes between blocks. Smooth parameters yourself.

Examples: `biquad_eq` (4-band EQ, smoothed, presets), `am_reverb` (Clouds/Rings reverb, int16
tanks, `mem` and `fast_mem`), `gain` (the firmware agent's test plugin).

### FP modes and the deviation metric

Every plugin is compiled in its own FP mode, from the table `dsp/fp_modes.txt`.
Both builds read it through `dsp/fp_modes.cmake`, which `mi.cmake` and
`logue.cmake` include. Each table line is `<unit> strict|contract|fast`:
- the unit name is a plugins.list directory, an mi.list name or a logue.list name, and covers
  all of its instances (`waves` covers waves_0 and waves_1);
- `default` sets the mode of plugins not listed;
- `shared` sets the mode of code shared between plugins: the slot hosts, the harness, the logue
  adapter and runtime tables, the MI const tables, the kernels.

The table is from the board measurement (CPU mean vs strict, every valid configuration inaudible):
- **fast:** biquad_eq, macro_osc, modal_res, pluck, revfx_tmpl;
- **contract:** am_reverb (fast is slower there), waves, delfx_*, gain, the default and the
  shared code.

The modes:
- `strict`: `-ffp-contract=off -fno-fast-math -fno-unsafe-math-optimizations`.
- `contract`: `-ffp-contract=fast -fno-fast-math -fno-unsafe-math-optimizations`. On the ESP it
  fuses into `madd.s`/`msub.s`.
- `fast`: `-ffast-math -fno-finite-math-only -ffp-contract=fast`. Finite math must stay off: the
  hosts use NaN for "cv_out not set" and test it with `isnan`, in the firmware's slot host,
  `SlotHost` and the LV2 wrapper. The plugins themselves test for NaN or infinity nowhere, and
  neither do the Rings/Plaits/stmlib or logue sources. `-ffast-math` appears only in compile
  options, never at link time, so no binary links crtfastmath: the host process's FTZ/DAZ is left
  alone (matters for LV2 hosts; the ESP32-S3 has no FTZ either).

Each set is complete: it sets or clears contraction, fast-math and unsafe-math explicitly. It
goes in as target or source options, after `CMAKE_<LANG>_FLAGS` and after the shared set, so the
plugin's own mode wins over packagers' CFLAGS (`-O3 -ffast-math`) and over the shared default.

`-DAMYX_DSP_FP_MODE=table|strict|contract|fast` is the global override; the default is `table`.
`strict` forces every unit strict. That is what host↔board parity tests need on both sides
(`compare`, `D T` against `amyx-dsp trender`, `compare-osc`), with the firmware built the same
way. ctest's bit-exactness checks work in every mode, because both sides of each check use the
same objects: block size, split on/off, LV2 vs `amyx-dsp`. A table build matches a table firmware
only within the metric below, not bit for bit (x86 and Xtensa contract different expressions,
and libm differs anyway).

x86: contraction needs `-mfma`, which `AMYX_DSP_FP_HOST_FMA` adds:
- **ON** for the dev harness, so it contracts like the ESP's `madd.s`.
- **OFF by default with `AMYX_LV2_ONLY`.** Packaged x86_64 LV2 bundles must run on the x86_64
  baseline, which has no FMA; contraction is then a no-op there.
- aarch64 contracts into its own `fmadd`/`fmla` without a flag; armv7 does with VFPv4/NEON
  (`-mfpu=neon-vfpv4`, a packager's choice).
- Don't turn it on for distribution packages: a binary built with `-mfma` dies with SIGILL on
  CPUs without FMA.

Deviation tools (how the table was chosen; rerun them when adding a plugin to it):
- `amyx-dsp render --all --out DIR/` renders every plugin's profile stimulus (the typical and
  stress phases, with deterministic input) to float WAVs.
- `amyx-dsp diff REFDIR TESTDIR` prints one row per plugin; `diff REF.wav TEST.wav` prints the
  full report.
- `compare --metric` computes the same metrics for board against host strict, on compare's
  sample-aligned capture.
- `amyx-dsp trender PLUGIN BLOCKS [split=1] [notes=P] [PARAM=V...] [--out F.wav]` is the host
  twin of the board's `D T` test render: the same scratch instance, input, note pattern,
  synchronous `background()` and FNV-1a hashes, so its reply equals the board's. The
  `--out` file matches what `amyx-test dsp capture PLUGIN BLOCKS ... --out` reads back, so
  `amyx-dsp diff host.wav board.wav` compares the two directly. `trender fp [N]` is the twin of
  `D T fp`, the libm/FPU hashes. Keep it in step with `test_cmd()` in `dsp_host_ctl.c`.
  **Don't run `D T <plugin>` while a slot of the same instance plugin is loaded** (e.g.
  `modal_res_0`, `macro_osc_0`, `waves_1`). The MI and logue builds make the plugin's globals
  per instance *name* (stmlib's `Random` state, the logue unit's singleton state, the boot
  snapshot), not per `mem`. D T's scratch instance therefore shares them with the live slot, and
  its init's `state_restore()` overwrites the slot's. Both renders are then wrong. trender runs
  in a fresh process and doesn't have this problem.

compare details that matter for the metric:
- **Alignment:** the stream marker on USB OUT 1/2 normally reaches the capture unchanged (the dry
  route). An insert on the DAC filters it, e.g. `biquad_eq`. compare then takes the marker
  response's onset (the first sample above 3 LSB) and places it against the host's own response
  to the marker.
- **Presets:** the board applies a `-p name:preset` (D K) some blocks after the load. compare
  re-sends the slot's `--set` values after it, so the order matches the host (preset, then sets),
  and waits 0.8 s before the reset, so parameter smoothing has settled.
- **Strict residual:** the remaining strict difference for `biquad_eq:smile`/`telephone` is a
  sparse 1-LSB rounding residual, which is "inaudible (null)". It comes from libm (glibc vs
  newlib, in the coefficient design's `powf`/`sinf`/`cosf`), not from the protocol.

The metrics:
- **Null residual:** peak and RMS of test − ref in dBFS, and its RMS relative to the signal.
- **Long-term spectrum:** a Welch estimate in 1/3-octave bands, with the max and mean |ΔdB| over
  the bands within 80 dB of the reference's loudest band.
- **Loudness:** BS.1770 K-weighted, ungated, as a difference in LU; plus the plain RMS difference.
- **Spectral centroid** shift.
- **Sanity:** NaN/inf, subnormals, DC offset, blow-up.

Verdicts and why:
- **inaudible (null):** residual below −90 dBFS, or 90 dB below the signal, and band max under
  0.1 dB. That is under the 16-bit noise floor, so nothing can be heard regardless of character.
  It is the criterion for linear plugins (gain, EQ, the delays at fixed settings), where a sample
  null is meaningful.
- **inaudible (spectral):** band max under 0.5 dB, band mean under 0.2 dB, loudness within
  0.1 LU, centroid within 1 %. This is for chaotic plugins: feedback with modulation or
  quantization (the reverbs' int16 tanks with LFO-read delays, resonators, FM, Plaits engines),
  where any rounding change makes the sample-wise output diverge while it sounds the same. The
  limits sit below the usual just-noticeable differences: about 0.5–1 dB for narrow-band level,
  about 0.5–1 LU for loudness, and several percent for brightness.
- **borderline:** band max under 1 dB and loudness within 0.3 LU: listen.
- **audible?:** anything worse, or a failed sanity check.

The metric was validated on pluck_0's render:
- a +0.1 dB gain change gives 0.100 dB in every band and +0.100 LU (borderline);
- a 1-sample delay fails the null test but its spectrum is identical (inaudible, spectral);
- −100 dBFS of added noise gives inaudible (null);
- a 10x level jump is flagged as a blow-up.

### Voice-parallel parts (API v6, Phase 4i)

A plugin whose block splits into independent parts, such as voices, can have them rendered on
both board cores in the same block. The contract is in `amyx_dsp.h`. In short:

1. `num_parts(mem, io)` runs serially after the events. It may read `io->in`, and it plans the
   block: voice allocation, strum, which state the parts use.
2. `process_part(mem, io, p, scratch[p])` runs for every part, in any order, on any core.
   - It reads only `io->in`, `io->cv_in`, the plan and its own state. It writes only its own
     state and its host-owned scratch.
   - It never touches `io->out`. The chain's signal exists only in the mix, so a plugin that
     needs it as a part input can't split.
3. `process_mix(mem, io, scratch, done, k)` runs serially. It sums the parts in part order, so
   the output doesn't depend on the split, and then runs the shared stages. `done[p] = 0`
   means part p was late and is mixed as silence.

`process()` stays required and must give the same output; modal_res implements it as these
three stages run serially.

- **Host (`SlotHost`):** the parts run serially by default. `--split off` calls `process()`
  instead (the board's `D O split=off`). `--parts-threads 2` runs the odd parts on a second
  thread with a barrier; this is the thread-safety test, meant for a `-fsanitize=thread` build.
- **`amyx-dsp check`:** for plugins with parts, checks that
  - split, `process()`, the parts in reverse order and 2 threads are bit-exact;
  - the parts write only their scratch (guard floats after every channel, `io->out`
    unchanged);
  - a part that is skipped every block still leaves the output finite;
  - a threaded background with 2 part threads swaps without guard hits (run it under TSan).
- **`amyx-dsp bench --stimulus`:** prints the per-block p99 of the slowest part and of
  num_parts + mix. Board profile lines get `split parts= part= part_sp99= mix= mix_sp99=` from
  the board's `D H` (`amyx-dsp profile --write`).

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
      `mul` + `add`. In a quantized feedback loop such as `am_reverb` that grows to −53 dBFS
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
| `compare-osc -p OSC [-p OSC] [--set I.PARAM=V]` | oscillator parity for note-driven plugins. Slot *i* listens to MIDI channel *i*+1 (`D F`) and gets note 60+7*i* at vel 100, at 0.3+0.5*i* s of a DAC capture, held to 2.3 s. The host renders each plugin alone from init, with the note at block *k*. The fit searches *k* (the blocks between the board's init and the note, including load-time measurement blocks) and the onset offset, scoring q16(sum of the slots) against the capture, since the board saturates the float sum once. MATCH within 4 LSB over the held window. Debug: `AMYX_OSC_ONLY=<slot>` sends notes only for that slot; `AMYX_OSC_EXTRA_NOTE=1` adds a note on an unused channel to check the channel filter |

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

### Sample rate (Phase 4e)

Every mode runs at 44100 Hz unless `--rate 48000` is given. compare, compare-osc and realtime
(on the AMYboard) take the rate from the board: libamyx reads it from the USB stream
(`Board::rate`). They refuse a `--rate` that doesn't match, because nothing resamples. The
ESP budget and estimates use the actual block period (n / rate): 174150 cycles at 44.1 kHz
and 160000 at 48 kHz, for n = 32. ctest runs the plugin tests at both rates
(`amyx-dsp-test --rate 48000`).

logue units run at the host rate when it is 48000, so `forced_48k` needs no retune there. At
44100, oscillators that take their pitch from the runtime context are retuned (waves within
1 cent). Units that compute their pitch from the note number can't be retuned: pluck sounds
147 cents flat at 44.1 kHz (a test warning). At 48 kHz pluck is 15 cents flat, which is its
own tuning.

### `amyx-dsp check` and the tests

| check | fails on |
|---|---|
| descriptor | api version, a parameter table with def outside min..max, `param_str` without a NUL |
| stability | non-finite or subnormal impulse response, no decay (fx), extreme parameters (all min/max/random) on full-scale noise |
| block size | n = 1..64 not bit-identical to n = 32 (a warning for third-party/logue units) |
| denormal | subnormal outputs in a 30 s silence tail |
| settle (a) | cost-over-time profile after a parameter change: the steady cost (x1.5) of a fresh instance with the same settings (never changed) isn't reached within 2 s (never-settling smoother) |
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

  It also reports code and `.rodata` sizes. Extra directories: `esp_lint.sh --extra DIR` (one plugin dir) or `--extra-dirs DIR` (`AMYX_EXTRA_PLUGIN_DIRS`-style, README.md "Out-of-tree plugins").

### ESP estimate

`src/kernels.c` (biquad4, fir32, delay_interp, sinf, int16_tank) is compiled into the firmware
too (`host_esp/kernels_iram.c`, SysEx `D Q`). Its cycles per call at n=32 go into a file of
`<kernel> <cycles>` lines. `bench`/`check --calib FILE` turn host timings into ESP estimates
with the median ESP/host ratio, and also print the min..max range. They are estimates: the
cache, PSRAM and IRAM placement of the plugin differ from the kernels.

## Cost profiles (Phase 4g): `amyx-dsp profile`

`amyx-dsp profile <plugin>... | --all [--write | --check] [--seconds N]` (also
`amyx-test dsp profile ...`, which runs this) measures plugins on the board under realistic
conditions, then derives their defaults.

**What a run does, per plugin**
- **Configurations:** each plugin is measured in 3 configurations: inline, then the core-0
  worker with `wdelay=1` and with `wdelay=2`. The core is passed explicitly, so an existing
  profile doesn't decide the placement. A configuration the board's admission refuses is
  recorded as refused.
- **Audio:** the runner loads the plugin in slot 0 and streams 4-ch USB audio at the board's
  rate: program material on OUT 1/2, and the category stimulus on OUT 3/4.
- **Stimulus script:** `dsp/profiles/stimulus/<fx|osc|util>.txt` plays in real
  time:
  - params are sent as SysEx, coalesced, at most 80/s;
  - notes, CC and bend are sent as MIDI on the Synth cable, forwarded to the slot.
- **Stats:** the runner reads the slot's cycle stats (`D H`: mean/p99/max cycles per block,
  misses) and the D S overruns.
- **Script length:** `--seconds` shorter than the script time-compresses the whole script.
- **Two phases** per script (`phase typical` at 0 s, `phase stress` at 30 s); the stats are read
  and reset at the boundary:
  - **typical:** occasional tweaks, presets every 10 s, notes and chords at normal density. Its
    mean and p99 decide **placement**: p99 ≤ 50 % → inline (no overruns), ≤ 70 % → worker with
    wdelay=1 (no misses), else wdelay=2.
  - **stress:** full sweeps, every mode/model, fast triggers. Its p99 is `sp99`, the
    **admission** budget.
  - `max` is the overall max. `heavy` means sp99 > 90 % or misses at wdelay=2; `spike` means
    max > 100 % of the block.
- **Line format:**
  `<plugin> mean= p99= sp99= max= core= wdelay= [heavy] [spike=<cyc> spike]`.
- **Per run** it prints both phases, the host xruns, and the background stats (swaps, late,
  bg_max). Afterwards it restores the global options (cap, bend, tempo, delay, wdelay incl.
  `auto`) and the audio settings.
- **Output:**
  - `--write` **merges**: comments, hand-written findings and unmeasured plugins stay in place,
    measured lines are replaced where they are, new plugins are appended, and the `# measured`
    and format lines are updated.
  - `--check` warns at > 15 % on mean/max, > 25 % on p99/sp99 (~9 % bucket resolution), and
    when the defaults change.

**Stimulus scripts** use the script format plus three generic forms, so one script fits every
plugin of a category: `sweep <slot>.<param|*> <from> <to> <s>` (normalized 0..1),
`steps <slot>.<param|*stepped> <interval>` (every integer value, e.g. all macro_osc models), and
`presets <slot> <interval>`, `wiggle <slot> <interval> <count>` (occasional tweaks: one
param at a time, ±10 % and back) and `phase <name>`.
- fx: param sweeps, presets, stepped modes, chords for note-aware fx.
- osc: chords, fast 16ths with changing velocities, every model, sweeps with bend and CC 1.
- **CV:** the osc script drives CV in 1 through the CV loop cable (CV out 1 → CV in 1). CV out 1
  is the board's pitch CV, driven by notes plus pitch bend on the CV MIDI cable, so the CV
  config stays unchanged.
  - `cv`, `cvlfo` (sine, square, saw, random; up to 500 updates/s) play on their own thread.
  - `cvmap` makes the board's `D M src=cv0` maps; `setopt` sets a param only where the plugin
    has it (e.g. macro_osc's cv1 destination).
  - The runner checks the loop first: map, ±1 V, read back.
  - The host models the same CV: `io->cv_in` per block, and the maps' x = (V + 5) / 10.

**Host side:** `amyx-dsp bench --stimulus [-p P...] --calib calib/esp32s3_32x4.txt` runs the
same stimulus on the host. It prints the host mean/p99/max, the ESP estimate, the board profile
line, and the board/host ratio: the number the calibration should converge to.

## MI-based plugins (`macro_osc`, `modal_res`; Phase 4f)

**modal_res 1.6: CV routing.** `cv_in1_dest`/`cv_in1_amount`, `cv_in2_dest`/`cv_in2_amount` ("CV1
To"/"CV1 Amt"/"CV2 To"/"CV2 Amt", group "CV In"): the CV inputs onto the MPE destinations (the same
enum, `amyx_mpe_route.h`, `AMYX_MPE_SRC_CV`), for every voice, per 16-frame chunk (the block's CV):
cv_in / 5 V clamped to +-1 x amount (default dest Off, amount 1; Volume: 0..1 from -1..1). `cv_strum`
("CV Strum", Off/CV1/CV2, group "CV Strum"): a rising edge across 0.3 (1.5 V; re-armed below 0.15,
0.75 V) strums like a note-on: poly note mode a voice of its own at the last note, mono the module's
strum. modal_res no longer declares `AMYX_DSP_FLAG_NO_CV_IN`; `bus_in_now` reports the CV inputs it
uses (`AMYX_DSP_BUS_CV_IN(k)`), so the board still skips it while they are off. The defaults render as
1.5. (LV2: the cv_in ports are -1..1 now, x 5 V at the plugin.)

**modal_res 1.5: per-voice MPE routing** (`dsp/mpe/amyx_mpe_route.h`, the convention for every amyx
synth). Params (groups "MPE", "MPE CC1".."MPE CC3"; board and Linux, so also modal_res_synth):
`mpe_pressure_dest`/`mpe_pressure_amount` ("Pressure To"/"Pressure Amt"), `mpe_timbre_dest`/
`mpe_timbre_amount` ("Timbre To"/"Timbre Amt"), `mpe_cc<n>_number`/`_dest`/`_amount` ("CC<n>
Number"/"CC<n> To"/"CC<n> Amt", n = 1..3, CC 85/86/87). Destinations: 0 Off, 1 Damping,
2 Brightness, 3 Position, 4 Structure, 5 Volume, 6 Bright+Pos; amounts -1..1 (the sign inverts).
Pressure and the CCs are unipolar from 0, timbre (CC 74) bipolar around 0.5; sources on one
destination add up, then clamp. Full-scale depths: Damping 0.85 of the way toward 0.995 (amount < 0:
toward 0), Brightness/Position/Structure +-0.5, Volume a gain per source (amount > 0 swells from
1 - amount at rest to unity, < 0 attenuates to 1 + amount), Bright+Pos brightness 0.9 x, position
0.15 x (+-0.45/+-0.075 for timbre). The defaults (pressure -> Damping, timbre -> Bright+Pos, amount
1, the CCs Off) render exactly as 1.4 (the 1.4 code path, also in the fast-math build). The CCs
arrive as per-note CC kinds (`AMYX_DSP_FLAG_NOTE_CC`, `AMYX_DSP_NOTE_EXPR_CC_BASE + cc`): a member
channel's CC its notes', the master's every voice's.

**modal_res 1.4: up to 16 voices (host/LV2 builds).** The voice capacity is amyx-mi's
`AMYX_RINGS_MAX_POLYPHONY` (CMake `AMYX_MI_MAX_POLYPHONY`, default 16 in the host/LV2 builds; the
board's firmware keeps 4). `polyphony` then has the levels 1/2/4/8/16; 1/2/4 render exactly as
before (the module's shared budget: 64 / polyphony - 4 modes per modal voice, 2 x 4 / polyphony
strings per sympathetic voice; ctest `modal_res_capacity` compares capacity 4 and 16). 8 and 16
voices budget per voice: `voice_modes` modes per modal voice (8..60, default 24; a new param in
these builds only, LV2 port `voice_modes`), 2 strings per sympathetic voice with the 4-voice
chords, one string or FM voice each. Every voice is a part (`num_parts` up to 16;
`AMYX_DSP_MAX_PARTS` is now 16, the board hosts 8). mem: ~1.0 MiB (was 352 KiB) at capacity 16.
Host cost per 32-frame block (Threadripper 3960X, one core, serial): modal 1 voice 4.2 us, 4
voices 4.5 us, 8 voices (24 modes) 13 us, 16 voices 26 us (voice_modes 8/16/32/60: 12/19/32/55
us); string 16 voices 13 us, FM 16 us. A Pi 5 core is roughly 2.5x slower: 16 modal voices about
65 us = ~10 % of a block, less with the split over cores.

**modal_res 1.3.1:** in note_mode poly the global pitch bend (plain MIDI, the MPE master
channel) moves every sounding voice, smoothed per chunk like the per-note expression; 1.2/1.3.0
latched it into the voice being strummed (the older voices kept the bend of their strike).
Mono note_mode is unchanged.

**modal_res 1.3 (API v9 per-note expression, MPE).** Notes carry ids; each voice keeps its note's
expression, smoothed per 16-frame chunk (~2 ms) in its own part (split == serial, bit-exact;
`amyx-mpe-test` also runs the parts on two threads, for TSan):
- TUNING: semitones added to the voice's note (a glide; a new note starts at its own value)
- PRESSURE: sustain, damping 0.85 x pressure of the way toward 0.995
- BRIGHTNESS (0.5 neutral): brightness +-0.45, position +-0.075
- release velocity above 0.5 shortens the decay (damping x 1 - 0.6 x (v - 0.5) x 2); 0.5 (none)
  changes nothing
- VOLUME: the voice's gain; strike velocity: the internal exciter (note_mode poly, as before)
- PAN, VIBRATO, EXPRESSION: ignored
Neutral expression renders exactly as 1.2.1. note_mode poly now steals predictably: a voice
whose note was released (the oldest release first), else the oldest held one (1.2: round robin).
Tests: `amyx-mpe-test` (ctest `dsp_mpe`: the translator's zones, master/member, RPN 6/RPN 0, and
modal_res's expression, stealing, split == serial), `lv2_bitexact` (MPE input, LV2 vs offline).

**modal_res 1.2.1** (fixes found by MicroDexed-touch, which vendors modal_res): `stereo` = mono
no longer cancels String+Reverb (model 5) -- its aux is inverted after the reverb (the module's
EVEN output), so the mono sum there is `out - aux`; at position 0.5 `out + aux` left only the
reverb's L/R difference. With `AMYX_MODAL_RES_NO_REVERB`, model 5 is mapped to String before the
compare with the last request, so re-writing model/polyphony while 5 is selected no longer
requests a new configuration (with `AMYX_MODAL_RES_SINGLE_PART`: a fade-out each time). The
small-host builds are tested as such: `modal_res_variant_{default,no_reverb,single_part,both}`
(ctest; tests/modal_res_variants.cpp, unprefixed as a small host compiles it).

**modal_res 1.2.**
- **Chunk-rate constants:** the note filter and the string LFOs run at the 16-frame chunk rate
  (`AMYX_RINGS_CHUNK` in amyx-mi's `rings/dsp/part.cc`). The module derives them from its 24-frame calls, so
  in 1.1 they ran 1.5x fast. This changes the sympathetic-string models audibly, slightly.
- **The host's sample rate:** Rings' `kSampleRate` is a runtime value set at init. 44.1 kHz runs
  with the module's own tuning and time constants instead of a retune; only the reverb's delays
  stay in samples, so the room is 8.8 % smaller at 44.1 kHz.
- **Swaps by frames (API v7 `swap_frames` 3072):** the same swap frame at any host block size.
  n = 32 is unchanged.
- **`note_mode` (appended; LV2 index 29, after the old ports):** in poly mode, every note-on
  strums a voice of its own (one per chunk, past the strummer's inhibit). The velocity scales the
  internal exciter.
- **Quiescence (API v7 `is_silent`):** after 64 chunks below -100 dBFS with zero input and nothing
  pending, process() freezes. Frozen blocks render nothing, so a host may skip them exactly
  (`amyx-dsp-test` checks skip == process at n = 32/128).
- **State in mem:** voice 0's RNG stream and `model_gains_` const; the only writable global left
  is the process-wide `rings::kSampleRate`.
- **Build options** for small hosts: `AMYX_MODAL_RES_SINGLE_PART` (one Part, reconfigured in
  place while silent) and `AMYX_MODAL_RES_NO_REVERB` (String+Reverb plays as String). mem at
  44.1 kHz / max_block 128: default 352 KiB, no reverb 224 KiB, single Part 179 KiB, both
  115 KiB.

**modal_res 1.1 (API v6 parts).** Each voice is a part (polyphony 1/2/4); `rings::Part::Process`
is split into planning, per-voice renders and the mix. The voice renders are copied verbatim
from `part.cc`, with the shared buffers moved per call; amyx-mi (the eurorack fork) makes `Part`'s members
public.

The global `stmlib::Random`, which the plucker and the strings' dispersion use, is replaced by
per-voice streams; voice 0 keeps the global one. As a result:
- polyphony 1, and Modal and FM Voice at any polyphony, render bit-exactly as in 1.0;
- the string models at polyphony 2/4 with the internal exciter or dispersion get a different
  noise realization (the same character);
- after a swap into String or String+Reverb, the background's configure chunk no longer draws
  from voice 0's stream. That draw was a data race between threads in 1.0.


`dsp/mi/` builds two native plugins on Emilie Gillet's MIT eurorack code:
`macro_osc` (24 synthesis models) and `modal_res` (6 resonator models, polyphony 1/2/4). The
sources are fetched by `mi/fetch.sh` at pinned commits into `mi/src/` (gitignored), and
`mi/NOTICE` has the license. `mi/mi.cmake` (`amyx_mi_build()`) compiles them into the host's
static registry, ON automatically once fetched, and into the firmware the same way. It uses the
logue pipeline: each instance is its own symbol-prefixed copy, so stmlib's globals are per
instance, with a boot-state snapshot restored at every init. The const tables
(`resources.cc`, stmlib `units.cc`) are compiled once. `mi/mi.list` sets the instance count;
plugin names are `<name>_<k>`.

- **macro_osc:**
  - Params, in display order: model, harmonics, timbre, morph | coarse, decay, lpg_color,
    level | fm_amount, timbre_mod, morph_mod | env_mode (ping, gate, drone), cv1_dest/cv2_dest
    (timbre, morph, FM, harmonics, level), route (main/aux → DAC L/R, main → DAC, or USB IN
    1/2).
  - Events: notes give V/oct (last-note priority) and the trigger; velocity sets the level.
  - CV: 5 V = full scale, and FM is 1 V/oct. MIDI CCs reach any param through host maps.
- **modal_res:**
  - Params, in display order: structure, brightness, damping, position | model, polyphony,
    chord, coarse | exciter (ADC L, USB OUT 3+4, internal), strum (notes, input onsets),
    input_gain, level | route (add to DAC, insert, USB IN).
  - Odd/even outputs go to L/R.
  - The exciter input is clipped to ±1 like the module's codec; beyond full scale the FM voice
    can go non-finite. A ±1e-20 anti-denormal offset replaces the Cortex-M flush-to-zero.
  - Category modfx: resonating an input is its defining use.
- **Chunking:** both render fixed 16-frame chunks through a FIFO. That adds 16 frames
  (0.33 ms) of latency, and the output does not depend on the host block size. 16 means exactly
  2 chunks per 32-frame block, so the cost per block is constant. The modules' own sizes (12 and
  24) would alternate the number of chunks per block (worst block 1.12× and 1.5× the mean).
- **Sample rate:** 48 kHz is native. `plaits/dsp/dsp.h` `kCorrectedSampleRate` (47872.34, the
  module's STM32 clock error) is patched to 48000. At 44.1 kHz the note is retuned (+1.468
  semitones) and time constants run 8.8 % slow (forced_48k in the description).
- **Tests** (`amyx-dsp-test`, at 44.1k and 48k):
  - pitch for the plain-fundamental models: note 57 = 220 Hz within 0.3 cents (all 24 models
    are reported);
  - Rings modal resonance: exact at 48 kHz;
  - polyphony 4 vs 1;
  - re-init reproducibility;
  - instance independence, with ×2 lists via `-DAMYX_DSP_MI_LIST=`.

## Hosting Korg logue SDK v2 units

NTS-1 mkII units (osc, modfx, delfx, revfx; logue SDK v2) run as amyx_dsp plugins through one
portable adapter, `dsp/logue/logue_adapter.c`. It is plain C99, without
allocation or I/O, and it is shared by every build:

- **compiled in** (the firmware and the host's static registry). The units in
  `dsp/logue/logue.list` are built from source through `logue/logue.cmake`.
  Each instance *k* becomes a normal plugin, `amyx_dsp_plugin_<unit>_<k>`.
- **loaded at run time** (host only, for prototyping a unit): `-p logue:PATH.so` loads a
  unit .so (`logue/logue_unit.cpp` dlopen()s a private copy and probes it).

The SDK and the units are **not** vendored. `dsp/logue/fetch.sh` fetches them
at pinned commits into `dsp/logue/src/` (gitignored). Licenses are in
`dsp/logue/NOTICE`: Korg BSD-3 for the SDK, websim, waves and pluck;
techno-cat MIT for the delfx/revfx templates.

### Adding a logue unit (both builds)

1. Make the sources available. Either add a `fetch` line with a pinned commit to `fetch.sh`,
   or (for a local test) put the unit dir under `logue/src/`. Run `fetch.sh`, and add the
   license to `NOTICE`.
2. Append a line to `dsp/logue/logue.list`:
   `<name> <unit dir relative to src/> <instances>`. For example
   `waves logue-sdk/platform/nts-1_mkii/waves 2` gives `waves_0` and `waves_1`. The unit dir
   is the one with `unit.cc` and `header.c`. All `*.c/*.cc/*.cpp` in it and in its `lib/` are
   compiled, except `wasm.cc`. Units whose `config.mk` lists sources elsewhere need a
   `lib/` layout, or an extension of `tools/logue_prepare.py`.
3. Host: re-run cmake. `AMYX_DSP_LOGUE_STATIC` is ON automatically when `src/` exists. The
   instances are then in the registry and in `amyx-dsp list`, and `amyx-dsp-test` runs the
   generic checks on them (third-party mode: block-size and subnormal findings warn). It also
   checks that `_0` and `_1` are independent and that every instance renders bit-identically
  after a re-init. `-DAMYX_DSP_LOGUE_LIST=<file>` points the host build at another list,
  e.g. to test N instances.
4. ESP: run `tools/esp_lint.sh --logue`. It cross-builds logue.list with the same
   `logue.cmake` and the firmware flags, then lints each instance (see below). The firmware
   picks the unit up from logue.list on its next build.
5. Run `amyx-dsp bench -p <name>_0 --calib calib/esp32s3_32x4.txt` for the ESP estimate. On
   the board, use `amyx-dsp compare -p <name>_0` (parity; strict FP is the default on both
   sides).

### How the build works (`logue/logue.cmake`, `amyx_logue_build()`)

```
include(<repo>/dsp/logue/logue.cmake)
amyx_logue_build(TARGET <lib> [IRAM] [EXTRA_FLAGS <target flags>]
                 OUT_DESCRIPTORS descs [OUT_OBJECTS objs] [LIST ...] [SRC ...])
# then add `extern const amyx_dsp_plugin_t <d>;` / `&<d>,` for each d in descs to the registry
```

- **configure:**
  - `tools/logue_prepare.py` stages patched copies of the runtime and the unit (see the
    shims below).
  - A **host probe** (`tools/logue_probe.c` plus the unit, built with the host gcc/g++,
    unprefixed) reports what the unit needs: header, module, the sample rate it accepts,
    the SDRAM need (it counts `sdram_alloc` during `unit_init()`) and the callbacks it
    defines.
  - `tools/logue_gen.py` writes one glue file per instance: `amyx_logue_unit_t`, the param
    table and the descriptor.
- **build (target toolchain):**
  - The unit sources are compiled together with websim's `osc_api.cpp`/`fx_api.cpp`, which
    hold the noise generator state, so that state is per instance too.
  - They are partially linked (`ld -r`) into one relocatable object.
  - `tools/logue_prefix.py` runs once per instance. It renames every symbol the object
    defines to `lgu_<name>_<k>_…` with `objcopy --redefine-syms`. That covers globals, C++
    statics, COMDAT inlines and vtables. It also renames the NTS-1 placement sections
    (`.unit_header`, `.api.*`) to `.rodata.*`. `IRAM` additionally renames `.text.*`/`.literal.*`
    to `.iram1.*` (esp-idf IRAM placement).
  - With `--ld`, the instance's whole mutable state (`.data`/`.bss` of the unit and its runtime
    copy) is gathered by `ld -r -T` into one section, `.data.lgu_state_<p>`, which has a
    same-sized snapshot twin, `.bss.lgu_snap_<p>` (`SNAP_PSRAM`: `.ext_ram.bss.*`). The adapter
    snapshots the state at the instance's first init, i.e. the state right after the boot-time
    static constructors, and restores it at every later init. A (re)loaded instance therefore
    starts exactly as after boot, whatever the unit's `unit_init()` forgets to reset (pluck's
    DC blocker and delay line, waves' filters). This also makes host/board parity independent
    of what the instance did before. `reset()` additionally reseeds the runtime noise
    generator. The cost is the state size twice in DRAM (pluck: 2 × 16.7 KB) and the state's
    initial image in flash. Static destructors are never registered (`atexit` and
    `__cxa_atexit` are redirected to no-ops), so constructors run once, at boot.
  - This is the static answer to logue's singleton globals. Each instance has its own
    `.bss`/`.data` and code. The const runtime tables (websim LUTs and wavetables, 69 KB
    rodata) and the adapter are compiled once.
- Unit flags are the logue SDK's own: `-fsingle-precision-constant` (without it, pluck's
  `2 * M_PI / x` is soft double on the ESP), `-fno-exceptions -fno-rtti -fno-use-cxa-atexit`,
  `-include stddef.h`. On top of those, `-ffp-contract=off` for parity.

### Mapping (adapter)

- `unit_runtime_desc_t`: 44100 Hz (48000 if the unit refuses; see below), `frames_per_buffer`
  = n, fx 2/2 channels and osc 2/1 (interleaved). `sdram_alloc` is a bump arena inside our
  `mem`, sized by the probe. `runtime_context` is an osc context (pitch, shape LFO).
- Busses: fx read USB 3/4 and add their output to the DAC. An osc reads the ADC, and its mono
  output × a gate envelope is added to DAC L/R (the NTS-1 applies its amp EG outside the unit).
  The extra last param `route` selects 1 = insert on the DAC bus or 2 = ADC in.
- Params: int16 `min/max/init` with `frac` (`frac_mode` decimal: /10^frac, fixed: /2^frac) map
  to floats, and `unit_get_param_str_value` backs `param_str`.
- Events: `unit_note_on/off`, `unit_gate_on/off` (if defined), `unit_all_note_off`,
  `unit_set_tempo` (UQ16.16). Pitch bend is baked into the osc context pitch.
- The adapter's only mutable global is the instance whose `unit_init()` is running
  (`sdram_alloc` has no context argument). It is set and cleared inside `init`, and
  esp-lint whitelists it. Probe mode (`calloc`) is host-only (`-DAMYX_LOGUE_PROBE`).

### Shims and patches (build-time copies; the fetched checkouts stay untouched)

1. The SDK's **websim** host implementations (`websim/dsp`: the `osc_api`/`fx_api` LUTs,
   wavetables and noise) replace the hardware runtime. `osc_api`/`fx_api` are linked before
   the unit, so their static objects are constructed first. The wavetables' `section(".oscapi.r0")`
   attributes are dropped: on the ESP they would be orphan writable sections, i.e. 48 KB of DRAM.
2. **CMSIS**: `dsp/logue/shim/arm_math.h` (MIT, written from the ARMv7E-M
   semantics) replaces CMSIS for `utils/cortexm.h`. It has portable C for the scalar and SIMD
   intrinsics (`__SSAT`, `__QADD16`, `__SMMUL`, `__SMLAD`, ...). Barriers are no-ops.
3. `-include stddef.h`: SDK `utils/buffer_ops.h` uses `size_t` without including it.
4. websim's `osc_white()` indexes its LUT out of range for r < 0.005: `(uint32_t)` of a
   negative float saturates on ARM but not on x86/Xtensa. The patch clamps the argument and
   reseeds a zero noise state (static-init order). Don't call websim's `osc_api_init()`: it
   zeroes the seed.
5. SDK samples `waves` and `pluck` (at e78b16c) never call `Processor::init()` from
   `unit_init()`, so they render silence (only `wasm.cc` calls it). The call is injected.
6. **48 kHz:** the NTS-1 mkII runs at 48 kHz, and all five proof units check
   `samplerate == 48000`. The probe falls back to 48000 and the unit is marked `forced_48k`
   (in its description):
   - an osc is retuned through the context pitch (+1.468 semitones; measured 440.08 Hz for
     note 69);
   - fx run 8.8 % slow (delay times, LFO rates, cutoffs).
7. logue units have no denormal protection (the Cortex-M FPU is run with flush-to-zero). On the
   ESP, which has no FTZ, check the silence tail (`check` warns).

### esp-lint for logue units (`tools/esp_lint.sh --logue`)

For each instance, the lint reads the prefixed unit object, its glue and the adapter. The
process() roots are `amyx_logue_process` and the instance's `unit_render`, which is called
through a pointer. Mutable globals in the instance object are the unit's singleton state,
private by construction, so they are listed as `inst-state` (DRAM per instance), not FAIL.
The shared runtime must have none. FAIL/WARN rules are as for native plugins.

Proof units, built and checked (logue.list; host bench at n=32 on this dev host; the ESP
estimate is from calib/esp32s3_32x4.txt, which put am_reverb within +9 % of the board):

| plugin | source, license | type | ESP code / instance state | host mean | ESP est. | esp-lint | notes |
|---|---|---|---|---|---|---|---|
| `waves_0`, `waves_1` | logue-sdk nts-1_mkii (Korg), BSD-3 | osc | 6.8 KB / 280 B | 1.20 µs | 10 % (4–32) | WARN: `__divsf3` in process | 48 kHz (retuned); instances independent; board parity 0 LSB, also both at once |
| `pluck_0` | logue-sdk nts-1_mkii (Korg), BSD-3 | osc | 6.8 KB / 16.3 KB (delay line in `.bss`) | 1.17 µs | 10 % (4–31) | WARN: powf/expf/cosf, `__divsf3` per block | 48 kHz; worst block ~63 µs on a note burst; draws noise every sample (needs the state restore and reseed for parity) |
| `delfx_simple_0` | techno-cat/nts-1_mkii-my-templates, MIT | delfx | 4.6 KB / 148 B + 2 MB SDRAM (mem) | 0.28 µs | 3 % (1–7) | WARN: `__divsf3` in render | 48 kHz; subnormal tail; 2 MB PSRAM (estimate ignores PSRAM latency) |
| `delfx_filter_0` | techno-cat/nts-1_mkii-my-templates, MIT | delfx | 4.8 KB / 204 B + 514 KiB SDRAM | 0.75 µs | 6 % (3–20) | WARN (control path only) | 48 kHz; subnormal tail |
| `revfx_tmpl_0` | techno-cat/nts-1_mkii-my-templates, MIT | revfx | 4.0 KB / 112 B | 0.13 µs | 1 % (0–3) | WARN (control path only) | 48 kHz; template (pass-through) |
