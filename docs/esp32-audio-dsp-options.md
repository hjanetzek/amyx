# What could run in the native AMYboard firmware's DSP hook (besides AMY)

Research notes, 2026-11-29. Context: `tulip/amyboard-native/` (Phase 4b part 1) runs
TinyUSB UAC2 (4 OUT / 2 IN, S16), the stereo PCM9211 ADC and the PCM5101A DAC, 3 USB-MIDI
cables, 2 CV in and 2 CV out, with **no MicroPython and no AMY**. The audio loop is in
`main/audio_io.c`: `i2s_channel_read()` → `usb_audio_block_in()` → `usb_audio_block_out(NULL)`
→ `i2s_channel_write()`, at **44.1 kHz in 32-frame blocks (0.726 ms)** with 4 DMA blocks.
The question is what besides AMY (part 2) could be plugged in between.

Measured or confirmed facts are marked **[measured: who]** or **[source]**. My own estimates are
marked **[est.]**. No hardware was touched for these notes.

## 0. Ground truth from our firmware that constrains everything

- **Budget per block.** 32 / 44100 s × 240 MHz = **174 150 cycles per core per block**, about
  **5 440 cycles per sample per core**. This is exactly the constant CTAG TBD uses
  (`CPU_MAX_ALLOWED_CYCLES 174150 // is 32/44100kHz * 240MHz`, `main/SPManager.cpp`).
- **Task placement today** (`grep xTaskCreatePinnedToCore`):
  - Core 1: `audio` (prio MAX−1) and `usb` (MAX−6). The USB ISR is in IRAM (`main/linker.lf`).
  - Core 0: `din_rx` (MAX−3), `cv_read` (MIN+2) and `console` (MIN+3).
  - So **core 0 is almost idle**, and it is the natural place for a heavy DSP worker.
- **Hook data formats.**
  - `usb_audio_block_in()` gets the ADC as 32-bit MSB-aligned stereo slots.
  - It splits USB OUT into `dry_buf` (1/2) and `ch34_buf` (3/4), packed S16 stereo.
  - `usb_audio_block_out(synth)` mixes a 32-bit-slot synth block (`int16 << 16` convention)
    with OUT 1/2 (and 3/4 when `ch34=dry`) and saturates.
  - The DSP slot fits as the `synth` argument, plus a tap on `ch34_buf` and the ADC.
  - It never sends exact zero (PCM510x auto-mute).
- **PSRAM is off in the native build** (`sdkconfig.defaults`: `CONFIG_SPIRAM=n`). Anything that
  needs long delays, reverbs or samples needs the octal PSRAM enabled
  (`CONFIG_SPIRAM_MODE_OCT=y`, as CTAG's ESP32-S3 config does).
- **Flash erases stall audio**, because the cache is off (Phase 4b note). Any flash-resident or
  PSRAM-resident DSP stalls too, so preset saving must stay "not while streaming".
- **AMY's own data point** (§3.2a, measured by us in the dev build, 8 Juno voices + FX):
  - load 0.44 at 256-frame blocks, 0.67 at 64×4;
  - 0.92 with 76 late blocks at 32×4, which is **not viable**.
  - AMY's per-block overhead grows sharply at small blocks, so part 2 probably runs at 64×3
    or 64×4, as the plan already says. The CTAG-style engines below were written for 32-frame
    blocks.

## 1. DSP libraries and frameworks

### 1.1 Espressif esp-dsp: the building-block layer (Apache-2.0)

- <https://github.com/espressif/esp-dsp>, IDF component `espressif/esp-dsp`, actively maintained.
  It has hand-written Xtensa/PIE ("aes3") kernels for the S3.
- Benchmarks are on
  <https://docs.espressif.com/projects/esp-dsp/en/latest/esp-dsp-benchmarks.html>.
  The figures below are **[measured: Espressif]** on the S3, -O2.

| Kernel | S3 cycles | Per sample | Our block (32 fr) |
|---|---|---|---|
| `dsps_biquad_f32`, 1024 samples | 17 552 | ~17 | 1 biquad × 2 ch ≈ 1 100 cyc (0.6 % core) |
| `dsps_fir_f32`, 1024 × 256 taps | 443 671 | ~433 | 256-tap stereo ≈ 27 700 cyc (**16 %**) |
| `dsps_fird_f32`, 1024 × 256, decim 4 | 115 499 | ~113 | for resampling/oversampling |
| `dsps_dotprod_f32` N=256 / `_s16` N=256 | 432 / 307 | 1.7 / 1.2 per MAC | the core of FIR/conv/NN layers |
| `dsps_fft4r_fc32` 256 / 1024 points | 13 213 / 64 482 | | basis for partitioned convolution, vocoder, spectral FX |
| `dsps_fft2r_sc16` 256 / 1024 points (fixed) | 3 412 / 15 623 | | 4× cheaper than float FFT |
| `dspm_mult_f32` 16×16 | 6 280 | | small dense NN layers |

- What it is: kernels only, float32 plus some s16 variants. There are no effects and no
  parameter smoothing.
- Use it inside other code: EQ, crossovers, cabinet IRs, FFT-based vocoder and pitch tools.
- **[est.]** A 2 048-tap cabinet IR by uniform-partitioned FFT convolution (block 32 → 64-point
  FFTs, 64 partitions) is about 64 complex MACs per bin per block plus 1 FFT/IFFT pair. That
  is roughly 20–30 % of a core per channel, versus about 120 % direct-form.

### 1.2 Espressif esp_audio_effects (ESP-ADF/GMF), avoid for licensing

- <https://docs.espressif.com/projects/esp-adf/en/latest/basic-components/effects/esp-audio-effects.html>,
  component `espressif/esp_audio_effects` (v1.4.x).
- Modules: ALC, EQ, DRC, multi-band compressor, "Sonic" (tempo/pitch), howling suppression,
  mixer, fade, and since v1.4 also **reverb (Freeverb-based) and delay**.
- It handles S16/S24/S32, interleaved or not.
- Espressif claims **most modules are below 1 % CPU on the S3 at 240 MHz, and the MBC is
  below 5 %** **[measured: Espressif, conditions not stated]**.
- **The libraries are binary-only.** The registry lists the license as "Custom". The sibling
  components use the *Espressif Modified MIT* license: Espressif products only, with
  restrictions on redistribution
  (<https://components.espressif.com/components/espressif/esp_audio_codec/versions/2.6.1/license>).
- That is legally usable on our ESP32-S3, but it is **not source** and **incompatible with a
  GPL firmware**. It is also voice/consumer-grade (speaker EQ, AGC), not musical.
- Good for "a loudness limiter on the DAC out". Not a creative engine.

### 1.3 DaisySP (Electrosmith): MIT core, very easy port

- <https://github.com/electro-smith/DaisySP>, MIT, maintained (CI, about 590 commits).
- Plain C++ float, no ARM/CMSIS dependency in the core, per-sample `Process()` calls.
- Contents:
  - oscillators, BL waveforms, ADSR, SVF/ladder filters;
  - drums (analog/synth BD/SD, hi-hat), Karplus-Strong, modal/resonator, granular player,
    looper;
  - effects: phaser, wavefolder, decimator, overdrive, limiter.
- Some modules (e.g. ReverbSc, MoogLadder, some filters) live in the **DaisySP-LGPL** submodule.
  LGPL statically linked into a firmware means offering relinkable objects; avoid it or treat
  it as GPL-ish.
- No known ESP32 port, and none is needed: it compiles anywhere. The search found only
  ESP32-controls-Daisy projects.
- **[est.]** CPU per module is small. A Karplus voice is about 50–100 cyc/sample; an SVF is
  about 30.
- PSRAM is needed only for loopers and granular buffers. Block size doesn't matter (per-sample
  API).

### 1.4 Faust (GRAME): a compiler; output license is yours

- Tutorial: <https://faustdoc.grame.fr/tutorials/esp32/>.
- Paper: Michon et al., *A Faust architecture for the ESP32 microcontroller*, SMC 2020
  (<https://zenodo.org/record/3898692>).
- What `faust2esp32 -lib` generates:
  - a C++ DSP class (`compute(count, inputs, outputs)` over float buffers, `setParamValue()`);
  - optionally `-midi -nvoices N` polyphony with a jdksmidi parser;
  - codec drivers for WM8978/AC101 only.
  - You'd use just the DSP class (`faust -lang c` or `-lang cpp`) and drive it from our hook,
    ignoring their I2S task.
- **Performance [measured: Michon et al., original ESP32 WROVER-B, 48 kHz]:**
  - 143–145 table-lookup sine oscillators in parallel, independent of block size (8/128/256);
  - Teensy 3.6: about 74; Teensy 4.0: about 620.
  - The S3 at the same clock should be similar or slightly better for scalar float code
    **[est.]**. Faust doesn't use PIE.
- Large tables can be moved to PSRAM with `EXT_RAM_ATTR` (manual).
- License: code generated by Faust belongs to you. The Faust libraries are mostly MIT/STK-style,
  with some LGPL/GPL functions, so check the ones you import.
- **The biggest win:** a huge corpus (`stdfaust.lib`: zita-rev1, JPverb/greyhole, dattorro,
  phaser, flanger, vocoder, physical models from `pm.lib`, virtual analog `ve.lib`). Write
  effects in a DSL and get portable C.
- Per-block control is sampled once per `compute()`, which suits our MIDI/CV path.

### 1.5 Pure Data via hvcc/Heavy: works, a niche

- <https://github.com/Wasted-Audio/hvcc> (maintained fork; compiler GPL-3.0). The generated
  code plus Heavy runtime are ISC/permissive
  (<https://wasted-audio.github.io/hvcc/docs/01.introduction.html>).
- ESP32 precedent: <https://github.com/sinneb/esp32-hvcc>, a Eurorack module (2020, inactive).
  A large patch ("Fascination IV") used **about 60 % of an ESP32** **[measured: author]**.
- Float, block-based `hv_processInline()`, any block size that's a multiple of 4 (SIMD paths
  for SSE/NEON only).
- Fine for "patch in Pd, flash". Less efficient and less rich than Faust or hand-written C++.

### 1.6 Teensy Audio Library: poor fit

- <https://github.com/PaulStoffregen/Audio> is int16 fixed-point, 128-sample blocks, with heavy
  use of Cortex-M4/M7 DSP intrinsics (`__SMLAD`, etc.) and Teensy-specific update scheduling.
- The ESP32 port <https://github.com/macaba/ESP32Audio> was **archived in July 2024**.
- Individual algorithms (its freeverb, granular and so on) can be borrowed, but the
  framework assumes 128-sample blocks.

### 1.7 Mozzi: not suitable

- <https://github.com/sensorium/Mozzi>, LGPL-2.1+, Mozzi 2 supports ESP32 via the **legacy**
  I2S driver
  (<https://sensorium.github.io/Mozzi/doc/html/hardware_esp32.html>).
- Its sample-at-a-time 8/16-bit fixed-point design is aimed at AVR-class MCUs. It owns the
  audio output and has no block or input-processing model.
- Nothing it does is missing from AMY or DaisySP.

### 1.8 Mutable Instruments (pichenettes/eurorack, stmlib): high value, MIT

- <https://github.com/pichenettes/eurorack>. The STM32 projects (Plaits, Rings, Clouds,
  Elements, Warps, Beads, Marbles, Tides, stmlib) are **MIT**; the AVR projects are GPL-3.
  "Mutable Instruments" is a trademark, so don't use the name for derivatives.
- Mostly float DSP. Clouds mixes in fixed-point buffers. Native rates and blocks (from the
  upstream sources, **verify when porting**):
  - Plaits: 48 kHz, block 12.
  - Rings: 48 kHz, block 24.
  - Clouds: 32 kHz, block 32, about 118 KB buffer.
  - Elements: 32 kHz, block 16.
  - Warps: 96 kHz.
- Running them at 44.1 kHz is a compile-time constant plus retuning. CTAG does this already.
- **ESP32 evidence:**
  - **CTAG TBD** ships ESP32/S3 ports: `TBDaits` = Plaits, `TBDings` = Rings, and the
    `MIVerb`, `MIVerb2`, `MIChorus`, `MIEnsemble`, `MIPShft` (pitch shifter) and `MIDifu`
    (diffuser) Clouds/Rings FX, all at **44.1 kHz in 32-frame blocks** (see §2).
  - **Tresse** (Våld Labs, 2026): an ESP32-S3 desktop synth, **3-voice polyphonic Plaits**
    (24 Plaits engines incl. Rings modes) on both cores **[claimed: author]**. Closed, no code.
    <https://www.elektronauts.com/t/tresse-by-vald-labs-polyphonic-desktop-synth-with-39-engines/246506>
  - **arduinoMI** (<https://github.com/poetaster/arduinoMI>, MIT): Braids/Tides/Rings on
    RP2040/RP2350, Plaits/Elements on RP2350, Rings 4-voice on RP2350, Clouds "pushing it at
    48 kHz". It also has a `PlaitsEngines1.2-ESP32-S3` folder (status undocumented).
- **[est.]**
  - Plaits: one voice is about 15–35 % of one S3 core, depending on the engine (the
    six-op/chord/speech engines are heaviest).
  - Rings: one voice is about 25–40 %.
  - The Clouds reverb/diffuser alone is about 5–10 %.

### 1.9 Airwindows: MIT, but double-precision. Port carefully

- <https://github.com/airwindows/airwindows>, MIT, about 400 plugins (read-only repo).
- Each plugin's `processReplacing()` is plain C++ but runs in **double** with `fpd` dither. The
  S3 FPU is single precision only, so double is soft-float and 10–50× slower.
- **CTAG TBD** has float conversions of several: `CStrip`, `CStripM` (channel strips),
  `EChorus`, `EveryTrim`, `TDelay`
  (`components/ctagSoundProcessor/airwindows/`). They show that a mechanical
  `double`→`float` port works.
- Expert Sleepers did a hardware port, but for disting NT (Cortex-M7, double-precision FPU), so
  it doesn't carry over.
- Musically: console/tape/saturation/character ("Console", "ToTape", "Density", "Galactic"
  reverb). These are things AMY doesn't have.

### 1.10 Reverbs (Freeverb / plate / FDN)

- **Freeverb** (Jezar, public domain): 8 combs + 4 allpasses per channel.
  - Memory: about 25 k samples (float ≈ 100 KB stereo; int16 ≈ 50 KB, fits internal SRAM).
  - **[est.]** About 150–250 cyc/sample stereo in SRAM, i.e. 3–5 % of a core.
  - Versions: CTAG `freeverb`/`freeverb3`; esp_audio_effects reverb; AMY's reverb is also
    Freeverb-derived.
- **Dattorro plate / Clouds reverb (MIVerb)**: cheap (about 5 % **[est.]**), dense and lush.
  The Clouds/Rings `FxEngine` uses 16-bit delay memory, which is ideal for SRAM.
- **FDN / zita-rev1 / JPverb / Greyhole** (Faust `re.lib`): about 10–25 % **[est.]**. Delays of
  about 100–300 KB want PSRAM.
- **GVerb** (CTAG `gverb`, from LADSPA, GPL) and Tesselode (CTAG `tesselode`).

### 1.11 CMSIS-DSP equivalents

- CMSIS-DSP itself compiles portably (Apache-2.0, has non-Neon C fallbacks), but its generic C
  path is not faster than esp-dsp.
- On the S3, **esp-dsp plus esp-nn** (<https://github.com/espressif/esp-nn>, Apache-2.0: int8/int16
  conv, FC and activations with PIE) cover the same ground.

## 2. Concrete ESP32 audio projects

| Project | What | Status | CPU / voices (who measured) | Number format |
|---|---|---|---|---|
| **CTAG TBD** <https://github.com/ctag-fh-kiel/ctag-tbd> | Eurorack module, more than 50 "sound processors" (Plaits, Rings, Clouds FX, Freeverb, GVerb, talkbox vocoder, drum rack, rompler, Karplus, Moog filter, delays, Airwindows strips, Vult filters, polypad, WT osc, ...). Has a VCV port (`tbd4vcv`) and a simulator | Active (pushed 2026-09; IDF 5.5; branches `p4_main`, `patch/migration_idf6`). **ESP32-S3 + octal PSRAM build `sdkconfig.defaults.bba`** | Designed for **44.1 kHz / 32-frame blocks / 240 MHz**, with a CPU guard of 174 150 cycles (orange LED on overrun). Per-plugin load not published | float (`ProcessData{float *buf; float *cv; uint8_t *trig}`) |
| **CoyoPedal** <https://github.com/dashersw/coyopedal> | Full **NAM A2** (23-layer WaveNet, 8 channels) amp sim on the S3, plus gate/comp/chorus/drive, a 1 024-tap cab IR, delay and spring reverb | Active 2026 | **91 % / 94 % of both cores** at 48 kHz / 64-frame blocks on a headless S3 devkit [measured: author] | block floating point, hand-written Xtensa kernels, model in PSRAM |
| NAM on ESP32-S31 (Espressif community) <https://esp32-s31.espressif.com/en/community/66> | integer-only NAM A2 Full, 48 kHz mono, 32-sample blocks | 2026 | on the newer **S31**, not the S3 | int |
| **AcidBox** <https://github.com/copych/AcidBox> | 2× TB-303 (Open303) + TR-808-style drums + FX chain (reverb, delay, compressor), headless MIDI. S3 branch uses OPI PSRAM and USB | Maintained; fork AcidBoxMynah (2026) | Runs everything on an ESP32/S3 at 44.1 kHz [author]. Needs at least 4 MB PSRAM; drum samples in LittleFS | float |
| copych **ESP32_S3_Sampler** <https://github.com/copych/ESP32_S3_Sampler> | SD-streaming multisample sampler + reverb | Active | **about 17 stereo voices on the S3** (FX thru), 25 on the P4 [author] | 16-bit |
| copych **esp32-s3_fm_drum_synth**, **esp32_open303** | FM drums, Open303 | MIT | – | float |
| **ML_SynthTools** (marcel-licence) <https://github.com/marcel-licence/ml_synth_basic_example> | polyphonic synths, organ, e-piano, sampler, reverb/delay | Active | – | **The core library is a precompiled binary**, so not usable in our build |
| **esp32-microdexed** <https://github.com/nyh-workshop/esp32-microdexed> | Dexed/msfa DX7 on the original ESP32 | Archived | **6–8 voices** before stutter [author/Zynthian forum] | msfa is int fixed-point |
| MicroDexed-touch <https://codeberg.org/positionhigh/MicroDexed-touch> | Teensy groovebox, has an `ESP32` dir | Active | – | GPL-3 (msfa Apache-2.0) |
| Hypersonic <https://github.com/adaand00/Hypersonic> | S3 guitar pedal: drive, filters, comp, rotary, wah, echo/reverb | WIP, 7 commits, MIT | – | – |
| portcard-esp <https://github.com/volodya7292/portcard-esp> | **S3 UAC2 multichannel in → convolution binaural → PCM5102** | small project | – | – |
| atomic14 esp32-usb-uac-experiments <https://github.com/atomic14/esp32-usb-uac-experiments> | S3 UAC2 mic | demo | – | – |
| WeebLabs DSPi <https://github.com/WeebLabs/DSPi> | 8-ch USB DSP sound card (EQ/crossover) | RP2040/2350, not ESP | (already in `usb-audio-prior-art.md`) | – |
| Ohmic PICO DSP / PÚCA DSP <https://www.crowdsupply.com/ohmic/puca-dsp> | ESP32 audio dev boards incl. Eurorack, Faust/Arduino | Shipped | – | – |

No vocoder or pitch shifter was found as a stand-alone ESP32 project. They come inside CTAG
(`Talkbox`, `MIPShft`, `Formantor`) and Espressif's "Sonic" (speech-grade).

**Granular and loopers:** CTAG `RecNPlay`, `DLoop` and `Retroactor`; DaisySP `GranularPlayer`
and `Looper`. Clouds-style granular needs about 118 KB+ buffers; PSRAM is fine for 1–10 s.

## 3. Fit for our firmware

The tulipcc repo `LICENSE` is **MIT** (Brian Whitman). Linking GPL-3 code (CTAG, Dexed, GVerb)
into the native firmware makes **that firmware binary GPL-3**. That's legal (MIT and ESP-IDF's
Apache-2.0 are GPL-3-compatible), but it obliges source distribution of the whole build. It
conflicts with Espressif binary-only blobs under the "Modified MIT" license (esp_audio_effects;
the Wi-Fi/BT libs aren't used in this firmware). Keep GPL engines as a **separately built
variant**, or reimplement from MIT sources (stmlib).

Budget: 100 % = one S3 core at 32-frame / 44.1 kHz = 174 k cycles per block.

| # | Candidate | License / firmware linkage | CPU on the S3 @ 44.1 k | Format, PSRAM | 32-frame OK? | Integration | Control | Adds over AMY |
|---|---|---|---|---|---|---|---|---|
| 1 | **esp-dsp kernels** (EQ, FIR cab IR, FFT) | Apache-2.0 ✔ | biquad about 0.6 %/ch; 256-tap FIR 8 %/ch [**measured: Espressif**, scaled] | f32 + s16; IR in SRAM | ✔ | Trivial (IDF component) | CC → coefficient recompute off the audio task | Proper parametric EQ, cab IRs, linear-phase crossovers, spectral analysis |
| 2 | **stmlib / Plaits** (macro-osc voice) | MIT ✔ (no MI trademark) | about 15–35 % per voice [est.]; Tresse: 3 voices on 2 cores [claimed] | float; about 20 KB, no PSRAM | ✔ (native block 12; CTAG runs it at 32) | Medium: 44.1 kHz retune, a voice allocator | Note/pitch-bend on a cable, CC = harmonics/timbre/morph, CV in = V/oct + FM | 16+ synthesis models (speech, modal, chords, string, particle) |
| 3 | **stmlib / Rings** (resonator; ADC/USB in as exciter) | MIT ✔ | about 25–40 % per voice [est.]; RP2350: 4-poly [measured: arduinoMI] | float, small | ✔ (CTAG) | Medium | CC = structure/brightness/damping, CV = V/oct, the trigger from a gate | Physical-model resonator that *processes our inputs* |
| 4 | **Clouds/Rings FxEngine** (MIVerb, diffuser, pitch shifter, ensemble, chorus) | MIT ✔ | about 3–10 % each [est.] | int16 delay RAM 16–64 KB SRAM | ✔ | Low (self-contained headers) | CC per param | Lush plate/"Clouds" reverb, shimmer pitch shift |
| 5 | **Faust-generated FX** (zita-rev1, JPverb, flanger, phaser, vocoder, `pm.lib` models) | output yours; check per-lib ✔ | ≈ 145 table-sines per ESP32 core [**measured: Michon 2020**]; reverbs 10–25 % [est.] | float; `EXT_RAM_ATTR` tables to PSRAM | ✔ (block-size neutral) | Low per effect once one wrapper exists; `faust -lang c` | Faust `[midi:ctrl N]` metadata maps CC automatically | An open-ended library and DSL; fast experimentation |
| 6 | **DaisySP** (MIT parts) | MIT ✔ (avoid the LGPL submodule) | small per module [est.] | float; PSRAM for looper/granular | ✔ (per-sample) | Low | CC/CV | Drums, Karplus/modal, granular, looper, folder |
| 7 | **CTAG TBD processors** (50+, incl. the MI and Airwindows ports) | **GPL-3** (variant firmware) | designed to fit **174 k cyc / 32 frames** [design constant]; per-plugin unpublished | float; S3 + OPI PSRAM build exists (ESP-IDF 5.5) | ✔ **identical** | Medium: lift `ctagSoundProcessor` + the JSON param model; drop Wi-Fi/Web UI | Its params already have CV/trig mapping; add CC | The largest ready-made, already-on-S3 effect and synth catalogue |
| 8 | **Airwindows** (selected, float-converted) | MIT ✔ | 1–10 % each after conversion to float [est.]; **double kills it** | float; small | ✔ | Low per plugin, but a manual double→float pass | CC | Console/tape/saturation "character" FX |
| 9 | **Freeverb / Dattorro plate** (own C) | PD / MIT ✔ | 3–5 % [est.] | int16 in SRAM or float in PSRAM | ✔ | Low | CC: size/damp/mix | A dedicated FX-send reverb on OUT 3/4 without AMY |
| 10 | **NAM / RTNeural** amp model | NAM: MIT; RTNeural: BSD-3 ✔; CoyoPedal: GPL-3 | Full A2: **91–94 % of both cores** [**measured: CoyoPedal**]; tiny LSTM-8 about 25–40 % of a core [est.] | float/block-fp, models in PSRAM | Coyo uses 64 | High | CC: gain/model select | Guitar amp sim. Leaves no room for USB/other work at full size |
| 11 | **Dexed / msfa FM** | msfa Apache-2.0 ✔; Dexed/MicroDexed GPL-3 | 6–8 voices on the original ESP32 [**measured: forum**]; S3 similar | int fixed; small | msfa N=64 internal | Medium (block 64 inside 32: buffer 2) | Note/CC/SysEx (DX7 SysEx voices!) | AMY already has DX7-style FM; low marginal value |
| 12 | **hvcc / Pure Data** | ISC runtime ✔ | Big patch about 60 % of an ESP32 [**measured: sinneb**] | float | ✔ (multiple of 4) | Low per patch | `r` receivers ↔ CC | Patch in Pd instead of C |
| 13 | **esp_audio_effects** (ALC/EQ/DRC/MBC/reverb/Sonic) | **binary-only, Espressif-only** ✗ GPL | below 1 %, MBC below 5 % [**claimed: Espressif**] | s16/24/32 | probably (frame-agnostic) | Low | CC | A master limiter/MBC for line out |
| 14 | **Sampler / drum ROMpler** (AcidBox, CTAG Rompler) | MIT (AcidBox) / GPL-3 | 17 stereo voices from SD [measured: copych]; from PSRAM: more [est.] | int16; **PSRAM/flash heavy** | ✔ | Medium; flash erase vs streaming conflict | Note-on; CC | Drum machine, 303 – AMY has PCM drums already |
| 15 | Mozzi / Teensy Audio | LGPL / MIT-ish | – | int8/16, 128-sample (Teensy) | ✗ (Teensy) | High | – | Nothing |

## 4. Recommendations

### Top candidates

1. **A "DSP slot" in plain C plus esp-dsp, first.** EQ, biquads and the FFT are free in license
   terms and nearly free in CPU. They validate the slot API, the CPU meter, coefficient handoff
   between cores and PSRAM, with no foreign framework.
2. **The MIT Mutable Instruments set via stmlib: the Clouds/Rings FxEngine (reverb, diffuser,
   pitch shifter, ensemble), Rings, and Plaits.** This is the best musical return per effort.
   It has proven ESP32 ports at our exact block size (CTAG TBD), the code is MIT, and it adds
   what AMY lacks:
   - a resonator that processes the ADC/USB-in (Rings);
   - a lush plate/shimmer FX send for OUT 3/4;
   - a Plaits voice on a MIDI cable with V/oct CV.
3. **Faust as the "effects factory".** One generic wrapper (`compute()` + params ↔ CC) gives
   zita-rev1, JPverb, flangers, phasers, vocoders and physical models as compiled C.
   - Its output license is clean, and its performance is measured on the ESP32.
   - It's the best route for "try 20 effects quickly". The VCV port and the Linux host can run
     the same `.dsp` for A/B testing.
4. **CTAG TBD as a mine, or a GPL variant firmware.** It is the closest existing project to
   ours: ESP32-S3, octal PSRAM, 44.1 kHz, 32 frames, a CPU guard, CV/trig parameter mapping,
   more than 50 processors, active in 2026.
   - Its `ctagSoundProcessor::Process(const ProcessData&)` is effectively the slot API we want.
   - Because it is GPL-3, either build an explicitly GPL "amyboard-native-tbd" variant, or take
     only the MIT-origin pieces (the MI and Airwindows parts) from upstream.
5. **Optional, a niche:** a small NAM/RTNeural LSTM amp model on core 0 for guitar via the
   ADC. Full NAM A2 is proven possible on the S3 (CoyoPedal) but eats both cores.

### Is AMY (part 2) still the best first choice?

- **Yes, as the default synth.** It is the project's own engine. It's already integrated in the
  dev build (`AUDIO_EXT0/1` for OUT 3/4, SysEx, the editor, patches, drums partition), and it
  gives polyphony (Juno/DX7/PCM) that none of the above match per CPU.
- **But it's not the best first *effects* engine at the native block size.** At 32×4 AMY with
  8 Juno voices + FX went to 0.92 load with late blocks; it needs 64-frame blocks, which gives
  up part of 4b's latency win (5.8 ms device playback).
- Suggested order:
  - (a) build the slot API with esp-dsp and one MI FxEngine reverb at 32 frames, so the
    expander gets "FX send on OUT 3/4" without AMY;
  - (b) host AMY as one slot type (a 64-frame render fed by two 32-frame hook calls, or a
    compile-time 64-frame build), as planned.
  - The slot API also makes AMY and the other engines coexist (AMY on cable 0, Rings on the
    ADC, etc.).

### Sketch: a pluggable DSP slot in `amyboard-native`

```c
// dsp_slot.h
typedef struct {
    const float *in[6];   // 0/1 ADC L/R, 2/3 USB OUT 1/2, 4/5 USB OUT 3/4 (float, ±1)
    float       *out[4];  // 0/1 to DAC (summed with dry per cfg.mix), 2/3 to USB IN 1/2 (optional)
    uint32_t     n;       // frames, == AMYX_BLOCK_FRAMES (32), never changes at runtime
    const float *cv_in;   // 2 values, volts, latest (≈500 Hz), from cv_in.c
    float       *cv_out;  // 2 values, volts, the slot may write; cv_midi's writer task sends them
} dsp_io_t;

typedef struct {
    const char *name;
    uint8_t nparams;
    const struct dsp_param { const char *id; float min, max, def; uint8_t curve; } *params;
    size_t   (*mem_size)(uint32_t sr);              // bytes from the PSRAM arena (delays, tables)
    int      (*init)(void *st, void *mem, uint32_t sr, uint32_t n);
    void     (*set_param)(void *st, uint8_t idx, float value);   // audio thread, between blocks
    void     (*note)(void *st, uint8_t ch, uint8_t note, uint8_t vel);  // optional (synth slots)
    void     (*process)(void *st, dsp_io_t *io);    // IRAM_ATTR recommended, no alloc/locks
} dsp_slot_vt_t;
```

- **Host loop.** Insert it between `usb_audio_block_in()` and `usb_audio_block_out()`:
  - convert to float once;
  - drain an SPSC parameter queue (MIDI/CV → `set_param` with a one-pole smoother inside the
    slot);
  - call up to N slots in series or parallel (FX send on 3/4 + insert on ADC);
  - convert back to the `int16<<16` slots, never exact zero;
  - pass the result as the `synth` argument.
- **Second core.** Core 0 is nearly idle. A heavy slot runs on a core-0 worker:
  - the audio task posts block k and takes the result of block k−1 (+0.73 ms latency);
  - or both cores split the work in the same block (CTAG/Tresse/CoyoPedal do this) with a
    task-notify barrier;
  - a missed deadline outputs dry plus a counter.
- **Parameter mapping.**
  - A table `{source: cc|nrpn|cv_in|pitchbend|note, cable, ch, num} → {slot, param, lo, hi,
    curve}`, configured through a new SysEx command (e.g. `D S <text>` in the existing `zX`
    text style, alongside `C S`).
  - Defaults: cable 1 = FX CCs (CC 12–31 per slot), cable 2 stays CV.
  - CV in can be mapped to any param (`src=cv_in0`), sampled per block.
- **CPU budget and monitoring.**
  - Measure `esp_cpu_get_cycle_count()` around each `process()`; keep a per-slot max and a mean
    (EMA), next to the existing `i2s_period_max` / `i2s_late` / `audio_io_loop_max_us()`.
  - Report them in `S` (`dsp=<slot>:<mean%>/<max%>`).
  - Admission control: each slot declares a worst-case estimate. `init` refuses if the sum is
    over 70 % of 174 k cycles on core 1, or 85 % on the core-0 worker.
  - At runtime, bypass a slot (with a crossfade) after M consecutive overruns.
- **Memory.**
  - A bump allocator over one PSRAM arena (e.g. 4–6 MB, `heap_caps_malloc(MALLOC_CAP_SPIRAM)`
    at boot), reset when the slot config changes (never during `process`).
  - A small internal-SRAM arena (e.g. 64–96 KB `MALLOC_CAP_INTERNAL|MALLOC_CAP_8BIT`) for hot
    state, short delays and coefficient tables. Slots ask `mem_size` with a "fast" vs "bulk"
    hint.

### Pitfalls

- **Denormals.**
  - The Xtensa LX7 single-precision FPU has no documented flush-to-zero control (I found no
    Espressif statement either way). Whether subnormals cost extra cycles on the S3 is
    **unverified**, so measure: a feedback reverb decaying to silence should show no
    cycle-count increase.
  - Defensive practice regardless: add a tiny DC/noise offset (±1e-20) in feedback paths, or
    flush state below 1e-15. stmlib/CTAG code does similar.
- **double precision is soft-float on the S3.**
  - Grep ported code for `double`, `sin()` vs `sinf()`, `1.0` literals.
  - Build with `-fsingle-precision-constant` (with care), or `-Wdouble-promotion` to find them.
  - Airwindows and some Faust libs need this.
- **PSRAM bandwidth and latency.**
  - Octal PSRAM (80 MHz DDR, 16-bit ⇒ ≤ 160 MB/s nominal, much less effective) sits behind
    the shared 32–64 KB data cache.
  - Many-tap delays with scattered reads (FDN, granular, chorus with long modulated taps) miss
    the cache every sample. Budget about 100+ cycles per miss **[est.]**.
  - Keep reverb tanks int16 in internal SRAM where possible (MI FxEngine style), use PSRAM for
    long linear buffers (loopers, granular, samples), and read sequentially in block-sized
    chunks.
  - PSRAM shares the cache with flash, so **flash erases/writes stall both**: no NVS/littlefs
    writes while streaming (already our rule).
- **Instruction cache misses at 0.73 ms blocks.**
  - Code in flash (XIP) runs from a 16/32 KB I-cache. A 50 KB engine plus TinyUSB thrashes it,
    and a cold block can cost tens of µs.
  - Put `process()` and its hot callees in IRAM (`IRAM_ATTR`, or a `linker.lf` `(noflash)`
    mapping like `amyx_usb_iram`).
  - Measure IRAM headroom with `idf.py size-components`. The USB stack already takes a
    chunk; IRAM and DRAM share the 512 KB SRAM, so IRAM growth shrinks the internal heap.
  - Also look at `CONFIG_ESP32S3_INSTRUCTION_CACHE_32KB` and the 64 KB data cache.
- **Block size and rate assumptions.**
  - MI code is tuned for 32/48/96 kHz and blocks of 12–32. AMY wants ≥ 64. NAM ports use 64.
  - Engines with an internal block larger than 32 need a 2-block FIFO, which costs a block of
    latency, or a sub-blocking wrapper.
  - The rate is fixed at 44.1 kHz by the PCM9211 clock (no APLL), so engines need a runtime or
    compile-time sample rate.
- **Real-time hygiene in `process()`.** No `malloc`, `printf`/`ESP_LOG`, mutexes or I2C. CV out
  goes through the existing CV writer task (§3.4). Parameter changes go through a lock-free
  queue.
- **Two cores.** Core 1 also runs the `usb` task (MAX−6) and the IRAM USB ISR. A DSP slot on
  core 1 has to leave headroom for the ISR and iso re-arm, or `late=` and `missed=` counters
  will rise. Prefer core 0 for heavy slots.
- **Licensing.**
  - tulipcc is MIT. GPL-3 (CTAG TBD, Dexed/MicroDexed, GVerb, CoyoPedal, DaisySP-LGPL parts)
    turns the firmware binary into GPL-3; that's fine only as a deliberate, source-published
    variant.
  - Espressif "Modified MIT" binary libraries (esp_audio_effects) are not GPL-compatible and
    not source.
  - Mutable Instruments: MIT code, but no use of the trademark.
  - Faust: check the licenses of imported library functions.

## Sources

- esp-dsp: <https://github.com/espressif/esp-dsp>,
  <https://docs.espressif.com/projects/esp-dsp/en/latest/esp-dsp-benchmarks.html>
- esp_audio_effects: <https://docs.espressif.com/projects/esp-adf/en/latest/basic-components/effects/esp-audio-effects.html>,
  <https://components.espressif.com/components/espressif/esp_audio_effects>,
  <https://www.espressif.com/en/solutions/audio-solutions/esp-audio-effects>
- DaisySP: <https://github.com/electro-smith/DaisySP>
- Faust ESP32: <https://faustdoc.grame.fr/tutorials/esp32/>, <https://zenodo.org/record/3898692>,
  <https://ccrma.stanford.edu/~rmichon/faustMicro>
- hvcc: <https://github.com/Wasted-Audio/hvcc>, <https://github.com/sinneb/esp32-hvcc>
- Teensy Audio: <https://github.com/PaulStoffregen/Audio>, <https://github.com/macaba/ESP32Audio>
- Mozzi: <https://github.com/sensorium/Mozzi>, <https://sensorium.github.io/Mozzi/doc/html/hardware_esp32.html>
- Mutable Instruments: <https://github.com/pichenettes/eurorack>, <https://github.com/poetaster/arduinoMI>,
  Tresse <https://www.elektronauts.com/t/tresse-by-vald-labs-polyphonic-desktop-synth-with-39-engines/246506>
- Airwindows: <https://github.com/airwindows/airwindows>
- CTAG TBD: <https://github.com/ctag-fh-kiel/ctag-tbd> (`main/SPManager.cpp`,
  `components/ctagSoundProcessor/`, `sdkconfig.defaults.bba`, `LICENSE`)
- NAM: <https://github.com/dashersw/coyopedal>, <https://esp32-s31.espressif.com/en/community/66>,
  RTNeural <https://ccrma.stanford.edu/~jatin/rtneural>
- Synths/samplers: <https://github.com/copych/AcidBox>, <https://github.com/copych/ESP32_S3_Sampler>,
  <https://github.com/marcel-licence/ml_synth_basic_example>, <https://github.com/nyh-workshop/esp32-microdexed>,
  <https://codeberg.org/positionhigh/MicroDexed-touch>
- USB audio + DSP on the S3: <https://github.com/volodya7292/portcard-esp>,
  <https://github.com/atomic14/esp32-usb-uac-experiments>, <https://github.com/adaand00/Hypersonic>,
  <https://github.com/WeebLabs/DSPi>
- Eurorack: <https://www.crowdsupply.com/ohmic/puca-dsp>,
  <https://linuxgizmos.com/amyboard-esp32-s3-synth-board-supports-midi-cv-and-eurorack-integration/>
- ESP-IDF speed guide (single-precision FPU, avoid double): <https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-guides/performance/speed.html>
