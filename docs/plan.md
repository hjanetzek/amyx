# amyx — Development Plan

(amyx is the AMYboard USB expander project. It started inside tulipcc: the sections below keep
that history, including the MicroPython/AMY development build, `tulip/amyboard` paths and the
`amyboard-native` firmware name, which are now `firmware/` and `amyx`; see the repository's
README for the current layout.)


Goal: plug an AMYboard into a Linux host and have it show up as an **external
USB audio + MIDI interface**:

- **Audio out**: host → USB → AMYboard line/Eurorack out (PCM5101A DAC)
- **Audio in**: AMYboard line/Eurorack in (PCM9211 ADC) → USB → host
- **MIDI port "AMYboard Synth"**: host ↔ the AMY synth on the board (as today)
- **MIDI port "AMYboard DIN"**: host ↔ the TRS MIDI in/out jacks (a plain USB-MIDI cable)
- **MIDI port "AMYboard CV"**: host ↔ the CV jacks. Notes/CCs go out on the two
  GP8413 CV outs; the two ADS1015 CV ins come back as MIDI messages.

Two deliverables:

1. **ESP32 firmware** — an "expander" USB mode in the AMYboard firmware
   (`tulip/amyboard`), adding a USB Audio Class 2 function and multi-cable MIDI
   next to the existing CDC REPL.
2. **Linux host side** — no kernel driver (the device must be class-compliant
   and work with `snd-usb-audio`), used through **plain ALSA by a single client**
   (no PipeWire/JACK at first). The target program is a C++ app using **RtAudio +
   RtMidi on ALSA** (§4.1), and the host test app `amyx-test` uses the same stack.
   SDL3 is kept as a comparison backend.

**First target: AMYboard v1.4** (ESP32-S3-WROOM-1, 16 MB flash + octal PSRAM, as in
`boards/AMYBOARD/sdkconfig.board`). Later revisions only need re-validation (§1.1).

**Sample rate: 44.1 kHz only**, matching AMY's I2S clock. 48 kHz is a non-goal;
the host opens the device at 44.1 kHz directly.

---

## 1. Hardware facts the design depends on

Taken from `firmware/expander/pins.h`, `amyboard_support.c`,
`tulip/shared/amy_connector.c`, `docs/amyboard/modular.md` and the v1.4 schematic.

| Block | Part | Interface | Notes |
|---|---|---|---|
| MCU | ESP32-S3-WROOM-1 (v1.4) | USB D−/D+ on GPIO19/20 (internal FS PHY) | USB-OTG is **Full-Speed only** (12 Mbit/s). Dual core; MicroPython runs on core 1. No APLL — I2S rate can't be fine-tuned to follow the host. |
| Audio DAC | PCM5101A | I2S DOUT GPIO6, BCLK 8, LRCLK 2, MCLK 3 | Line out, DIP 3/4 switch to 10 Vpp |
| Audio ADC | PCM9211 | I2S DIN GPIO9, init over I2C @0x40 | Line in, DIP 1/2 attenuate for 10 Vpp |
| CV out ×2 | GP8413, 15-bit | I2C0 (SDA17/SCL18) @0x58, regs 0x02/0x04 | ≈ −10 V … +10 V; v1.4 powers up correctly (the half-scale issue is v1.5), `init_gp8413()` is harmless to keep |
| CV in ×2 | ADS1015, 12-bit | I2C0 @0x48 | Readable −10 V … +6.3 V, ~3.3 kSPS shared by both channels, currently polled once per AMY block (~5.8 ms) by `cv_read_task` |
| MIDI | opto in GPIO21, out GPIO14/15 (TRS type A/B) | UART1 | Owned by AMY's MIDI driver |
| USB today | TinyUSB device: CDC (REPL) + 1-cable MIDI | `mp_usbd_descriptor.c` | VID/PID `caf0:4009`, hand-added IAD for the MIDI function |

Consequences:

- **Bandwidth is fine**: 2 ch × 24-bit × 44.1 kHz = 264.6 B/ms per direction (frames of
  44 or 45 samples → max 270 B per packet), roughly 540 B per 1 ms frame for both directions. A FS iso endpoint can carry up to 1023 B.
- **Clocking**: the I2S codecs are clocked from the ESP32 crystal. The host's USB
  SOF clock will drift against it, so the audio function has to be
  **asynchronous**, with the device as clock master and a feedback endpoint (or
  implicit feedback). The device can't follow the host because there's no APLL.
- **DWC2 resources are tight. Measured in Phase 0** from the board's GHWCFG registers
  (2026-11-27):
  - GHWCFG4 INEps = 5 *including EP0*, which leaves **4 non-EP0 IN endpoints**. CDC
    notif, CDC data and MIDI already use 3, so there's room for exactly one more:
    audio capture. **An explicit feedback EP doesn't fit while CDC stays, so we use
    implicit feedback.**
  - FIFO RAM is 256 words. GHWCFG3 reports 200, but EP0's TX FIFO sits at words
    240–255 and works. TinyUSB 0.17 allocates RX = 15 + 2·(max OUT pkt/4) + 2·6 and
    TX = ceil(pkt/4) per IN EP. GAHBCFG.TXFELVL = 1, so TX FIFOs aren't doubled.
  - S16 stereo at 44.1 kHz (184 B EP) needs RX 119 + TX 96 = **215 of 256 words**.
    S32 (368 B EP) needs 348, so **S32 doesn't fit and the format is S16 only**.
  - TinyUSB 0.17 only treats `usage == 0` IN EPs as audio data. An implicit-feedback
    (`usage = 2`) capture EP needs a small patch to `audio_device.c`, vendored in
    `tulip/amyboard/`; the micropython submodule isn't touched. IN flow control is
    off, and the firmware sizes each IN packet from its own sample clock.
- **The CV I2C bus is shared** with the OLED, `machine.I2C`, the CV read task and the
  CV DAC writes that run on the audio thread. MIDI-to-CV must not add blocking I2C
  writes on the audio thread. It goes through a single CV writer task instead
  (see §3.4).

### 1.1 Board revisions

- **v1.4 (first target)**: ESP32-S3-WROOM-1. The schematic's MCU symbol is still
  named `ESP32-S2-SOLO` (a library leftover); the firmware and pin map are S3. All
  Phase 0–3 bring-up, calibration constants and soak tests run on v1.4.
- **v1.5**: same MCU and pin map, as far as the firmware is concerned. The only known
  difference that matters here is the GP8413 batch that powers up half-scale, which
  `init_gp8413()` already fixes at boot. Re-run the CV calibration and the hwci CV
  tests on v1.5 before calling it supported. No separate firmware build is expected.
- Nothing in the USB design depends on the board revision. The USB PHY, endpoints and
  codecs are the same.

---

## 2. USB device design

### 2.1 Composite layout (expander mode)

```
Device (IAD, class MISC/COMMON/IAD), VID:PID caf0:40xx (new PID for expander mode)
├─ IAD → CDC ACM                 itf 0,1   EP 0x81 notif, 0x02/0x82 data   (REPL, kept)
├─ IAD → UAC2 Audio function     itf 2,3,4
│   ├─ itf 2  AudioControl       (Clock Source: internal fixed, Input/Output Terminals;
│   │                             Feature Unit mute/volume later, not in Phase 0)
│   ├─ itf 3  AudioStreaming OUT  alt0 = zero-bw, alt1 = 2ch/S16
│   │                             EP 0x03 iso OUT async (no explicit feedback EP)
│   └─ itf 4  AudioStreaming IN   alt0 = zero-bw, alt1 = 2ch/S16
│                                 EP 0x83 iso IN async, usage = implicit feedback
└─ IAD → MIDI (AC + MS)          itf 5,6   EP 0x04 / 0x84 bulk, 3 embedded+3 external jacks
      cable 0 "AMYboard Synth"   → amy MIDI input / AMY MIDI out
      cable 1 "AMYboard DIN"     ↔ UART1 TRS jacks (thru, no synth)
      cable 2 "AMYboard CV"      ↔ CV engine (§3.4)
```

- **UAC2 rather than UAC1.** Linux, macOS and Windows 10+ all handle UAC2 at Full
  Speed, and its Clock Source entity makes the fixed device clock explicit. Keep a
  UAC1 build option as a fallback in case a host misbehaves.
  - **Linux is the only target (decided 2026-11-28).** Expander mode targets Linux
    hosts (the S3 phone and the ODROID-N2); Windows and macOS are non-targets. For the record: Windows' `usbaudio2.sys` doesn't
    support implicit feedback, so Windows playback wouldn't work with this design.
- **Sample rate is fixed at `AMY_SAMPLE_RATE`**, the rate the I2S bus already
  runs at (44.1 kHz). The clock source reports a single discrete rate, so
  there's no resampling on the device. 48 kHz is deliberately not offered; it would mean
  re-clocking AMY and the codecs, which is a later option (§6).
- **Feedback: implicit (decided in Phase 0, see §1)**. The capture EP paces playback.
  Linux's generic UAC2 detection (`sound/usb/implicit.c`) requires:
  - the playback AS interface N to have one iso OUT EP with sync type async;
  - interface N+1, at the same alt setting number, to have an iso IN EP with usage
    *implicit feedback*.

  Playback therefore only runs while capture is streaming. The kernel starts capture
  itself when playback opens.
- **Format: S16_LE only (decided in Phase 0, see §1)**. SDL3 can open this on a raw
  `hw:` device without conversion. S32 (24-in-32) doesn't fit the DWC2 FIFO RAM while
  CDC and MIDI are present. Packed 3-byte 24-bit is out anyway, because SDL3 has no
  matching format. Getting 24-bit later would mean dropping CDC in expander mode.
- **New PID / product string** for expander mode, so the host tooling (and
  WebMIDI pages that expect the 1-cable layout) can tell the two modes apart.
  MIDI port names come from the jack string descriptors, which
  `snd-usb-audio` shows as the ALSA port names.

### 2.2 Mode selection

Expander mode changes the descriptor, so it's chosen **at boot** and stored
in NVS / a file on the board's FS:

- `amyboard.usb_mode('expander' | 'default')`, then a reboot (same pattern as the
  existing 1200-bps-touch reset).
- Optional: hold the boot button at power-up to toggle, so a misconfigured board
  can always be recovered.
- A vendor SysEx on cable 0 to query and set the mode, so `amyx-test` can switch
  boards without the REPL.

If `MICROPY_HW_ENABLE_USB_RUNTIME_DEVICE` gets enabled later, the descriptors
could be switched at runtime. That's out of scope for v1.

---

## 3. Firmware work (ESP32-S3, `tulip/amyboard`)

### 3.1 TinyUSB plumbing

- Turn on `CFG_TUD_AUDIO` in `tulip/amyboard/mpconfigport.h` / `mpconfigboard.h`,
  along with the EP sizes, `CFG_TUD_AUDIO_FUNC_1_*` channel/format/FIFO sizes,
  `CFG_TUD_AUDIO_ENABLE_FEEDBACK_EP` and `CFG_TUD_MIDI` with 3 cables.
- Add `class/audio/audio_device.c` to `MICROPY_SOURCE_TINYUSB` in
  `tulip/amyboard/esp32_common.cmake`. Check that the pinned
  `micropython/lib/tinyusb` has the UAC2 FS feedback fixes; if it doesn't, bump it,
  or vendor it through `grab_submodules.sh`'s patch step.
- Write a second descriptor table, `mp_usbd_expander_desc_cfg[]`, in
  `mp_usbd_descriptor.c`, and have `tud_descriptor_configuration_cb` choose between
  the two tables based on the boot mode. Extend `tud_descriptor_string_cb` with the
  audio and jack strings. Keep the existing IAD-on-every-function rule (see the
  Windows comment in that file).
- Implement the UAC2 class callbacks: `tud_audio_get_req_entity_cb` and
  `tud_audio_set_req_entity_cb` (clock rate/valid, mute/volume ranges), plus
  `tud_audio_set_itf_cb` and `tud_audio_set_itf_close_EP_cb` (stream start/stop).
  Put them in a new file, `firmware/expander/usb_audio.c`.

### 3.2 Audio path

AMY already runs full-duplex I2S (`AMY_AUDIO_IS_I2S`, `features.audio_in = 1`) and
calls a render/fill loop once per block. Hook into that loop instead of opening a
second I2S driver:

- **USB OUT → DAC**: TinyUSB's RX FIFO feeds a lock-free ring buffer of 2–4 AMY
  blocks. On every AMY block, pop `AMY_BLOCK_SIZE` frames and **mix** them with AMY's
  output, with a per-mode gain setting (`usb_only`, `usb+amy`, `amy_only`). Expose
  this as an AMY hook: either add `amy_external_audio_out_mix_hook` to AMY (that's an
  amy change, so follow the AMY submodule PR flow in `CLAUDE.md`), or use an existing
  hook if one fits.
- **ADC → USB IN**: copy AMY's audio-in block, before or after AMY processing (a
  setting), into the TX ring, which TinyUSB drains at the nominal rate.
- **Rate control**: compute feedback from the OUT ring's fill level, smoothed with a
  slow PI loop, or from the I2S-vs-SOF frame counter, which is more accurate. Then
  call `tud_audio_fb_set()`. When the IN stream is running and playback isn't, the
  ring can absorb drift by dropping or duplicating one frame now and then.
- **Underrun/overrun**: insert silence or drop the oldest samples, never block the
  audio task, and count these events so `tulip.usb_audio_stats()` can report them.
- **Core placement**: run `tud_task` (MicroPython schedules it today) at high
  priority on core 0 next to AMY's fill task. Measure how much CPU audio streaming
  adds on top of an 8-voice AMY load, and make sure the overload failsafe
  (`tulip_amy_overload_hook`) still has headroom.

### 3.2a Latency step (done 2026-11-28)

Playback latency is measured from USB packet arrival to line out (±1 ms), via linked
analog vs digital loopback round trips. The host app buffer and about 1 ms of USB time
come on top; host 64×2 vs 128×2 barely matters, because the kernel's implicit-feedback
URB queue dominates.

| AMY block × I2S DMA blocks | Playback | AMY load idle / heavy (8 Juno voices + FX) | Result |
|---|---|---|---|
| 256×6 (stock) | 40.4 ms | 0.028 / 0.44 | clean |
| 256×2 | 17.0 ms | 0.028 / 0.44 | clean |
| 128×3 | 12.9 ms | 0.034 / 0.54 | clean, restart 6/6 (fallback if more synth headroom is needed) |
| **64×4** | **8.9 ms** | 0.048 / 0.67 | **clean, restart 6/6: the expander default** |
| 64×3 | 6.9 ms | 0.047 / 0.67 | clean, restart 5/6 (marginal capture-side check) |
| 32×4 | 4.9 ms | 0.069 / 0.92, 76 late blocks | not viable |

- **Expander builds default to `BLOCK_SIZE_BITS=6`, `AMY_I2S_DMA_BLOCKS=4`**
  (`AMYBOARD_AMY_DEFS`, overridable). Prefill and in_target scale with the block (64:
  160/160). The default firmware is unchanged.
- MicroPython GC pauses (up to 41 ms) had no audio effect.
- **Follow-ups:**
  - (a) `cv_read_task` runs once per block, i.e. every 1 ms at 64 frames, so the CV
    I2C bus is about 75% busy. Decouple its period from the block in Phase 3.
  - (b) USB-MIDI into AMY goes through `tud_task` in MicroPython's scheduler, so GC
    adds tens of ms to MIDI-in latency. Move it to a native USB task (§3.6); a
    candidate for Phase 2.
  - (c) Check Python code that assumes 256-sample AMY buffers.

### 3.2b Multichannel and AMY effects on USB channels (Phase 1b)

Goal: the ESP32 does **effects and mixing** on channels it receives from the host. The
board's analog I/O stays stereo in/out; the extra USB channels exist for processing.

Naming: USB directions are from the host's point of view. **OUT = host → board**
(the host's playback), **IN = board → host** (the host's recording).

**DWC2 FIFO budget.** S16 at 44.1 kHz with up to 46 frames per packet costs 92 B per
channel per 1 ms frame. *(Superseded below by the upstream #3984 formula.)* With
TinyUSB 0.17, the FIFO RAM (256 words) needs
77 + 46·OUT + 23·IN words, because the RX FIFO is sized for **2** of the largest OUT
packets.

| OUT (board receives) | IN (board sends) | Words | Change needed |
|---|---|---|---|
| 2 | 2 | 215 | none (Phase 1) |
| 3 | 1 | 238 | none |
| 3 | 2 | 245 | CDC/MIDI bulk EPs 64 → 32 B |
| **4** | **2** | 222 | **RX FIFO sized for 1 packet** (patch `calc_grxfsiz`) |
| 4 | 4 | 245 | 1-packet RX + 32 B bulk EPs |
| 6 | 2 | 245 | 1-packet RX + 32 B bulk EPs |

- At least one IN stream must always run, because with implicit feedback it is
  playback's clock source. In practice that's the stereo ADC.
- USB bandwidth is not the limit: Full Speed periodic is about 1350 B/ms, roughly 14
  channels in both directions combined.
- **Target: 4 OUT / 2 IN.**
  - OUT 1/2: the dry mix to the DAC.
  - OUT 3/4: an FX send into AMY.
  - IN 1/2: the ADC.
  - A UAC2 alt setting with fewer channels may be kept for hosts that only need stereo.
- **USB channels as AMY sources.** Expose USB OUT channels to AMY like its audio-in
  wave types, so AMY's filters, envelopes, chorus, reverb and echo process them, and
  AMY's mixer produces the line out. Optionally return AMY's stems or the processed mix
  on extra IN channels.
- **Latency/CPU:** AMY's 256-frame block adds 5.8 ms. AMY render load was about 3% idle
  and about 10% with a note playing, and each ISR stream costs about 1 ms per second, so
  a few channels of effects should fit. Measure.
- **Risks:**
  - A 1-packet RX FIFO for iso OUT relies on the ISR draining each packet within the
    frame; this needs a soak test.
  - A third patched TinyUSB file.
  - Host-side channel mapping: UAC2 channel config `NON_PREDEFINED` vs. named stereo
    pairs.
- **Use the upstream RX FIFO formula instead of a bare 1-packet RX** (TinyUSB PR
  #3984, commits `f21f01f9dd` and `5c014fda03`; master only, prompted by an ESP32-S3
  UAC2 report). It's `13 + 1 + max(L+1, (P1+1)+(P2+1)) + 2·ep_count`, which reserves
  one iso packet plus one bulk packet. The bulk headroom matters: a leftover 64 B
  CDC/MIDI packet in the RX FIFO would otherwise block the next iso packet. Budget
  with this formula: 2/2 = 186 words; **4/2 = 232 words (64 B bulk EPs)**; 4/4 and 6/2
  = 254 words with 32 B bulk EPs; 8/2 doesn't fit. Backport it into the vendored
  `usb_dcd_dwc2.c` (about 40 lines in `fifo_alloc()`).
- **Multiple alt settings:** if OUT gets alt1 = 2 ch and alt2 = 4 ch, the IN interface
  needs matching alt numbers (duplicate 2 ch alts are fine), or alt2 playback runs
  without its implicit feedback source.
- **Channel map:** Linux maps NON_PREDEFINED 4 ch as 3.1. Use `bmChannelConfig 0x33`
  for a clean quad. Raw `hw:` ignores the map anyway.
- **AMY hook:** AMY already has `amy_set_external_input_buffer()`
  (`amy/src/api.c:241`), which feeds oscillators with `wave=AUDIO_EXT0/1`
  (`amy.h:365`). USB OUT 3/4 as an FX send needs no AMY change. Only the OUT 1/2 →
  DAC mix point may need a new hook.
- Prior art and full notes: `docs/usb-audio-prior-art.md`
  (WeebLabs DSPi RP2040 8 ch; esp-iot-solution `usb_device_uac`; TinyUSB PRs
  #3150/#3153/#3984/#4013/#4115/#4234).

### 3.3 MIDI cables 0/1

- Cable 0 keeps today's behavior: the TinyUSB MIDI RX that AMY reads
  (`AMY_MIDI_IS_USB_GADGET`), and `send_usb_midi_out()` for output. Update the
  parser to look at the CIN/cable nibble and route by cable instead of assuming
  everything is cable 0. This lives partly in amy's USB gadget MIDI code, so it's
  an amy PR.
- Cable 1 (DIN): bytes from USB go straight to UART1 TX, and UART1 RX goes back to
  USB cable 1 without passing through the synth. This needs a "thru-only" flag in
  AMY's UART MIDI handling, so incoming DIN MIDI can be forwarded and, optionally,
  kept away from the synth. Configurable: `din_to_synth` = on/off.
- Running status, SysEx reassembly per cable, and real-time messages (clock/start/
  stop) passed through untouched with the lowest possible latency.

### 3.4 MIDI ↔ CV engine (cable 2)

New C module, `firmware/expander/cv_midi.c`, with a Python config API in
`amyboard.py`.

**Output (USB cable 2 → CV out 1/2).** Each CV out gets one of these sources:

| Source | Mapping |
|---|---|
| `pitch` | last/low/high note priority, **1 V/oct**, note 60 = 0 V (configurable ref), plus pitch bend (± N semitones) |
| `gate` | 0 V / +5 V (or +10 V), retrigger option |
| `velocity` | 0…127 → 0…+8 V |
| `cc N` | 0…127 → configurable range (default 0…+10 V or −5…+5 V), 14-bit via CC N/N+32 |
| `pitchbend` | −8192…8191 → −5…+5 V |
| `aftertouch` | channel pressure → 0…+8 V |
| `clock` | MIDI clock → trigger pulses at a set PPQN division, 5 ms pulse width |

Defaults: CV1 = pitch, CV2 = gate, MIDI channel 1 (omni optional).

- **Calibration**: the GP8413 has a gain/offset error, so store a 2-point
  calibration per channel (−5 V / +5 V, measured with a meter) in NVS. Reuse or
  extend the existing ADS1015-vs-GP8413 calibration routine in `amyboard.py`. Pitch
  CV needs about 1 mV accuracy for 1 V/oct, so calibrate after warm-up and document
  that.
- **Writing the DAC**: one high-priority CV writer task on core 0 owns the GP8413.
  Events from the MIDI parser set a target value and notify the task, which merges
  them (only the latest value per channel is written). That keeps blocking
  `i2c_master_write_to_device` calls out of the USB and audio tasks. A 3-byte write
  at 400 kHz takes about 100 µs, so latency stays under 1 ms.
- **Ownership conflict**: while cable-2 CV is enabled for a channel, turn off
  `set_cv_out` / `external_map` routing for that channel (or report the conflict
  clearly). Better still, make the existing `external_cv_render` path go through the
  same writer task, which also takes its I2C writes off the audio thread.
- Optional later: a portamento/slew limiter at the writer task's rate.

**Input (CV in 1/2 → USB cable 2).**

- Read the values published by `cv_read_task` (the double-buffered `cv_pair_buf`).
  Don't touch I2C again.
- Map each input to one of: `cc N` (7-bit, or 14-bit on N/N+32), `pitchbend`,
  `note` (quantize the volts to a semitone, sending note-on/off on change, gated by a
  threshold on the other input or by a "send on change" rule), or `gate→note`
  (threshold with hysteresis, fixed note).
- Rate-limit messages and apply a deadband (for example, send only if Δ > 1 LSB of
  the target resolution, at most 200 msgs/s per input), so a noisy input doesn't
  flood the host.
- Optional: raise the ADS1015 polling rate in expander mode (it can do about 1.6 kHz
  per channel when only the two inputs are scanned) if CV→gate timing matters.

**Configuration** happens through:
- Python: `amyboard.cv_midi(out=[('pitch', ch=1), ('gate', ch=1)], inp=[('cc', 74), ('cc', 75)])`
- SysEx on cable 2 (vendor ID `00 03 45`, the same prefix `amyboard.py` already
  uses), with commands for get/set config, store to NVS, calibrate, and get stats.
  `amyx-test` uses these.

### 3.4b Option: audio-rate CV out over USB (brainstorm 2026-11-28, not scheduled)

Idea: stream CV as samples at about **8–11 kHz** from the host, like Expert Sleepers ES-8
style DC-coupled channels, instead of event-based MIDI→CV.

- **CV out (GP8413 on I2C0) is I2C-bound.**
  - About 100 µs per 3-byte write at 400 kHz, so about 10 kHz on one channel, and about
    5 kHz for both channels as two transactions (about 7 kHz if a combined 2-register
    write works).
  - **8–11 kHz on both channels needs 1 MHz I2C (Fm+)** (about 15 kHz then). Check the
    GP8413 datasheet for Fm+ support.
  - The writes must be paced by a timer ISR driving the I2C peripheral directly (the
    IDF driver adds tens of µs per transaction). The GP8413 updates on the I2C ACK, so
    jitter equals ISR latency.
  - I2C0 is shared with the ADS1015, the OLED/Grove accessories and Python I2C. While
    streaming, pause the OLED and Python I2C and schedule ADS1015 reads in gaps.
- **CV in can't do audio rate.** The ADS1015 has 3300 SPS *total* through one mux
  (about 1.6 kHz per channel with two). Audio-rate input would have to use line in,
  and only for AC modulation; check in the schematic whether it's DC-coupled.
- **Transport, preferred: extra UAC2 OUT channels at 44.1 kHz** (OUT 3/4 = CV 1/2).
  The firmware low-pass-filters and decimates to the DAC update rate. Same clock,
  latency and sample-accurate sync as audio; no custom driver; RtAudio opens it as a
  4-channel device. It needs the Phase 1b 4 OUT / 2 IN layout (#3984 RX FIFO formula),
  and competes with the "OUT 3/4 = FX send" use, so pick one, or use 6 OUT / 2 IN with
  32 B bulk EPs.
- **Alternatives:**
  - A vendor-specific libusb interface on the free **EP5 OUT**. No free IN EP, so no
    CV-in return. It needs its own clock sync to the audio stream (timestamps or a
    fill servo). Only if the UAC2 option doesn't fit.
  - 14-bit pitch bend/CC at kHz rates over USB-MIDI (about 16 k packets/s; feasible
    over the ISR-serviced bulk EP, but no clock or sync). Fine for a quick experiment.
- **Side benefit:** today `external_cv_render` (AMY osc → CV) writes **one sample per
  AMY block** (about 690 Hz at 64-frame blocks). A timer-paced CV writer would lift
  that to kHz rates as well.
- **Next step when picked up (after Phase 3):** measure the real GP8413 update rate
  (timer-ISR-paced, combined 2-channel writes) at 400 kHz and, if allowed, 1 MHz, with
  the bus otherwise idle. That decides between about 5 kHz and about 15 kHz for two
  channels. If it's good, fold "CV as UAC2 channels" into Phase 1b.

### 3.5 Python/API surface

- `amyboard.usb_mode()`, `amyboard.usb_audio(mix='usb+amy', in_tap='pre')`,
  `amyboard.cv_midi(...)`, `amyboard.cv_calibrate(channel)`
- `tulip.usb_audio_stats()` → underruns, overruns, feedback value, ring fill, and
  current alt settings
- Document all of it in `docs/amyboard/` (a new `usb_interface.md`) and add it to
  the sketch-generator refdocs if needed.

### 3.6 Firmware architecture: development build vs final native firmware (decided 2026-11-28)

- **During development:** the expander stays an option on the stock AMYboard firmware
  (MicroPython + AMY + the amyboard Python layer), **as long as those don't interfere**
  with the USB audio, MIDI and CV paths. The REPL, `tulip.usb_audio_stats()`/trace and
  quick Python experiments are the main reasons to keep it. Rules so it doesn't
  interfere:
  - Nothing timing-critical runs in MicroPython. USB iso runs in the ISR; the rings and
    mixing run in AMY's fill task.
  - No flash writes while streaming (littlefs, NVS), because the USB ISR isn't in IRAM.
  - The user sketch may be skipped in expander mode.
  - If MicroPython or the stock AMY setup *is* shown to interfere (latency step, soak or
    stress tests), move that piece to native code early, not at the end.
- **Final target: a fully stripped-down, pure native firmware.** No MicroPython and no
  Python layer. It has only what the expander needs:
  - the TinyUSB device stack (UAC2 + MIDI, and CDC only if it's still useful as a
    console);
  - the audio rings, mixing and clock steering;
  - AMY as a C library, only as far as it's actually used (e.g. as the FX engine for
    Phase 1b);
  - the MIDI↔CV engine and the codec/DAC drivers;
  - configuration over SysEx (§2.2, §3.4) instead of the Python API.
- **Consequences for the code written now:**
  - Keep the expander logic (`usb_audio.c`, the vendored TinyUSB files, `cv_midi.c`,
    the codec init) in **plain C, free of MicroPython APIs**.
  - Keep MicroPython bindings (in `modtulip.c`) in thin wrappers.
  - Things currently done in Python must get a native equivalent before the final build:
    `init_pcm9211`/`init_gp8413`, MIDI type A/B pin setup, CV calibration storage, mode
    selection.
  - TinyUSB integration needs its own init and task glue in place of MicroPython's
    `mp_usbd`, and its own descriptor/string callbacks.
- **Options for the native build:**
  - A new ESP-IDF app with AMY and the vendored TinyUSB.
  - AMY's existing Arduino/AMYBOARD_ARDUINO path.

  Pick when Phase 5 starts, based on what the dev build has proven. Keep CDC as an
  optional console, or move to a SysEx-only control channel (see the deferred no-CDC
  option in §6).

---

## 4. Linux host side

The device has to work with **no driver**: `snd-usb-audio` binds the UAC2 and
MIDI functions, and `cdc_acm` binds the REPL. At first, the host is **plain ALSA
with a single client**: one process opens the card's `hw:` PCM devices exclusively.
There's no sound server, no dmix and no resampling. PipeWire/JACK support is out of
scope for v1.

### 4.1 Host audio/MIDI stack (same as the target program)

The program that will drive the expander is a **C++ application**. The test app uses
the same stack, so anything that works in `amyx-test` works in the real program.
**Decided 2026-11-28: RtAudio + RtMidi on ALSA.** SDL3 is kept only as a comparison
backend in `amyx-test`; measurements are in §6.

- **Audio: RtAudio ≥ 6.0.1, `LINUX_ALSA` API**, on `hw:CARD=AMYboard,DEV=0`.
  RtAudio names it "AMYboard (USB Audio)" and opens `hw:AMYboard,0`, a real hw device,
  not plug or dmix.
  - **One output-only stream plus one input-only stream. Never RtAudio's duplex
    stream.** Its single linked thread starts with an empty playback buffer and then
    writes one period per period read. Playback runs behind the hardware about 99% of
    the time, and because RtAudio sets ALSA's stop/silence thresholds, those xruns are
    never reported: 11,898 hidden playback xruns in 120 s at 256×2. With split streams
    the output thread blocks on a full buffer. Both RtAudio instances must list
    devices before either one opens, because RtAudio skips busy devices.
  - **Format:** S16 / 2 ch / 44100, interleaved, so `doConvertBuffer` is false and
    RtAudio does no conversion. RtAudio picks the *nearest* rate rather than failing, so
    the app must refuse the stream unless the opened rate is exactly 44100.
  - **Buffering:** `bufferFrames` = 128 and `numberOfBuffers` = 2, which sets the
    ALSA period count (about 2.9 ms per period). 64×2 is also clean.
  - **Priority:** `RTAUDIO_SCHEDULE_REALTIME`, priority about 70, which gives SCHED_RR
    via the `audio` group's rtprio limit. RtAudio silently falls back to normal
    scheduling if that isn't allowed, so check it.
  - **Xruns:** detect them from `/proc/asound/<card>/pcm0{p,c}/sub0/status`
    (`avail_max`, negative delay), not from RtAudio's status flags (see above).
  - **Measured on the desktop:** split streams were clean at all 64–384 frames ×
    2/3 periods, with and without RT. A 1 h soak at 128×2 with RT 70 gave 0 xruns, 0
    discontinuities, −11 ppm, and the device missed 0 frames in 3.6 M OUT packets.
    Re-measure on each real host.
- **JACK route (optional): RtAudio `UNIX_JACK`**, e.g. through `pipewire-jack`, for
  use inside a sound-server graph. This works, but the graph must run at 44.1 kHz
  (desktop test, quantum 256: about 24 ms latency, no resampling). At 48 kHz PipeWire
  resamples the board and RtAudio uses the server quantum (about 48 ms). It isn't the
  expander default, and it needs the WirePlumber disable rule (§4.3) switched off.
- **MIDI: RtMidi ≥ 6.0, ALSA sequencer API**, with the `<card name>:` port; the N-th
  port is cable N. The sequencer is shareable, so other clients don't block it with
  EBUSY. This needs `CONFIG_SND_SEQUENCER` and `snd-seq-midi` in the host kernel
  (being added to the ODROID-N2 kernel, §4.5).
  - Fallback: **ALSA rawmidi** via `amyx_midi.c`. `snd-usb-audio` exposes each cable as
    a subdevice: `hw:AMYboard,0,0` = Synth, `,0,1` = DIN, `,0,2` = CV. It's the lowest
    latency, but single-client: it fails with EBUSY if a sequencer client such as
    `snd-seq-midi` subscribers holds the substream.
- **Host build requirements** (for nura-builds): rtaudio ≥ 6.0.1 built with ALSA and
  JACK (meson `-Dalsa=enabled -Djack=enabled`); rtmidi ≥ 6.0 with ALSA (cmake
  `-DRTMIDI_API_ALSA=ON`, JACK optional); alsa-lib; libjack or pipewire-jack only for the
  JACK route; sdl3 only for amyx-test's comparison backend.
- **SDL3 (comparison backend only):** its ALSA backend always uses 2 periods and polls
  with 1–5 ms sleeps, so it is clean only at ≥384 frames per period. Enumerated devices
  open as `sysdefault:` names, which alsa-lib rejects, so select the device with the
  `SDL_HINT_AUDIO_ALSA_DEFAULT_{,PLAYBACK_,RECORDING_}DEVICE` hints. Use one buffer per
  callback thread. Relevant for SDL-based apps like MicroDexed-touch: they need
  `SDL_AUDIO_DEVICE_SAMPLE_FRAMES` ≥ 384.
- **Device exclusivity**: if a desktop sound server is running, it will grab the card.
  The udev rule in §4.3 sets `PULSE_IGNORE=1` / `ACP_IGNORE=1` on the AMYboard so
  PipeWire/Pulse leave it alone. Otherwise the test app reports `EBUSY` clearly.

### 4.2 `amyx-test`: test app (`host/`, backends rtaudio-alsa / rtaudio-jack / sdl)

A C/C++ program (alsa-lib, RtAudio, RtMidi, SDL3; plain Makefile with
`pkg-config sdl3 alsa rtaudio rtmidi`). The backend is chosen with
`--backend rtaudio-alsa|rtaudio-jack|sdl` and `--midi rtmidi|rawmidi`. It has headless
subcommands for CI and hwci; an SDL window for interactive use is planned.

**Interactive mode (window)**
- Input/output level meters, plus a scope view of the capture stream.
- Test-signal generator for playback (sine, sweep, MLS, silence) and a passthrough
  mode (capture → playback) to check by ear.
- Live xrun counters, measured round-trip latency, and device-side stats
  (underruns, feedback value, ring fill), polled via SysEx.
- A MIDI panel per cable: send notes/CCs and log what comes in. The CV page shows
  CV in 1/2 as values and graphs, and has sliders and a keyboard driving CV out
  through cable 2.

**Headless subcommands**
- `amyx-test list` — find AMYboards by VID:PID, and show the mode, firmware version,
  ALSA card, PCM devices and rawmidi subdevices.
- `amyx-test mode expander|default` — switch USB mode (SysEx, falling back to the
  REPL over `/dev/amyboard-repl`) and wait for re-enumeration.
- `amyx-test cv show|set ...` — read and write the CV mapping (§3.4) and store it
  to NVS.
- `amyx-test cv calibrate` — interactive 2-point calibration with a meter, or an
  automatic loopback calibration when CV out is patched into CV in (coarse, since the
  ADC is 12-bit).
- `amyx-test audio mix usb+amy|usb_only|amy_only`, `audio stats`.
- `amyx-test loopback --seconds N --samples 128|256` — the audio test in §4.6,
  exiting with a nonzero status on failure.

### 4.3 System integration files (`host/linux/`)

- `99-amyboard.rules` (udev):
  - Stable symlinks (`/dev/amyboard-repl`) and `uaccess` so users get access.
  - `ID_MM_DEVICE_IGNORE=1` so ModemManager leaves the CDC port alone.
  - `PULSE_IGNORE=1` / `ACP_IGNORE=1` so a desktop sound server doesn't claim the card.
- A fixed ALSA card id, `AMYboard` (via the USB product string, or `options snd-usb-audio
  id=AMYboard index=...` as a fallback), so `hw:CARD=AMYboard` is stable.
- Later, optionally: a PipeWire "pro-audio" profile/rule and a JACK example, once a
  multi-client setup is actually needed.

### 4.4 Target host: Samsung Galaxy S III Neo (s3ve3g, postmarketOS)

The program that will drive the expander runs on a **postmarketOS phone**: a Galaxy
S III Neo (`s3ve3g`), MSM8226, mainline kernel 7.3.6. The device overlay lives at
`~/bastel/github/nura-builds/overlays/s3ve3g/device/testing`. The phone is the
**USB host** (topology A), and the AMYboard is the UAC2/MIDI device. The phone's
kernel and drivers are ours to change.

**Priority: audio OUT (phone → AMYboard DAC) over audio IN.** With implicit feedback,
`snd-usb-audio` starts the capture EP itself as the clock source, so playback-only
works without a capture client.

What the overlay shows (`0001-…s3ve3g-full-device-tree.patch`, the kernel config):

- **USB controller:** ChipIdea HS OTG (`USB_CHIPIDEA{,_HOST,_UDC,_MSM}=y`,
  `PHY_QCOM_USB_HS=y`). In host mode it's EHCI with an integrated TT, so the
  AMYboard's Full-Speed iso endpoints are served by split transactions (siTDs).
  Linux supports that, but it's the part most worth testing on this phone.
- **Role detection:** an SM5502 MUIC (`siliconmitus,sm5502-muic` on `i2c-gpio`,
  `EXTCON_SM5502=y`) provides both extcons on `&usb` (VBUS and ID). A micro-USB
  **OTG cable/adapter (ID grounded)** should switch ChipIdea to host. To check:
  `extcon-sm5502` reports `EXTCON_USB_HOST` for ID = ground, and the MUIC routes
  D+/D− to the SoC (not to UART/audio) in that state.
- **VBUS:** `&usb` has no `vbus-supply`, and `qcom_smbb`'s OTG boost regulator isn't
  wired up, so **the phone doesn't power the AMYboard**. Power plan:
  - The AMYboard runs from Eurorack 12 V, or from 5 V injected into the link.
  - The phone is "externally powered" by **injecting 5 V into the link's VBUS** with a
    Y-cable/splitter. That VBUS charges the phone (`qcom_smbb` USBIN) and reaches the
    AMYboard's D14 (harmless: it's a sink, and its inputs are diode-OR'd).
  - Driver work: with ID grounded **and** VBUS present (the ACA-like case), the MUIC
    and ChipIdea must stay host and `qcom_smbb` must charge from USBIN. The phone must
    never enable its own boost into an injected supply.
  - The standard alternative is an ACA ID resistor (RID_A = 124 kΩ, "host + charging").
    Check which SM5502 ADC code it maps to, and teach `extcon-sm5502` that code if it's
    missing.
- **Audio/MIDI stack:** `SND_USB_AUDIO=m` and `SND_RAWMIDI=m` are already enabled.
  **PipeWire is bypassed for the AMYboard (decided).**
  - The phone runs PipeWire + WirePlumber for its own card (Pro Audio profile, 48 kHz,
    quantum 960; ALSA `default` → PipeWire), and that stays as it is.
  - The AMYboard card is excluded from PipeWire and opened **exclusively as `hw:`** by
    the target program (RtAudio `LINUX_ALSA`, §4.1).
  - `amyboard-usbif` ships the udev ENV flags plus a WirePlumber rule that disables the
    `caf0` device.
  - `bringup-check.sh` verifies that no PipeWire node exists for it and that its PCM is
    owned only by our process.
- **CPU:** a quad Cortex-A7 is plenty for 44.1 kHz/S16. Choose the period size on the
  phone itself: on the desktop, RtAudio split streams were clean from 64×2 and SDL3 from
  384 (§4.1).
- **To check on the AMYboard side:** it must enumerate **without its own USB VBUS** when
  powered from Eurorack. The ESP32-S3 PHY needs a forced VBUS-valid in device mode;
  confirm MicroPython's `usb.c` PHY setup does that.

**Phone access during host-mode tests (decided):** the phone's micro-USB port normally
carries the `usb0` USB network (172.16.42.1). While the AMYboard is attached it is in host
mode, `usb0` is down, and **ssh goes over Wi-Fi (`jeff@192.168.178.101`)**. Switching the
port between gadget and host is coordinated with the `device-testing` session, which owns
the kernel and device.

**Phone bring-up checklist (Phase 0b):**
1. `dmesg`/`/sys/class/extcon` show ID = ground → host, and the AMYboard enumerates
   (`lsusb`, `caf0:4019`).
2. `/proc/asound/AMYboard/stream0` reports implicit feedback, and ehci shows no
   split-iso errors in dmesg.
3. Build `amyx-test` for armv7 via nura-builds (alsa-lib, rtaudio, rtmidi, sdl3). Run
   `list`, then `meter --backend rtaudio-alsa --split --frames 128/256 --rt 70`, SDL at
   384/512 for comparison, and playback-only `aplay`.
4. Injected-VBUS power: the phone charges while staying host, and the AMYboard is
   powered.

### 4.5 Development host: ODROID-N2, and other embedded Linux hosts

**ODROID-N2** (Nura edge aarch64, systemd, kernel 7.2.14) is now the AMYboard
development host. Its USB-A host port avoids the S3's OTG, role and VBUS issues, while
the S3 (§4.4) remains a target.
- It enumerates the board as `caf0:4019`: card `AMYboard`, `stream0` reports implicit
  feedback, and MIDI is `hw:1,0,0`.
- The kernel is being rebuilt with the **ALSA sequencer** (`SND_SEQUENCER`,
  `snd-seq-midi`) for RtMidi. Until then, MIDI there is rawmidi only.
- MicroDexed-touch on the N2 uses SDL ALSA at 44.1 kHz through a plug PCM. Keep the
  plug a pure passthrough (S16_LE/2ch/44100) and use ≥384-frame periods (§4.1, SDL3).
- Test packaging of `amyx-test` for aarch64 goes through nura-builds.

Other embedded hosts:

The same setup should also work on a Raspberry Pi or similar board used as the host
(for example, a headless MIDI/CV brain in a rack). Test on Raspberry Pi OS (dwc_otg
/ xHCI on the Pi 4/5). Behind Pi USB hubs there's a known risk of FS iso
endpoints sharing a TT, which needs checking. `amyx-test` headless mode must run
without a display (no video subsystem).

### 4.6 Test harness (driven by `amyx-test`)

- **Enumeration**: parse the descriptors with `lsusb -v`, and check that
  `snd-usb-audio` creates the PCM playback/capture devices and 3 rawmidi subdevices
  with the expected names (`amyx-test list`).
- **Format check**: the opened AMYboard `hw:` device reports exactly 44100/2ch/S16 in
  `/proc/asound/.../hw_params`, and the backend does no conversion (RtAudio
  `doConvertBuffer` false; SDL stream spec equals device spec). Anything else counts as
  a failure.
- **Audio loopback**: patch line out to line in, then play a sweep or MLS and record
  it with the RtAudio backend (split streams). Measure round-trip latency, THD+N and dropouts
  over a **12 h soak**. Also log the device feedback value to confirm there's no
  long-term drift.
- **MIDI**: echo tests on each rawmidi subdevice, SysEx sizes up to the 768 B WebMIDI
  limit noted in `amyboard.py`, and a timing-jitter measurement.
- **CV**: patch CV out to CV in, sweep notes over cable 2 and read them back,
  checking pitch linearity against calibration and gate timing.
- **Stress**: run all three streams at once with an 8-voice AMY patch playing and the
  OLED updating, and record the underrun counters and CPU load.
- Hook the parts that need hardware into the existing `tulip/amyboard/hwci` setup.

---

## 5. Phases & milestones

| Phase | Scope | Exit criteria |
|---|---|---|
| **0. Spike (1 wk)** | Descriptors only, with dummy audio (sine out to USB IN, USB OUT discarded). Check the DWC2 endpoint/FIFO budget (S32 vs S16), the TinyUSB version, and explicit vs implicit feedback on Linux 6.x. Minimal `amyx-test` (SDL open + meters) | On a v1.4 board: enumerates on Linux with CDC + UAC2 + MIDI all working ; SDL3 opens the AMYboard `hw:` device at 44100/S32 or S16 with no conversion and runs for 1 h without xruns |
| **0b. Phone host (s3ve3g)** | §4.4 checklist: OTG role via SM5502, enumeration through ChipIdea/EHCI-TT, `amyx-test` on armv7, injected-VBUS power | Phone enumerates the AMYboard as host while charging; playback-only and duplex run at 44100 frames/s through RtAudio (split streams) |
| **1. Audio path** ✅ (2026-11-28) | Ring buffers, AMY mix hook (amy PR), feedback loop, stats | Loopback runs clean for 12 h; latency measured and documented. **Done:** USB OUT → line out mixed with AMY (I2S read/write wrapped at link time, no amy change); ADC → IN; PCM9211 crystal is master; IN packets 44/45 steered by ring fill. Results: 1 h soak clean, 10 min stress clean (duplex + MIDI flood + REPL), restart test 20/20, playback-only clean. Latency (6×256 I2S DMA) is about 44 ms playback; that's the next step. |
| **1b. Multichannel + AMY FX** ✅ (2026-11-28) | §3.2b: 4 OUT / 2 IN (1-packet RX FIFO patch), USB channels as AMY audio-in sources, FX/mix to the DAC | 4 OUT / 2 IN streams clean for 1 h with RtAudio split streams; AMY effects audibly applied to OUT 3/4 via the loopback cable; FIFO budget read back from the registers **Done:**
- #3984 RX FIFO formula backported: 232/256 words read back from the hardware.
- OUT alt1 = 2 ch, alt2 = 4 ch (quad 0x33); IN alt1/alt2 = 2 ch (matching implicit FB). OUT 1/2 go dry to the DAC; OUT 3/4 go to AMY `AUDIO_EXT0/1` via `amy_set_external_input_buffer()` (`ch34='amy'|'dry'|'off'`, SysEx `zX A`); example `host/examples/ch34_fx.py`.
- Prefill raised to 224 at 64×4, because OUT is taken before the render, so playback is about 10.4 ms.
- Results: restart 6/6, 2↔4 ch alt switching ×40 with no stall, 10-min stress clean, LPF on ch 3/4 proven by spectrum; AMY load 0.25 with the FX patch.
- **Watch:** the first 1 h soak had 4 discontinuities in one second (t=3488 s) with all device counters at 0; the rerun was clean, cause unexplained.
- GP8413 auto-increments: one 4-byte write sets both channels (343 µs from MicroPython at 400 kHz, about 135 µs wire), so about 3–7 kHz two-channel CV for a native timer-paced writer (§3.4b); Fm+ unconfirmed. |
| **2. Multi-cable MIDI** ✅ (2026-11-28) | 3 cables, DIN thru, cable-aware gadget parser (amy PR) | Cable echo tests pass; WebMIDI editor still works in default mode. **Done:**
- 3 named ports (Synth/DIN/CV). The MIDI bulk EPs are serviced in the USB ISR, independent of the MicroPython scheduler and GC.
- AMY sees only cable 0, via link-time wraps of `tud_midi_n_*`, no amy change. Cable 1 ↔ TRS via UART1 with a TX task; `din_to_synth` off, `amy_to_din` on (stock).
- SysEx control `F0 00 03 45 'z' 'X' …`: I/S/R, B0 = ROM bootloader (via an RTC flag and an early `usb_init` check), B1 = boot the other OTA slot (the stock firmware kept in ota_1 as recovery).
- Results: TRS loop RTT 1.7 ms (p99 2.2), cable 2 echo 0.12 ms, AMY ping 0.8 ms, 1000/4000 B SysEx byte-exact; 120 s flood with audio duplex: 0 errors. The default descriptor is byte-identical.
- **Default-firmware bug for Phase 5:** with no host reader, a SysEx flood makes AMY's blocking `midi_out` hang the stock firmware (repro: about 300× `F0 00 03 45 7A 49 F7`). |
| **3. MIDI↔CV** ✅ (2026-11-28) | `cv_midi.c`, CV writer task, calibration, SysEx config | 1 V/oct accurate to ±3 cents over 5 octaves after calibration; gate latency < 2 ms **Done:**
- `cv_midi.c`: a single CV writer task (AMY `set_cv_out` routed through it too). Cable 2 → CV out maps pitch/gate/velocity/CC(14-bit)/pitch bend/aftertouch/clock; CV in → CC/pitch bend/note/gate; defaults CV1 = pitch, CV2 = gate, ch 1.
- `cv_read_task` runs every 2 ms in expander mode. 2-point calibration in NVS, saved only on explicit request (refused while streaming). Config via a text string, from Python or SysEx `zX C`. `amy_to_din` defaults off in expander mode.
- Results: 5-octave linearity 4.3 mV rms (ADS1015 readback only verifies about ±10 cents); gate RTT 2.1 ms avg, 0/400 lost; 10-min all-at-once soak with 0 errors.
- **User to do:** the meter procedure for ±3 cents (`cv_cal_ref`/`cv_calibrate`). |
| **4. Host tooling** ✅ (2026-11-28) | Full `amyx-test` (window + headless; RtAudio/RtMidi backends, SDL3 for comparison), `amyx_midi.c`/`amyx_rtaudio.cpp`/`amyx_rtmidi.cpp` reusable by the C++ target app, udev rules, docs | Fresh Linux box with no sound server: plug in, and a C++ program using RtAudio/RtMidi on ALSA opens audio and all 3 MIDI cables with no extra setup **Done:**
- `libamyx` (C++17, CMake package + pkg-config): discovery by role/serial; `Audio` (RtAudio split, hw:, exactly 44.1k S16, 2/4 ch, checked RT, /proc xruns); `MidiPort` (seq, rawmidi fallback); `Control` (typed SysEx client).
- `amyx-test` is now a thin client: info/stats/audio/cv/reboot/meter (independent ch 3/4)/loopback/monitor. `examples/amyx_play.cpp` is the C++ app template. `docs/usb_interface.md`. nura-builds APKBUILD with -dev/-doc, armv7 VM build + ctest passing.
- Results: 10-min 4-ch meter clean; app round trip 23.3 ms (128×2) / 20.3 ms (64×2); reboot + reconnect 2.8 s.
- **Open:**
  - ~~USB serial changes between builds~~ (fixed in 5a).
  - ~~SysEx replies have no request id~~ (fixed in 5a).
  - ~~din_to_synth/amy_to_din aren't settable via SysEx~~ (fixed in 5a: `M`).
  - IN alt stays 1 while OUT is alt 2 (harmless).
  - The APKBUILD `_commit` is a placeholder until a push. |
| **5a. Small expander fixes** ✅ (2026-11-28) | USB serial, request ids, MIDI routing over SysEx, CV writer pair write, CV-in calibration, `cv_out()` through the writer, ZLP guard check, 256-sample assumptions | Restart 6/6 (4 ch), 10-min 4-ch soak, MIDI TRS/CV gate loops, `ctl-stress`, default build descriptor byte-identical **Done:**
- USB serial: `mp_usbd_port_get_serial_number` hex-encoded an 8-byte buffer filled with the 6-byte factory MAC, so 2 bytes were uninitialized stack (…`cb3f`/`cc3f`/`cd3f`). The expander uses the 6 bytes only (`14c19f5d77ec`, same on two different builds). **The default firmware (and upstream MicroPython's esp32 port) has the same bug**; left unchanged there.
- SysEx request ids: optional `'@' id_hi id_lo` before `<cmd>`, echoed in the reply; `I` advertises `caps=rid,midi_route,cv_in_cal`. libamyx `Control` (0.5.0) uses ids, falls back to legacy on old firmware; `amyx-test ctl-stress` (2 and 4 clients, ~4700–7000 requests each, 0 wrong).
- SysEx `M` (`din_to_synth`/`amy_to_din`); libamyx `midi_routing_set()`, `amyx-test midi-route`.
- CV writer: one 4-byte write (reg 0x02, auto-increment) when both channels are pending: 216 µs vs 2 × 165 µs (−114 µs, 35 %) per note-on.
- CV-in 2-point calibration per input (NVS `amyx_cv/cal_in`, saved only by `C W`, refused while streaming): automatic via the loop cables (−4/+5 V, `C A`, `amyboard.cv_calibrate_in()`), manual (`C P`). Fit on the test board: gain 1.006/1.008, offset −6/+9 mV.
- `amyboard.cv_out()` goes through the writer in expander builds (calibrated; a cable-2 mapping wins, counted as `user_conflicts`).
- TinyUSB #3293 (dwc2 ZLP OUT reported as a full packet) does not apply: the bug came with the 0.18+ RX refactor (`if (byte_count != 0)` around the short-packet truncation); 0.17's vendored code truncates for bcnt = 0 too.
- 256-sample assumptions fixed: `amyboard.draw_waveform()`, `self_test.input_rms()` (unpacked a fixed 512 samples), `tulip.amy_set_external_input_buffer()` (fixed 1024 B, expander only). Left: `amy/amy/constants.py` `AMY_BLOCK_SIZE=256` (amy submodule; no on-device user found). |
| **4b part 1. Native firmware without AMY and MicroPython** ✅ (2026-11-29) | Standalone ESP-IDF app: own I2S (ESP32 slave to the PCM9211), native PCM9211/GP8413 init, own UART MIDI, TinyUSB glue without `mp_usbd` (CDC as console incl. the 1200-bps bootloader touch), the expander modules reused, OUT 3/4 = dry/off, smaller blocks for lower latency, USB ISR in IRAM if feasible; flashed to ota_0 with the stock firmware in ota_1 (B1) | Same test suite as the dev build (restart, 1 h 4-ch soak, stress, MIDI/CV loops, libamyx/amyx-test unchanged), lower playback latency **Done:**
- `firmware/`, standalone IDF, sharing `usb_audio`/`usb_midi`/`cv_midi`/the vendored TinyUSB with the dev build via `amyx_port.h` + block hooks; TinyUSB 0.17 from `micropython/lib/tinyusb`.
- Same caf0:4019 descriptors; CDC console; 1200-bps touch, B0/B1/R work.
- Default 32×4: device playback 5.8 ms (dev 10.9), analog RTT 17.8 ms; TRS RTT 1.08 ms; reboot reconnect 1.5 s.
- USB ISR in IRAM: 0 missed frames during NVS writes (flash ISR: 422/384). Audio still drops during flash *erases* (cache off), so `C W` stays refused while streaming.
- Restart 6/6, 1 h 4-ch soak and 10-min stress clean.
- Part 2 needs: an AMY render-one-block entry (likely a small amy change), AMY MIDI fed from cable 0, CV/coef hooks, PSRAM, the drums partition, probably 64×3/64×4, boot synth defaults. |
| **4b part 2. AMY back as a C library: optional, later** (deferred 2026-11-29; the user needs the board as an interface: audio/MIDI/CV + DSP slots) | AMY linked natively (no MicroPython) behind the part 1 block hook; default synth on cable 0; OUT 3/4 into AMY again | Parity with the dev build's AMY features **If picked up:** host AMY as one DSP slot type (render-one-block entry, ≥64-frame blocks, so about 9 ms device playback instead of 5.8 ms; 8 Juno voices + FX ≈ 67% at 64 frames), PSRAM for the drums partition, AMY MIDI from cable 0, `set_cv_out` via the CV writer. Until then, the stock MicroPython+AMY firmware in ota_1 (B1 / `amyx-test reboot other`) covers standalone-synth use. |
| **4c. DSP slot API** ✅ (2026-11-29) | Shared plain-C plugin ABI `dsp/amyx_dsp.h` (float busses ADC/USB OUT 1–4 → DAC/USB IN 1–2, CV in/out, params, host-provided mem/fast_mem, single-thread contract). Native firmware: slot host between `usb_audio_block_in/out`, core-0 worker option, MIDI/CV→param mapping via SysEx, per-slot cycle budget in `S`, auto-bypass, PSRAM arena. Host harness (host/): the same ABI on Linux for offline WAV, real-time and benchmark runs, so plugins are developed and measured on the host first. First plugins: esp-dsp-style biquad EQ, an MI (stmlib, MIT) reverb as the OUT 3/4 FX send. Research: `docs/esp32-audio-dsp-options.md` | Same plugin source builds for host and ESP unchanged; host and device outputs match (within float tolerance) for a test signal; reverb + EQ at 32×4 within budget, with 0 late blocks in a 10-min soak **Done:**
- **ESP:** `dsp/host_esp/` hosts 4 slots (inline ser/par on core 1, core-0 worker +1 block), with load-time admission (70% / 85%), auto-bypass with crossfade, a PSRAM 1 MB + SRAM 16 KB arena per slot, CC/NRPN/bend/CV → param maps, note/tempo forwarding, SysEx `D` (+ libamyx `dsp_*`, `amyx-test dsp`), `cap=dac` device compare, plugins + RT path in IRAM (flash raises worst blocks, e.g. reverb max 15→26%), and octal PSRAM on.
- **Host:** `host/dsp-host` (`amyx-dsp`: list/offline/realtime/bench --calib/check/compare), esp-lint (xtensa cross-build; flags soft-double, libm, 64-bit div, malloc, mutable globals, FMA contraction), settle and cost-over-time checks, and a logue v2 unit adapter (5 NTS-1 mkII units; all hard-code 48 kHz).
- **Plugins:** gain, biquad_eq, am_reverb (MIT, MI-derived).
- **Results:**
  - Parity: **bit-exact host ↔ board with `-ffp-contract=off`**. GCC's default FMA contraction caused up to 812 LSB on the reverb.
  - **`AMYX_DSP_STRICT_FP=1` is the default** (user decision), costing biquad_eq +21% and am_reverb +10% CPU.
  - Board cost at 32×4 (FMA): gain 0.5%, biquad_eq 6.0%, am_reverb 11.0%; the chain max is about 25%.
  - Restart 6/6 with slots loaded; 10-min soak clean; 742 config changes in 60 s with 0 glitches; MIDI/CV regression OK.
  - The host cost estimate is good to about ±35% (calib from on-device kernel cycles).
- **Open:** a rings resonator, the ESP-side logue port (symbol prefixing), and a struct/multichannel biquad calibration kernel. |
| **4d step 1. logue units compiled into the firmware** ✅ (2026-11-29) | A portable logue SDK v2 adapter shared by host and ESP. Each unit is compiled from source for Xtensa with a symbol prefix per unit and instance (static solution to logue's singleton globals), registered like any plugin, IRAM-placed. SDK and unit sources are fetched at pinned commits, not vendored. | The 5 host-proven units (waves, pluck, delfx-simple, delfx-filter, revfx-tmpl) run on the board within budget at 32×4, incl. two instances of one unit; host/board parity with strict FP; 48 kHz assumptions handled (retune/flag) **Done:**
- `dsp/logue/`: a portable C99 adapter + `amyx_logue_build()` (`ld -r` + objcopy per-instance symbol prefix `lgu_<unit>_<k>_`, generated descriptors), `logue.list`, `fetch.sh` (pinned commits, gitignored `src/`), NOTICE.
- Each instance's state is snapshotted at first init and restored at every init, with a per-instance noise reseed, so reloads start from the boot state.
- Native integration (`AMYX_LOGUE`, IRAM). Slot host: PSRAM arena sized from `mem_req` (6 MB first-fit) + 64 KB SRAM, 8 slots, per-slot MIDI channel filter.
- Board at 32×4: waves 9%, pluck 9%, delfx_simple 3%, delfx_filter 7.4%, revfx_tmpl 1%; all 6 together 51% mean. **All 6 instances bit-exact host ↔ board**, including two waves at once and pluck reloads; 10-min soak and restart 6/6 clean.
- DIRAM 67% (112 KB free). 48 kHz units: oscillators retuned, fx flagged.
- **Open:** denormals in the delay units' silence tails. |
| **4d step 2. Runtime-loadable plugins (option, later)** | **Goal:** load amyx_dsp plugins, and Korg logue SDK v2 units built from source for Xtensa through the logue adapter, at runtime without reflashing. **How:**
- Espressif's ELF loader (`esp-iot-solution/components/elf_loader`; supports the ESP32-S3, incl. running ELF from PSRAM via the cache MMU, with a dlopen-style API). Each load gets its own `.data`/`.bss`, so singleton logue units can run as several instances without symbol prefixing.
- A plugin store (a flash partition or a littlefs dir) with upload via SysEx/libamyx (`amyx-test dsp upload`), plus a manifest/ABI check (amyx_dsp API version, category, mem needs).
- The host toolchain: the `amyx-dsp` / esp-lint flow emits the loadable ELF, using the same sources as the host `.so`.

**Risks:**
- No memory protection: a faulty plugin can crash the board (UART/B1 recovery).
- Code in PSRAM or flash raises worst-case blocks (+66% measured from flash), so hot code wants IRAM, which is scarce.
- No flash writes while streaming (uploads only when idle).
- The ELF loader's maturity.
- logue units hard-code 48 kHz (retune or flag). | A logue modfx/revfx unit and an own plugin built for Xtensa, uploaded and loaded twice as separate instances, run within budget at 32×4; upload refused while streaming; a crashing test plugin is recoverable. Measure the PSRAM vs IRAM execution cost. |
| **4e. 48 kHz mode: ESP32-S3 as I2S master** ✅ steps 1+2 (2026-11-29) | **Why:** the codec clock is a 22.5792 MHz SM77H oscillator (T1) on the PCM9211 XTI pin (512 × 44.1 kHz), so 48 kHz can't be derived from it; the user chose option B over swapping the oscillator.

**Step 1, 48 kHz playback:**
- The PCM9211 stops driving BCLK/LRCK (MPIO_C as inputs / hi-Z), and the ESP drives BCLK (IO8) and LRCK (IO2) from its PLL (fractional divider, no APLL on the S3).
- The PCM5101A runs from BCK through its own PLL.
- UAC2 at 48 kHz (48/49-frame packets), steering/prefill/plugins at sample_rate 48000; logue units then run natively.
- IN stream: cap=dac / loopback / silence (the ADC is asynchronous at 44.1 kHz).

**Step 2:** ADC capture at 48 kHz, via an ASRC on the ESP or a PCM9211 ADC slave mode if one exists.

**Optional:** one UAC2 clock with both rates; SET_CUR switches between PCM9211-master 44.1 and ESP-master 48.

**Watch:** BCLK jitter vs THD+N; S/PDIF out (the DIT is clocked from XTI) at 48 kHz; the FIFO budget at 49-frame packets (4/2 ≈ 241 of 256 words). | Step 1: 48 kHz playback clean for a 10 min soak, restart 6/6; THD+N and noise floor at 48 kHz measured and compared with 44.1 kHz crystal mode; host tooling rate-configurable. Step 2: ADC capture at 48 kHz with documented quality and latency. **Done:**
- Datasheet (TI SBAS495D): `6Dh=0x0E` puts SCKO/BCK/LRCK in Hi-Z, `42h=0x04` makes the ADC a slave from AUXIN1 (the ESP's clocks), `61h=0x10` clocks the DIT from AUXIN1 at 256 fs.
- The ESP is the master: MCLK 12.288 MHz = 160 MHz/(13+1/48), BCLK 64 fs; steering within −23…+44 ppm against the host.
- **The ADC is synchronous at 48k too**, so step 2 needs no ASRC.
- UAC2 47/48/49-frame packets, FIFO 241/256 words; the `I` reply reports `rate=`; host tooling is rate-aware.
- Results: 10-min 4-ch soak clean, restart 6/6; six logue units + EQ at 54%; logue units native (waves 439.97 Hz; pluck no longer 147 cents flat as at 44.1k).
- Quality through the analog loop: **48k THD+N −63.5 dB / noise −91.9 dBFS vs 44.1k −63.6 / −91.0**, so no visible jitter sidebands.
- **48 kHz is the default** (user decision); 44.1k stays as a build option, byte-identical to before.
- **S/PDIF out verified at 48k (2026-12-01):** the DIT mirrors the DAC; a Scarlett 18i20 locks to it (clock source S/PDIF, Sync Locked), level exact (-12 dBFS tone), THD+N -84 dB, idle data noise about -90 dBFS RMS (to check: dither or a routed input), one phase step 1.1 s after playback start (likely the USB OUT start adjustment, not S/PDIF).
- **Open:** a DAC-only measurement via the Scarlett (optional); runtime switching of both rates via one UAC2 clock (optional). |
| **4f. MI-based plugins: macro oscillator (Plaits) and modal resonator (Rings)** ✅ (2026-11-29; modal_res headroom pending) | Native `amyx_dsp` plugins from Mutable Instruments' MIT code (pichenettes/eurorack + stmlib), fetched at pinned commits like the logue sources (NOTICE, not vendored), with no MI trademarks in plugin names (e.g. `macro_osc`, `modal_res`). They use the full I/O that logue can't offer:
- **Plaits:** all models and params; V/oct via notes; timbre/morph/FM modulation from CV in 1/2 or MIDI; trigger/level from note-on/velocity; main/aux → DAC L/R or USB IN.
- **Rings:** structure/brightness/damping/position/frequency/model/polyphony; exciter from ADC or USB OUT; strum from notes/triggers; odd/even → stereo.

48 kHz native (MI's own rate); sub-block handling for MI's internal block sizes inside our 32-frame blocks; developed host-first with `amyx-dsp` (check, esp-lint, bench). Optional quick comparison: an existing logue port (e.g. eurorack-prologue) through the logue adapter. | Both pass `amyx-dsp check` and esp-lint (no FAIL); board budget at 48k/32 measured (inline or core-0 worker), with a soak clean; host↔board parity bit-exact with strict FP; CV/MIDI modulation and the Rings audio exciter demonstrated on the board **Done:**
- `dsp/mi/`: eurorack f4cfa76 + stmlib e3bd7c9 (MIT, fetched, NOTICE); `macro_osc` (24 models) and `modal_res` (6 models, poly 1/2/4).
- Per-instance pipeline (prefix + boot snapshot); 16-frame chunk FIFO (+0.33 ms); native 48 kHz.
- CV → timbre/morph and the Rings exciter (ADC, USB 3/4, internal) demonstrated on the board.
- **Bit-exact host ↔ board** for all macro_osc models tried (ping/gate) and for modal_res poly 1/4 internal exciter. USB 3/4 exciter runs differ only in blocks with worker misses.
- Board cost at 48k/32 (MI in flash):
  - macro_osc 19–28% mean inline, string max 50%;
  - modal_res 61% mean on the core-0 worker, peaks 68–82% against the 85% limit, so 1–2 misses per 3 s run → optimisation next.
- **Big caches (32 KB I + 64 KB D) are now the native default** ("until we run out of heap"; heap about 104 → 52 KB free), and each build dir gets its own sdkconfig.
- The usb_midi task stack is 12 KB (plugin init on load overflowed 4 KB).
- Host estimates are about 2× low for MI (flash/PSRAM effects). |
| **4g. Per-plugin cost profiles and defaults** ✅ (2026-11-29) | Measure every plugin under realistic conditions on the board and derive per-plugin defaults instead of relying on the 16-block noise estimate.
- **Profile table** per build configuration: `dsp/profiles/esp32s3_<rate>_<block>x<dma>.txt`, one line per plugin, compiled into the firmware registry:
  `<plugin> mean=<cyc> p99=<cyc> sp99=<cyc> max=<cyc> core=<0|1> wdelay=<1|2> [heavy] [spike=<cyc> spike]`
- **Runner** (`amyx-dsp profile <plugin>|--all [--write|--check]`, `amyx-test dsp profile`): plays a 4-ch USB stream and a category stimulus script (fx/osc/util) while the board reports per-slot stats (D H). Each script has a **typical** phase (0–30 s: occasional param tweaks, a preset every 10 s, normal note density) and a **stress** phase (30–60 s: full sweeps, every model, bursts, reset). Profiling loads use `D A … measure=1` (admission ignores the profile). `--write` merges into the file; global options are restored.
- **Placement policy (option B, user decision):** core/wdelay from the typical-phase p99 (≤ 50 % inline, ≤ 70 % wdelay=1, else wdelay=2), and each placement must also pass admission on the stress p99 `sp99` (inline ≤ 70 %, wdelay=1 ≤ 85 %, wdelay=2 ≤ 100 %). `heavy` if sp99 > 90 % or misses at wdelay=2; `spike` if max > 100 %.
- **Firmware:** admission = max(sp99 or p99, noise estimate); `D A` without `--core` follows the profile; effective worker wdelay = max over loaded worker slots (auto); `D L` shows the profile. `--check` warns at > 15 % (sp99 25 %) regression.
- **API v4 background preparation** (`background()`, `swap_blocks`, `swap_stats`): macro_osc (three six-op engine objects, warm-up chunks, swap 32 blocks), modal_res (shadow Part, swap 96 blocks, 32-frame fade); the logue adapter coalesces note-ons per block.
- **Result v2 (48k/32x4):** every plugin inline except modal_res_0 (worker wdelay=2, heavy). biquad_eq 41/56 %, am_reverb 38/46 %, macro_osc 33/38 % (max 54 %, no spike), pluck max 52 %.
- **Per-plugin FP modes (2026-12):** `dsp/fp_modes.txt` (read by both builds through `fp_modes.cmake`): fast for biquad_eq, macro_osc, modal_res, pluck, revfx_tmpl; contract for am_reverb, waves, delfx_simple, delfx_filter, gain and the default (new plugins) and shared code. From the board's FP-mode measurement: every valid compare config was inaudible (null/spectral), CPU mean −8 to −20 % vs strict. `AMYX_DSP_FP_MODE=strict` forces strict everywhere for host↔board parity tests (compare, `D T`, `amyx-dsp trender`); the profile table must be re-measured on the table build.
- **Accepted:** late swaps under overload (modal_res stress: 3–4 of ~30; the bg task can be starved ~0.8 s). A late swap only delays the change; host/board parity differs only then. No CPU guarantee for the bg task (it would cost audio headroom).
- **Board reset fix:** an overloaded worker starved cv_read_task → I2C timeout → FSM-reset ISR storm → interrupt WDT. The worker yields after 4 ms busy; I2C timeouts are 50 ms.
- **CV modulation (osc stimulus):** through the real path (CV out 1 → loop cable → CV in 1, `D M src=cv0` maps); typical: a 0.7 Hz sine on a continuous param; stress: CV on the model param (step crossings → background swaps), CV-driven pitch/FM, saw/square/S&H/50 Hz shapes at 500 updates/s. macro_osc: ~260 CV-driven swaps per stress phase, 0 late, max 64 %, stays inline; logue units barely change. Host offline/bench/check model the same CV. | A profile for all 11 plugins at 48k/32x4, written by the runner; loads without `--core` pick the profile defaults; admission and auto-wdelay verified; no resets under overload |
| **4h. Per-plugin LV2 builds (Linux, Zynthian)** | Compile **each `amyx_dsp` plugin as its own LV2 plugin** (one bundle per plugin: a generated C wrapper + TTL), so the board's plugins run unchanged on Linux hosts, primarily zynthian-ui (Qt6 port, `~/bastel/github/zynthian-ui`; upstream guide `.claude/skills/zynthian-lv2-plugin/`), also jalv/Carla/Ardour.
- **Zynthian hosting facts** (from the zynthian-ui qt6-port session):
  - each instance is its own `jalv` process with a JACK client, so per-process globals are fine (the logue singleton issue disappears);
  - **provided:** URID, options (rate, nominal/max block), worker, state, log, `time:Position`, MIDI atoms, LV2 presets;
  - **not usable:** CV ports (not routed by chains); latency is reported but not compensated;
  - the block size is the JACK period (variable under PipeWire); both 44.1 and 48 kHz occur; buffers may be in-place; `instantiate`/`activate` must be fast (the UI times out).
- **API v5 (optional fields, both hosts):**
  - `get_param(mem, index)`, so the generator can turn `load_preset()` into `pset:Preset` files with port values, and so state/snapshots and preset changes keep the host's controls in sync;
  - `bus_in`/`bus_out` masks, so each bundle gets the right ports (osc: MIDI in → stereo out; fx: stereo in → stereo out) and Zynthian picks the right engine type;
  - an optional per-param `group` (page name), for `pg:group` pages of up to 4 controls;
  - optionally `latency` (frames).
- **Wrapper (`host/lv2/`, shared C source compiled once per plugin with the descriptor linked in):**
  - `instantiate` = `mem_req` + zeroed aligned alloc + `init(rate, max_block)` from the options; chunk host buffers to `max_block`; split at event frames;
  - copy inputs to scratch first (in-place safe), then pre-fill the dry outputs as on the board;
  - control ports → `set_param` on change; MIDI atoms → `note_on/off`, `pitch_bend` (a bend-range port), `midi`; `time:Position` → `tempo`;
  - `background()` → the LV2 worker (synchronous when the host renders offline); state via ports (+ `state:interface` if needed);
  - CV: plain control ports (hidden or omitted in the Zynthian TTL).
- **TTL generator** (`amyx-dsp lv2 --out <dir> [plugin…]`): from the descriptor: symbols (our `[a-z0-9_]` names are valid LV2 symbols), ranges, units (`units:`), `pprops:logarithmic`, `lv2:integer` + `lv2:enumeration` with scale points from `param_str`, `pg:group` pages, the LV2 class from the category (osc → `OscillatorPlugin`/`InstrumentPlugin`, revfx → `ReverbPlugin`, delfx → `DelayPlugin`, masterfx/EQ → `EQPlugin`, modfx → `ModulatorPlugin`/`FilterPlugin`), designations where they fit (biquad_eq: `param:cutoffFrequency`/`resonance`, `lv2:enabled` bypass), presets as `pset:Preset` + `pset:bank`.
- **Build:** native per plugin, strict FP (bit-identical with the board apart from swap timing); x86_64 + aarch64 (nura-builds / Debian arm64 packaging later); logue units and MI sources staged as now (not vendored).
- **Widgets:** handed to the zynthian-ui **plugin-widgets** session. It writes **zynwidgets declarations** (github.com/hjanetzek/zynwidgets): one Python declaration per plugin, shipped as a separate `<plugin>-zyngui.lv2` bundle (`zyngui:widget`), rendered natively by both the upstream Tk UI and the Qt UI. Planned: an EQ curve with draggable band handles, a model browser with descriptions and per-model macro labels, meters. This phase provides the ports and data below; send it the bundle paths when they exist.
- **TTL conventions (from plugin-widgets), binding for the generator:**
  - **stable symbols and port indices forever:** never reorder or reuse; new ports and enum values are appended at the end. Port order = display order;
  - one `pg:group` per logical block with a readable `rdfs:label` ("Band 1", "Reverb", "Model"), **≤ 4 controls per group** (a Zynthian page = 4 encoders), bigger blocks split into "X 1"/"X 2"; labels ≤ 10 characters;
  - every control: full min/max/default, `units:unit` (hz, db, ms, pc), `pprops:logarithmic` on frequencies/times, `lv2:integer` + `lv2:enumeration` + scale points for every choice, `lv2:toggled` for switches; ports that edit internal state get `pprops:notAutomatic`; internal state beyond ports goes through LV2 State;
  - **meters on every plugin, computed by the wrapper** (no plugin change): output control ports `mon_in_l/r`, `mon_out_l/r`, peak dBFS -60..+6 with ~300 ms hold/decay, in a final "Meters" group (never mixed with inputs); `mon_gr` for gain reduction where it exists;
  - **biquad_eq:** symbols `band<N>_type|freq|gain|q` (N = 1..4; `type` a stable enum; optional `band<N>_on`), one group per band, `out_gain` if present. The widget computes the response curve itself, so **the spec must state the DSP's exact filter formulas** (e.g. RBJ cookbook, shelf slope, Q convention, rate handling); if they deviate, the wrapper exports normalised coefficients `mon_band<N>_b0..a2` instead;
  - **macro_osc / modal_res:** one `model` port (integer enumeration 0..N-1, short labels, stable forever); a **`models.json`** in the plugin bundle (`value`, `name`, `short`, `desc`, and `params` giving the per-model meaning of harmonics/timbre/morph); macro ports `harmonics`, `timbre`, `morph` (0..1) plus level/decay/… as needed; modal_res polyphony an enumeration 1/2/4; one MIDI atom input; stereo out as `pg:StereoGroup`; optional `mon_model_active` (the swapped-in model, since v4 swaps lag the port) and `mon_note`/`mon_gate`;
  - **plugin classes:** `lv2:EQPlugin`, `lv2:ReverbPlugin`, `lv2:InstrumentPlugin` (macro_osc, modal_res).
  - **To decide during implementation:** where the LV2 symbols come from. Either rename plugin params to these conventions (they're also the board's SysEx names, so do it before anything depends on them) or keep a per-plugin symbol map in the generator. Prefer renaming now, while nothing external uses the names.
- **Order:** API v5 + wrapper + generator → biquad_eq, am_reverb, macro_osc first → jalv/`lv2lint` → zynthian-ui → all plugins. | Each plugin is an `lv2lint`-clean bundle; jalv runs biquad_eq, am_reverb and macro_osc at 44.1/48 kHz with variable block sizes, presets and state; offline output matches `amyx-dsp offline` bit-exactly; the three show up and work in zynthian-ui (engine type, pages, selectors, presets) |
| **4i. Voice-parallel rendering across both cores (API v6, optional)** | Today the unit of parallelism is the slot: one `process()` per block on one core (inline core 1 or worker core 0, +1–2 blocks). Polyphony is internal (modal_res polyphony 1/2/4 loops inside one `process()`, sp99 102 %). `background()` only prepares state; `mode=par` is signal routing, not multicore. Add an optional split so one polyphonic plugin can use both cores **in the same block, without added latency**.
- **API v6 (optional fields; plugins without them are unchanged):**
  - `num_parts(mem)`: independent parts this block (e.g. active voices), ≤ a declared `max_parts`;
  - `process_part(mem, io, part, scratch)`: renders one part into private scratch buffers, touching only that part's state (no shared writes);
  - `process_mix(mem, io, scratch[], n)`: sums the parts in a fixed order and runs any shared stage (post-processing, reverb);
  - note handling and voice allocation stay serial, between blocks, as now; `mem_req` covers per-part scratch.
- **Board (slot host):** in the same block, core 1 renders some parts and the worker on core 0 the rest; a barrier, then `process_mix` on core 1. Admission budgets per core (from per-part profiles). The cross-core sync costs a few µs against a ~667 µs block (48k/32). The worker's existing jobs (wdelay slots) and the bg task share core 0, so they need a priority/ordering rule.
- **Hosts (harness, LV2):** call the parts serially, so output stays **bit-exact** (each part renders the same way; the mix sums in a fixed order). An optional LV2/host thread pool is possible later; not needed for parity.
- **First plugin: modal_res**, whose 2/4 voices are independent `Part`s internally (check Rings' `Part`/string-synth internals for shared state, e.g. the shared reverb and the strummer). Expected: up to ~2× for that plugin minus sync and the serial mix, moving it from heavy to inline-comfortable. macro_osc is mono (nothing to split unless a paraphonic mode comes); logue units are monophonic singletons.
- **FP modes:** the parts compile with the plugin's `fp_modes.txt` mode (modal_res: fast); split on/off and host part threads stay bit-exact in every mode (the same objects render either way), host↔board parity needs `AMYX_DSP_FP_MODE=strict` builds on both sides.
- **Profiles:** per-part cost lines in the profile table so placement and admission can split the budget. | modal_res at polyphony 4 runs split across both cores in the same block with no added latency, sp99 per core well under the limits, 0 misses in the stress phase; bit-exact host/LV2/board parity; unchanged behaviour for plugins without v6 |
| **4j. Standalone widget runner (Python Qt/QML) for host and board plugins** | One desktop app that shows the zynwidgets UIs (the same declarations zynthian uses) and controls the AMYboard DSP plugins both as **host LV2 instances** and **on the ESP32 board**. Parameter names = LV2 symbols = the board's SysEx names, so one parameter model serves both.
- **zynwidgets side (plugin-widgets session, its repo):** an official `zynwidgets.standalone` module: a `ParamModel` spec (get/set by symbol, port info: range/toggle/integer/log/enum labels/groups, monitors, plugin URI, bundle dir) mapped to the duck-typed processor/zctrl/control objects zynwidgets uses (`testing.py` already fakes them); `WidgetPage.qml` (a themed DeclView, QML module `ZynWidgets 1.0`); theme token sets; hooks `zw.set_sample_rate(r)` and a `models.json`/plugin-file resolver; a demo runner; docs. **PySide6, Qt ≥ 6.8**; QML imports QtQuick, QtQuick.Shapes, ZynWidgets only.
- **Our side (`host/ui/`):**
  - app shell: instance list, add/remove, backend per instance, presets (LV2 psets / board `D K`), a widget page per instance, CPU/status line;
  - **LV2 backend:** one `jalv` per instance (as zynthian) controlled via stdin (set/get controls, presets, monitors), or a small lilv host; meters and `mon_*` from output ports; the sample rate from JACK/PipeWire;
  - **board backend:** SysEx over USB MIDI (libamyx Python bindings or the documented protocol via RtMidi): `D A` load (core/split), `D V` set, `D G`/`D P` values, labels and output params (`model_active`), `D S`/`D H` CPU, `D K` presets; port info from `D P` (or the generated TTL); rate from `I`; models.json from the local tree;
  - **board meters:** a small firmware addition (per-slot output peak/hold, e.g. in `D S` or a `D M`-free poll command) so `mon_out_l/r` work for board slots too;
  - `host.note()` from pad widgets routed to the instance's MIDI (jalv atom / board synth cable).
- **Order:** spec from plugin-widgets → app shell + board backend against `testing` fakes → LV2 backend → firmware meters → both together on biquad_eq, am_reverb, macro_osc, modal_res. | The four plugins' widgets work in one app, each instance switchable between host LV2 and board, values and monitors (incl. `model_active`, meters) live, presets load; the same declarations run unchanged in zynthian |
| **4k. External clock: lock to the ODROID-N2's MCLK (one clock domain with its CS42448)** | The AMYboard (on the N2's USB) runs frequency-locked to the N2's audio clock, so the CS42448 (8-slot TDM from the N2) and the AMYboard share one clock domain under jack2. Facts from the odroid-n2 session (verified in `clk_summary`): MCLK **24.576 MHz = 512 fs @ 48 kHz** (`mpll2` 294.909637 MHz → /12 = 24.575804 MHz, −8 ppm; a fractional MPLL, no other user), on **J7 pin 4** (GPIOA_0, `mclk0_a`), **3.3 V CMOS, not 5 V tolerant**; the CS42448 runs 48 kHz `dsp_a` 8×32 bit (SCLK 12.288 MHz), the N2 is master of MCLK/SCLK/FS; jackd holds the PCM from boot but **restarts cause MCLK gaps of 1–3 s** (period switch 64↔256, USB network unplug, watchdog); whether MCLK stops with the PCM closed is unverified.
- **Hardware mod:** remove the 22.5792 MHz oscillator module (SM77H) on the PCM9211's XTI; feed the N2's MCLK through a buffer next to the PCM9211 (e.g. 74LVC1G125/1G17, ~33 Ω series at the source), ground wire alongside; keep the footprint for reverting. Check the PCM9211 datasheet for XTI as an external clock input (level, 24.576 MHz, register settings).
- **Firmware: a clock mode "external XTI, 48 kHz"**: the PCM9211 is the I2S master from XTI (BCK/LRCK/SCKO), the ESP is an I2S slave, the PCM5101A takes its clock from the bus, the ADC and DIR run from XTI. Topologically the existing 44.1 kHz build (PCM9211 master), at 24.576 MHz / 48 kHz. Build option plus `I`/`D L` reporting.
- **Clock loss:** detect a missing I2S clock (DMA timeout); keep USB alive (nominal IN packets of silence, so the host's UAC2 stream and jackd's USB side don't break); mute the DSP slots; resync cleanly when MCLK returns; count gaps in `S`. Optional later: fall back to the ESP's own clock while MCLK is missing.
- **USB:** with implicit feedback the host follows the board, so once locked, the AMYboard's UAC2 streams run at the N2's exact rate.
- **jack2 on the N2:** first `zita-a2j`/`zita-j2a` for the AMYboard (the resampling ratio stays ~1.0 on a locked clock, no drift, some latency); later possibly both cards as one ALSA device (no resampling; risky at 64-frame periods because the USB side's timing follows 1 ms / 125 µs packets and the two cards' period interrupts aren't in phase).
- **Jitter:** `mpll2` is fractional; measure the ADC/DAC THD+N and noise floor with the Scarlett before/after (the ESP's own MCLK is also a fractional divider). | The board runs from the N2's MCLK; zita reports a ratio of 1.0 without drift over hours; the AMYboard's USB IN follows 48.000 kHz relative to the CS42448; jackd restarts (MCLK gaps) are survived without a reset or a broken USB stream; THD+N and noise floor not worse than the ESP-clocked build |
| **4l. CV on the line outputs (DC-coupled, audio-rate CV)** | The line outputs are DC-coupled (PCM5101A ground-centred outputs → TL074 OUT3/OUT4 → 100 Ω → jack; no coupling capacitors), so they can carry CV: about ±5 V in the DIP switches' Eurorack mode, from DC to audio rate. The line inputs are AC-coupled (electrolytic caps before the PCM9211 ADC, plus its digital high-pass), so not usable for DC CV (audio-rate modulation only).
- **Routing option "CV on line out"**, per channel: line out L/R carries audio (default) or CV. Sources: a DSP slot's `cv_out`, a CV MIDI map (pitch/gate/CC as for CV out 1/2 today), or a slot writing volts straight to the DAC bus at audio rate. The CV writer path for the GP8413 outs stays as is.
- **Calibration**, per channel and per range (the firmware can't read the DIP switches, so a range is selected explicitly; Eurorack mode is the main case), stored in NVS like the CV-in calibration (RAM until written):
  1. **automatic with a loop cable** line out L/R → CV in 1/2: output a few digital levels (e.g. −80 %, 0, +80 % FS), average many calibrated CV-in readings per point (the ADS1015's ~5 mV step needs averaging; accuracy is bounded by the CV-in calibration), fit gain and offset;
  2. **manual with a multimeter** (like `C K`): output nominal −4 V / +4 V, enter the readings;
  3. optionally fine-tune the 1 V/oct scaling by ear/tuner.
  Calibrate warm (TL074/resistor temperature drift). The PCM5101A's auto-mute on long digital zero is harmless (0 V).
- **Interfaces:** SysEx `C`-style commands for line-out calibration and routing, documented in `docs/usb_interface.md`; libamyx and `amyx-test cv lo-cal` (guided); CV-out status in `amyx_ui`. | Output error < ~1 mV over ±5 V after calibration (multimeter); 1 V/oct pitch over 5 octaves within ~1 cent; audio default unchanged; calibration survives reboot |
| **4b (overall)** | §3.6: strip MicroPython and the Python layer; standalone ESP-IDF (or AMY Arduino) app with TinyUSB glue, native codec/CV init, SysEx config; port the expander C modules unchanged | Native build passes the same amyx-test playback/soak/stress tests and CV tests as the dev build, with equal or better latency |
| **5. Hardening/release** | Verify the default-firmware PCM9211 change on hardware (`0x6B = 0x22` at boot, `spdif_in()` switching; commit 313a258f, postponed until the expander work is done); hwci tests, soak tests, v1.5 re-validation (CV calibration), docs in `docs/usb_interface.md`, amyboardweb toggle for the mode | Ships via the normal continuous AMYboard release on `main` |

---

## 6. Open questions / risks

1. **DWC2 endpoint/FIFO budget (resolved in Phase 0).** It fits only with implicit
   feedback and S16, at 215 of 256 FIFO words. Dropping CDC in expander mode, with the
   REPL over a SysEx tunnel instead, remains the escape hatch if we need 24-bit or an
   explicit feedback EP.
2. **Deferred option: expander mode without CDC, with the REPL over MIDI.** Not planned
   for Phases 0–2, where CDC stays as an independent console for USB debugging, and the
   default firmware mode (CDC + MIDI, no audio) serves as "dev mode".
   - **What it frees:** 2 IN EPs (CDC notif and data) and 18 FIFO words. That makes room
     for an **explicit feedback EP**, so playback no longer depends on capture. S16 with
     explicit FB uses 198 of 256 words.
   - **What it doesn't buy:** 24-bit/S32. TinyUSB reserves RX FIFO space for 2 of the
     largest OUT packets, so S32 needs 336 words. It would fit only with an additional
     patch to `calc_grxfsiz` that reserves 1 packet (244 words), which is untested and
     risky for iso OUT.
   - **Cost:**
     - REPL bytes travel as 7-bit SysEx on a dedicated MIDI cable ("AMYboard REPL"),
       because raw 8-bit bytes only survive ALSA rawmidi, not CoreMIDI, Windows or
       WebMIDI.
     - Firmware: the cable-aware MIDI demux from Phase 2 must feed that cable into
       MicroPython's stdin ring, including Ctrl-C keyboard interrupts.
     - Host: `amyx-test repl` has to bridge the tunnel to a pty, so `mpremote` and
       `picocom` keep working.
     - The 1200-bps bootloader touch is replaced by a SysEx "reboot to bootloader"
       command (`machine.bootloader()`).
   - **Bonus:** a browser REPL over WebMIDI on amyboard.com.
   - **Revisit if:** playback-only use without a running capture stream matters, a host
     handles implicit feedback badly, or 24-bit becomes worth the RX FIFO patch.
   - **Regardless of this decision**, the SysEx control channel (§2.2, §3.4) must include
     "reboot to default mode" and "reboot to bootloader", so a board in expander mode is
     always recoverable without the REPL.
3. **Single ALSA client (decided).** Only one process can use the expander at a time.
   That's fine for the target program. If multiple clients are needed later, add a
   PipeWire profile: its default graph rate is 48 kHz, so it would need 44100 in
   `default.clock.allowed-rates` to avoid resampling. SDL3's ALSA backend sets the
   latency floor. **Measured 2026-11-27 (desktop, AMYboard, SDL 3.4.20):**
   - SDL3 always uses exactly 2 periods and polls availability with 1–5 ms sleeps
     instead of waiting for period wakeups.
   - The **smallest clean period is 384 frames** (8.7 ms; 512 frames for margin). At
     256 frames (one AMY block) it loses data even capture-only, and SCHED_FIFO on SDL's
     audio threads reduces the loss without fixing it.
   - A plain alsa-lib blocking duplex loop on the same device is clean at 256×2, 128×2
     and 64×2.
   - **So: target program settings are 384–512 frames, with separate buffers per
     callback thread. If the target needs ≤256 frames, the fallback is a thin
     direct-alsa-lib backend behind the same API.** Re-measure on the phone (Cortex-A7)
     in Phase 0b.
4. **SDL3 device selection on ALSA (resolved).** SDL3's enumerated names open as
   `sysdefault:CARD=…,DEV=…`, which alsa-lib 1.2.16 rejects, and they're not `hw:` anyway.
   Use the `SDL_HINT_AUDIO_ALSA_DEFAULT_{,PLAYBACK_,RECORDING_}DEVICE` hints, set to
   `hw:CARD=<id>,DEV=0` (route (b)). Original note: it was unverified whether SDL3's ALSA
   enumeration lists the card's `hw:` device, and which default-device hint the pinned
   SDL3
   version honours. The Phase 0 spike must confirm one of the two routes in §4.1.
5. **CPU headroom.** USB iso servicing and ring copies run alongside AMY rendering on
   the same cores. Should expander mode cap AMY's polyphony?
6. **I2C contention** between the OLED flush, CV reads and CV writes. The writer task
   plus the existing background I2C queue (`i2c_bg_task`) should be enough, but this
   needs measuring under load.
7. **CV in resolution.** The bench calibration gives raw = 20080 + 2003·V, which is about
   125 real 12-bit LSB per volt (about 8 mV/LSB, or about 10 LSB per semitone). That's
   enough for CV→note quantization, but it needs hysteresis against noise, and inputs
   above +6.3 V clip.
8. **Mode UX on Windows (non-target for expander mode; this only concerns not breaking
   the default mode).** A new PID means a fresh driver binding. Keep the IAD layout
   identical in style to today's descriptor to avoid the "shows up only as a sound
   card" problem.
9. **AMY submodule changes** (audio-out mix hook, cable-aware USB MIDI, UART thru flag)
   have to follow the AMY PR → test → merge → pin flow in `CLAUDE.md`, including
   refreshing `amy_kwmap.h` and the refdocs when the pin moves.
10. **Deferred track: AMYboard as USB *host* (`usb_mode('host')`).** Investigated
    2026-11-27. Not needed for the phone (topology A). It's useful later for plugging
    class-compliant USB MIDI controllers straight into the AMYboard.
    - **Hardware (v1.4):** the USB-C port is sink-only. CC has Rd (R52/R53), VBUS runs
      through FB3 → D14 into VPWR with no switch, and there's no VBUS sense or ESD on
      D+/D−. Host mode works only with **external 5 V on VBUS** (Eurorack power + OTG
      adapter + powered hub). A proper fix would be a PCB change: a VBUS load switch,
      sense and ESD.
    - **Firmware:**
      - Reuse the MIDI part of Tulip's `tulip/esp32s3/usb_host.c` (ESP-IDF usb_host,
        one MIDI device, bulk). The role is chosen per boot: TinyUSB 0.17's dwc2 has no
        `dcd_deinit`, so the device stack can't be released at runtime.
      - In host mode the REPL moves to UART0 on the `HOST` header (IO43/44).
      - MIDI-host MVP: about 3–5 days. USB *audio* host: 1–2+ weeks and high risk; defer.
11. **TinyUSB backports and robustness (research 2026-11-28).** Keep the vendored 0.17
    files and backport; don't bump. MicroPython's newest TinyUSB 0.21 still lacks
    these, and a bump brings API breaks. In priority order:
    1. #3984 RX FIFO sizing (§3.2b).
    2. Locking from #4013, #4115 and #4234 around the DIEPEMPMSK, GINTMSK/DAINTMSK and
       TX FIFO accesses. With the ISR re-arm, `dcd_edpt_xfer` runs from both ISR and
       task. A lost bit wedges a bulk EP (CDC/MIDI) for good; iso EPs self-heal.
    3. Optional: #3293 (dwc2 ZLP OUT) and #3295 (direct single-packet IN writes).

    Upstream #3150 moved audio iso re-arming into the ISR the same way we did, which
    validates the design.

    Other pitfalls:
    - IN packets at 44.1 kHz must be **44 or 45 frames only**. Steer which packets carry
      45 (rate from I2S frames vs SOF, plus a slow fill trim), not the size.
    - The USB ISR is LOWMED and not in IRAM, so flash writes (NVS, littlefs) stall it
      and drop packets.
    - Alt 1→0→1 switching can busy-wait about 5 s in `edpt_disable()` (TinyUSB #3689,
      seen on the ESP32-S2). Add it to the soak tests.
