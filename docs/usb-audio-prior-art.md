# USB audio device prior art: notes for amyx (the AMYboard USB expander)

Research notes for `docs/plan.md` §3.2 / §3.2b (Phase 1 and 1b), collected
2026-11-28. No hardware was used. TinyUSB facts come from reading hathach/tinyusb
master (`40b17972`, 2026-11-27), releases 0.18.0 to 0.21.0, and the PRs and issues
linked below. FIFO arithmetic is in 32-bit words.

## 1. Most relevant sources

| Source | Why it matters |
|---|---|
| [tinyusb PR #3984](https://github.com/hathach/tinyusb/pull/3984) and [issue #3983](https://github.com/hathach/tinyusb/issues/3983) ("dcd/dwc2: size the RX FIFO by the packets that can be pending", merged 2026-10-26, **master only, not in 0.21.0**) | Fixes exactly our RX FIFO problem. The report came from an ESP32-S3 UAC2 speaker, where TinyUSB's 2x RX rule could not fit the 256-word DFIFO. Commits `f21f01f9dd` and `5c014fda03`. |
| [tinyusb PR #3153](https://github.com/hathach/tinyusb/pull/3153) ("audio_device: Fix data IN endpoints with implicit feedback", 0.19.0) | Upstream version of our `usb_audio_device.c` usage==2 patch. |
| [tinyusb PR #3150](https://github.com/hathach/tinyusb/pull/3150) ("audio: manage ISO transfer in ISR", 0.19.0) | Upstream moved audio ISO re-arming into the USB ISR through a new `xfer_isr()` class hook. That is our `usb_dcd_dwc2.c` / `amyx_iso_xfer_isr()` design, so upstream has validated the approach. |
| [tinyusb PRs #4013](https://github.com/hathach/tinyusb/pull/4013), [#4115](https://github.com/hathach/tinyusb/pull/4115), [#4234](https://github.com/hathach/tinyusb/pull/4234) | Fix task-vs-ISR read-modify-write races in dcd_dwc2 on dual-core ESP32-S3/P4 (`DIEPEMPMSK`, `GINTMSK`/`DAINTMSK`, TX FIFO writes and flushes). Our ISR re-arm path makes these races more likely. |
| [Microsoft: USB Audio 2.0 drivers](https://learn.microsoft.com/windows-hardware/drivers/audio/usb-2-0-audio-drivers) | usbaudio2.sys: "For the asynchronous OUT case, the driver supports explicit feedback only ... The driver doesn't support implicit feedback." It also limits packet sizes to nominal ±1 audio slot. |
| [WeebLabs/DSPi](https://github.com/WeebLabs/DSPi) (RP2040/RP2350 USB DSP sound card), especially `Documentation/current_architecture.md` and `Documentation/Features/usb_8ch_input_spec.md` | The best-documented MCU USB-audio + DSP firmware found. It runs 8 ch S16 at 48 kHz at Full Speed (788 B iso OUT), uses an explicit 10.14 feedback EP with bRefresh=2, and computes feedback in the SOF ISR with a dual-loop controller (long-window DMA-consumed rate + fill servo). It also uses a soft-VCXO PLL trim. |
| [espressif/esp-iot-solution `usb_device_uac`](https://github.com/espressif/esp-iot-solution/tree/master/components/usb/usb_device_uac) (v1.3.2, TinyUSB ^0.19.0~3) | Espressif's ESP32-S2/S3/P4 UAC2 device: up to 8 speaker / 4 mic channels, explicit FIFO-count feedback, `NON_PREDEFINED` speaker channel config, and a Windows multichannel "Code 10" fix (frame-aligned EP size). It has no CDC, so it has spare IN EPs. |
| [Linux `sound/usb/implicit.c`](https://github.com/torvalds/linux/blob/master/sound/usb/implicit.c) and [`stream.c` `convert_chmap()`](https://github.com/torvalds/linux/blob/master/sound/usb/stream.c) | The exact generic UAC2 implicit-fb rule: interface N+1, **same `bAlternateSetting`**, EP 0 iso IN with usage=implicit. Also the channel-map fallback for `NON_PREDEFINED`. |
| [Apple TN2274](https://developer.apple.com/library/mac/technotes/tn2274/_index.html) | AppleUSBAudio supports implicit feedback: it sizes output packets from input packets. |
| [Zephyr uac2_implicit_feedback sample](https://docs.zephyrproject.org/latest/samples/subsys/usb/uac2_implicit_feedback/README.html) / [explicit sample](https://docs.zephyrproject.org/latest/samples/subsys/usb/uac2_explicit_feedback/README.html) | Reference implicit-fb device (nRF5340). It times I2S blocks against SOF with single-sample accuracy, and it also warns that Windows lacks implicit fb. The explicit sample notes that Windows wants a 4-byte FS feedback EP. |

## 2. RP2040 / Pico

- **pico-playground `apps/usb_sound_card/usb_sound_card.c`** ([source](https://github.com/raspberrypi/pico-playground/blob/master/apps/usb_sound_card/usb_sound_card.c)):
  - Uses the pico-extras `usb_device` stack (not TinyUSB). UAC1, 44.1/48 kHz, S16 stereo.
  - Iso OUT is async (`bmAttributes 5`), with an explicit sync EP, `bRefresh = 2`, and 3-byte 10.14 format.
  - **The feedback is a constant**: `_as_sync_packet()` sends `(freq << 14) / 1000`.
  - I2S comes from `pico_audio_i2s`, where a PIO clock divider is set from clk_sys. Nothing is tracked, so the buffer slowly drifts until it over/underruns.
  - Treat it as a baseline that "works for minutes". Do not copy its feedback handling.
  - Derived project: [sctanf/picoamp](https://github.com/sctanf/picoamp) (USB audio + I2S + DSP).
- **DSPi** (see §1):
  - The main interface is UAC1 with a custom TinyUSB class driver (`uac1_driver_xfer_cb`, `uac1_driver_sof()` in `usb_audio.c`).
  - Feedback is computed in the SOF ISR (`usb_feedback_controller.c`). Q16.16 internally, sent as 10.14.
  - Loop A takes the rate from DMA words consumed between anchors 8–16 s apart. A short IIR (α = 1/16) bridges until that window is valid.
  - Loop B is a dual-slope proportional fill servo with a target of 8×48-frame buffers. Gain is about 81 ppm per buffer inside the knee and 1/16 sample/frame per buffer outside it, clamped to ±0.5 sample/frame.
  - Clocks: clk_sys is fixed at 307.2 MHz so all dividers are integers. `soft_vcxo.c` trims PLL fbdiv by ppm with DMA-pulsed dithering. This only matters when following external inputs.
  - Latency: output latency 2–8 ms, with USB at a 2 ms minimum.
  - RP2350 multichannel uses alt 3 = 8 ch S16 at 48 kHz, with one shared IT/FU sized for the superset and `wChannelConfig 0x063F`. The authors flag Windows/macOS handling of a shared terminal as untested.
  - CPU split: core 0 handles USB, matrix and outputs 1–2; core 1 is the EQ worker.
- **TinyUSB examples** ([examples/device](https://github.com/hathach/tinyusb/tree/master/examples/device)):
  - `uac2_speaker_fb` uses `AUDIO_FEEDBACK_METHOD_FIFO_COUNT` (`tud_audio_feedback_params_cb`), with a threshold of half the FIFO by default.
  - The others are `uac2_headset`, `audio_4_channel_mic` (TDM-style 4-ch mic), `audio_test_multi_rate` and `cdc_uac2`.
  - RP2040 ISO support was reworked in 0.18 (PRs #2846, #2847) and again for the ISR-based audio driver in 0.19 (#3203, #2937).
  - Issue [#1186](https://github.com/hathach/tinyusb/issues/1186): the old pico-sdk 4-channel mic produced "bit-crushed" noise from an `i2s_dummy_buffer` path.
- **RP2040 vs ESP32-S3**: RP2040 has 4 KB of DPRAM, 16 EPs and no shared-FIFO accounting, so its FS limits are bandwidth only. Our DWC2 limits (5 TX FIFOs, 256-word SPRAM) don't exist there.
- **CircuitPython `usb_audio`** ([docs](https://docs.circuitpython.org/en/latest/shared-bindings/usb_audio/index.html)):
  - UAC2 mic and/or speaker, 1–2 ch, S16, default 16 kHz, on RP2040 and ESP32-S3.
  - Needs 2 IN EPs. Users must disable `usb_hid`/`usb_midi` when endpoints run out, the same wall we hit.
  - Experimental.

## 3. ESP32-S2/S3 as a USB audio device

- **esp-iot-solution `usb_device_uac`** (`tusb_uac/tusb_config_uac.h`, `uac_descriptors.h`, `Kconfig.uac`):
  - EP size = (rate/1000 + 1) × frame size, aligned to whole frames. The v1.2.3 changelog fixed Windows multichannel enumeration "Code 10" by changing the EP size padding from a fixed +4 to a frame-aligned value.
  - IN SW FIFO = EP_SZ × (2·interval + 2). v1.3.2 fixed "chronic mic-stream dropouts" by sizing the IN FIFO to TinyUSB's flow-control constraints and prefilling it to the setpoint.
  - Speaker IT and AS use `AUDIO_CHANNEL_CONFIG_NON_PREDEFINED`.
  - `UAC_SUPPORT_MACOS` turns on `CFG_TUD_AUDIO_ENABLE_FEEDBACK_FORMAT_CORRECTION` (16.16 → 10.14 at FS). The README says it "cannot be compatible with both Windows and Linux simultaneously" because of that.
  - Default SPK/MIC interval is 10 ms of batching.
  - [Changelog](https://components.espressif.com/components/espressif/usb_device_uac/versions/1.3.2/changelog).
- **Issue [#3983](https://github.com/hathach/tinyusb/issues/3983)** (ESP32-S3 + PCM5102A, UAC2, 32-bit stereo at 96 kHz, 776 B OUT):
  - The 2x RX rule needs 418 words, but only 239 are free. The alloc assert was ignored by the audio class, so the device enumerated and then **silently received nothing**.
  - It also confirms `otg_dfifo_depth = 256` and `ep_count = 7` for S2/S3 on current master.
- **Issue [#3825](https://github.com/hathach/tinyusb/issues/3825)** (ESP32-S3 MSC):
  - GHWCFG3 = `0x00C804B5`: xfer_size 16 bits, **packet_count 7 bits (max 127)**. dwc2 doesn't clamp transfers to this, so >127-packet transfers hang (DMA) or trip the interrupt WDT (slave).
  - Also shows **Buffer DMA working on the S3 in device mode** (`GAHBCFG = 0x27`, `CFG_TUD_DWC2_DMA_ENABLE 1`, MSC at ~1 MB/s).
- **DMA on the S3**:
  - TinyUSB ≥ 0.18 supports dwc2 Buffer DMA (`CFG_TUD_DWC2_DMA_ENABLE`, [PR #2576](https://github.com/hathach/tinyusb/pull/2576)). `dma_device_enabled()` requires `GHWCFG2.arch == internal DMA`, which the S3 has. Scatter/gather is not supported.
  - DMA costs 2 × ep_count words of EPInfo at the top of the SPRAM (14 words).
  - Buffers must be word-aligned, in DMA-capable internal RAM (not PSRAM).
  - `CFG_TUD_DWC2_PTI_ENABLE` ([PR #3859](https://github.com/hathach/tinyusb/pull/3859), DMA only) sets `DCTL.IgnrFrmNum`, so an ISO EP can be armed for the current or next frame without even/odd matching. ST's RM0431 lists that bit as reserved on F72x. **Whether the S3's DWC2 build implements PTI is unknown.**
  - Not available in 0.17.
- **Issue [#3689](https://github.com/hathach/tinyusb/issues/3689)** (ESP32-S2 UAC2 speaker, still open):
  - On re-open (alt 1→0→1), `dcd_edpt_iso_activate()` → `edpt_disable()` busy-waits about **5 s** for EPDISD on an idle but still-enabled ISO OUT EP. That stalls all USB.
  - The cause is that `audio_device.c` skips `usbd_edpt_close()` on alt 0 under `TUP_DCD_EDPT_ISO_ALLOC`.
  - Windows does this every time it idles a stream. Maintainers couldn't reproduce it on the S3. Watch for it in our soak tests.
- **Issues [#4007](https://github.com/hathach/tinyusb/issues/4007), [#4280](https://github.com/hathach/tinyusb/pull/4280), [#4446](https://github.com/hathach/tinyusb/issues/4446), [#4448](https://github.com/hathach/tinyusb/pull/4448): the arduino-esp32 "EP 0x85" trick.**
  - arduino-esp32 puts its CDC notification EP at **0x85** on S2/S3 (`cores/esp32/USBCDC.cpp:33`, `esp32-hal-tinyusb.c` `tinyusb_has_available_fifos`: "CDC endpoint 0x85 is actually not linked to FIFO and not used").
  - That EP never sends, so it doesn't use up one of the 5 TX FIFOs. Upstream master supports this explicitly: an interrupt IN EP beyond the TX FIFOs opens without a FIFO, and transfers on it are refused.
  - **This would free a TX FIFO for an explicit feedback EP while keeping CDC** (see §8).
- **ESPHome `usb_audio`** ([docs](https://esphome.io/components/usb_audio/)) is a *host*-side component. It quotes "800 bytes of usable FIFO" for S2/S3, which is GHWCFG3's 200 words. Our Phase 0 measured that 256 words work, which matches upstream's `otg_dfifo_depth = 256`.
- **[portcard-esp](https://github.com/volodya7292/portcard-esp)**: ESP32-S3 + PCM5102, UAC2 stereo 48 kHz S16 in. It runs a 2048-sample overlap-save FFT convolution (ESP-DSP) across both cores. A reference for heavy block DSP on the S3 fed by USB.
- [arduino-esp32 #12053](https://github.com/espressif/arduino-esp32/issues/12053): the Arduino core doesn't ship `CFG_TUD_AUDIO`.

## 4. TinyUSB internals: 0.17.0 vs current

### 4a. Implicit-feedback IN EP (usage = 2)

Fixed upstream in 0.19.0 by [PR #3153](https://github.com/hathach/tinyusb/pull/3153) (commit `2843eb4052`). The PR edits the same three places as our patch: `audiod_open()` EP scan, the interval scan, and `audiod_set_interface()`. Our extra fix (don't bail out on a 0-byte iso OUT in `audiod_rx_done_cb`) has no direct upstream equivalent in 0.17-style code. The 0.20 dwc2 ZLP OUT fix ([PR #3293](https://github.com/hathach/tinyusb/pull/3293), from ESP32-S3 bulk issue #3154) is related: dwc2 0.17 can report a ZLP as a full-size packet.

### 4b. dwc2 changes since 0.17

- **0.18** (Dec 2024):
  - DMA support (`CFG_TUD_DWC2_DMA_ENABLE` / `CFG_TUD_DWC2_SLAVE_ENABLE`, [PR #2576](https://github.com/hathach/tinyusb/pull/2576)).
  - `dwc2_common.c` split, host driver.
  - `ep_fifo_size` → `otg_dfifo_depth`, with dfifo allocation top-down from `dfifo_top`.
  - TX FIFO numbering fix (`roma-jam` [#2891](https://github.com/hathach/tinyusb/pull/2891)).
- **0.19** (Oct 2025):
  - `xfer_isr()` hook. Audio ISO moved to the ISR ([#3150](https://github.com/hathach/tinyusb/pull/3150)).
  - osal spinlock + dwc2 race fix ([#3127](https://github.com/hathach/tinyusb/pull/3127)).
  - macOS/esp32s3 timing workaround ([#2955](https://github.com/hathach/tinyusb/pull/2955)).
  - Reset procedure for core ≥ 4.20a (S3 is `GSNPSID 0x4F54400A`, i.e. v4.00a).
- **0.20** (Nov 2025):
  - ZLP OUT fix ([#3293](https://github.com/hathach/tinyusb/pull/3293)).
  - "For IN endpoint, write initial packet directly to FIFO and only use TXFE for subsequent packets" (`d4fa8912c5`, [#3295](https://github.com/hathach/tinyusb/pull/3295)).
  - ISO IN with bInterval > 1 via incomplete-IN handling ([#3275](https://github.com/hathach/tinyusb/pull/3275)).
  - `dcd_edpt_iso_alloc/activate` became the default ISO API ([#3345](https://github.com/hathach/tinyusb/pull/3345)).
  - The old `dcd_esp32sx` was removed.
- **0.21** (Jun 2026):
  - `is_isr` parameter on `dcd_edpt_xfer`/`usbd_edpt_xfer` (API break).
  - `dcd_configure()` for FIFO config + **dwc2 deinit** (relevant to the host-mode track in plan §6.10).
  - HWFIFO refactor: no per-EP RAM buffer on dedicated-FIFO ports.
  - "Fix ISO OUT endpoint failure on alt-setting MPS change" (usbd).
- **master after 0.21**, not released:
  - **RX FIFO formula** ([#3984](https://github.com/hathach/tinyusb/pull/3984)).
  - Locking: [#4013](https://github.com/hathach/tinyusb/pull/4013) `diepempmsk`, [#4115](https://github.com/hathach/tinyusb/pull/4115) `GINTMSK`/`DAINTMSK`, [#4234](https://github.com/hathach/tinyusb/pull/4234) TX FIFO writes/flushes.
  - TX FIFO count bounded by `GHWCFG4.INEps` / `ep_in_count = 5` ([#4280](https://github.com/hathach/tinyusb/pull/4280), [#4448](https://github.com/hathach/tinyusb/pull/4448)).
  - PTI ([#3859](https://github.com/hathach/tinyusb/pull/3859)).
  - TX FIFO kept on re-open without close (`24f996e015`).
  - Packets bounded to the transfer ([#4544](https://github.com/hathach/tinyusb/pull/4544)).
  - Audits still open: [#4609](https://github.com/hathach/tinyusb/pull/4609) (audio: "an alt setting without a feedback EP closed endpoint 0") and [#4612](https://github.com/hathach/tinyusb/pull/4612).
- **ISO OUT parity**: [issue #4444](https://github.com/hathach/tinyusb/issues/4444) proposes arming an ISO OUT for frame P+1 of the received packet, not "next frame after now". A completion handled late in frame P (>~100 µs after SOF) otherwise re-arms for P+2 and loses P+1. Closed and not merged; master still uses the plain `DSTS.FNSOF` parity in `edpt_schedule_packets()`.

**RX FIFO formula on master** (`calc_device_grxfsiz()`, in words, packet = ceil(MPS/4)):

```
GRXFSIZ = 13 + 1 + max(L+1, (P1+1)+(P2+1), HS-slave ? S : 0) + 2*ep_count
  L  = largest OUT packet (incl. EP0)
  P1,P2 = 2 largest of {B, B, I1, I2}   (B = largest bulk, I1/I2 = 2 largest periodic)
```

So an FS slave config with one iso OUT and bulk OUTs reserves **iso + one bulk packet**, not 2× iso.

- The PR argues this as follows: the core admits an OUT only while free space ≥ that EP's MPS (bisected on U5A5: MPS/4 + 29 words). Periodic packets come first in a frame. At FS, popping is much faster than the bus, and the pair leaves about 50 µs of ISR latency.
- The PR measured it on F407 OTG_FS, including the #3983 UAC2 776 B case: 0 gaps.
- **The S3 itself was not run on hardware.** The formula gives 223 of 239 words for the #3983 case.

### 4c. Audio class rework (0.19+)

- Support FIFOs removed ([#3137](https://github.com/hathach/tinyusb/pull/3137)). Alt-setting management simplified ([#3266](https://github.com/hathach/tinyusb/pull/3266)).
- ISO runs in the ISR ([#3150](https://github.com/hathach/tinyusb/pull/3150)). Callbacks became `tud_audio_tx_done_isr` / `tud_audio_rx_done_isr`, and data is meant to be moved from the I2S IRQ / audio task.
- The FIFO mutex was removed (SPSC). `tud_audio_n_mounted()` was added.
- UAC1 support ([#3270](https://github.com/hathach/tinyusb/pull/3270)). IN FIFO threshold (`tud_audio_set_ep_in_fifo_threshold`, [#3321](https://github.com/hathach/tinyusb/pull/3321)).
- Feedback is configured through `tud_audio_feedback_params_cb()` (methods FREQUENCY_FIXED/FLOAT/POWER_OF_2, FIFO_COUNT). `tud_audio_feedback_interval_isr()`. `CFG_TUD_AUDIO_ENABLE_FEEDBACK_FORMAT_CORRECTION` for macOS 10.14.
- Rename: `tud_audio_set_itf_close_EP_cb` → `tud_audio_set_itf_close_ep_cb` ([#3197](https://github.com/hathach/tinyusb/pull/3197)).

### 4d. Bump vs vendor

- Our micropython submodule is `v1.24.0-preview-409` (Oct 2024) with TinyUSB 0.17.0.
- Upstream MicroPython moved to 0.18.0 (2025-10), 0.19.0+24 (2025-11), **0.21.0 (2026-07, v1.29.0)**, then its own fork (`b549ac1d84`, 0.21.0 + 1 commit).
- The 0.21 bump touched `extmod/machine_usb_device.c` (new `is_isr` arg) plus port glue.
- Bumping only `lib/tinyusb` under a v1.24 MicroPython means porting those API breaks, plus the 0.19 CDC rename and audio API changes, into MicroPython's `shared/tinyusb` and our `usb_audio.c`.
- Even 0.21.0 does **not** contain #3984 or the dual-core locking fixes. They're master-only.
- Upstream dwc2 is also in heavy churn (an audit series is still open in Nov 2026).
- **Conclusion: keep vendoring 0.17 files and backport targeted changes.** Revisit a bump when Tulip moves MicroPython to ≥ 1.29 *and* TinyUSB tags a release containing #3984.

## 5. Multichannel UAC2 details

- **Bandwidth.** FS frame = 1500 B. Periodic ≤ 90% (1350 B including per-transaction overhead of about 9 B iso). Max iso packet = 1023 B, i.e. 11 ch S16 at 44.1 kHz per EP (46 frames × 2 B × 11 = 1012). 4 OUT + 2 IN = 368 + 184 B: easy.
- **Packet sizes.** Per FMT-2 §2.3.1.1, which Windows enforces, the actual packet size must stay within **±1 audio slot of nominal**. At 44.1 kHz that means 44 or 45 frames, never 46 or 43.
- **wMaxPacketSize.** Keep it frame-aligned (Espressif's Windows Code 10 fix). Our 46-frame MPS is a frame multiple and gives one frame of headroom.
- **Channel config.**
  - Linux `convert_chmap()`:
    - UAC2 takes `bmChannelConfig` from the AS General descriptor.
    - If it is 0 (`NON_PREDEFINED`), Linux guesses FL FR FC LFE for 4 ch, so 4-ch NON_PREDEFINED shows up as "3.1" to PipeWire.
    - With `0x33` (FL|FR|BL|BR) you get a clean quad map.
    - Raw `hw:` access ignores the chmap.
  - Windows maps the mask to a KSAUDIO speaker config. More than 8 ch isn't supported in shared mode.
  - Espressif uses NON_PREDEFINED, DSPi uses 7.1 (`0x063F`).
  - `iChannelNames` strings are ignored by snd-usb-audio.
- **One PCM with several alts.** snd-usb-audio puts all alts of one AS interface into **one substream** (one `hw:X,0` playback PCM) as several audioformats. `hw_params` with channels=2 picks the 2-ch alt and channels=4 picks the 4-ch alt. The `match_endpoint_audioformats` score prefers an exact channel match.
- **Implicit feedback + several alts.** The generic UAC2 implicit-fb detection (`add_generic_uac2_implicit_fb(ifnum+1, same altsetting)`) needs the capture interface to have **the same alt number**. If OUT gets alt 1 = 2 ch and alt 2 = 4 ch, the IN interface needs alt 2 as well, even if it is a duplicate 2-ch alt with the same EP. Otherwise alt 2 playback runs with no feedback at all and drifts.
- **Duplex constraints.** With implicit fb, the kernel starts the capture EP when playback starts. A later capture open must match rate, format, period and alt (`snd_usb_find_implicit_fb_sync_format`, plus endpoint-sharing constraints), or `hw_params` fails with EBUSY.
- **RtAudio** (`RtApiAlsa::probeDeviceOpen`): device channels = max(`snd_pcm_hw_params_get_channels_min`, requested + firstChannel). It converts between user and device channel counts. Output is opened before input, and both directions use the same bufferSize, which suits the implicit-fb constraints. Opening 4 channels on `hw:CARD=AMYboard,DEV=0` gives one interleaved 4-ch stream.
- **Windows.** usbaudio2.sys picks, for a given rate, the alt with the smallest wMaxPacketSize that fits. It also allows several alts with the same format and different MPS.

## 6. On-device mixing / DSP references

- **AMY already has the hook.** `amy_set_external_input_buffer(output_sample_type*)` (`amy/src/api.c:241`) copies one block (AMY_BLOCK_SIZE × AMY_NCHANS) into `amy_external_in_block`. Oscillators with `wave = AUDIO_EXT0/AUDIO_EXT1` (14/15, `amy/src/amy.h:365`) render it (`render_external_audio_in()`, `oscillators.c:503`), next to `AUDIO_IN0/1` (the I2S ADC).
  - So USB OUT 3/4 → the external-input buffer → AMY filters/envelopes/FX needs **no AMY change**.
  - Only OUT 1/2 → DAC direct mix still needs the planned post-render mix hook.
- **DSPi**: USB ring → per-block matrix mixer → per-output EQ/limiter/delay. Core 0 runs USB + matrix, core 1 runs the EQ worker. Fixed-point Q28 on M0+, float on M33.
- **portcard-esp**: USB stereo → 2048-sample FFT convolution on S3, split across both cores (ESP-DSP).
- **XMOS lib_xua** ([github.com/xmos/lib_xua](https://github.com/xmos/lib_xua)) is the canonical class-compliant UAC2 firmware architecture: EP buffer → "decouple" FIFO → audio hub, with an optional mixer that mixes host-out channels with device inputs and exposes UAC2 Mixer Unit controls. A design reference for a "USB FX send" path.
- **General pattern** (DSPi, esp `usb_device_uac`, Zephyr):
  - The USB ISR only moves packets into per-direction SPSC rings in frames (44/45).
  - The block renderer (here 256 frames, 5.8 ms) pulls exactly one block per channel group at its own I2S cadence.
  - Fill is held at about 1.5–2 blocks + USB jitter.
  - Underruns are filled with silence and counted.
  - Clock correction happens in exactly one place: feedback, or IN packet sizes for implicit fb.

## 7. FIFO budget with the upstream formula (S3, 0.17 `ep_count = 6`, EP0 TX 16, CDC notif 2, CDC/MIDI bulk 16+16)

S16 at 44.1 kHz, MPS 46 frames: OUT n ch = 23n words, IN m ch = 23m words.
RX = 14 + (23n+1) + (B+1) + 12, TX = 16 + 2 + 2B + 23m, where B = bulk packet in words (16 for 64 B, 8 for 32 B).

| OUT/IN | bulk | 0.17 (2×iso) | **#3984 (iso+bulk)** | plan's "1 packet" |
|---|---|---|---|---|
| 2/2 | 64 | 215 | 186 | — |
| 4/2 | 64 | 307 ✗ | **232 ✓** | 222 |
| 4/4 | 32 | — | 254 ✓ (2 spare) | 245 |
| 6/2 | 32 | — | 254 ✓ (2 spare) | 245 |
| 8/2 | 32 | — | 300 ✗ | — |

- Buffer DMA adds about 12–14 words of EPInfo. 4/2 still fits at about 246.
- Moving the CDC notif EP to 0x85 saves nothing in RAM in 0.17: it still allocates 2 words.

## 8. Things that challenge the current design

1. **Windows and implicit feedback.** usbaudio2.sys does not support implicit feedback for async OUT, so the playback endpoint won't work on Windows. The plan (§2.1) says Windows 10+ handles UAC2. True, but not this configuration.
   - Cheapest fix: the arduino-esp32 trick. Put the CDC notification EP at 0x85 (EP5, beyond the 5 TX FIFOs, never sent on). In 0.17, EP5 < ep_count = 6 passes the assert.
   - That frees TX FIFO 1 for a 4-byte explicit feedback EP (1 word of SPRAM). Explicit fb also decouples playback from capture (plan §6.2).
   - Needs a bench test: does cdc_acm still work, and does writing DIEPTXF5 / TxFNum=5 have side effects? The ESP32-S3 TRM says "at most five IN endpoints concurrently active including EP0".
2. **ISR re-arm is right** (upstream 0.19 does the same), but:
   - (a) `dcd_edpt_xfer()` now runs from both the ISR and tud_task with no locking in 0.17. The `diepempmsk` / `GINTMSK` / `DAINTMSK` RMW races can wedge a **bulk** EP (CDC or MIDI) for good. ISO EPs self-heal.
   - (b) The USB ISR is allocated `ESP_INTR_FLAG_LOWMED` and isn't in IRAM. Any flash write (FS save, NVS, OTA) stalls it for ms → lost iso frames. Also, any ISR latency past the frame boundary loses a packet through the even/odd parity (#4444).
3. **IN packet steering** must stay at 44/45 frames (±1 slot). Steer *when* the 45-frame packets happen, not their size. Best done DSPi/Zephyr-style: measure I2S frames consumed vs SOF (rate term) plus a slow fill trim.
4. **Fixed 44.1 kHz** is fine for raw ALSA. Windows/macOS shared mode resample anyway. PipeWire needs 44100 in allowed-rates (already in the plan).
