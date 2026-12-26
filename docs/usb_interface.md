# amyx: the AMYboard as a USB audio/MIDI/CV interface

With the amyx firmware (`firmware/`) the AMYboard is a class-compliant USB device for a Linux
host. A phone, an ODROID or a Raspberry Pi can then use it as:

- a **USB sound card**: 2 or 4 channels out, 2 in, 16-bit, 48 kHz (or 44.1 kHz). Line out plays
  the host's audio and the DSP slots' output; host channels 3/4 feed the slots (the FX send);
- a **3-port USB-MIDI interface**: a control cable (SysEx), the TRS MIDI jacks, and a MIDI ↔ CV
  converter for the two CV outs and two CV ins;
- a **DSP host**: up to 8 plugin slots (`dsp/`, the amyx_dsp ABI) on both cores;
- a board that's **configured over MIDI SysEx**, with no REPL needed.

It enumerates as an AMYboard (USB product "AMYboard", ALSA card `AMYboard`, MIDI ports
"AMYboard Synth/DIN/CV"): the names describe the hardware, so existing udev/WirePlumber rules and
host code keep working.

The host needs no driver. Linux's `snd-usb-audio` binds the audio and MIDI functions. The
reference host stack is RtAudio + RtMidi on ALSA, wrapped by **libamyx** and its tool
**amyx-test** in [`host/`](../host/README.md). Linux is the only supported host.

The design notes and measurements behind this page are in [`plan.md`](plan.md). (The earlier
MicroPython/AMY development build of the expander, in tulipcc, is not part of amyx.)

## 1. Build and flash

`firmware/` is a plain ESP-IDF (v5.4.1) app. Its USB device is caf0:4019, with the same
descriptors and SysEx channel as the earlier development build, so libamyx and amyx-test work
unchanged. Cable 0 carries the control channel; OUT 3/4 go to the DSP slots and the DAC
(`ch34=dry`, default) or are dropped (`off`). The default audio block is 32 frames × 4 DMA.

```
cd firmware
./fetch.sh                                   # TinyUSB 0.17.0 (and ../dsp/mi/fetch.sh, ../dsp/logue/fetch.sh)
idf.py -B build build                                                  # 32 x 4, 48 kHz
idf.py -B build-64x3 -DAMYX_BLOCK_FRAMES=64 -DAMYX_DMA_BLOCKS=3 build  # other block sizes
esptool --chip esp32s3 -p /dev/ttyACM0 --before no-reset --after hard-reset \
    write-flash 0xd000 build/ota_data_initial.bin 0x10000 build/amyx.bin
```

- The app goes to `ota_0`. **Keep the stock AMYboard firmware in `ota_1` as a recovery image**
  (the partition table, `firmware/partitions-16MB.csv`, is the stock one, so NVS calibration and
  OTA stay compatible). SysEx `B1` (`amyx-test reboot other`) boots the stock firmware without a
  cable change.

**Sample rate: 48 kHz is the default** (`AMYX_SAMPLE_RATE=48000`); `-DAMYX_SAMPLE_RATE=44100` gives the
original crystal mode (PCM9211 master from the 22.5792 MHz oscillator). Measured through the analog
loop, both have the same THD+N (about −63.5 dB) and noise floor (about −91 dBFS). In 48 kHz mode the ESP32-S3 becomes the I2S
master (PLL: MCLK 12.288 MHz = 160 MHz / (13 + 1/48), BCLK = MCLK / 4) and drives BCLK (IO8),
LRCK (IO2) and MCLK (IO3). The PCM9211's main-port SCKO/BCK/LRCK go Hi-Z (register 6Dh = 0x0E).
Its ADC runs from AUXIN1 (42h ADCLK = 100: the ESP's MCLK/BCK/LRCK on MPIO_C0..2), so line in
stays synchronous, and the DIT (S/PDIF out) runs from AUXIN1 at 256 fs (61h = 0x10). UAC2 then
offers 48000 Hz only (196/392-byte iso endpoints, 48/49-frame packets; FIFO 241 of 256 words),
`I` reports `rate=48000`, and DSP plugins and logue units run at 48 kHz (no logue retune). The
44.1 kHz build is unchanged byte for byte (descriptors verified).

The ROM bootloader is reachable through the 1200-bps touch on the console port, esptool's
DTR/RTS sequence, or SysEx `B0`. The CDC port is a console: ESP log output, and the commands
`info`, `stats [reset]`, `audio [k=v;...]`, `log <0..5>`, `reboot`, `bootloader`.
Firmware specifics (compared with the earlier development build):

- `I` reports `fw=amyx ...;caps=rid,cv_in_cal,dsp;synth=none`.
- DSP slots (§5b), with octal PSRAM for their memory.
- `A`: only `mix=usb_only`; `ch34=amy` and the AMY mix modes are refused.
- `M`: reports `din_to_synth=0;amy_to_din=0`; setting is refused (no synth). TRS MIDI in goes
  to cable 1 only.
- Cable 0 messages other than the control channel are dropped (`c0_ignored` in `S`).
- The USB interrupt runs from IRAM, so flash writes don't drop USB packets; audio still
  stalls during an NVS page erase, which is why `C W` stays refused while streaming.

## 2. What the host sees

| | |
|---|---|
| USB | `caf0:4019` "SPSS AMYboard", Full Speed, composite: CDC ACM (console), UAC2 audio, USB-MIDI |
| ALSA card | id `AMYboard` (from the product string; a second board becomes `AMYboard_1`) |
| PCM `hw:CARD=AMYboard,DEV=0` | playback alt 1 = 2 ch, alt 2 = 4 ch (quad); capture 2 ch; S16_LE, 48000 Hz (44100 Hz in the 44.1 kHz build), implicit feedback |
| MIDI | one rawmidi device with 3 subdevices / sequencer ports: **AMYboard Synth** (0), **AMYboard DIN** (1), **AMYboard CV** (2) |
| console | `/dev/ttyACM*` (`/dev/amyboard-repl` with the udev rule): log output and a few commands; the host software never needs it |
| USB serial | the 12 hex digits of the factory MAC (e.g. `14c19f5d77ec`), the same across firmware builds: use it to pick a board (`--board`, `find_board()`) and in udev/WirePlumber rules |

Check with `amyx-test list`:

```
card 4  id AMYboard  serial 14c19f5d77ec  usb caf0:4019 bcd 0100 at 5-4.3  "SPSS" / "AMYboard"  [expander]
  pcm  hw:CARD=AMYboard,DEV=0  playback yes (max 4 ch)  capture yes (max 2 ch)
  midi synth hw:4,0,0  seq 32:0     "AMYboard Synth"
  midi din   hw:4,0,1  seq 32:1     "AMYboard DIN"
  midi cv    hw:4,0,2  seq 32:2     "AMYboard CV"
  firmware amyboard-expander v5.4.1 (...), expander, partition ota_0, AMY block 64 x 4 DMA, 3 cables
```

`/proc/asound/AMYboard/stream0` should say `Implicit Feedback Mode: Yes` for both playback alt
settings.

### Host setup: udev and WirePlumber

A sound server must not hold the card, because the program opens `hw:` exclusively. Install
the files from `host/linux/`:

- `99-amyboard.rules`, as `/etc/udev/rules.d/70-amyboard.rules`: group `audio` plus
  `uaccess`, ModemManager off, `PULSE_IGNORE`/`ACP_IGNORE` on the card, and the
  `/dev/amyboard-repl` symlink.
- `60-amyboard-no-pipewire.conf`, into `/usr/share/wireplumber/wireplumber.conf.d/` or
  `~/.config/wireplumber/wireplumber.conf.d/`: disables the AMYboard's ALSA device in
  WirePlumber 0.5.

Without them, desktop PipeWire typically makes the AMYboard a default source or sink, and any
recording app (a browser, a VM) then holds the PCM. libamyx's open then fails with "RtAudio
skips devices that are busy". `fuser -v /dev/snd/pcmC<card>D0*` shows who holds it.

Users need to be in the `audio` group, both for device access and for realtime scheduling
(rtprio).

MIDI through the ALSA sequencer is shareable. Rawmidi is exclusive: it fails with EBUSY while a
sequencer client (PipeWire's MIDI bridge, a DAW) is subscribed to the board's ports.

## 3. Audio

**Format:** S16_LE at the build's rate (48 kHz default, 44.1 kHz build). Neither the device nor libamyx resamples or converts
anything. Data paths:

- USB OUT 1/2 go to the line out DAC, with the DSP slots' output.
- USB OUT 3/4 (4-channel alt only) are routed according to `ch34` (below).
- The line in ADC goes to USB IN 1/2.

The ADC is the clock master, so the board's IN packet size (44/45 frames) is steered from its
ring fill level (±1000 ppm). With implicit feedback the host's OUT stream follows it, so
playback only runs while the kernel streams capture. The kernel does that by itself.

**Host settings (measured good):** RtAudio `LINUX_ALSA` on `hw:CARD=AMYboard,DEV=0`:

- **one output-only and one input-only stream**, never RtAudio's linked duplex stream, which
  silently starves playback;
- 128 frames × 2 periods; 64 × 2 is also clean;
- `RTAUDIO_SCHEDULE_REALTIME` at priority about 70;
- the stream refused unless it opened at exactly 44100 Hz.

`amyx::Audio` does all of this. Detect xruns from
`/proc/asound/<card>/pcm0{p,c}/sub0/status` (`avail_max` above the buffer size, or a negative
delay). RtAudio's own status flags never report them. On the desktop, split streams were clean
at 64–384 frames × 2/3 periods; a 1 h soak at 128 × 2 had 0 xruns.

**Latency:** the board's playback path is the I2S DMA (block × DMA blocks) plus the OUT
prefill; add the host buffer and about 1 ms of USB time. `amyx-test loopback` measures the
app-to-app round trip through a line-out → line-in cable (`--digital` takes the codecs out of
the path). Measurements per block size are in [`plan.md`](plan.md).

**Board audio settings** (SysEx `A`, `amyx-test audio set k=v`, `amyx::Control::audio_set`):

| key | values | meaning |
|---|---|---|
| `mix` | `usb_only` | what the DAC plays: the host's audio (and the DSP slots' output) |
| `ch34` | `dry` (default), `off` | USB OUT 3/4: to the DAC (summed with 1/2) and to the DSP slots' USB OUT 3/4 busses, or dropped |
| `source` | `adc` (default), `loopback`, `sine` | USB IN: line in, OUT 1/2 digitally (test), or a 440 Hz −12 dBFS test sine |
| `prefill` | frames (224) | OUT ring prefill at stream start |
| `in_target` | frames (160) | IN ring fill the clock steering aims for |

The settings are RAM only: they reset at reboot.

### Channels 3/4 (FX send)

Open the PCM with 4 channels (`AudioOptions::out_channels = 4`). OUT 3/4 reach the DSP slots as
the USB OUT 3/4 busses: fx plugins (reverbs, delays, modal_res's exciter) read them by default,
so an app sends its effect signal there and its dry signal on 1/2.
`amyx-test meter --out-channels 4 --tone --tone34 1500` plays an independent tone on 3/4. With
a line loop and `ch34=dry`, its level shows up in the `t34` column.

## 4. MIDI ports

| port (cable) | host → board | board → host |
|---|---|---|
| **AMYboard Synth** (0) | the **control channel** (§6); notes for DSP slots with forwarding on (`D F`) | control replies |
| **AMYboard DIN** (1) | TRS MIDI out (thru, not to the synth) | TRS MIDI in |
| **AMYboard CV** (2) | MIDI → CV out 1/2 | CV in 1/2 → MIDI |

The MIDI endpoints are serviced in the USB interrupt. Measured round trips: TRS loop 1.7 ms,
CV port echo 0.12 ms; SysEx of 4000 B arrives byte-exact. TRS MIDI in goes to cable 1 only;
SysEx `M` reports `din_to_synth=0;amy_to_din=0` (there is no synth to route to).

## 5. CV: MIDI ↔ CV

The CV engine maps cable-2 MIDI to the two CV outs (GP8413, ±10 V) and the two CV ins (ADS1015,
−10 … +6.3 V) to cable-2 MIDI. The config is a text string set over SysEx `C S` (`amyx-test cv
set`, `amyx::Control::cv_set`). Entries are separated by `;`:

```
oN=<source>[,key=val...]   N = 0 (CV out 1) / 1 (CV out 2)
   source: off | pitch | gate | velocity | cc | pitchbend | aftertouch | clock
   ch=0..16 (0 = omni)  prio=last|low|high  ref=<note at 0 V> (60)  bend=<semitones> (2)
   v=<gate/clock volts> (5)  retrig=0|1  cc=<n>  cc14=0|1  lo= hi= (cc range, 0..10 V)
   div=<clock ticks per pulse, 24 PPQN> (6)  pw=<pulse ms> (5)
iN=<mode>[,key=val...]     N = 0 (CV in 1) / 1 (CV in 2)
   mode: off | cc | pitchbend | note | gate
   ch=1..16  cc=<n> (74/75)  cc14=0|1  lo= hi= (volts mapped to 0..max, -5..5)
   ref=<note at 0 V>  gatein=0|1|2  thr=<V> (1)  hyst=<V> (0.2)  note=<gate note> (60)  rate=<msgs/s> (200)
```

- Defaults: CV out 1 = `pitch` (1 V/oct, note 60 = 0 V, last-note priority, ±2 semitones
  bend), CV out 2 = `gate` (5 V), MIDI channel 1; CV ins off. Example:
  `amyx-test cv set "o0=pitch,ch=1" "o1=gate,ch=1" "i0=cc,cc=74" "i1=gate,note=36,thr=1"`.
- `cv save` (SysEx `C W`) stores the config and the calibration in NVS. It's refused while USB
  audio streams, because a flash write would stall the USB interrupt.
- DSP plugins' `cv_out` goes through the same calibrated CV writer as the MIDI mapping. If a
  cable-2 mapping owns that output (`oN` not `off`), the mapping wins, and `C T` counts the
  dropped values in `user_conflicts`.
- The writer sends both channels in one 4-byte GP8413 write (register 0x02, auto-increment)
  when both are pending, e.g. pitch + gate on a note-on: 216 µs instead of 2 × 165 µs.
- CV in messages are sent on change, with a deadband and a rate limit (`rate`). The ADC is
  polled every 2 ms.
- `amyx-test cv read` and `monitor` decode them back to volts.

### Calibrating CV out (1 V/oct)

The GP8413 has a gain and offset error per channel. A 2-point calibration with a meter gives
**1.000 V ± 2.5 mV per octave (±3 cents)**. The board's own ADC readback is only good for
about ±10 cents. Calibrate after 10 minutes of warm-up, with nothing connected but the meter:

1. `amyx-test cv ref 0 -5`: CV out 1 outputs nominal
   −5 V, uncalibrated. Note the meter reading `m_lo`, for example −4.9871.
2. `amyx-test cv ref 0 5`: note `m_hi`, for example 5.0213.
3. `amyx-test cv calibrate 0 -4.9871 5.0213 --save`. Stop USB audio first, or the save is
   refused.

   `amyx-test cv calibrate 0 --save` walks through steps 1–3 interactively.
4. Repeat for channel 1. Check: notes 48, 60, 72 and 84 should read −1.000, 0.000, +1.000 and
   +2.000 V (±2.5 mV) on the meter.

### Calibrating CV in

Each CV input has its own 2-point calibration (`actual = gain · nominal + offset`, nominal
being the fixed ADS1015 mapping). It applies to everything that reads CV in: CV in → MIDI,
the DSP slots' `cv_in`. The ADC only reads up to about **+6.3 V** (and down to
−10 V), so both points must stay inside that window. The calibration lives in RAM until
`cv save` (SysEx `C W`), which also stores it in NVS and is refused while USB audio streams.

- **Automatic** (recommended): patch CV out 1 → CV in 1 and CV out 2 → CV in 2. `amyx-test cv
  calibrate-in auto [--save]` (SysEx `C A3`). The outputs
  go to −4 V and +5 V for about 0.3 s, the inputs are fitted, and the outputs return to their
  previous values; CV-in → MIDI pauses meanwhile. The reference is the CV outputs, so
  calibrate them with a meter first (above) for absolute accuracy; uncalibrated outputs
  are within a few tens of mV. A fit with gain outside 0.8–1.25 or an offset above 1 V is
  rejected (`error -3`: an input isn't patched).
- **Manual** (meter, external source): `amyx-test cv calibrate-in manual <ch>` asks for a low
  and a high known voltage at CV in `<ch>`; or step by step with `cv calibrate-in point <ch> 0
  <volts>` then `point <ch> 1 <volts>`. The points must be ≥ 1 V apart.
- `amyx-test cv cal` lists all four calibrations (SysEx `C L`); `cv cal-clear in <ch>` resets
  one input to nominal.

On the test board, the automatic fit gave gains of 1.006 / 1.008 and offsets of −6 / +9 mV
(reading error at ±5 V before: about 30–50 mV).

## 5b. DSP slots (native firmware)

The native firmware hosts up to **8 DSP plugins** ("slots") written against the plain-C API
`dsp/amyx_dsp.h` (API 2), the same source the Linux host harness
(`host/dsp-host`) runs. Plugins are built in from
`dsp/plugins.list` (one directory per line, `dir == <name>` of
`amyx_dsp_plugin_<name>`), the Korg logue SDK v2 units of `dsp/logue/logue.list`
(compiled per instance with prefixed symbols, as `<unit>_<k>`; only if `logue/fetch.sh` has been
run; each instance can be in one slot at a time), plus the built-in test plugin `burn`. Control is SysEx `D`
(`amyx-test dsp ...`, `amyx::Control::dsp_*`).

**Signal flow, per block** (32 frames at 32 × 4, 0.73 ms):

1. Float busses, −1 … +1. Inputs: ADC L/R, USB OUT 1–4. Outputs, pre-filled with the dry
   routing of the current `A` settings: DAC = USB 1/2 (+ 3/4 with `ch34=dry`; silent with
   `source=loopback`), USB IN 1/2 = the IN source (`adc`/`loopback`/`sine`).
2. **Inline slots** (core 1, the audio task), in slot order:
   - `mode=ser` (default): in series; each slot sees the output busses as the previous one
     left them (insert effects on the DAC, FX sends that add to it).
   - `mode=par`: runs on a copy of the busses from before the inline chain; its change is
     added after the serial slots.
3. **Worker slots** (`core=0`): a core-0 task runs them in series on the inline chain's
   output, **one block behind** (+0.73 ms while a worker slot is loaded). A missed deadline
   outputs the delayed dry signal (no time jump) and counts a miss. Loading the first / unloading
   the last worker slot shifts the output by one block (an audible tick on tones);
   `D O delay=on` keeps the delayed path engaged so worker slots load without it.
   `D O wdelay=2` gives the worker two blocks per job (pipelined, +2 blocks latency): with one
   block, the worker's real deadline is shorter than the block (it starts when the audio task
   posts the job), so heavy worker slots (modal_res) miss at peaks; with two, a worker load
   of 95 % mean / 101 % max ran without misses.
4. DAC = the DAC busses (never exact zero), USB IN 1/2 = the USB IN busses, or with
   `D O cap=dac` a copy of the DAC busses (**device compare**: feed a test signal on USB OUT 1/2,
   capture the board's processed result on USB IN and compare it with the host harness).

**Budget and safety:**

- At load, the host measures the plugin's cost on −20 dBFS noise (16 blocks; initial
  parameters from the load command apply) and refuses it if the inline slots would exceed
  **70 %** of a block (core 1; 174 150 cycles at 32 frames) or the worker slots **85 %**.
- At run time: when the inline chain takes more than 85 % of a block, the costliest inline
  slot gets an overrun; 8 in a row **auto-bypass** it (5.8 ms crossfade). Sustained worker
  misses (leaky bucket, about 8–16 blocks) auto-bypass the costliest worker slot. Sustained inline
  overload shared by several slots (the costliest changes from block to block, so no slot gets 8 in
  a row) trips an inline leaky bucket (+2 per overrun block, −1 per good block): the slot with the
  most cycles in those overrun blocks is bypassed (ties: the highest slot index), then the next
  one if the overload continues.
  `bypass <slot> off` re-enables it.
- Per-slot cycles (mean/max in % of the budget), overruns and misses are in `D S` and in the
  `S` reply (`dsp=`, `dsp_total=`, `dsp_worker=`, `dsp_miss=`, `dsp_over=`), next to
  `i2s_late` and `i2s_period_max`.
- Memory: a 6 MB PSRAM arena (`mem`) and a 64 KB internal-SRAM arena (`fast_mem`). Each loaded
  slot gets one block of each, sized by its plugin's `mem_req()` (first fit, freed on unload,
  zeroed on every (re)load); a load is refused when no free block is big enough (`D L` shows
  the largest free block). The slot host's real-time code and all plugins run from IRAM.
- Bypass, load, unload and auto-bypass crossfade over 5.8 ms. Loading/unloading while
  streaming is glitch-free (measured: 0 discontinuities for gain, EQ and reverb load/unload
  cycles on a 1 kHz tone).

**Per-plugin profiles** (`dsp/profiles/esp32s3_<rate>_<block>x<dma>.txt`, compiled
in for the matching build; written by `amyx-test dsp profile`): one line per plugin,
`<plugin> mean=<cyc> p99=<cyc> max=<cyc> core=<0|1> wdelay=<1|2> [sp99=<cyc>] [heavy] [spike=<cyc> spike]` (cycles per
block; `p99`: typical use, from which the runner derives `core`/`wdelay`; `sp99`: the p99 of the
stress phase; `spike`: reconfigurations such as model/engine changes cost more than a block; other
`name[=n]` tokens are ignored).
- `D A` without `core=` takes the profile's core (inline without a profile); `core=` overrides.
- Split slots (API v6, 4i; inline only): profile tokens `split parts=<n> part=<cyc> part_sp99=<cyc> mix=<cyc> mix_sp99=<cyc>`
  (per-part and num_parts + process_mix costs; `D L` shows `/split=<parts>/<part>/<part_sp99>/<mix>/<mix_sp99>` in `prof=`).
  Admission per core: core 1 `mix + ceil(n/2)*part + 4000` <= 70 %, core 0 `floor(n/2)*part` + the worker slots <= the
  worker limit capped at 90 % (n = num_parts at the load-time settings, raised to the profile's `parts`; costs =
  max(profile sp99, noise measurement of each part and the mix)). If core 0 can't take its share the slot is admitted
  serial (`split=admit_serial`, process()) when that fits inline, else refused. `D S` adds
  `split=on|serial|admit_serial|off,est0=,c0=,wait=,part_late=,steals=,split_off=` (est = core 1's share); `D H` adds
  `split=,c0=<mean>/<p99>/<max>,part=<p99>,part_max=,mix=<p99>,mix_max=,wait=<p99>,wait_max=,part_late=,steals=,split_off=`
  with `h<i>` mean/p99/max = the core-1 critical path (own parts + barrier wait + num_parts + mix).
- Admission with a profile line uses the profile's measured cost (sp99, or p99 without one; for split lines c1 = sp99 and c0 = `c0_sp99`), so the same load always lands in the same place; the load-time noise measurement is only a safety bound, used when it exceeds the profile value by more than 25 % (a configuration the profile didn't cover). Without a profile line: the noise measurement (second-worst block + 20 %). Note-driven plugins (category osc/synth with `note_on` or `midi`) are measured with a held note (48, velocity 0.8), so a sleeping voice doesn't measure ~0; one that still reports `is_silent` on every measured block gets a floor of 10 % of the block (the reply says so). A load with one part at its settings is admitted serial. A load without `core=` that doesn't fit inline falls back to the worker (`core_src=fallback`) when it fits there.
- (Before 4i/v7:) admission used max(profile sp99, or p99 without one, the load-time noise measurement); placement
  (`core`/`wdelay`) is decided on the typical p99,
  since reconfiguration spikes make max meaningless. `spike` plugins get a warning on load.
- The worker deadline is the largest profile `wdelay` of the loaded worker slots (re-evaluated
  on load and unload, a one-block time step if it changes); `D O wdelay=1|2` overrides it,
  `wdelay=auto` returns to the profiles. `D L` shows each plugin's profile and the source of
  the current wdelay; `heavy` plugins get a warning on load.
- Runtime stats for profiling: `D H [slot]` gives per slot `n` (blocks), `mean`, `p99` (1/8-octave
  histogram) and `max` cycles per block plus worker `miss`es since `D H R <slot|*>`
  (`amyx-test dsp cycles [slot] [--reset]`, libamyx `dsp_cycles()`).

**MIDI and CV control:**

- Maps `D M src=cc|nrpn|pb|cv0|cv1,ch=0..16,num=N,slot=S,param=P[,lo=,hi=,curve=lin|log|sq]`:
  cable-0 CC (7-bit), NRPN (14-bit: CC 99/98, then 6/38), pitch bend, or CV in 1/2 (−5 … +5 V,
  sampled per block) → a parameter between `lo` and `hi` (default: the parameter's range,
  log curve for `LOG` parameters).
- `D F <slot> 1 [ch]` forwards cable 0 (only MIDI channel `ch`, if given) to the slot, parsed into the API's events: note on
  (velocity 0 → note off), note off, all notes off (CC 120/123), pitch bend (in semitones, after
  the `bend=` range, default ±2), tempo (from MIDI clock F8 or `D O tempo=`), and the rest as
  raw `midi()` (unmapped CC, aftertouch, program change; not SysEx). Mapped CCs are not
  forwarded. Cable-0 messages that no map or slot takes count as `c0_ignored`.
- API v9 plugins (`D P` events `x`, per-note events: modal_res 1.3) get the forwarded MIDI through
  the MPE translator (`dsp/mpe/amyx_mpe.h`) instead: note ids, note_on_ex/note_off_ex (strike and
  release velocity), per-note expression. `D F <slot> 1 mpe=1` (or `D A ... mpe=1`) turns on MPE
  zones: the MPE Configuration Message (RPN 6 on channel 1/16) sets them, before it a lower zone
  with 15 members; member-channel bend -> the note's TUNING (+-48, RPN 0 on a member sets the
  zone's range), channel pressure -> PRESSURE, CC 74 -> BRIGHTNESS; the master channel (and
  channels outside the zones) play ordinary voices, their bend is the global bend (`bend=`
  range), their pressure every voice's PRESSURE; poly aftertouch -> that key's PRESSURE. With
  mpe=1 the slot listens on every channel (the channel filter is ignored). mpe=0 (the default):
  plain MIDI with synthesized note ids, as before for the sound. `mpe_bend=` sets the member
  channels' bend range (default 48; an RPN 0 overrides it). Plugins with `AMYX_DSP_FLAG_NOTE_CC`
  (modal_res 1.5) get the CCs (but bank, data entry/RPN/NRPN, sustain, member CC 74 and the
  channel-mode CCs) as per-note CC kinds: a member channel's per note, the others' for every
  voice, instead of raw `midi()`.
- A plugin's `cv_out` values go to the CV outs through the CV writer (a cable-2 mapping on
  that output wins).

## 6. SysEx control reference

The control channel is on cable 0 (AMYboard Synth). Requests and replies are 7-bit ASCII
between a fixed prefix and F7:

```
request:  F0 00 03 45 7A 58 <cmd> [ascii args] F7        (7A 58 = 'z' 'X')
reply:    F0 00 03 45 7A 58 <cmd> <ascii text> F7         ('?' + "unknown command" if unknown)
```

**Request id (optional):** a request may carry `40 <id_hi> <id_lo>` (`'@'` and a 14-bit id in
two 7-bit bytes) right before `<cmd>`; the reply then carries the same three bytes before its
`<cmd>`. Requests without it get the old reply format. Every client sees every reply on the
Synth port, so with several clients (threads or processes through the ALSA sequencer) each
should send ids and ignore replies with ids it didn't send; libamyx's `Control` does (random
start id per object) and falls back to the id-less format on firmware without `rid` in the
`I` reply's `caps`. `amyx-test ctl-stress --clients 4` checks this. Without ids, keep one
request in flight per board.

| cmd | args | reply |
|---|---|---|
| `I` | | `fw=amyboard-expander v5.4.1;date=...;mode=expander;part=ota_0;block=64;dma=4;cables=3;caps=rid,midi_route,cv_in_cal` (amyx: `fw=amyx ...;caps=rid,cv_in_cal,dsp;synth=none`; the example before it is the earlier tulipcc dev build's) |
| `S` | `R` = also reset the counters | `alt=1/1;out_ring=min-max;out_under=;out_over=;in_ring=min-max;in_under=;in_over=;corr=<ppm>;rx=a/b/c;tx=a/b/c;din_rx=;din_tx=;drop=synth/tx;c0_ignored=;missed=out/in;incomplete=out/in;late=out/in;corr_range=min/max;in_avg=;i2s_late=;i2s_period_max=<us>;i2s_lost=` (native with DSP slots also `;dsp=<slot>:..|..;dsp_total=;dsp_worker=;dsp_miss=;dsp_over=`) (`missed`: USB frames without a packet; `late`: iso re-arms after the next SOF; `i2s_lost`: blocks lost in stalls longer than the DMA queue, rings resynced) |
| `A` | `[k=v;...]` (§3) | current settings: `mix=..;ch34=..;source=..;prefill=..;in_target=..;alt_out=..;alt_in=..` or `error: bad 'k=v'` |
| `C` `G` | | the CV config text |
| `C` `S` | `<config text>` | `ok` / `error: ...` |
| `C` `W` | | `saved` / `refused: USB audio is streaming` |
| `C` `K` | `<ch>,<m_lo>,<m_hi>` | `ok gain=.. offset=..` (2-point calibration from the meter readings at nominal −5/+5 V; RAM until `C W`) |
| `C` `R` | `<ch>,<volts>` | `ok` (output a nominal, uncalibrated voltage) |
| `M` | `[din_to_synth=0\|1;amy_to_din=0\|1]` | `din_to_synth=..;amy_to_din=..` or `error: bad '...'` (TRS MIDI routing, §4; not stored) |
| `C` `T` | | `rx=;tx=;dac=;dac_err=;coalesced=;render=;conflicts=;limited=;writer_max_us=;single=;pair=;single_us=;pair_us=;user=;user_conflicts=` (`single`/`pair`: 1- and 2-channel DAC writes with their mean I2C µs; `user`: DSP plugins' `cv_out` values) |
| `C` `L` | | `out0=g,o,valid;out1=..;in0=..;in1=..` (all calibrations) |
| `C` `A` | `[mask]` (1 = in 1, 2 = in 2, 3 = both, default) | automatic CV-in calibration (§5): the `C L` text, or `error -3: input did not follow ...` / `error -4: no ADC reads` |
| `C` `P` | `<ch>,<point 0\|1>,<volts>` | manual CV-in point: `ok point 0`, then the `C L` text after point 1, or `error <n>` |
| `C` `X` | `o<ch>` \| `i<ch>` | clear one calibration (RAM): the `C L` text |
| `D` `L` | | `n=;plugins=<name>:<category>:<ver>[:bg=<swap_blocks>][:bus=<in>/<out>][:lat=<frames>][:fp=strict\|contract\|fast][:nocv][:svc][:prof=<mean>/<p99>/<sp99>/<max>/c<core>/w<wdelay>[/heavy][/spike=<cyc>]],...;fp=table\|strict\|contract\|fast;mk_fixed=1;profiles=;wdelay=;slots=;block=;budget=<cycles>;mem=;mem_free=;fast=;fast_free=;psram=` (native). `svc`: the plugin uses the API v10 host services (`init_ex`; the board has no data files, so a ROM plugin reports `MISSING: ...` in `D S` `status=` and plays silence; shared blocks live in PSRAM). `nocv`: the plugin declares `AMYX_DSP_FLAG_NO_CV_IN` (it never reads the CV inputs; the slot host may skip it while silent despite live CV). `fp=` per plugin: the FP mode the plugin was compiled with (`dsp/fp_modes.txt`); the global `fp=`: the build's `AMYX_DSP_FP_MODE` (`table` = per plugin from the table, else one forced mode; `strict` builds are bit-exact with the host harness's strict build, for `compare`/`D T` parity tests). API v5: `bus` = hex `bus_in`/`bus_out` masks (bit k = `AMYX_DSP_IN_k`/`OUT_k`, `80000000` = declared empty), shown when either is declared; `lat` when non-zero |
| `D` `P` | `<plugin> [<from>]` | `name=;cat=;ver=;license=;desc=;api=;[display=<name>;]events=<nbtmsrgx>;[swap_blocks=;][info=1;]presets=<n>[:a\|b];[slot=<i>;]np=<num_params>;from=<k>;p<i>=<name>,<unit>,<min>,<max>,<def>,<flags>,<group>,in\|out,<value>`. `flags` is the bit mask 1 = log, 2 = stepped, 4 = output (v5), 8 = CV-only (v5: only meaningful with the board's CV inputs; LV2 builds omit it). API v5: `group` (empty = none), `out` = `AMYX_DSP_PARAM_OUTPUT` (read-only monitor value); `value` is the current value of the first loaded instance (`slot=`), from `get_param` when the plugin has it, else the host-tracked value; empty without a loaded instance. `info=1`: the plugin has API v8 labels, read with `D I`. Paged: the params from `from` (default 0) while they fit the reply, then `next=<k>` (ask `D P <plugin> <k>`; the plugin fields come with every page). `display=`: the API v10 `display_name`. The slot host keeps the values of up to 128 params per slot (`DSP_MAX_PARAMS`; beyond: the default is shown) |
| `D` `I` | `<plugin> [<from>]` | API v8 param labels (kept out of `D P`, which is near the 2100-byte reply size for large plugins): `name=;n=<num_params>;from=;i<k>=<label>,<short label>,<v>:<label>\|<v>:<label>...` from param `from` on; `next=<k>` when the reply was full (ask again from `k`). Empty fields = none (the label is then derived from the name); the points are marks on continuous params |
| `D` `S` | | per slot `s<i>=<plugin>,cat=,core=,mode=ser\|par,state=,bypass=,auto=,fwd=,ch=,mpe=-1\|0\|1,est=,mean=,max=,over=,miss=,autocount=,qdrop=,fade=,...,profiling=0\|1,silent=,silent_no=<events>/<cv>/<bus>/<plugin>,frames_load=,frames_reset=,reset_at=,stream0_y=[,status=<text>]` (or `s<i>=-`; `status` for API v10 plugins: their last status line, empty = none; `silent` = blocks whose process() was skipped (API v7 `is_silent`: nothing drained or pending, every `bus_in` bus and, unless `AMYX_DSP_FLAG_NO_CV_IN`, `cv_in` exactly zero), `silent_no` = why blocks weren't skipped the busses checked are the plugin's `bus_in_now()` when it has one (API v7, e.g. modal_res: only the selected exciter), else `bus_in`; debug: `D O silentadc=0` ignores the ADC busses, `D O silent=0` disables skipping); frames_load/frames_reset = frames process() rendered since the load / the last reset; `reset_at` = frames_load when the last reset was applied (exact compare X, written by the executing thread); `marker_y` = frames_reset at which the first USB OUT 1 sample == 0.5 (compare's marker, global `usb_out_marker=` = its stream index) was the slot's input -- compare's exact Y is `marker_y - mk` (firmware with `D L mk_fixed=1`; older firmware recorded the marker one block late: `- block`), independent of extra leading frames in the host's stream; `stream0_y` = frames_reset at which USB OUT stream frame 0 was (or, if trimmed/dropped, would have been) the slot's input (exact compare Y, from the OUT ring's stream index; -1 = no stream since load); with the global `usb_out_frames=` (USB OUT frames consumed since the playback stream started), `block_frame=` `frames_sampled=1` and `usb_out_pads=<events>:<frames>:<first stream index>;usb_out_skips=...` (silence in the bus / stream frames that never reached it, since the stream started) all sampled in one audio block -- the compare protocol: X = frames_load - frames_reset, Y = frames_reset - usb_out_frames); `total=;worker=;miss=;over=;cap=;bend=` |
| `D` `A` | `<slot> <plugin> [core=0\|1] [mode=par] [fwd=1] [measure=1] [mpe=1] [<param>=<value>...]` | `ok slot=.. est=<%>` or `error: over budget ...` / `needs mem ...`; `measure=1` (profiling runs): admission ignores the profile (noise estimate only), worker limit 100 % |
| `D` `U` / `Z` | `<slot>` | unload / reset the plugin's state (tails) |
| `D` `V` / `G` | `<slot> <param> <value>` / `<slot>` | all values `name=<v>\|<text>;...` (current values: `get_param` when available). `V` on an output param: `error: '<p>' is an output (read-only) param` `G <slot> meters=1` appends `;@in_l=;@in_r=;@out_l=;@out_r=` (dBFS, one decimal, floor -90): per-block peaks held ~0.5 s, then falling ~20 dB/s, computed by the executing thread (audio task, worker, split path). in = the slot's input pair (mod/del/rev fx: the first declared `bus_in` pair, USB OUT 3/4 > 1/2 > ADC; inserts (masterfx, util), osc/synth or nothing declared: the DAC bus before the slot, i.e. the pre-fill); out = the DAC bus after the slot. Metering runs only while polled (idle after ~3 s without `meters=1`; the first poll after that reads the floor) |
| `D` `B` / `F` / `K` | `<slot> <0\|1>` / `<slot> <0\|1> [ch] [mpe=0\|1] [mpe_bend=<0..96>]` / `<slot> <preset>` | bypass (0 also clears an auto-bypass) / MIDI forwarding (`mpe=`: API v9 plugins, MPE zones; `D S` `mpe=` -1 = not a v9 plugin) / load preset |
| `D` `T` | `fp [n]` / `<plugin> <blocks> [split=1] [dump=<block>] [<param>=<v>...]` | deterministic test renders in the control task, for host/board arithmetic parity (host side: the same algorithm). `fp`: FNV-1a hashes of sqrtf, x/y, 1/x, 1/sqrtf, expf, logf, sinf, cosf, powf, tanhf over n LCG inputs (`n=;sqrt=;div=;...`). `<plugin>`: a scratch instance (own memory), every in bus fed LCG noise bursts (960 of every 24000 frames, ±1e-20 offset), out busses zeroed per block, background() run to completion before each block, process() or (split=1) num_parts/parts in order/process_mix; cumulative FNV-1a over all out busses every 100 blocks: `b100=;...;plugin=;blocks=;split=;hash=;ms=` (blocks the control task for ~1 s per 2000 modal_res blocks) |
| `D` `E` | `<plugin> <param>` | enum labels of a stepped param: `plugin=;param=;from=<min>;n=;truncated=0\|1;src=slot<i>\|scratch\|none;v0=<text>;v1=...` (`v<k>` = value from+k; at most 64 steps, `truncated=1` beyond; text from `param_str`, the number when it returns nothing). Uses a loaded slot's instance, else a scratch instance (init only); if that can't be allocated: `error: ... load it in a slot first` |
| `D` `N` | | memory: `int_free=;int_largest=;int_min=;psram_free=;psram_largest=;hwm=<task>:<free stack bytes>,...` (task stack high-water marks) |
| `D` `W` | `[R]` | voice-parallel split (API v6, 4i), per split slot: `split=on\|off;w<i>=<plugin>,mode=split\|serial\|off,n=<blocks>,serial=,parts_c0=,parts_c1=,late=,offs=,hard=<n>/<max cyc>,crit=<mean>/<max>,c1=,c0=,wait=,mix=,wake_us=<mean>/<max>` (cycles per block; `crit` = core 1 from the steal to the end of process_mix, `mix` includes num_parts, `late` = parts mixed as silence, `hard` = block starts that waited for a late part, `offs` = leaky-bucket trips to serial); `R` resets. `D O split=on\|off` (on re-arms tripped slots; off = process()) |
| `D` `M` / `X` | `src=..,ch=..,num=..,slot=..,param=..[,lo,hi,curve]` (none: list) / `<map>` or `*` | `ok map=<i>` / map list; output params can't be mapped |
| `D` `O` | `[cap=src\|dac] [bend=<st>] [tempo=<bpm>] [delay=auto\|on] [wdelay=1\|2]` | the options |
| `D` `H` | `[slot]` / `R <slot\|*>` | `h<i>=<plugin>,core=,n=,mean=,p99=,max=,miss=;...;budget=;rate=;block=;wdelay=` / `ok` (reset) |
| `D` `R` / `Q` | — / `[n] [calls]` | reset the stats / calibration-kernel cycles (`kernels.c`, IRAM and flash copies) |
| `R` | | `reboot`, then a plain restart about 100 ms later |
| `B` `0` | | `rom bootloader`: restart into the ESP32-S3 ROM's USB download mode (for esptool) |
| `B` `1` | | `booting ota_1 (...)`: boot the other OTA slot (the stock firmware), or `error: no valid app in the other OTA slot` |

Example with alsa-utils: `amidi -p hw:AMYboard,0,0 -S 'F0 00 03 45 7A 58 49 F7' -d -t 1`.

## 7. Host software: libamyx and amyx-test

`host/` builds with CMake. It needs rtaudio ≥ 6.0.1 (ALSA API), rtmidi ≥ 6.0
(ALSA API), alsa-lib, and optionally sdl3 for amyx-test's comparison backend. It installs:

- `libamyx` (C++17; CMake package `amyx`, target `amyx::amyx`; pkg-config `amyx`);
- `amyx-test`;
- the examples.

```cpp
#include <amyx/amyx.hpp>
auto board = amyx::find_board();                  // or find_board("<serial>")
amyx::MidiPort synth, cv;
synth.open(*board, amyx::Role::Synth);            // ALSA sequencer, rawmidi fallback
cv.open(*board, amyx::Role::Cv);
amyx::Control ctl(synth);                         // SysEx control client
ctl.audio_set("ch34=amy");
amyx::Audio audio;
amyx::AudioOptions opt; opt.out_channels = 4;     // 128 x 2, split streams, SCHED_RR 70
audio.open(*board, opt, [](int16_t *out, unsigned frames, unsigned ch) { /* fill */ },
                        [](const int16_t *in, unsigned frames, unsigned ch) { /* read */ });
audio.start();
cv.note_on(1, 72, 100);                           // CV out 1 = +1 V, CV out 2 = gate
```

`examples/amyx_play.cpp` is a complete template. amyx-test commands: `list`, `info`, `stats`,
`audio`, `cv`, `midi-route`, `dsp`, `reboot`, `meter`, `loopback`, `monitor`, `midi-mon`, `midi-send`,
`ctl-stress`, `selftest`.
See its README.

After `reboot`, the board re-enumerates in about 3 s, and the card index or sequencer client
can change. Close the ports, call `amyx::wait_for_board(serial, timeout)`, then open again.

## 8. Limits

- **Linux only.** Windows' class driver doesn't support implicit feedback; macOS is untested
  and not a target.
- **S16 only, one rate per build** (48 kHz default, or 44.1 kHz). S32 doesn't fit the USB FIFO
  RAM next to CDC and MIDI; a PipeWire graph at another rate resamples the board.
- **Implicit feedback:** playback runs only while capture streams. The kernel handles that.
  The input stream can't be disabled on the device side.
- **One audio client.** `hw:` is exclusive. A JACK/PipeWire route works (RtAudio `UNIX_JACK`
  through pipewire-jack), but only with the graph at 44.1 kHz, and with about 24 ms latency.
- Board settings (`A`) and the MIDI switches (`M`) are not persistent; only the CV config and
  the CV out/in calibrations are (`C W`).

## 9. Recovery

- **Back to the stock firmware:** `amyx-test reboot other` (SysEx `B1`) boots the other OTA
  slot. In the stock firmware, `amyboard.upgrade()` or the web flasher reinstall as usual.
- **ROM bootloader without buttons:** `amyx-test reboot bootloader` (SysEx `B0`). The board
  enumerates as the ESP32-S3 USB download device. Flash with
  `esptool --chip esp32s3 write-flash ...` (or `idf.py flash`), then power-cycle, or use
  `esptool ... --after hard-reset`.
- **Wedged board:** use the UART0 debug header with a USB-UART adapter and esptool ≥ 5
  (`--before default-reset --after hard-reset`). Hold BOOT while resetting if the adapter has
  no DTR/RTS reset. Opening a DTR/RTS-wired adapter resets the board.
- Full re-flash of the stock image: see [firmware.md](firmware.md), option 3.
