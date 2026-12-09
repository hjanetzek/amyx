# amyx host: libamyx, amyx-test, amyx-dsp, the LV2 bundles, the widget runner

This directory holds the Linux host software for the AMYboard running the amyx firmware
(`caf0:4019`: UAC2 audio with 2 or 4 out / 2 in, three USB-MIDI cables Synth/DIN/CV, and the
SysEx control channel). The user documentation is
[`docs/usb_interface.md`](../docs/usb_interface.md); the design and the
measurements are in [`docs/plan.md`](../docs/plan.md) §4.

- **libamyx**: a C++17 library for C++ programs that drive the board (RtAudio + RtMidi on
  ALSA, plus discovery and the SysEx control client).
- **amyx-test**: the test and control tool, a thin client of libamyx.
- **dsp-host/**: `amyx-dsp`, the host harness for the DSP slot plugins
  (`dsp/amyx_dsp.h`): offline WAV, real-time, bench, check and board compare
  modes, plugin tests, the ESP cross-check (`make esp-lint`) and the logue SDK unit adapter.
  See [dsp-host/README.md](dsp-host/README.md).
- **examples/**: `amyx_play.cpp`, the template for an application.
- **lv2/**: the per-plugin LV2 bundles (wrapper, offline host, tests). **ui/**: the uniwidgets
  runner for board and host instances (Python, PySide6).
- **linux/**: udev rule and WirePlumber rule. **phone/**: the s3ve3g bring-up script and its
  handoff notes.

## Build

CMake. It needs rtaudio ≥ 6.0.1 and rtmidi ≥ 6.0, both with their ALSA API, plus alsa-lib and
pkg-config. sdl3 is optional, only for amyx-test's comparison backend.

```
cmake -B build [-DAMYX_WITH_SDL=OFF] [-DBUILD_SHARED_LIBS=OFF] [-DCMAKE_INSTALL_PREFIX=/usr]
cmake --build build
ctest --test-dir build          # amyx-test selftest (no device)
cmake --install build
```

`make` is a wrapper around the same steps. It also symlinks `./amyx-test`.

Installed files:

- `lib/libamyx.so.0`
- `include/amyx/*.hpp`, and the older C headers under `include/amyx/c/`
- the CMake package `amyx` (`find_package(amyx)`, target `amyx::amyx`)
- `lib/pkgconfig/amyx.pc`
- `bin/amyx-test`
- `share/doc/amyx/examples/`

## libamyx

| header | |
|---|---|
| `amyx/amyx.hpp` | umbrella; `discover()`, `find_board(sel)`, `wait_for_board(sel, timeout)`; `Board` (card, id, serial, USB path, PCM channels, MIDI ports by `Role::Synth/Din/Cv` with rawmidi and sequencer addresses); `amyx::Error` / `amyx::Timeout` |
| `amyx/audio.hpp` | `Audio`: open(board, `AudioOptions`, output fn, input fn) / start / stop / close. Split RtAudio streams on `hw:`; S16, exactly 44100 Hz (otherwise refused); 2 or 4 out ch; SCHED_RR (checked; `require_rt`); `/proc` xrun monitor (`xruns()`); `info()` with hw_params and the RT state |
| `amyx/midi.hpp` | `MidiPort`: open(board, role, `MidiApi::Auto/Seq/RawMidi`); `send()` takes any byte stream; note/cc/bend helpers; listeners get complete messages; `MidiParser` |
| `amyx/control.hpp` | `Control(synth_port)`: `info()`, `stats(reset)`, `audio()` / `audio_set()`, `cv_config()` / `cv_set()` / `cv_save()` / `cv_calibrate()` / `cv_ref()` / `cv_stats()`, `reboot(Plain/Bootloader/OtherSlot)`, raw `request()`. Serialized requests, matched by command byte, with timeouts |

The thread-safety rules are in the header comment of `amyx.hpp`. In short:

- discovery is reentrant;
- each object can be used from any thread, but open and close it from one owner thread;
- `send()` is serialized internally; control requests carry request ids, so several threads,
  `Control` objects or processes can use one board at once (older firmware: serialized);
- callbacks run on library threads: the output and input callbacks run concurrently on two
  realtime threads, and MIDI listeners run on RtMidi's or the rawmidi reader's thread.

Don't close an object from inside its own callback.

The C APIs from Phase 0 are still in the library, unchanged: `amyx_card.h` (sysfs discovery
and `/proc` PCM status), `amyx_midi.h` (rawmidi), `amyx_rtaudio.h` and `amyx_rtmidi.h`.
`amyx_audio.[ch]` (SDL3) is built into amyx-test only.

The minimal program is `examples/amyx_play.cpp`:

```
c++ -std=c++17 -O2 amyx_play.cpp $(pkg-config --cflags --libs amyx)
```

## amyx-test

Common options: `--board SERIAL|ID|INDEX` (default: the first board), `--midi auto|seq|rawmidi`,
`--timeout MS`. Exit status 0 = ok, 1 = usage, 2 = error (no board, busy device, control
timeout).

| command | what it does |
|---|---|
| `list [--all] [--no-query] [--rtaudio]` | boards with serial, USB path, PCM channels, the three MIDI ports (rawmidi + sequencer), and firmware/audio settings over SysEx. `--all` lists every ALSA card |
| `info` | SysEx `I`: firmware, build date, partition, AMY block/DMA, cables |
| `stats [--reset] [--cv] [--raw]` | SysEx `S`: alt settings, ring min-max, under/overruns, clock correction, MIDI counters; `--cv` adds the CV engine counters |
| `audio get` / `audio set k=v...` | SysEx `A`: `mix=usb+amy\|usb_only\|amy_only ch34=amy\|dry\|off source=adc\|loopback\|sine prefill=N in_target=N` |
| `cv show [--raw]`, `cv set "<text>"... [--save]`, `cv save`, `cv stats` | the CV mapping (SysEx `C G/S/W/T`); config syntax in usb_interface.md §5 |
| `cv ref <ch> <volts>`, `cv calibrate <ch> [<m_lo> <m_hi>] [--save]` | meter calibration of CV out (ch 0/1); without the readings it runs interactively |
| `cv cal`, `cv cal-clear out\|in <ch> [--save]` | all CV calibrations (SysEx `C L`); reset one (`C X`) |
| `cv calibrate-in auto [<ch>] \| manual <ch> \| point <ch> <0\|1> <volts> [--save]` | CV-in calibration: `auto` through CV out N → CV in N loop cables (`C A`), `manual` asks for two known voltages (`C P`); usb_interface.md §5 |
| `midi-route [din_to_synth=0\|1] [amy_to_din=0\|1]` | SysEx `M`: TRS MIDI routing (not stored) |
| `dsp list`, `dsp info <plugin>`, `dsp status` | DSP slot host (native firmware, SysEx `D`): plugins with category/version/license, params and presets; slots with cycles (mean/max % of the block budget), overruns, worker misses, auto-bypass |
| `dsp load <slot> <plugin> [<param>=<v>...] [--core 0\|1] [--parallel] [--fwd]`, `dsp unload <slot>` | load (cost measured, refused over budget) / unload; `--core 0` = core-0 worker (+1 block) |
| `dsp set <slot> <param> <v>`, `dsp get`, `dsp bypass\|forward <slot> on\|off`, `dsp preset <slot> <n>`, `dsp reset <slot>` | parameters, bypass (off clears an auto-bypass), cable-0 MIDI forwarding, presets, clear tails |
| `dsp map "<kv>"`, `dsp maps`, `dsp unmap <i\|all>`, `dsp opt [cap=src\|dac] [bend=] [tempo=] [delay=auto\|on]`, `dsp stats-reset` | CC/NRPN/pitch-bend/CV → parameter maps; device-compare capture (`cap=dac`), bend range, tempo, fixed worker latency; usb_interface.md §5b |
| `ctl-stress [--clients N] [--seconds N]` | N control clients on their own sequencer connections and threads; every reply must answer its own request (request ids). PASS/FAIL |
| `cv read [--seconds N]` | CV in values, decoded from the CV port's MIDI per the CV-in mapping |
| `reboot [plain\|bootloader\|other] [--wait]` | SysEx `R` / `B0` / `B1`; `--wait` waits for re-enumeration and reconnects |
| `meter [opts]` | audio test, below |
| `loopback [--digital] [--seconds N] [--frames N] [--periods N] [--interval MS]` | round-trip latency: a pulse every 250 ms on OUT 1/2, detected on IN L; analog loop (line out → line in) or `--digital` (board `source=loopback`). Sets `mix=usb_only ch34=off` for the test, then restores the settings |
| `monitor [--interval MS] [--seconds N] [--plain]` | live text view: alt settings, ring levels, under/overruns, MIDI rates, CV engine counters, CV in values (map a CV in first, e.g. `cv set "i0=pitchbend"`) |
| `midi-mon [--role synth\|din\|cv\|all] [--seconds N]` | prints incoming messages |
| `midi-send [--role ...] HEX...` | sends bytes (`90 3c 64`, `903c64`, `0xf07d01f7`) |
| `selftest` | analyzer, MIDI parser and kv parser, without a device |

### `meter`

The default backend is `rtaudio-alsa`, through `amyx::Audio`. `rtaudio-jack` uses RtAudio's
JACK API. `sdl` is the SDL3 comparison backend, stereo only, ≥ 384 frames. `--duplex` uses
RtAudio's linked duplex stream through the old C API, only to show its hidden playback xruns.

| option | default |
|---|---|
| `--seconds N` | 10 |
| `--frames N` / `--periods N` | 128 / 2 |
| `--out-channels 2\|4` | 2 |
| `--rt PRIO` | 70 (0 = off) |
| `--tone` / `--tone-freq HZ` / `--level DB` | off (silence) / 1000 Hz / −30 dBFS; the level is clamped to ≤ −12 dBFS |
| `--tone34 HZ` / `--level34 DB` / `--silence34` | ch 3/4 get an **independent** tone: 1500 Hz |
| `--no-playback` / `--no-capture` | |
| `--no-control` | no board stats |
| `--dump F.wav` | the raw capture |
| `--disc-thresh PCT` | 1 |

One line per second:

- per capture channel: peak / RMS dBFS, the zero-crossing frequency, and `d` =
  discontinuities. A sine recurrence predictor is armed only for a single sine above −40 dBFS,
  such as the board's `source=sine`.
- with `--tone`, `t12` / `t34` = the Goertzel level of the ch 1/2 and ch 3/4 tones in the
  capture. With a line loop and `ch34=dry` both tones show up; with `ch34=off` only t12 does.
- capture rate in ppm and the longest gap between capture blocks;
- `out`: per-channel peak of what was sent;
- `xrun p/c`: kernel-side playback/capture xruns from `/proc`;
- `board ring out min-max / in min-max`, plus the board's under/overruns since the first second.
  At t = 1 s the meter resets the board counters (SysEx `S R`), so start-up transients drop
  out.

Exit codes:

| code | meaning |
|---|---|
| 2 | open failed |
| 3 | no capture |
| 4 | discontinuities |
| 5 | capture rate off by more than 1000 ppm |
| 6 | host xruns |
| 7 | board under/overruns |

A test with the board's digital test source:

```
amyx-test audio set source=sine
amyx-test meter --out-channels 4 --tone --seconds 600
```

## Background: RtAudio findings (6.0.1, AMYboard, Linux 7.3)

Read from the RtAudio 6.0.1 source (`RtApiAlsa`) and checked against the running
stream through `/proc/asound/AMYboard/pcm0{p,c}/sub0/{hw_params,sw_params,status}`,
which `meter` prints. These are Phase 0 measurements, taken with the earlier C version of `amyx-test`; `--duplex` still selects the broken mode for comparison:

- **hw device**: RtAudio lists every card PCM as `"<card name> (<pcm id>)"`, for
  example "AMYboard (USB Audio)", and opens it as `hw:<card id>,<dev>`. There is no
  plughw/dmix, and `default` is only used with `RTAUDIO_ALSA_USE_DEFAULT`.
  `amyx_rtaudio.cpp` picks the entry by card name (the n-th one if several boards
  share a name), and `meter` checks `owner_pid` in /proc. RtAudio probes (opens)
  every PCM when listing devices and leaves out busy ones.
- **Periods**: `StreamOptions.numberOfBuffers` → `snd_pcm_hw_params_set_periods_near`.
  The buffer frames value is the period size. Confirmed: `period_size=128 buffer_size=256`
  for 128×2.
- **No conversion**: for S16, 2 ch and interleaved, `doConvertBuffer` is false
  (format, channel count and interleaving all match) and there's no byte swap.
  `set_rate_near` is used, so `amyx_rtaudio` refuses the stream if
  `getStreamSampleRate()` isn't 44100. /proc shows `S16_LE 2ch 44100 (44100/1)`.
- **RT priority**: `RTAUDIO_SCHEDULE_REALTIME` creates the callback thread with
  SCHED_RR at `priority`. It works for a non-root member of `audio` (rtprio 99);
  `-v` shows `RR70`. If that fails, RtAudio silently falls back to SCHED_OTHER.
- **Duplex is one thread with `snd_pcm_link`**, and its playback is broken. Each
  cycle is callback → `readi` → `writei`, with no prefill. The capture `readi`
  starts both linked PCMs while the playback buffer is still empty. After that,
  exactly one period is written per period read, so the playback `appl_ptr` stays
  at or behind `hw_ptr`. In /proc the playback `delay` keeps going negative and
  `avail_max` goes above `buffer_size`, in almost every 10 ms sample, at every size
  tried (128×2 up to 1024×4). Because RtAudio sets `stop_threshold` = boundary
  and `silence_size` = boundary, ALSA never reports an xrun: RtAudio's
  `RTAUDIO_OUTPUT_UNDERFLOW` stays 0, and late output frames are played one ring
  later or replaced by silence. Capture is unaffected.
- **The fix, used by `amyx::Audio`** (and `amyx_rtaudio`'s `split` option): an output-only stream and an input-only
  stream, each with its own RtAudio thread. The output-only thread blocks in
  `writei` on a full buffer, so the buffer stays full (`delay` = buffer). Both
  instances have to enumerate devices before either opens one (see above).

Measured with a 440 Hz input from the device and a -30 dBFS 1 kHz tone out,
using `--dump` plus the offline recurrence residual check:

| backend / setting | time | kernel xruns (play/cap) | disc (meter / offline) | ppm | max capture gap |
|---|---|---|---|---|---|
| rtaudio-alsa split 64×2, 64×3, 128×3, 256×2/3, 384×2/3, RT on and off | 30 s each | 0 / 0 | 0 / 0 | -85…+120 | 2.5–11 ms |
| rtaudio-alsa split 64×2 RT70 | 120 s | 0 / 0 | 0 / 0 | -25 | 3.7 ms |
| rtaudio-alsa split 128×2 (no RT) | 120 s | 0 / 0 | 0 / 0 | -29 | 4.8 ms |
| rtaudio-alsa split 128×2 RT70 | 120 s | 0 / 0 | 0 / 0 | -8 | 4.0 ms |
| **rtaudio-alsa split 128×2 RT70, soak** | **3600 s** | 0 / 0 | 0 / – | -11 | 4.5 ms |
| rtaudio-alsa split 256×2 (no RT) | 120 s | 0 / 0 | 0 / 0 | -26 | 8.0 ms |
| rtaudio-alsa **duplex** 128×2, 256×3, 384×2 RT70 | 30 s | ~2975 / 0 | 0 / 0 | ±100 | – |
| rtaudio-alsa **duplex** 256×2 RT70 | 120 s | 11898 / 0 | 0 / 0 | +24 | 6.9 ms |
| sdl 256 | 30 s | 11 / 13 (32 ALSA msgs) | 16 / 16 | -6176 | 20 ms |
| sdl 384 | 120 s | 0 / 0 | 0 / 0 | +2 | 10.6 ms |
| sdl 512 | 120 s | 0 / 0 | 0 / 0 | +61 | 15.6 ms |

Device side, from `tulip.usb_audio_stats()` before and after the 128×2 120 s run:
`out_usb_frames_missed` +0, `in_usb_frames_missed` +0, `out_incomplete` +1,
`in_incomplete` +1, `out_packets` +120202 (≈ 1 per ms). Across the 1 h soak:
both `*_usb_frames_missed` +0, both `*_incomplete` +1 (at stream start), and
`out_packets` +3600175.

**Recommendation for a C++ target app**: RtAudio with `LINUX_ALSA` on the hw
device, **two streams (output-only and input-only), not RtAudio duplex**, S16, 2 ch,
44100, 128 frames × 2 periods (2.9 ms per period), `RTAUDIO_SCHEDULE_REALTIME`
with priority about 70. 64×2 also ran clean for 120 s. For MIDI, use RtMidi over
the ALSA sequencer, or rawmidi through `amyx_midi`. Detect xruns from `/proc`
status, not from RtAudio's status flags.

**JACK** (`pw-jack`, pipewire-jack 1.6.11). The AMYboard shows up as the duplex
JACK device "AMYboard Analog Stereo". The desktop graph is fixed at 48 kHz
(`clock.allowed-rates [48000]`), so RtAudio refuses 44100 ("different than the JACK
server rate"). With `--test-rate 48000` it runs, but PipeWire resamples
44.1↔48 kHz: the node format is 44100 inside a 48000 graph. It used quantum 1024
(RtAudio JACK ignores the requested frames), with 2327 frames ≈ 48 ms latency and
0 discontinuities. With `clock.force-rate 44100` and `clock.force-quantum 256`
(temporary, reset to 0 afterwards) it runs with no resampling at quantum 256,
1070 frames ≈ 24 ms latency, 0 discontinuities, and one under/overflow flag at
start-up.

## Known limitations and the SDL comparison backend

- Single client: the card's `hw:` PCM is opened exclusively. If PipeWire/Pulse
  holds the card, opening fails with EBUSY (the udev rule in plan §4.3 is the fix).
- **SDL3's ALSA backend can't do clean duplex below about 384 frames** (measured
  on the AMYboard, Linux 7.3, SDL 3.4.20). SDL always configures 2 periods of
  `--frames` and `start_threshold` = 1. Its `WaitDevice` doesn't poll on period
  wakeups: it checks `snd_pcm_avail()` and sleeps with `SDL_Delay(clamp(period_ms, 1, 5))`.
  snd-usb-audio moves the hw pointer in URB-sized chunks, so at period 256 the
  headroom left after a chunk is shorter than SDL's sleep plus jitter.
  Measured over 30–120 s with a 440 Hz input:

  | `--frames` (ALSA buffer) | SDL3 meter | with `--rt 50` |
  |---|---|---|
  | 128 (256) | – | 15 xruns, 7 disc |
  | 256 (512), capture only | 18 xruns, -9000 ppm | – |
  | 256 (512) | 136 xruns/120 s, -7100 ppm, 72 disc | 11 xruns/30 s, 3 disc |
  | 384 (768) | 0 xruns, 0 disc | 0 |
  | 512 (1024) | 0 xruns, 0 disc, +3 ppm over 120 s | – |

  For comparison, a plain alsa-lib duplex loop (blocking `readi`, then `writei`,
  playback prefilled, SCHED_OTHER) on the same device is clean at 256×2, 128×2 and
  even 64×2. The limit is SDL's wait strategy, not the device or the kernel. SDL
  has no hint for the period count or for the wait method, so with SDL3 the floor
  is `SDL_AUDIO_DEVICE_SAMPLE_FRAMES=384`, about 8.7 ms per period. Going lower
  needs the direct-alsa backend from plan §6 item 2.
- SDL gives no xrun counters. Overruns are inferred from the frame count (exit 5)
  and, with a sine input, from `disc`. alsa-lib also prints `overrun occurred`
  to stderr.
- Not implemented: the interactive window from plan §4.2 (`monitor` is the text
  view), switching USB modes other than `reboot other`, and PCM devices other than 0.
- With firmware older than the request ids (no `rid` in the `I` caps), `Control` falls
  back to matching replies by command byte: then use one `Control` per board. (The
  fallback is implemented but untested on hardware: no such firmware with `zX` exists
  outside development builds.)
