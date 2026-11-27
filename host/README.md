# amyboard-usbif: host tools for the AMYboard USB expander

`amyx-test` is the Phase 0 host test tool from `usb-expander-plan.md` (§4.1, §4.2,
§4.5). It talks to the AMYboard the same way the target program will. There are
two audio backends:

- **SDL3**, linked directly (`pkg-config sdl3`, not sdl2-compat), with the ALSA
  driver. This is the default (`--backend sdl`) because it was there first.
- **RtAudio 6** (C++), using ALSA `hw:` (`--backend rtaudio-alsa`) or JACK
  (`--backend rtaudio-jack`).

There are also two MIDI paths: **alsa-lib rawmidi** (default) and **RtMidi** over
the ALSA sequencer (`--midi rtmidi`). With the ALSA backends there's no sound
server, dmix or resampling in the path.

| File | Purpose |
|---|---|
| `amyx_card.[ch]` | Finds AMYboard ALSA cards from sysfs/procfs only (card id `AMYboard*` or USB VID `caf0`), without opening any device node |
| `amyx_audio.[ch]` | Opens the AMYboard's PCM through SDL3, asserts the exact format, and checks that the hw device really is ours. Reusable by the target program |
| `amyx_midi.[ch]` | Non-blocking rawmidi open by card/device/subdevice (or subdevice name), send, and poll-read with a callback. Reusable by the target program |
| `amyx_rtaudio.{h,cpp}` | C API over RtAudio: device pick by card, duplex or split streams, RT priority, rate check. Reusable by the target program |
| `amyx_rtmidi.{h,cpp}` | C API over RtMidi (ALSA seq), with the same shape as `amyx_midi.h` |
| `amyx_test.c` | The CLI (C), linked with g++ |

## Build

```
make            # needs pkg-config sdl3 alsa rtaudio rtmidi (C + C++17, links with g++)
make clean
```

## Commands

Global exit codes: 0 = ok, 1 = usage, 2 = no device, open or format failure.

### `amyx-test list [--no-sdl] [--skip-card ID] [--rtaudio] [--rtmidi]`

- **ALSA**: every card with its index, id, USB VID:PID, bcdDevice, product and
  serial (from sysfs), plus long name, PCM devices (playback/capture) and rawmidi
  devices with per-subdevice names (from the ctl API). AMYboards are flagged
  `** AMYboard **`. `--skip-card` doesn't open that card's control device.
- **SDL3** (driver forced to `alsa` unless the `SDL_AUDIO_DRIVER` env var says
  otherwise): every playback and recording device with its id, name and preferred
  format. Devices whose name is `<card name>:...` are tagged with their card, and
  each card gets a line saying whether route `enum` (below) could select it uniquely.
- `--rtaudio`: RtAudio's ALSA and JACK device lists. RtAudio opens every PCM to
  probe it and leaves out busy ones. `--rtmidi`: RtMidi's sequencer ports.
- Exit status 3 if no AMYboard was found.

### `amyx-test meter [options]`

Headless. Only `SDL_INIT_AUDIO` is initialised. It opens capture and playback
together (capture is started first, because the device uses implicit feedback),
sends silence (`--silence`, the default) or a quiet tone (`--tone`, 1 kHz at
-30 dBFS; `--tone-freq`, `--level`, clamped to -12 dBFS at most), and prints one line
per second:

```
t=  3s | L pk -6.0 rms -9.0 dBFS f 440.0 Hz disc 0 | R ... | cap 132300 fr (win 44100) exp 132298 d +2 (+15 ppm) | play 132352 fr (win 44100) q 0 B max 1024 B
```

- `pk`/`rms`: capture peak and RMS per channel for that second, in dBFS.
- `f`: dominant frequency, from zero up-crossings with hysteresis, with
  crossing times interpolated linearly; f = (crossings-1)/(t_last-t_first). The
  Phase 0 firmware sends 440 Hz.
- `disc`: discontinuities. A sine satisfies x[n] = 2cos(w)·x[n-1] - x[n-2], with w
  taken from the previous second's `f`. If the residual is larger than
  `--disc-thresh` percent (default 1%) of the previous second's peak (and at
  least 8 LSB), that counts as one event, followed by an 8-sample hold-off. A
  dropped or repeated sample at 440 Hz gives a residual of about 6%. Detection is
  only armed while the previous second had a valid 20 Hz–15 kHz signal above
  -40 dBFS, so it's off in the first second and on silence. Because the predictor
  assumes a pure sine, a distorted test signal needs a higher `--disc-thresh`.
- `cap ... exp ... d ... ppm`: frames captured since the first capture callback,
  compared with elapsed host time × 44100. The difference is clock drift plus lost
  frames. Overruns show up as large negative ppm values.
- `play ... q ... max`: frames handed to the playback stream, plus the current
  and maximum `SDL_GetAudioStreamQueued()` for that second. The get-callback only
  supplies what SDL asks for, so the queue stays at about one device buffer or
  less.

Options:
- `--backend sdl|rtaudio-alsa|rtaudio-jack` (default `sdl`). The RtAudio
  backends run one callback per period that gets the input and fills the output.
- `--periods N`: RtAudio's `numberOfBuffers`, which sets the ALSA period count
  (default 2). SDL always uses 2.
- `--split` (RtAudio): use two streams, output-only and input-only, each with its
  own RtAudio thread, instead of RtAudio's linked duplex stream. **Use this with
  ALSA.** See "RtAudio findings" below.
- `--jack-match STR` (rtaudio-jack): JACK device name substring. The default is
  the card name, for example the PipeWire node "AMYboard Analog Stereo".
- `--seconds N` (default 10) and `--frames N` (`SDL_HINT_AUDIO_DEVICE_SAMPLE_FRAMES`,
  default 256). On SDL 3.4.x, only 384 and up run clean (see Known limitations).
- `--device-id ID|INDEX`: use this ALSA card. It skips AMYboard autodetection and
  allows other cards.
- `--route auto|enum|hint|sysdefault`, explained below. `auto` is the default.
- `--no-playback` / `--no-capture`, `-v` (shows the route decision and the
  scheduling policy of every thread, including SDL's `SDLAudioP*`/`SDLAudioC*`).
- `--dump FILE.wav`: writes the raw captured samples (exactly what the
  analyzer saw) to a wav after the run, for offline checks.
- `--rt PRIO`: with RtAudio, sets `RTAUDIO_SCHEDULE_REALTIME` with priority PRIO
  (RtAudio's thread runs as SCHED_RR). With SDL, it moves SDL's audio device threads to SCHED_FIFO PRIO from inside
  the first callback. This needs an rtprio rlimit, for example from the `audio`
  group. SDL 3.4.20 leaves them at SCHED_OTHER (only renicing them), and
  `SDL_HINT_THREAD_FORCE_REALTIME_TIME_CRITICAL=1` did not change that here.
- `--test-rate HZ`: **testing on other cards only**. Expects this rate instead of
  44100.

Before the loop it prints the route used, the SDL device names, the format, the
device buffer frames SDL reports, and the real ALSA `hw_params` (period and
buffer size) from `/proc/asound/cardN/pcm0{p,c}/sub0/hw_params`.

With the ALSA backends, it also samples `/proc/asound/cardN/pcm0{p,c}/sub0/status`
every 10 ms. Reading `status` resets the kernel's `avail_max`, so each sample gives
the maximum since the previous one. Playback `avail_max` above `buffer_size`, or a
negative `delay`, means the playback ran dry; capture `avail_max` above
`buffer_size` means it overflowed. Those samples are printed as `kp ... xr N` and
`kc ... xr N`. This is the only xrun detector that works for RtAudio: it sets
`stop_threshold` = boundary, so ALSA never enters XRUN and RtAudio's status flags
(`rt-status in-ovf/out-unf`) always stay 0. `gap` is the longest time between
two capture blocks in that second.

Exit codes: 2 = open, format or ownership failure; 3 = no capture data;
4 = discontinuities; 5 = capture rate off by more than 1000 ppm plus one buffer
(overruns); 6 = kernel-side xrun samples.

#### Device selection (plan §4.1) and the Phase 0 finding

Both routes are implemented in `amyx_audio.c`, and neither ever falls back to the
system default device:

- **hint**: sets `SDL_AUDIO_ALSA_DEFAULT_DEVICE`, `SDL_AUDIO_ALSA_DEFAULT_PLAYBACK_DEVICE`
  and `SDL_AUDIO_ALSA_DEFAULT_RECORDING_DEVICE` to `hw:CARD=<id>,DEV=0`, then
  opens `SDL_AUDIO_DEVICE_DEFAULT_PLAYBACK` / `_RECORDING`. It needs the alsa
  driver. If the hw device can't be opened, the open fails; SDL doesn't fall back.
- **enum**: picks the only SDL device named `<ALSA card name>:<pcm name>`. If more
  than one matches (several PCMs, or two boards with the same name), it fails.
- **auto** tries hint first, then enum. The reason: **SDL 3.4.20 opens an
  enumerated device as `sysdefault:CARD=<id>,DEV=<n>`**. alsa-lib 1.2.16 rejects
  that name (`Unknown parameter DEV`), so every enumerated card device fails to
  open. Even where it does open, `sysdefault` is a plug/dmix chain, not `hw:`.
  Only route hint gives a real hw device.
- After opening: `SDL_GetAudioDeviceFormat()` must report exactly S16/2ch/44100.
  The stream is created with that same spec, and a passthrough check is done with
  `SDL_GetAudioStreamFormat()`. After starting with the alsa driver, the
  `owner_pid` in `/proc/asound/cardN/pcm0{p,c}/sub0/status` must be a thread of
  this process. That proves SDL opened the AMYboard's hw substream and not
  something else.
- `sysdefault`: **test only**. It opens the system default device without any card
  checks, for example to exercise the meter with `SDL_AUDIO_DRIVER=dummy`.

### `amyx-test midi-mon [--midi rawmidi|rtmidi] [--device-id ID] [--dev D] [--sub N] [--port-match STR] [--seconds N]`

rawmidi (the default) opens `hw:<card>,D,N` for input, non-blocking. `--midi rtmidi`
opens RtMidi input port #N among the sequencer ports matching `<card name>:` (or
`--port-match STR`), with SysEx, clock and active sensing enabled. Either way, it prints a timestamp and the hex
bytes of each chunk read, for N seconds (default 10; Ctrl-C stops). Subdevice 0
is Synth; later 1 is DIN and 2 is CV.

### `amyx-test midi-send [--midi rawmidi|rtmidi] [--device-id ID] [--dev D] [--sub N] [--port-match STR] HEX...`

Sends bytes to `hw:<card>,D,N` and drains (rawmidi). With RtMidi, the bytes are
split into complete messages, without running status. Bytes can be given as `90 3c 64`,
`903c64` or `0xf07d01f7`.

### `amyx-test selftest`

Runs the meter's analyzer offline on a synthetic 440 Hz sine with a 64-frame
dropout, and checks the frequency and discontinuity results.

## RtAudio findings (6.0.1, AMYboard, Linux 7.3)

Read from the RtAudio 6.0.1 source (`RtApiAlsa`) and checked against the running
stream through `/proc/asound/AMYboard/pcm0{p,c}/sub0/{hw_params,sw_params,status}`,
which `meter` prints:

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
- **Fix in `amyx_rtaudio` (`--split`)**: an output-only stream and an input-only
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

## Known limitations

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
- Not implemented yet (later phases): interactive window, `mode`, `cv`, `audio`,
  `loopback`, SysEx device stats, round-trip latency, PCM devices other than 0,
  and S32.
