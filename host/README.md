# amyboard-usbif: host tools for the AMYboard USB expander

`amyx-test` is the Phase 0 host test tool from `usb-expander-plan.md` (§4.1, §4.2,
§4.5). It talks to the AMYboard the same way the target program will:
**SDL3** (linked directly, `pkg-config sdl3`, not sdl2-compat) with the ALSA backend
for audio, and **alsa-lib rawmidi** for MIDI. There's no sound server, dmix or
resampling in the path.

| File | Purpose |
|---|---|
| `amyx_card.[ch]` | Finds AMYboard ALSA cards from sysfs/procfs only (card id `AMYboard*` or USB VID `caf0`), without opening any device node |
| `amyx_audio.[ch]` | Opens the AMYboard's PCM through SDL3, asserts the exact format, and checks that the hw device really is ours. Reusable by the target program |
| `amyx_midi.[ch]` | Non-blocking rawmidi open by card/device/subdevice (or subdevice name), send, and poll-read with a callback. Reusable by the target program |
| `amyx_test.c` | The CLI |

## Build

```
make            # needs SDL3 and alsa-lib dev packages (pkg-config sdl3 alsa)
make clean
```

## Commands

Global exit codes: 0 = ok, 1 = usage, 2 = no device, open or format failure.

### `amyx-test list [--no-sdl] [--skip-card ID]`

- **ALSA**: every card with its index, id, USB VID:PID, bcdDevice, product and
  serial (from sysfs), plus long name, PCM devices (playback/capture) and rawmidi
  devices with per-subdevice names (from the ctl API). AMYboards are flagged
  `** AMYboard **`. `--skip-card` doesn't open that card's control device.
- **SDL3** (driver forced to `alsa` unless the `SDL_AUDIO_DRIVER` env var says
  otherwise): every playback and recording device with its id, name and preferred
  format. Devices whose name is `<card name>:...` are tagged with their card, and
  each card gets a line saying whether route `enum` (below) could select it uniquely.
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
- `--seconds N` (default 10) and `--frames 128|256` (`SDL_HINT_AUDIO_DEVICE_SAMPLE_FRAMES`, default 256).
- `--device-id ID|INDEX`: use this ALSA card. It skips AMYboard autodetection and
  allows other cards.
- `--route auto|enum|hint|sysdefault`, explained below. `auto` is the default.
- `--no-playback` / `--no-capture`, `-v` (shows the route decision).
- `--test-rate HZ`: **testing on other cards only**. Expects this rate instead of
  44100.

Before the loop it prints the route used, the SDL device names, the format, the
device buffer frames SDL reports, and the real ALSA `hw_params` (period and
buffer size) from `/proc/asound/cardN/pcm0{p,c}/sub0/hw_params`.

Exit codes: 2 = open, format or ownership failure; 3 = no capture data;
4 = discontinuities; 5 = capture rate off by more than 1000 ppm (overruns).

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

### `amyx-test midi-mon [--device-id ID] [--dev D] [--sub N] [--seconds N]`

Opens `hw:<card>,D,N` for input, non-blocking, and prints a timestamp and the hex
bytes of each chunk read, for N seconds (default 10; Ctrl-C stops). Subdevice 0
is Synth; later 1 is DIN and 2 is CV.

### `amyx-test midi-send [--device-id ID] [--dev D] [--sub N] HEX...`

Sends bytes to `hw:<card>,D,N` and drains. Bytes can be given as `90 3c 64`,
`903c64` or `0xf07d01f7`.

### `amyx-test selftest`

Runs the meter's analyzer offline on a synthetic 440 Hz sine with a 64-frame
dropout, and checks the frequency and discontinuity results.

## Known limitations

- Single client: the card's `hw:` PCM is opened exclusively. If PipeWire/Pulse
  holds the card, opening fails with EBUSY (the udev rule in plan §4.3 is the fix).
- SDL's ALSA backend uses 2 periods of `--frames` as the ALSA buffer
  (period 256 → buffer 512). On this dev box, capture from another USB card at
  256 frames overran constantly (about 3% of frames lost), while 512 and 1024 were
  clean. This still has to be measured on the AMYboard (plan §6 item 2).
- SDL gives no xrun counters. Overruns are inferred from the frame count (exit 5)
  and, with a sine input, from `disc`. alsa-lib also prints `overrun occurred`
  to stderr.
- Not implemented yet (later phases): interactive window, `mode`, `cv`, `audio`,
  `loopback`, SysEx device stats, round-trip latency, PCM devices other than 0,
  and S32.
