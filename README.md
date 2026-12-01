# amyx

amyx turns the [AMYboard](https://github.com/shorepine/tulipcc) (ESP32-S3, PCM9211 codec, two
CV outs and ins, TRS MIDI) into a class-compliant **USB audio/MIDI/CV interface with a DSP
host** for Linux, and brings the same DSP plugins to the desktop as LV2.

- **firmware/**: a plain ESP-IDF app. UAC2 audio (2 or 4 out, 2 in, 48 kHz), three USB-MIDI
  cables (control/SysEx, TRS MIDI, MIDI ↔ CV), and up to 8 DSP plugin slots on both cores,
  configured over SysEx.
- **dsp/**: the plugin ABI (`amyx_dsp.h`, plain C), the plugins (EQ, reverb, Mutable
  Instruments' Plaits and Rings as `macro_osc` and `modal_res`, Korg logue SDK units), the
  board's slot host (`host_esp/`) and the per-plugin cost profiles. The same plugin source
  builds for the board, the host harness and LV2.
- **host/**: Linux software. **libamyx** (C++ client: audio, MIDI, discovery, the SysEx control
  channel), **amyx-test** (test and control tool), **amyx-dsp** (the plugin harness: offline,
  real-time, benchmarks, checks, host ↔ board compare), the **LV2 bundles**, and a widget runner
  (`ui/`, zynwidgets UIs for board and host instances).
- **docs/**: [`usb_interface.md`](docs/usb_interface.md) (the device and its SysEx protocol),
  [`plan.md`](docs/plan.md) (design notes, measurements, history) and background notes.

amyx runs on the AMYboard and enumerates as one: the USB descriptor strings, the ALSA card name
`AMYboard`, the udev rule and its `/dev/amyboard-*` symlinks and libamyx's discovery all keep the
board's name, so hosts, udev and WirePlumber rules find it as before.

Linux is the only supported host. amyx started inside tulipcc (the AMYboard's MicroPython
firmware); the MicroPython/AMY development build of the expander stayed there.

## Quick start

### Host software (libamyx, amyx-test, amyx-dsp, LV2)

Needs CMake, a C++17 compiler, alsa-lib, rtaudio ≥ 6.0.1, rtmidi ≥ 6.0, and for the LV2 bundles
lv2 (plus lilv and libsndfile for the LV2 tests).

```
dsp/mi/fetch.sh && dsp/logue/fetch.sh     # optional: the MI and logue plugins' sources
cmake -S host -B host/build -G Ninja      # -DAMYX_DSP_FP_MODE=strict: bit-exact with a strict board build
cmake --build host/build
ctest --test-dir host/build
```

### LV2 bundles only (packaging)

```
dsp/mi/fetch.sh                           # macro_osc, modal_res
cmake -S host -B build-lv2 -DAMYX_LV2_ONLY=ON && cmake --build build-lv2
DESTDIR=$pkgdir cmake --install build-lv2 --prefix /usr
```

The plugin URIs are `https://github.com/hjanetzek/amyx/dsp/<plugin>`. See
[`host/lv2/README.md`](host/lv2/README.md).

### Firmware (ESP-IDF v5.4.1)

```
cd firmware
./fetch.sh                                 # TinyUSB 0.17.0 (+ ../dsp/mi/fetch.sh, ../dsp/logue/fetch.sh)
idf.py -B build build
esptool --chip esp32s3 -p /dev/ttyACM0 write-flash 0xd000 build/ota_data_initial.bin 0x10000 build/amyx.bin
```

The app goes to `ota_0`; keep the stock AMYboard firmware in `ota_1` as the recovery image
(`amyx-test reboot other`). Details: [`docs/usb_interface.md`](docs/usb_interface.md) §1.

## Layout

| path | what |
|---|---|
| `dsp/amyx_dsp.h` | the plugin ABI (API v7) |
| `dsp/plugins/`, `dsp/mi/`, `dsp/logue/` | plugins; MI and logue code is fetched, not vendored |
| `dsp/host_esp/`, `dsp/profiles/`, `dsp/kernels/` | the board's slot host, cost profiles, calibration kernels |
| `dsp/fp_modes.txt` | per-plugin floating-point modes (both builds) |
| `firmware/main/`, `firmware/expander/` | the ESP-IDF app; the USB audio/MIDI/CV modules |
| `host/` | libamyx, amyx-test, `dsp-host/` (amyx-dsp), `lv2/`, `ui/`, `linux/` (udev, WirePlumber) |
| `docs/` | documentation |

## License

MIT (see [LICENSE](LICENSE)). Fetched third-party code (TinyUSB, Mutable Instruments, Korg
logue SDK, techno-cat templates) keeps its own license: see [NOTICE](NOTICE).
