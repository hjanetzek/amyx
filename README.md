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
  (`ui/`, uniwidgets UIs for board and host instances).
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

## Out-of-tree plugins

A separate repository can add DSP plugins without editing amyx: point `AMYX_EXTRA_PLUGIN_DIRS`
(a CMake list of absolute paths) at directories laid out like `dsp/plugins/`. The host harness
(static registry, `.so` builds, ctest), the LV2 build and the firmware all pick them up. The
plugins join the registry after the built-in, MI and logue plugins. Reference:
[`dsp/extra_plugins.cmake`](dsp/extra_plugins.cmake). Working example (C + C++, every knob):
[`host/dsp-host/tests/extra_plugin/`](host/dsp-host/tests/extra_plugin).

```
my-repo/
  amyx/                          # this repository (e.g. a git submodule)
  plugins/                       # -> AMYX_EXTRA_PLUGIN_DIRS
    plugins.list                 # optional: which subdirs are plugins, in order (else every subdir
                                 #   except profiles/ and names starting with '.' or '_')
    plugins.cmake                # optional, per dir: AMYX_LV2_URI_BASE, AMYX_LV2_MAINTAINER,
                                 #   AMYX_LV2_HOMEPAGE, AMYX_LV2_NAME_PREFIX, AMYX_LV2_LICENSE_URI
    fp_modes.txt                 # optional: "<name> strict|contract|fast", merged with dsp/fp_modes.txt
    profiles/esp32s3_48000_32x4.txt   # optional: cost profile lines, added to the firmware's table
    my_fx/                       # dir name = plugin name = descriptor amyx_dsp_plugin_my_fx
      my_fx.c                    # all *.c/*.cpp/*.cc compiled, with my_fx/ and amyx/dsp/ on the include path
      my_fx_dsp.cpp
      my_fx.cmake                # optional (or plugin.cmake): see below
```

The plugin is written exactly like a built-in one (dsp-host/README.md, "Writing a plugin"), and
built like one: on the host its C files get `-std=c99 -Wall -Wextra -Wdouble-promotion
-Wfloat-conversion -Werror` (its own compile options come after them), FP flags come from the
fp_modes tables (default `contract`). Names
are `[a-z][a-z0-9_]*` and must not end in `_<digits>`. A name that clashes with a built-in plugin
or another extra dir is a configure error, and so are a missing directory, a plugin without sources
or without a source that defines `amyx_dsp_plugin_<name>` (prefix helper dirs such as shared code
with `_`, or list the plugins in `plugins.list`), and fp/profile lines for plugins of other dirs.

`<name>.cmake` is included with `AMYX_PLUGIN_NAME`, `AMYX_PLUGIN_DIR`, `AMYX_DSP_DIR` and
`AMYX_TARGET` (`host` or `esp32s3`) set, and may set:

```cmake
list(APPEND AMYX_PLUGIN_SOURCES ../_common/voice.cpp)      # more sources (relative to the plugin dir)
list(APPEND AMYX_PLUGIN_INCLUDE_DIRS ../_common include)   # more include dirs
list(APPEND AMYX_PLUGIN_DEFINITIONS MY_TABLE_SIZE=256)
list(APPEND AMYX_PLUGIN_COMPILE_OPTIONS $<$<COMPILE_LANGUAGE:CXX>:-Wno-shadow>)   # not FP flags: use fp_modes.txt
# set(AMYX_PLUGIN_GLOB OFF)                  # only AMYX_PLUGIN_SOURCES, no glob of the plugin dir
# list(APPEND AMYX_PLUGIN_IRAM_SOURCES small_luts.c)   # firmware: code AND rodata in internal RAM
# list(APPEND AMYX_PLUGIN_FLASH_SOURCES ui_text.c)     # firmware: stays in flash entirely
# set(AMYX_PLUGIN_NO_DESCRIPTOR_CHECK ON)    # the descriptor is made by a macro
# set(AMYX_LV2_URI_BASE ...)                 # the per-dir LV2 settings, for this plugin only
```

A plugin can also appear as further LV2 plugins (variants: another URI, class, name, no audio
inputs, fixed params) with `AMYX_LV2_VARIANTS` in `plugins.cmake` or `<name>.cmake`
(host/lv2/README.md, "Variants").

LV2 URIs are `<AMYX_LV2_URI_BASE><name>`, by default `https://github.com/hjanetzek/amyx/dsp/<name>`;
third-party repositories should set their own base in `plugins.cmake`. `doap:license` comes from
the descriptor's `.license` when it is MIT or a common SPDX id (GPL/LGPL/AGPL, BSD, Apache-2.0,
MPL-2.0, ISC, Zlib, CC0-1.0, ...: the spdx.org page); for a `LicenseRef-*` set
`AMYX_LV2_LICENSE_URI`, otherwise the bundle has no license and amyx-lv2gen says so.

```
# host: harness, tests, LV2 (the extra plugins get dsp_so_<name>/dsp_lint_<name> tests and
# are in the default AMYX_DSP_LV2_PLUGINS)
cmake -S amyx/host -B build -G Ninja -DAMYX_EXTRA_PLUGIN_DIRS=$PWD/plugins
cmake --build build && ctest --test-dir build

# LV2 bundles only
cmake -S amyx/host -B build-lv2 -DAMYX_LV2_ONLY=ON -DAMYX_EXTRA_PLUGIN_DIRS=$PWD/plugins
cmake --build build-lv2      # build-lv2/lv2/my_fx.lv2

# firmware
cd amyx/firmware && idf.py -B build-mine -DAMYX_EXTRA_PLUGIN_DIRS=$PWD/../../plugins build
```

Several directories: `-DAMYX_EXTRA_PLUGIN_DIRS="/a/plugins;/b/plugins"`. In the firmware
(`AMYX_DSP_IRAM=1`) the extra plugins' code goes to IRAM, their read-only data (tables) stays in
flash (`noflash_text`): internal RAM is also the heap the slots' fast_mem arena comes from, and a
75 KB wavetable there leaves no room for it. `AMYX_PLUGIN_IRAM_SOURCES` moves a source's rodata to
internal RAM too (small hot tables), `AMYX_PLUGIN_FLASH_SOURCES` keeps a source out of IRAM. amyx's own host
build adds its test dir (`AMYX_DSP_TEST_EXTRA_PLUGIN`: ON when `host/` or `host/dsp-host/` is the
top-level project, OFF with `AMYX_LV2_ONLY` and when amyx is a subproject, e.g.
`add_subdirectory(amyx/host)` in a consumer repo). Its LV2 bundle is built into the build tree
for the tests only: it is not in the default `AMYX_DSP_LV2_PLUGINS` and `cmake --install` leaves
it out (unless the test dir is given explicitly in `AMYX_EXTRA_PLUGIN_DIRS`, as CI's lv2 job does).

The default `AMYX_DSP_LV2_PLUGINS` is `biquad_eq;am_reverb`, plus `macro_osc_0;modal_res_0` when
the MI sources are fetched, plus every extra plugin. The `lv2_bitexact` test checks every bundle's
TTL and runs its bit-exact cases only for the amyx bundles that were built;
`-DAMYX_LV2_BITEXACT=OFF` drops it, and `-DAMYX_LV2_BITEXACT_CASES="/abs/case.sh;..."` adds a
repo's own cases (each run as `case.sh AMYX_DSP LV2_OFFLINE LV2_DIR WORKDIR`, non-zero exit = fail).

The ESP32-S3 cross-check takes the same dirs: `amyx/host/dsp-host/tools/esp_lint.sh --extra-dirs
$PWD/plugins` (or the `esp-lint` target of a host build). It resolves them like the firmware
build (plugins.list, `<name>.cmake` sources/include dirs/definitions/options, fp_modes.txt) and
mounts each directory's git top level at the same path in the container, so sources elsewhere in
the consumer repo are found (`--mount DIR` adds another root).
`amyx-dsp profile <plugin> --write` (or `--check`) uses the plugin's own dir: amyx's plugins go to
`dsp/profiles/<cfg>.txt`, out-of-tree plugins to `<their dir>/profiles/<cfg>.txt`; plugins from
different tables in one run need `--out FILE` (or separate runs).

## Layout

| path | what |
|---|---|
| `dsp/amyx_dsp.h` | the plugin ABI (API v8) |
| `dsp/plugins/`, `dsp/mi/`, `dsp/logue/` | plugins; MI and logue code is fetched, not vendored |
| `dsp/host_esp/`, `dsp/profiles/`, `dsp/kernels/` | the board's slot host, cost profiles, calibration kernels |
| `dsp/fp_modes.txt` | per-plugin floating-point modes (both builds) |
| `dsp/extra_plugins.cmake` | out-of-tree plugin dirs (`AMYX_EXTRA_PLUGIN_DIRS`, all builds) |
| `firmware/main/`, `firmware/expander/` | the ESP-IDF app; the USB audio/MIDI/CV modules |
| `host/` | libamyx, amyx-test, `dsp-host/` (amyx-dsp), `lv2/`, `ui/`, `linux/` (udev, WirePlumber) |
| `docs/` | documentation |

## License

MIT (see [LICENSE](LICENSE)). Fetched third-party code (TinyUSB, Mutable Instruments, Korg
logue SDK, techno-cat templates) keeps its own license: see [NOTICE](NOTICE).
