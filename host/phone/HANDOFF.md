# AMYboard expander: phone (s3ve3g) bring-up handoff for nura-builds

The phone is the USB host and the AMYboard (caf0:4019) is a UAC2 + MIDI device. During
host-mode tests ssh goes over Wi-Fi (`ssh -o UserKnownHostsFile=<own file>
jeff@192.168.178.101`), and usb0 is down. Install on the phone only with the user's
go-ahead. `device-testing` owns the kernel and the switch-over.

## 1. Build
- The package (`nura-builds/aports/base/amyboard-usbif`) builds this directory with CMake:
  libamyx (`libamyx.so.0`, headers, `amyx.pc`, CMake package `amyx`), `amyx-test`,
  `amyboard-bringup-check`, the udev and WirePlumber rules, and the examples.
  - makedepends: `cmake samurai pkgconf alsa-lib-dev rtaudio-dev rtmidi-dev`, plus `sdl3-dev`
    for the comparison backend.
  - rtaudio ≥ 6.0.1 built with ALSA (and JACK); rtmidi ≥ 6.0 with ALSA.
  - The kernel needs the ALSA sequencer (`SND_SEQUENCER`, `snd-seq-midi`) for RtMidi.
    Without it, libamyx falls back to rawmidi (`--midi rawmidi`).
- After tulipcc is pushed: set `_commit` in `nura-builds/aports/base/amyboard-usbif/APKBUILD`
  to a commit with the CMake build (`tools/amyboard-usbif/CMakeLists.txt`), run
  `abuild checksum`, then `tools/vm-deploy.sh -d s3 -b amyboard-usbif`.
- Before the push, build inside the VM from a checkout:
  `pmbootstrap build --arch armv7 --force --src=<tulipcc>/tools/amyboard-usbif amyboard-usbif`.
- Install (only with the user's OK): `apk add`, then `sudo udevadm control --reload`.

## 2. Baseline (Wi-Fi)
`amyboard-bringup-check` should show USB-HOST=0, role gadget, usb0 UP, and PASS for 4b/5a.

## 3. Switch-over (coordinate with device-testing; usb0 goes down)
1. Unplug the PC USB cable.
2. Attach the micro-USB OTG adapter (ID grounded) and the cable to the AMYboard, with the
   AMYboard powered from Eurorack 12 V.
3. `dmesg | tail` should show sm5502, then ci_hdrc host, then "new full-speed USB device"
   caf0:4019, snd-usb-audio loaded, and card AMYboard.
4. If USB-HOST stays 0: run `cat /sys/kernel/debug/regmap/0-0025/registers` (ADC should
   be 00, DEV_TYPE1 80). Only with the go-ahead:
   `echo host | sudo tee /sys/bus/platform/devices/ci_hdrc.0/role`

## 4. Checks, in order
1. `amyboard-bringup-check`: PASS for 1a-c, 2a/2b and 5a/5b.
2. `amyx-test list` should show the board, its 3 MIDI ports with their sequencer addresses,
   and the firmware info read over SysEx. Then run `amyx-test info` and `amyx-test stats`
   (the control channel works without the REPL).
3. Playback only:
   `amyx-test meter --no-capture --tone --seconds 30`
   (rtaudio-alsa split streams, 128×2, RT 70 are the defaults).
4. Duplex with the board's test sine: `amyx-test audio set source=sine`, then
   `amyx-test meter --tone --seconds 60` and `--frames 256`. Then the 4-channel alt:
   `--out-channels 4`. Expect f 440, d0, ppm within ±1000, xrun p0 c0, board u0 o0, exit 0.
   For comparison: `--backend sdl --frames 384` and `512`. Use `--duplex` only to see the
   broken RtAudio linked mode. Afterwards: `amyx-test audio set source=adc`.
5. `aplay -D hw:CARD=AMYboard,DEV=0 -f S16_LE -r 44100 -c 2 <wav>`
6. MIDI: `amyx-test midi-mon --role all`, and `midi-send --role din 90 3c 64` (it comes back
   on DIN when a TRS loop cable is fitted). With RtMidi missing the sequencer, use
   `--midi rawmidi`. If check 5c reports an owner PID, unsubscribe the ALSA sequencer client
   (MDT / PipeWire Midi-Bridge) from the AMYboard ports.
7. Inject 5 V on VBUS. Expect smbb-usbin online=1 and status Charging, role still host
   (4a PASS), and otg-vbus disabled (4b). If the role drops to gadget, that's the
   sm5502 VBUS case; see the kernel patch plan below.
8. The app template: `/usr/share/doc/amyx/examples/amyx_play.cpp` (build it with
   `c++ -std=c++17 amyx_play.cpp $(pkg-config --cflags --libs amyx)`).

## 5. Switch-back
Stop amyx-test and unplug the OTG adapter (expect role gadget and USB-HOST=0). Reconnect
the PC cable and check that usb0 is back at 172.16.42.1. If the role was forced earlier:
`echo gadget | sudo tee /sys/bus/platform/devices/ci_hdrc.0/role`

## Kernel patch plan (device-testing), only if step 4.7 or the role switch fails
The analysis was done on a 7.3.4 tree plus overlay patches 0001–0044. No overlay patch
touches these files. Re-check the line numbers against 7.3.6.
1. `extcon-sm5502.c` `sm5502_muic_get_cable_type()`: for ADC=GROUND, treat it as OTG
   even when DEV_TYPE1 != 0x80 exactly (:377-393). A grounded ID is unambiguous.
2. `sm5502_parse_irq()`: re-run the handler on VBUS_DET/ADC_CHG (VBUS_DET is ignored
   today, :569). Stay host while ADC=GROUND, whatever the VBUS state.
3. Optionally, a DT flag so ChipIdea's VBUS extcon doesn't flip the role back to gadget.
4. ACA (RID_A 124 kΩ) would read as ADC 0x15 (UART, ignored at :504) and needs manual
   switching. Prefer ID=ground plus injected VBUS instead.
5. qcom_smbb: no change expected. Charging doesn't depend on the USB role, and otg-vbus
   has no consumer.

## Known risk
`snd-seq-midi` exposes the AMYboard's ports to the ALSA sequencer. Any subscriber then
holds the rawmidi substreams, so a rawmidi open fails with EBUSY. libamyx uses the sequencer
by default (`--midi auto`), so this only matters with `--midi rawmidi`.
