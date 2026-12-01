#!/bin/sh
# fetch.sh -- fetch TinyUSB 0.17.0 (hathach/tinyusb, MIT) at its pinned commit into tinyusb/
# (gitignored; nothing of it is vendored). The firmware compiles tusb.c, common/tusb_fifo.c,
# device/usbd.c, device/usbd_control.c, class/cdc/cdc_device.c and class/midi/midi_device.c from
# it; expander/usb_audio_device.c and expander/usb_dcd_dwc2.c replace its audio class and dwc2
# driver (our patched copies of the same version).
#   firmware/fetch.sh [DESTDIR]     (default: the tinyusb/ directory next to this script)
# The DSP plugins' optional sources: ../dsp/mi/fetch.sh, ../dsp/logue/fetch.sh.
set -eu
here=$(cd "$(dirname "$0")" && pwd)
d=${1:-$here/tinyusb}
commit=5217cee5de4cd555018da90f9f1bcc87fb1c1d3a   # tag 0.17.0
if [ ! -d "$d/.git" ]; then
	git init -q "$d"
	git -C "$d" remote add origin https://github.com/hathach/tinyusb.git
fi
if [ "$(git -C "$d" rev-parse -q --verify HEAD 2>/dev/null || true)" != "$commit" ]; then
	git -C "$d" fetch -q --depth 1 origin "$commit"
	git -C "$d" -c advice.detachedHead=false checkout -q "$commit"
fi
echo "tinyusb $(git -C "$d" rev-parse --short HEAD)"
