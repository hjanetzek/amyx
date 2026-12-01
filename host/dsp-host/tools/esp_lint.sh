#!/bin/sh
# esp_lint.sh -- run esp_lint.py inside the espressif/idf:v5.4.1 image (the toolchain the
# firmware uses), on the plugins in tulip/amyboard/dsp/plugins.list (+ any extra dirs).
#   tools/amyboard-usbif/dsp-host/tools/esp_lint.sh [--strict] [--fp-mode table|strict|contract|fast] [--extra DIR...]
#   tools/amyboard-usbif/dsp-host/tools/esp_lint.sh --logue [--strict]
#       cross-builds tulip/amyboard/dsp/logue/logue.list (after logue/fetch.sh) with the firmware's
#       logue.cmake pipeline (tools/esp_logue) and lints every instance
# Needs docker and the image (docker pull espressif/idf:v5.4.1). The repository is mounted
# read-only; objects go to a temporary directory in the container.
set -eu
here=$(cd "$(dirname "$0")" && pwd)
repo=$(cd "$here/../../../.." && pwd)
image=${AMYX_ESP_IMAGE:-espressif/idf:v5.4.1}
extra_mounts=""
args=""
for a in "$@"; do
	case $a in
	/*) if [ -d "$a" ] && [ "${a#"$repo"}" = "$a" ]; then
		extra_mounts="$extra_mounts -v $a:/extra/$(basename "$a"):ro"
		a=/extra/$(basename "$a")
	    else
		a=/project${a#"$repo"}
	    fi ;;
	esac
	args="$args $a"
done
if [ "${1:-}" = "--logue" ]; then
	shift
	fpm=table   # --fp-mode M: the cross build's AMYX_DSP_FP_MODE too (default: fp_modes.txt)
	prev=""
	for a in "$@"; do [ "$prev" = "--fp-mode" ] && fpm=$a; prev=$a; done
	exec docker run --rm -u "$(id -u):$(id -g)" -e HOME=/tmp -e FPM="$fpm" -v "$repo:/project:ro" -w /project "$image" bash -c '
		set -e
		cmake -G Ninja -DCMAKE_TOOLCHAIN_FILE=$IDF_PATH/tools/cmake/toolchain-esp32s3.cmake -DAMYX_DSP_FP_MODE=$FPM \
			-S /project/tools/amyboard-usbif/dsp-host/tools/esp_logue -B /tmp/esp_logue >/tmp/cfg.log 2>&1 || { cat /tmp/cfg.log; exit 2; }
		grep "logue unit" /tmp/cfg.log | cut -c1-160
		cmake --build /tmp/esp_logue >/tmp/bld.log 2>&1 || { cat /tmp/bld.log; exit 2; }
		python3 /project/tools/amyboard-usbif/dsp-host/tools/esp_lint.py --dsp /project/tulip/amyboard/dsp --logue /tmp/esp_logue "$@"
	' esp_lint "$@"
fi
# shellcheck disable=SC2086
exec docker run --rm -u "$(id -u):$(id -g)" -v "$repo:/project:ro" $extra_mounts -w /project "$image" \
	python3 /project/tools/amyboard-usbif/dsp-host/tools/esp_lint.py --dsp /project/tulip/amyboard/dsp \
	--out /tmp/amyx-esp-lint $args
