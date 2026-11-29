#!/bin/sh
# esp_lint.sh -- run esp_lint.py inside the espressif/idf:v5.4.1 image (the toolchain the
# firmware uses), on the plugins in tulip/amyboard/dsp/plugins.list (+ any extra dirs).
#   tools/amyboard-usbif/dsp-host/tools/esp_lint.sh [--strict] [--extra DIR...]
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
# shellcheck disable=SC2086
exec docker run --rm -u "$(id -u):$(id -g)" -v "$repo:/project:ro" $extra_mounts -w /project "$image" \
	python3 /project/tools/amyboard-usbif/dsp-host/tools/esp_lint.py --dsp /project/tulip/amyboard/dsp \
	--out /tmp/amyx-esp-lint $args
