#!/bin/sh
# esp_lint.sh -- run esp_lint.py inside the espressif/idf:v5.4.1 image (the toolchain the
# firmware uses), on the plugins in dsp/plugins.list (+ any extra dirs).
#   host/dsp-host/tools/esp_lint.sh [--strict] [--fp-mode table|strict|contract|fast] [--extra DIR...]
#                                   [--extra-dirs DIR...] [--mount DIR]
#       --extra DIR       single plugin dirs (dir name = plugin name)
#       --extra-dirs DIR  AMYX_EXTRA_PLUGIN_DIRS-style dirs (plugins.list, plugin.cmake sources and
#                         include dirs, fp_modes.txt; see esp_lint.py)
#       Paths are mounted read-only at the same path in the container: the amyx checkout and, for
#       each directory argument, its git top level (so sources a plugin.cmake pulls from elsewhere
#       in the consumer repo, e.g. ../../third_party, are there too). --mount DIR adds another root.
#   host/dsp-host/tools/esp_lint.sh --logue [--strict]
#       cross-builds dsp/logue/logue.list (after logue/fetch.sh) with the firmware's
#       logue.cmake pipeline (tools/esp_logue) and lints every instance
# Needs docker and the image (docker pull espressif/idf:v5.4.1). The repository is mounted
# read-only; objects go to a temporary directory in the container.
set -eu
here=$(cd "$(dirname "$0")" && pwd)
repo=$(cd "$here/../../.." && pwd -P)
image=${AMYX_ESP_IMAGE:-espressif/idf:v5.4.1}
extra_mounts=""
args=""
mounted=" $repo "
mount_root() {   # the dir's git top level (or the dir), once, at the same path
	r=$(git -C "$1" rev-parse --show-toplevel 2>/dev/null || echo "$1")
	r=$(cd "$r" && pwd -P)
	case $mounted in *" $r "*) return ;; esac
	mounted="$mounted$r "
	extra_mounts="$extra_mounts -v $r:$r:ro"
}
prev=""
for a in "$@"; do
	if [ "$prev" = "--mount" ]; then
		mount_root "$a"
		prev=""
		continue
	fi
	prev=$a
	[ "$a" = "--mount" ] && continue
	if [ -d "$a" ]; then
		a=$(cd "$a" && pwd -P)
		mount_root "$a"
	fi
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
			-S /project/host/dsp-host/tools/esp_logue -B /tmp/esp_logue >/tmp/cfg.log 2>&1 || { cat /tmp/cfg.log; exit 2; }
		grep "logue unit" /tmp/cfg.log | cut -c1-160
		cmake --build /tmp/esp_logue >/tmp/bld.log 2>&1 || { cat /tmp/bld.log; exit 2; }
		python3 /project/host/dsp-host/tools/esp_lint.py --dsp /project/dsp --logue /tmp/esp_logue "$@"
	' esp_lint "$@"
fi
# shellcheck disable=SC2086
exec docker run --rm -u "$(id -u):$(id -g)" -e HOME=/tmp -v "$repo:$repo:ro" $extra_mounts -w "$repo" "$image" \
	python3 "$repo/host/dsp-host/tools/esp_lint.py" --dsp "$repo/dsp" \
	--out /tmp/amyx-esp-lint $args
