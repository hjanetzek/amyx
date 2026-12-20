#!/bin/sh
# fetch.sh -- fetch the Mutable Instruments eurorack code (plaits/, rings/) and stmlib at pinned
# commits into src/ (gitignored; nothing of it is vendored). Licenses: see NOTICE.
#   dsp/mi/fetch.sh [DESTDIR]     (default: the src/ directory next to this script)
# The eurorack code comes from amyx-mi, a fork of pichenettes/eurorack (branch amyx: the amyx
# changes as separate commits on upstream's pinned commit). AMYX_MI_REPO=<path or URL>: another
# clone of it (a local checkout while working on the fork).
set -eu
here=$(cd "$(dirname "$0")" && pwd)
dest=${1:-$here/src}
mkdir -p "$dest"

fetch() {	# dir url commit
	d=$dest/$1
	if [ ! -d "$d/.git" ]; then
		git init -q "$d"
		git -C "$d" remote add origin "$2"
	fi
	git -C "$d" remote set-url origin "$2"
	if [ "$(git -C "$d" rev-parse -q --verify HEAD 2>/dev/null || true)" != "$3" ]; then
		git -C "$d" fetch -q --depth 1 origin "$3"
		git -C "$d" -c advice.detachedHead=false checkout -q "$3"
	fi
	echo "$1 $(git -C "$d" rev-parse --short HEAD)"
}

# amyx-mi: pichenettes/eurorack f4cfa769 + the amyx commits (MIT code; only plaits/ and rings/ are
# compiled), and stmlib (unpatched) at the commit eurorack pins
fetch eurorack "${AMYX_MI_REPO:-https://github.com/hjanetzek/amyx-mi.git}" 1fdc6e2b31010f79f9057a0e47e599a0bb8d6b39
fetch stmlib https://github.com/pichenettes/stmlib.git e3bd7c9cc00e4364166f9905c0509b6ffd0535ec
