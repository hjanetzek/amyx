#!/bin/sh
# fetch.sh -- fetch the Mutable Instruments eurorack code (plaits/, rings/) and stmlib at pinned
# commits into src/ (gitignored; nothing of it is vendored). Licenses: see NOTICE.
#   tulip/amyboard/dsp/mi/fetch.sh [DESTDIR]     (default: the src/ directory next to this script)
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
	if [ "$(git -C "$d" rev-parse -q --verify HEAD 2>/dev/null || true)" != "$3" ]; then
		git -C "$d" fetch -q --depth 1 origin "$3"
		git -C "$d" -c advice.detachedHead=false checkout -q "$3"
	fi
	echo "$1 $(git -C "$d" rev-parse --short HEAD)"
}

# pichenettes/eurorack (MIT code; only plaits/ and rings/ are compiled), and its stmlib submodule
# at the commit eurorack pins
fetch eurorack https://github.com/pichenettes/eurorack.git f4cfa7697095a28d292bff758beb51deb49b5a86
fetch stmlib https://github.com/pichenettes/stmlib.git e3bd7c9cc00e4364166f9905c0509b6ffd0535ec
