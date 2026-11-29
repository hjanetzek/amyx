#!/bin/sh
# fetch.sh -- fetch the logue SDK and the proven logue units at pinned commits into src/
# (gitignored; nothing of it is vendored). Re-running is cheap: existing checkouts are only
# moved to the pinned commit. Licenses: see NOTICE.
#   tulip/amyboard/dsp/logue/fetch.sh [DESTDIR]     (default: the src/ directory next to this script)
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

# Korg logue SDK (BSD-3-Clause): headers, the websim runtime (osc_api/fx_api), the waves and
# pluck oscillators (platform/nts-1_mkii)
fetch logue-sdk https://github.com/korginc/logue-sdk.git e78b16c6068b1c30fc072f2aebb8da5eef6c005c
# techno-cat's NTS-1 mkII templates (MIT): delfx-simple, delfx-filter, revfx-tmpl
fetch nts-1_mkii-my-templates https://github.com/techno-cat/nts-1_mkii-my-templates.git fed8f712dc59be956b6cbe59be24cdb4aa32cf6a
