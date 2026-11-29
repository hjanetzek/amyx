#!/usr/bin/env bash
# test_bitexact.sh -- the LV2 bundles vs `amyx-dsp offline -n 32` (4h): bit-identical output for
# several host periods (fixed, variable, larger than the plugin block), at 48 and 44.1 kHz.
#   test_bitexact.sh AMYX_DSP LV2_OFFLINE LV2_DIR WORKDIR
# SPDX-License-Identifier: MIT
set -euo pipefail
D=$1 H=$2 B=$3 W=$4
U=https://github.com/hjanetzek/amyboard/dsp
export LV2_PATH="$B${LV2_PATH:+:$LV2_PATH}"
mkdir -p "$W"
cd "$W"
fail=0
check() {   # label, lv2_offline args...
    local label=$1
    shift
    if out=$("$H" "$@" 2>&1); then
        printf '  ok    %s\n' "$label"
    else
        printf '  FAIL  %s: %s\n' "$label" "$(echo "$out" | tail -1)"
        fail=1
    fi
}
"$H" --gen in.wav
# fx: the insert route (biquad_eq 0, am_reverb 1), defaults and a setting
"$D" offline -i in.wav -o ref_eq.wav -p biquad_eq --rate 48000 -n 32 --in-map usb1,usb2 --set 0.route=0 \
    --set 0.band2_gain=9 --set 0.band3_type=4 --set 0.band3_freq=6000 --set 0.out_gain=-3 >/dev/null
"$D" offline -i in.wav -o ref_rv.wav -p am_reverb --rate 48000 -n 32 --in-map usb1,usb2 --set 0.route=1 \
    --set 0.mix=0.7 --set 0.time=0.9 --set 0.diffusion=0.5 --set 0.lowpass=0.4 >/dev/null
for m in "-n 32" "-n 256" "-n 300 --var" "-n 7" "-n 4096 --max-block 4096"; do
    check "biquad_eq $m" "$U/biquad_eq" -i in.wav -o o.wav $m --set band2_gain=9 --set band3_type=4 \
        --set band3_freq=6000 --set out_gain=-3 --ref ref_eq.wav
    check "am_reverb $m" "$U/am_reverb" -i in.wav -o o.wav $m --set mix=0.7 --set time=0.9 \
        --set diffusion=0.5 --set lowpass=0.4 --ref ref_rv.wav
done
# osc: notes, bends, model changes (background preparation + swap) on 1024-frame boundaries (so
# every tested host period sees them at a period start); note times are not block aligned
for sr in 48000 44100; do
    awk -v sr=$sr 'function t(k) { return k * 1024 / sr - 1e-8 }
        BEGIN { printf "0.0503 note 60 100 0.4\n0.3011 midi e0 00 50\n%.10f set 0.model 5\n", t(24);
                printf "0.5517 note 64 90 0.3\n%.10f set 0.harmonics 0.8\n%.10f set 0.model 2\n", t(38), t(42);
                printf "0.9509 note 67 120 0.5\n1.2002 midi e0 00 30\n%.10f set 0.model 14\n", t(61);
                printf "1.3507 note 48 80 0.6\n%.10f set 0.model 21\n1.7513 note 40 127 0.3\n", t(80) }' \
        > osc_$sr.txt
    "$H" --gen sil_$sr.wav $sr silence
    "$D" offline -i sil_$sr.wav -o ref_osc_$sr.wav -p macro_osc_0 --rate $sr -n 32 --script osc_$sr.txt >/dev/null 2>&1
    for m in "-n 32" "-n 256" "-n 1024 --max-block 1024" "-n 64 --max-block 64"; do
        check "macro_osc $sr $m" "$U/macro_osc" --rate $sr --seconds 2.5 -o o.wav --quant 1 $m \
            --script osc_$sr.txt --ref ref_osc_$sr.wav
    done
done
exit $fail
