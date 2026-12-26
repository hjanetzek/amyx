#!/bin/sh
# test_bitexact.sh -- the LV2 bundles vs `amyx-dsp offline -n 32` (4h): bit-identical output for
# several host periods (fixed, variable, larger than the plugin block), at 48 and 44.1 kHz.
#   test_bitexact.sh AMYX_DSP LV2_OFFLINE LV2_DIR WORKDIR [CASE_SCRIPT...]
# The TTL checks cover every bundle in LV2_DIR; the bit-exact cases run for the amyx bundles that
# were built (biquad_eq, am_reverb, macro_osc, modal_res) and are skipped otherwise. Each
# CASE_SCRIPT (AMYX_LV2_BITEXACT_CASES: an out-of-tree repo's own cases) runs afterwards as
#   CASE_SCRIPT AMYX_DSP LV2_OFFLINE LV2_DIR WORKDIR/<script name>   (exit != 0 = fail)
# SPDX-License-Identifier: MIT
set -eu
(set -o pipefail) 2>/dev/null && set -o pipefail   # POSIX sh (busybox/dash) safe
D=$1 H=$2 B=$3 W=$4
shift 4
U=https://github.com/hjanetzek/amyx/dsp
export LV2_PATH="$B${LV2_PATH:+:$LV2_PATH}"
mkdir -p "$W"
cd "$W"
fail=0
have() { [ -f "$B/$1.lv2/$1.so" ] && [ -f "$B/$1.lv2/manifest.ttl" ]; }
skip() { printf '  skip  %s (bundle not built)\n' "$1"; }
# static TTL checks (presets / defaults only on control inputs)
if command -v python3 >/dev/null; then
    python3 "$(dirname "$0")/check_ttl.py" "$B" || fail=1
fi
check() {   # label, lv2_offline args...
    label=$1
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
if have biquad_eq; then
    "$D" offline -i in.wav -o ref_eq.wav -p biquad_eq --rate 48000 -n 32 --in-map usb1,usb2 --set 0.route=0 \
        --set 0.band2_gain=9 --set 0.band3_type=4 --set 0.band3_freq=6000 --set 0.out_gain=-3 >/dev/null
    for m in "-n 32" "-n 256" "-n 300 --var" "-n 7" "-n 4096 --max-block 4096"; do
        check "biquad_eq $m" "$U/biquad_eq" -i in.wav -o o.wav $m --set band2_gain=9 --set band3_type=4 \
            --set band3_freq=6000 --set out_gain=-3 --ref ref_eq.wav
    done
else
    skip biquad_eq
fi
if have am_reverb; then
    "$D" offline -i in.wav -o ref_rv.wav -p am_reverb --rate 48000 -n 32 --in-map usb1,usb2 --set 0.route=1 \
        --set 0.mix=0.7 --set 0.time=0.9 --set 0.diffusion=0.5 --set 0.lowpass=0.4 >/dev/null
    for m in "-n 32" "-n 256" "-n 300 --var" "-n 7" "-n 4096 --max-block 4096"; do
        check "am_reverb $m" "$U/am_reverb" -i in.wav -o o.wav $m --set mix=0.7 --set time=0.9 \
            --set diffusion=0.5 --set lowpass=0.4 --ref ref_rv.wav
    done
else
    skip am_reverb
fi
if have macro_osc; then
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
    grep -v ' set ' osc_$sr.txt > oscn_$sr.txt   # events only: any period
    "$D" offline -i sil_$sr.wav -o ref_oscn_$sr.wav -p macro_osc_0 --rate $sr -n 32 --script oscn_$sr.txt >/dev/null 2>&1
    for m in "-n 7" "-n 300 --var"; do
        check "macro_osc $sr $m (events only)" "$U/macro_osc" --rate $sr --seconds 2.5 -o o.wav --quant 1 $m \
            --script oscn_$sr.txt --ref ref_oscn_$sr.wav
    done
done
# CV (cv_in_1/2; with the CV-only param ports, macro_osc cv1_dest/cv2_dest): a CV ramp on
# cv_in_1 -> timbre, steps on cv_in_2 -> FM. The plugin sees the previous block's mean;
# lv2_offline --emit-cv writes those values as `amyx-dsp offline` cv events for the reference.
# Params only at t = 0, so any period. Unconnected CV inputs = 0 V = no CV at all.
if grep -q '"cv1_dest"' "$B/macro_osc.lv2/macro_osc.ttl"; then
    for sr in 48000 44100; do
        # (the cv_in ports are -1..1 = +-5 V at the plugin)
        printf '0.0503 note 48 100 0.8\n0.1 cvramp 1 -1 1 2.0\n0.3011 cvin 2 0.1\n0.9 note 55 110 0.6\n1.0 cvin 2 -0.05\n1.5 note 60 90 0.6\n1.6 cvin 2 0.2\n' > cv_$sr.txt
        cvp="--set cv1_dest=1 --set cv2_dest=3 --set timbre_mod=1 --set fm_amount=1"
        "$H" "$U/macro_osc" --rate $sr --seconds 2.5 -o o.wav --quant 1 $cvp --script cv_$sr.txt --emit-cv cvev_$sr.txt >/dev/null
        (grep -vE 'cvin|cvramp' cv_$sr.txt; cat cvev_$sr.txt) > cvoff_$sr.txt
        "$D" offline -i sil_$sr.wav -o ref_cv_$sr.wav -p macro_osc_0 --rate $sr -n 32 --set 0.cv1_dest=1 --set 0.cv2_dest=3 \
            --set 0.timbre_mod=1 --set 0.fm_amount=1 --script cvoff_$sr.txt >/dev/null 2>&1
        grep -vE 'cvin|cvramp' cv_$sr.txt > cvnone_$sr.txt
        "$D" offline -i sil_$sr.wav -o ref_cvnone_$sr.wav -p macro_osc_0 --rate $sr -n 32 --set 0.cv1_dest=1 \
            --set 0.cv2_dest=3 --set 0.timbre_mod=1 --set 0.fm_amount=1 --script cvnone_$sr.txt >/dev/null 2>&1
        for m in "-n 32" "-n 256" "-n 7" "-n 300 --var" "-n 4096 --max-block 4096"; do
            check "macro_osc $sr CV $m" "$U/macro_osc" --rate $sr --seconds 2.5 -o o.wav --quant 1 $m $cvp \
                --script cv_$sr.txt --ref ref_cv_$sr.wav
        done
        check "macro_osc $sr CV unconnected" "$U/macro_osc" --rate $sr --seconds 2.5 -o o.wav --quant 1 -n 256 $cvp \
            --cv-unconnected --script cv_$sr.txt --ref ref_cvnone_$sr.wav
        check "macro_osc $sr CV connected, 0 V" "$U/macro_osc" --rate $sr --seconds 2.5 -o o.wav --quant 1 -n 256 $cvp \
            --script cvnone_$sr.txt --ref ref_cvnone_$sr.wav
    done
fi
else
    skip macro_osc
fi
if have modal_res; then
# modal_res: audio in (exciter In L / In L+R / internal), notes, bend, strum, chord, and model /
# polyphony changes (background preparation, swap 96 blocks later + crossfade). Control changes on
# 4096-frame boundaries (every tested period sees them at a period start). Without a worker and
# with a synchronous one the output is bit-exact; with a worker thread (realtime hosts) the swap
# timing depends on the thread, so that run checks that every change arrives (mon_model_active).
for sr in 48000 44100; do
    "$H" --gen in3_$sr.wav $sr dup3   # L, R, L: usb3 = In L, usb4 = In R, adc_l = In L
    "$H" --gen in_$sr.wav $sr
    awk -v sr=$sr 'function t(k) { return k * 4096 / sr - 1e-8 }
        BEGIN { printf "0.0503 note 48 100 0.3\n%.10f set 0.model 1\n0.4507 note 55 90 0.3\n", t(4);
                printf "%.10f set 0.polyphony 2\n0.8011 note 60 100 0.4\n0.9013 note 64 100 0.4\n", t(8);
                printf "1.0001 midi e0 00 50\n%.10f set 0.strum 1\n%.10f set 0.exciter 0\n", t(12), t(14);
                printf "%.10f set 0.model 3\n%.10f set 0.exciter 2\n%.10f set 0.strum 0\n", t(17), t(20), t(20);
                printf "1.7803 note 52 120 0.3\n%.10f set 0.chord 3\n%.10f set 0.model 4\n", t(23), t(23);
                printf "2.1009 note 59 100 0.2\n" }' > mr_$sr.txt
    "$D" offline -i in3_$sr.wav -o ref_mr_$sr.wav -p modal_res_0 --rate $sr -n 32 --in-map usb3,usb4,adc_l \
        --set 0.route=1 --script mr_$sr.txt >/dev/null 2>&1
    for m in "-n 32" "-n 256" "-n 4096 --max-block 4096" "-n 256 --worker sync" "-n 4096 --max-block 4096 --worker sync"; do
        check "modal_res $sr $m" "$U/modal_res" --rate $sr -i in_$sr.wav -o o.wav --quant 1 $m \
            --script mr_$sr.txt --ref ref_mr_$sr.wav
    done
    # events only (no control changes): bit-exact at any period, odd and variable ones too (MIDI
    # after a period's last block start is carried to the next period)
    grep -v ' set ' mr_$sr.txt > mrn_$sr.txt
    "$D" offline -i in3_$sr.wav -o ref_mrn_$sr.wav -p modal_res_0 --rate $sr -n 32 --in-map usb3,usb4,adc_l \
        --set 0.route=1 --set 0.exciter=2 --script mrn_$sr.txt >/dev/null 2>&1
    for m in "-n 7" "-n 300 --var" "-n 33 --var"; do
        check "modal_res $sr $m (events only)" "$U/modal_res" --rate $sr -i in_$sr.wav -o o.wav --quant 1 $m \
            --set exciter=2 --script mrn_$sr.txt --ref ref_mrn_$sr.wav
    done
    for m in "-n 32" "-n 300 --var" "-n 4096 --max-block 4096"; do
        out=$("$H" "$U/modal_res" --rate $sr -i in_$sr.wav -o o.wav --quant 1 $m --worker thread \
              --script mr_$sr.txt --trace mon_model_active 2>&1)
        seen=$(echo "$out" | sed -n 's/.*mon_model_active = \([0-9]*\) at.*/\1/p' | paste -sd' ')
        if [ "$seen" = "0 1 3 4" ]; then
            printf '  ok    modal_res %s %s --worker thread (models %s)\n' $sr "$m" "$seen"
        else
            printf '  FAIL  modal_res %s %s --worker thread: models seen "%s", want "0 1 3 4"\n' $sr "$m" "$seen"
            fail=1
        fi
    done
done
else
    skip modal_res
fi
# MPE (API v9: the hosts' translator -> modal_res's per-note expression): member channels 2..4
# with per-note bend (TUNING), pressure, CC 74 (BRIGHTNESS), a master-channel note and global
# pressure, release velocity, per-note CCs 85/86 (routed, 1.5); MIDI only, so any host period
if have modal_res; then
    cat > mpe.txt <<'MPE'
0.0503 midi 91 30 64
0.1011 midi e1 00 48
0.1504 midi 92 37 50
0.2001 midi d2 50
0.2507 midi b1 4a 7f
0.3003 midi 90 3c 70
0.3511 midi e2 7f 50
0.4012 midi d0 30
0.4505 midi e0 00 60
0.5009 midi 81 30 70
0.5505 midi b3 55 60
0.5507 midi 93 34 60
0.6003 midi b3 4a 10
0.6505 midi b1 55 7f
0.6802 midi b3 56 30
0.7505 midi b0 56 40
0.7011 midi e3 00 30
0.9007 midi 82 37 00
1.0003 midi 80 3c 40
MPE
    for sr in 48000 44100; do
        "$H" --gen sil_mpe_$sr.wav $sr silence
        "$D" offline -i sil_mpe_$sr.wav -o ref_mpe_$sr.wav -p modal_res_0 --rate $sr -n 32 --set 0.exciter=2 \
            --set 0.polyphony=2 --set 0.note_mode=1 --set 0.mpe_cc1_dest=2 --set 0.mpe_cc2_dest=4 \
            --set 0.mpe_pressure_dest=5 --set 0.mpe_pressure_amount=-0.5 --script mpe.txt >/dev/null 2>&1
        for m in "-n 32" "-n 256" "-n 7" "-n 300 --var"; do
            check "modal_res MPE $sr $m" "$U/modal_res" --rate $sr --seconds 2.5 -o o.wav --quant 1 $m \
                --set exciter=2 --set polyphony=2 --set note_mode=1 --set mpe_cc1_dest=2 --set mpe_cc2_dest=4 \
                --set mpe_pressure_dest=5 --set mpe_pressure_amount=-0.5 --script mpe.txt --ref ref_mpe_$sr.wav
        done
    done
fi
# modal_res 1.6 CV: cv_in_1 ramp -> brightness, cv_in_2 steps -> structure and the strum trigger
# (poly: a voice of its own at the last note), with notes; the plugin's CV from --emit-cv
if have modal_res; then
    for sr in 48000 44100; do
        printf '0.0503 note 48 100 0.4\n0.1 cvramp 1 -1 1 1.5\n0.3011 cvin 2 0.5\n0.5 cvin 2 0.0\n0.7 cvin 2 0.8\n0.75 note 55 90 0.3\n0.9 cvin 2 0.1\n1.1 cvin 2 0.9\n' > mrcv_$sr.txt
        cvp="--set exciter=2 --set polyphony=2 --set note_mode=1 --set cv_in1_dest=2 --set cv_in2_dest=4 --set cv_in2_amount=-0.6 --set cv_strum=2"
        "$H" "$U/modal_res" --rate $sr --seconds 2.5 -o o.wav --quant 1 $cvp --script mrcv_$sr.txt --emit-cv mrcvev_$sr.txt >/dev/null
        (grep -vE 'cvin|cvramp' mrcv_$sr.txt; cat mrcvev_$sr.txt) > mrcvoff_$sr.txt
        "$H" --gen sil2_$sr.wav $sr silence
        "$D" offline -i sil2_$sr.wav -o ref_mrcv_$sr.wav -p modal_res_0 --rate $sr -n 32 --set 0.route=1 --set 0.exciter=2 \
            --set 0.polyphony=2 --set 0.note_mode=1 --set 0.cv_in1_dest=2 --set 0.cv_in2_dest=4 --set 0.cv_in2_amount=-0.6 \
            --set 0.cv_strum=2 --script mrcvoff_$sr.txt >/dev/null 2>&1
        for m in "-n 32" "-n 256" "-n 7" "-n 300 --var"; do
            check "modal_res $sr CV $m" "$U/modal_res" --rate $sr --seconds 2.5 -o o.wav --quant 1 $m $cvp \
                --script mrcv_$sr.txt --ref ref_mrcv_$sr.wav
        done
    done
fi
# the modal_res_synth variant (no audio in; exciter Internal, strum Notes, input_gain 1 fixed): the
# same plugin as amyx-dsp offline with those settings, MPE input
if [ -f "$B/modal_res.lv2/modal_res_synth.ttl" ]; then
    for sr in 48000 44100; do
        "$H" --gen sil_syn_$sr.wav $sr silence
        "$D" offline -i sil_syn_$sr.wav -o ref_syn_$sr.wav -p modal_res_0 --rate $sr -n 32 --set 0.route=1 \
            --set 0.exciter=2 --set 0.strum=0 --set 0.input_gain=1 --set 0.polyphony=2 --set 0.note_mode=1 \
            --script mpe.txt >/dev/null 2>&1
        for m in "-n 32" "-n 256" "-n 7" "-n 300 --var"; do
            check "modal_res_synth MPE $sr $m" "$U/modal_res_synth" --rate $sr --seconds 2.5 -o o.wav --quant 1 $m \
                --set polyphony=2 --set note_mode=1 --script mpe.txt --ref ref_syn_$sr.wav
        done
    done
else
    skip modal_res_synth
fi
# every note sounds (36..96, one per 0.5 s, held 0.3 s, velocity 100) at its pitch, at a large and
# an odd host period: no dropped, quantized or mistuned notes (instrument plugins)
if command -v python3 >/dev/null; then
    awk 'BEGIN { for (n = 36; n <= 96; n++) printf "%.3f note %d 100 0.3\n", (n - 36) * 0.5, n }' > allnotes.txt
    for m in "-n 1024" "-n 300 --var"; do
        have macro_osc && { "$H" "$U/macro_osc" --rate 48000 --seconds 31 -o notes_mo.wav $m --script allnotes.txt >/dev/null 2>&1 &&
            python3 "$(dirname "$0")/check_notes.py" notes_mo.wav "macro_osc $m" || fail=1; }
        have modal_res && { "$H" "$U/modal_res" --rate 48000 --seconds 31 -o notes_mr.wav $m --set exciter=2 --script allnotes.txt >/dev/null 2>&1 &&
            python3 "$(dirname "$0")/check_notes.py" notes_mr.wav "modal_res $m (internal exciter)" || fail=1; }
    done
fi
# LV2 names (the test bundles): AMYX_LV2_NAME (oot_gain), the API v10 display_name (oot_rom)
for nb in "oot_gain:AMYX Test Gain" "oot_rom:AMYX Test ROM Wave"; do
    bn=${nb%%:*} want=${nb#*:}
    if have "$bn"; then
        if grep -q "doap:name \"$want\" ;" "$B/$bn.lv2/$bn.ttl"; then
            printf '  ok    %s doap:name "%s"\n' "$bn" "$want"
        else
            printf '  FAIL  %s doap:name: want "%s", have %s\n' "$bn" "$want" "$(grep -m1 doap:name "$B/$bn.lv2/$bn.ttl")"
            fail=1
        fi
    fi
done
# API v10 (the oot_rom test bundle, build tree only): its data file from AMYX_DATA_DIR, loaded in
# background() at the first period; notes, program and native-rate changes (the resampler's ratio)
# on 4096-frame boundaries; the status port without the file
if have oot_rom && command -v python3 >/dev/null; then
    XU=https://example.org/amyx-extra-test/oot_rom
    mkdir -p romdata/OOTROM
    python3 -c "
import struct, math
d = b'OOTR' + struct.pack('<I', 4) + b''.join(('Wave %02d' % k).encode().ljust(16, b'\\0') for k in range(4))
d += b''.join(struct.pack('<h', int(round(20000 * math.sin(2 * math.pi * i / 256) ** 3))) for i in range(256))
open('romdata/OOTROM/oot_rom.bin', 'wb').write(d)"
    export AMYX_DATA_DIR=$W/romdata
    for sr in 48000 44100; do
        awk -v sr=$sr 'function t(k) { return k * 4096 / sr - 1e-8 }
            BEGIN { printf "0.0503 note 57 100 0.4\n%.10f set 0.native 1\n0.4507 note 64 90 0.3\n", t(4);
                    printf "%.10f set 0.program 2\n0.8011 note 60 110 0.4\n%.10f set 0.native 2\n", t(8), t(10);
                    printf "1.2009 note 45 100 0.5\n" }' > rom_$sr.txt
        "$H" --gen sil_rom_$sr.wav $sr silence
        "$D" offline -i sil_rom_$sr.wav -o ref_rom_$sr.wav -p oot_rom --rate $sr -n 32 --data-dir romdata \
            --script rom_$sr.txt >/dev/null 2>&1
        for m in "-n 32" "-n 256" "-n 4096 --max-block 4096"; do
            check "oot_rom $sr $m" "$XU" --rate $sr --seconds 2.5 -o o.wav --quant 1 $m \
                --script rom_$sr.txt --ref ref_rom_$sr.wav
        done
        grep -v ' set ' rom_$sr.txt > romn_$sr.txt
        "$D" offline -i sil_rom_$sr.wav -o ref_romn_$sr.wav -p oot_rom --rate $sr -n 32 --data-dir romdata \
            --script romn_$sr.txt >/dev/null 2>&1
        for m in "-n 7" "-n 300 --var"; do
            check "oot_rom $sr $m (events only)" "$XU" --rate $sr --seconds 2.5 -o o.wav \
                --quant 1 $m --script romn_$sr.txt --ref ref_romn_$sr.wav
        done
    done
    unset AMYX_DATA_DIR
    st=$(AMYX_DATA_DIR=$W/romdata "$H" "$XU" --seconds 0.1 -o o.wav --trace status 2>&1 | sed -n 's/.*status = \([0-9]*\) at.*/\1/p' | paste -sd' ')
    stm=$(AMYX_DATA_DIR=$W/nodata "$H" "$XU" --seconds 0.1 -o o.wav --trace status 2>&1 | sed -n 's/.*status = \([0-9]*\) at.*/\1/p' | paste -sd' ')
    if { [ "$st" = "" ] || [ "$st" = "0" ]; } && [ "$stm" = "1" ]; then
        printf '  ok    oot_rom status port (with the file: 0; without: 1)\n'
    else
        printf '  FAIL  oot_rom status port: with the file "%s", without "%s" (want "0", "1")\n' "$st" "$stm"
        fail=1
    fi
else
    skip oot_rom
fi
# out-of-tree cases (AMYX_LV2_BITEXACT_CASES)
for c in "$@"; do
    cw="$W/case_$(basename "$c")"
    mkdir -p "$cw"
    if "$c" "$D" "$H" "$B" "$cw"; then
        printf '  ok    case %s\n' "$c"
    else
        printf '  FAIL  case %s\n' "$c"
        fail=1
    fi
done
exit $fail
