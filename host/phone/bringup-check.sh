#!/bin/sh
# AMYboard USB expander, phone bring-up check (usb-expander-plan.md §4.4, phase 0b): the
# Galaxy S III Neo (s3ve3g, postmarketOS/Nura, MSM8226) as the USB host, the AMYboard
# (caf0:4019, UAC2 + USB-MIDI + CDC) as the device.
#
# Read-only: it only reads /proc, /sys, debugfs and the kernel log and lists devices. It doesn't
# load modules, change roles, write sysfs/debugfs or open PCM devices. Root parts (dmesg when
# dmesg_restrict is set, debugfs) use `sudo -n` and are skipped without passwordless sudo.
# `amyx-test list --no-sdl` (if installed) opens the cards' control devices only.
#
# Run it over Wi-Fi ssh while the OTG cable is attached: the micro-USB port is then the
# AMYboard's, and the usb0 network (USB gadget, 172.16.42.1) is down.
#
# Usage: bringup-check.sh [-n DMESG_LINES]     (default 60)
# Exit status: 0 all PASS, 1 a WARN/FAIL in the checklist.

LINES_DMESG=60
while [ $# -gt 0 ]; do
	case $1 in
	-n) LINES_DMESG=$2; shift 2 ;;
	-h|--help) sed -n '2,/^$/s/^# \{0,1\}//p' "$0"; exit 0 ;;
	*) echo "unknown option $1" >&2; exit 2 ;;
	esac
done

VID=caf0
PID_EXP=4019
nwarn=0
summary=""

hdr() { printf '\n=== %s\n' "$*"; }
note() { summary="$summary
$1"; case $1 in PASS*) ;; *) nwarn=$((nwarn + 1)) ;; esac; }
rd() { [ -r "$1" ] && cat "$1" 2>/dev/null; }
asroot() {	# read-only commands needing root, if sudo works without a password
	if [ "$(id -u)" = 0 ]; then "$@"; elif sudo -n true 2>/dev/null; then sudo -n "$@"; else return 125; fi
}

hdr "kernel"
uname -a
rd /proc/cmdline | tr ' ' '\n' | grep -E '^(pmos_|console|fbcon)' | tr '\n' ' '; echo

hdr "kernel config (USB host, MUIC, charger, USB audio)"
cfg=""
if [ -r /proc/config.gz ]; then cfg="zcat /proc/config.gz"
elif [ -r "/boot/config-$(uname -r)" ]; then cfg="cat /boot/config-$(uname -r)"
elif ls /boot/config-* >/dev/null 2>&1; then cfg="cat $(ls /boot/config-* | tail -n 1)"
fi
if [ -n "$cfg" ]; then
	$cfg | grep -E '^(# )?CONFIG_(USB_CHIPIDEA(_HOST|_UDC|_MSM)?|USB_EHCI_HCD|USB_EHCI_ROOT_HUB_TT|USB_EHCI_TT_NEWSCHED|USB_OTG|USB_ROLE_SWITCH|EXTCON_SM5502|PHY_QCOM_USB_HS|CHARGER_QCOM_SMBB|SND_USB_AUDIO|SND_RAWMIDI|SND_SEQ_MIDI|USB_ACM)[ =]'
else
	echo "(no /proc/config.gz or /boot/config-*)"
fi

hdr "modules"
for m in snd_usb_audio snd_usbmidi_lib snd_rawmidi snd_seq_midi cdc_acm ci_hdrc ci_hdrc_msm extcon_sm5502 qcom_smbb; do
	if grep -q "^$m " /proc/modules 2>/dev/null; then echo "$m: loaded"
	elif [ -d "/sys/module/$m" ]; then echo "$m: built in"
	else echo "$m: -"
	fi
done

hdr "extcon"
host_cable=0
for e in /sys/class/extcon/extcon*; do
	[ -d "$e" ] || continue
	name=$(rd "$e/name"); dev=$(readlink -f "$e/device" 2>/dev/null)
	echo "$(basename "$e") name=$name dev=${dev##*/}"
	rd "$e/state" | sed 's/^/    /'
	for c in "$e"/cable.*; do
		[ -d "$c" ] || continue
		echo "    $(basename "$c"): $(rd "$c/name")=$(rd "$c/state")"
		[ "$(rd "$c/name")" = USB-HOST ] && [ "$(rd "$c/state")" = 1 ] && host_cable=1
	done
done

hdr "SM5502 MUIC registers (debugfs regmap, read-only)"
# 0x01 DEVICE_ID, 0x02 CONTROL (bit2 1 = automatic switching), 0x07 ADC (0x00 ground/OTG,
# 0x15 121k UART, 0x1f open), 0x0a DEV_TYPE1 (bit7 OTG, bit2 SDP, bit6 DCP), 0x13 MANUAL_SW1
muic=$(ls -d /sys/kernel/debug/regmap/*-0025 2>/dev/null | head -n 1)
[ -z "$muic" ] && muic=$(asroot sh -c 'ls -d /sys/kernel/debug/regmap/*-0025 2>/dev/null | head -n 1' 2>/dev/null)
if [ -n "$muic" ]; then
	asroot cat "$muic/registers" 2>/dev/null | grep -E '^0?(01|02|07|0a|0b|13|14|15):' || echo "(not readable)"
else
	echo "(no regmap debugfs for the MUIC, or no root)"
fi

hdr "USB role / ChipIdea"
for r in /sys/class/usb_role/*; do
	[ -e "$r/role" ] && echo "$(basename "$r"): role=$(rd "$r/role")"
done
ci_role=""
for d in /sys/bus/platform/devices/ci_hdrc.*; do
	[ -d "$d" ] || continue
	ci_role=$(rd "$d/role")
	echo "$(basename "$d"): role=$ci_role driver=$(basename "$(readlink -f "$d/driver" 2>/dev/null)")"
	dbg=/sys/kernel/debug/usb/$(basename "$d")
	for f in otg device; do
		out=$(asroot cat "$dbg/$f" 2>/dev/null) && { echo "  debugfs $f:"; echo "$out" | head -n 20 | sed 's/^/    /'; }
	done
done
[ -z "$ci_role" ] && echo "(no ci_hdrc platform device role attribute)"

hdr "USB gadget network (usb0) - down while the OTG cable is attached"
ip -br addr show usb0 2>/dev/null || echo "usb0: not present"
for u in /sys/class/udc/*; do [ -e "$u/state" ] && echo "udc $(basename "$u"): state=$(rd "$u/state")"; done

hdr "USB devices"
found=""
for d in /sys/bus/usb/devices/*; do
	[ -r "$d/idVendor" ] || continue
	v=$(rd "$d/idVendor"); p=$(rd "$d/idProduct")
	echo "$(basename "$d"): $v:$p speed=$(rd "$d/speed") $(rd "$d/manufacturer") $(rd "$d/product")"
	[ "$v" = "$VID" ] && found="$(basename "$d") $p"
done
command -v lsusb >/dev/null && lsusb

hdr "ALSA"
rd /proc/asound/cards
card=""
for c in /proc/asound/card[0-9]*; do
	[ -r "$c/usbid" ] && case $(rd "$c/usbid") in "$VID":*) card=$c ;; esac
done
[ -z "$card" ] && [ -d /proc/asound/AMYboard ] && card=/proc/asound/AMYboard
if [ -n "$card" ]; then
	echo "--- $card/stream0"; rd "$card/stream0"
	for s in pcm0p pcm0c; do
		echo "--- $card/$s/sub0/status"; rd "$card/$s/sub0/status"
	done
	echo "--- $card/midi0"; rd "$card/midi0"
else
	echo "(no AMYboard card)"
fi
command -v amidi >/dev/null && { echo "--- amidi -l"; amidi -l; }
command -v amyx-test >/dev/null && { echo "--- amyx-test list --no-sdl"; amyx-test list --no-sdl; }

hdr "PipeWire (the AMYboard card must not be in it)"
pw_amy=""
pw_pids=$(pgrep -x pipewire 2>/dev/null; pgrep -x wireplumber 2>/dev/null)
echo "pipewire/wireplumber pids: $(echo $pw_pids)"
if command -v pw-dump >/dev/null && [ -n "$pw_pids" ]; then
	# the session's runtime dir from the pipewire process (the s3ve3g sessions use
	# /tmp/runtime-<user>, not /run/user/<uid>)
	pw1=$(echo "$pw_pids" | head -n 1)
	rt=$(tr '\0' '\n' < "/proc/$pw1/environ" 2>/dev/null | sed -n 's/^XDG_RUNTIME_DIR=//p')
	rt=${rt:-${XDG_RUNTIME_DIR:-/run/user/$(id -u)}}
	dump=$(XDG_RUNTIME_DIR=$rt timeout 5 pw-dump 2>/dev/null)
	if [ -n "$dump" ]; then
		pw_amy=$(echo "$dump" | grep -i -E '"(device|node)\.name": *"[^"]*amyboard|"device\.vendor\.id": *"0x'"$VID"'"' | sort -u)
		echo "${pw_amy:-no PipeWire device/node for the AMYboard}"
	else
		pw_amy="?"
		echo "pw-dump: no answer from PipeWire in $rt (other user's session?)"
	fi
fi
ls /usr/share/wireplumber/wireplumber.conf.d/ /etc/wireplumber/wireplumber.conf.d/ 2>/dev/null | grep -i amyboard

hdr "charger (qcom_smbb)"
for p in /sys/class/power_supply/*; do
	n=$(basename "$p")
	case $n in smbb-*|*usb*|*bif*|*battery*) ;; *) continue ;; esac
	printf '%s:' "$n"
	for a in online present status charge_type health voltage_now current_now current_max capacity; do
		[ -r "$p/$a" ] && printf ' %s=%s' "$a" "$(rd "$p/$a")"
	done
	echo
done
for r in /sys/class/regulator/*; do
	[ "$(rd "$r/name")" = otg-vbus ] && echo "regulator otg-vbus ($(basename "$r")): state=$(rd "$r/state") users=$(rd "$r/num_users")"
done

hdr "kernel log (USB, MUIC, charger, USB audio; last $LINES_DMESG)"
pat='ci_hdrc|ehci|usb [0-9]|usb[0-9]|hub|sm5502|muic|extcon|smbb|charger|snd-usb-audio|snd_usb|usbaudio|cdc_acm|caf0|AMYboard|split|sitd|iso'
log=$(dmesg 2>/dev/null) || log=$(asroot dmesg 2>/dev/null)
if [ -n "$log" ]; then
	echo "$log" | grep -i -E "$pat" | tail -n "$LINES_DMESG"
	errs=$(echo "$log" | grep -i -E 'ehci|ci_hdrc|snd-usb-audio|usb [0-9]' | grep -i -E 'error|fail|cannot|unable|timeout|-71|-110|over-current|disabled by hub' | tail -n 10)
else
	echo "(dmesg not readable: dmesg_restrict and no passwordless sudo)"; errs="?"
fi

# --- §4.4 checklist ----------------------------------------------------------------------------
# 1. ID = ground -> host, AMYboard enumerated
if [ "$host_cable" = 1 ]; then note "PASS 1a extcon reports USB-HOST"; else note "WARN 1a extcon: no USB-HOST cable state (no OTG cable, or SM5502 didn't classify it)"; fi
case $ci_role in host) note "PASS 1b ChipIdea role host" ;; *) note "WARN 1b ChipIdea role '${ci_role:-?}', not host" ;; esac
if [ -n "$found" ]; then
	set -- $found
	[ "$2" = "$PID_EXP" ] && note "PASS 1c AMYboard $VID:$2 enumerated ($1)" || note "WARN 1c AMYboard $VID:$2 enumerated, not in expander mode ($PID_EXP)"
else
	note "WARN 1c no $VID device on the bus"
fi
# 2. stream0 implicit feedback, no EHCI/split-iso errors
if [ -n "$card" ] && grep -q -i 'implicit' "$card/stream0" 2>/dev/null; then note "PASS 2a stream0 shows implicit feedback"
elif [ -n "$card" ]; then note "WARN 2a stream0 present, no implicit feedback line"
else note "WARN 2a no AMYboard ALSA card"; fi
case $errs in "") note "PASS 2b no USB/EHCI/snd-usb-audio errors in the kernel log" ;; "?") note "WARN 2b kernel log not readable" ;; *) note "WARN 2b kernel log errors: $(echo "$errs" | tail -n 1)" ;; esac
# 3. amyx-test installed (the audio runs themselves are manual: meter --frames 512/1024, aplay)
command -v amyx-test >/dev/null && note "PASS 3 amyx-test installed ($(command -v amyx-test))" || note "WARN 3 amyx-test not installed"
# 4. charging from injected VBUS while host
usbin=$(rd /sys/class/power_supply/smbb-usbin/online)
bat=$(rd /sys/class/power_supply/smbb-bif/status)
otg=""
for r in /sys/class/regulator/*; do [ "$(rd "$r/name")" = otg-vbus ] && otg=$(rd "$r/state"); done
if [ "$usbin" = 1 ] && [ "$ci_role" = host ]; then note "PASS 4a USBIN online while host (battery: $bat)"
else note "WARN 4a USBIN online=${usbin:-?} role=${ci_role:-?} (battery: ${bat:-?})"; fi
[ "$otg" = enabled ] && note "WARN 4b phone's OTG boost (otg-vbus) is ENABLED: must stay off with injected VBUS" || note "PASS 4b phone's OTG boost off (${otg:-not registered})"
# 5. card owned by no sound server
case $pw_amy in "") note "PASS 5a no PipeWire device/node for the AMYboard" ;; "?") note "WARN 5a PipeWire not queryable from this user" ;; *) note "WARN 5a PipeWire has the AMYboard: $(echo "$pw_amy" | head -n 1)" ;; esac
if [ -n "$card" ]; then
	for s in pcm0p pcm0c; do
		st=$(rd "$card/$s/sub0/status")
		case $st in
		closed*|"") note "PASS 5b $s closed" ;;
		*)	op=$(echo "$st" | sed -n 's/^owner_pid *: *//p')
			comm=$(rd "/proc/$op/comm")
			case $comm in pipewire*|wireplumber*|pulseaudio*|jackd*) note "WARN 5b $s held by $comm ($op)" ;;
			*) note "PASS 5b $s open by ${comm:-?} ($op), not a sound server" ;; esac ;;
		esac
	done
	mo=$(sed -n 's/.*Owner PID *: *//p' "$card/midi0" 2>/dev/null | sort -u | tr '\n' ' ')
	[ -n "$mo" ] && note "WARN 5c rawmidi substreams open by pid $mo (sequencer/PipeWire MIDI bridge?)" || note "PASS 5c rawmidi substreams free"
fi

hdr "summary (§4.4 checklist)"
echo "$summary" | sed '/^$/d'
[ "$nwarn" = 0 ]
