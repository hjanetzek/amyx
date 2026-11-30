#!/usr/bin/env python3
"""logue_prefix.py -- one instance of a logue unit: rename every symbol the unit's (partially
linked, ld -r) object defines to <prefix><symbol>.

  logue_prefix.py --nm NM --objcopy OBJCOPY --objdump OBJDUMP --prefix lgu_waves_0_ IN.o OUT.o

Global and weak definitions (functions, objects, C++ COMDAT/inline functions and their static
locals, vtables) are renamed, so N instances of a singleton unit don't share state; undefined
references (libc, libm, libstdc++, the shared logue runtime osc_api/fx_api) stay as they are.
Local symbols (static functions/objects) need no renaming. --bind SYM=NEW overrides the name of
one symbol (also an undefined reference): used by tulip/amyboard/dsp/mi for the exported
descriptor and the per-instance name/state symbols. Writes OUT.o.syms (the mapping).
atexit/__cxa_atexit references become amyx_logue_no_atexit/_no_cxa_atexit (static destructors never run).

--ld LD: the instance's whole mutable state (the unit and its runtime copy) is gathered by
`ld -r -T`: the initialized part (.data/.sdata) into .data.lgu_state_<prefix> between the symbols
<prefix>state_start/_end, the zero-initialized part (.bss/.sbss/COMMON) into a NOLOAD
.bss.lgu_bss_<prefix> (--bss-section: e.g. .ext_ram.bss.lgu_bss_ = PSRAM on ESP-IDF, zeroed at boot
before the static constructors) between <prefix>bss_start/_end, plus a snapshot of both,
.bss.lgu_snap_<prefix> (--snap-section: e.g. PSRAM) (<prefix>snap = data then bss): the
adapter snapshots the state at the instance's first init (= the state after the static
constructors ran at startup) and restores it at every later init, so a (re)loaded instance
always starts exactly as after boot -- whatever the unit's unit_init() forgets to reset.
The NTS-1 placement sections (.unit_header, .api.*, .oscapi.*) become .rodata.* so the
target's default linker script places them as constant data. --iram (ESP-IDF): the code
sections .text.* / .literal.* become .iram1.text.* / .iram1.literal.* (IRAM_ATTR placement:
esp-idf's linker script maps .iram1.* to IRAM).
SPDX-License-Identifier: MIT
"""
import argparse
import os
import subprocess
import sys


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--nm", required=True)
    ap.add_argument("--objcopy", required=True)
    ap.add_argument("--objdump", required=True)
    ap.add_argument("--prefix", required=True)
    ap.add_argument("--iram", action="store_true")
    ap.add_argument("--bind", action="append", default=[], metavar="SYM=NEW",
                    help="rename SYM (defined or referenced) to NEW instead of <prefix>SYM: exported "
                         "descriptors (amyx_dsp_plugin_x -> amyx_dsp_plugin_x_<k>), per-instance externals")
    ap.add_argument("--ld", help="linker for the state gathering (ld -r -T)")
    ap.add_argument("--snap-section", help="section name prefix of the snapshot (default .bss.lgu_snap_; "
                    "ESP-IDF PSRAM: .ext_ram.bss.lgu_snap_, needs CONFIG_SPIRAM_ALLOW_BSS_EXT_MEM_PLACEMENT)")
    ap.add_argument("--bss-section", help="section name prefix of the zero-initialized state (default "
                    ".bss.lgu_bss_; ESP-IDF PSRAM: .ext_ram.bss.lgu_bss_, same config)")
    ap.add_argument("inp")
    ap.add_argument("out")
    a = ap.parse_args()
    r = subprocess.run([a.nm, "--defined-only", "-g", a.inp], capture_output=True, text=True)
    if r.returncode:
        sys.exit(r.stderr)
    syms = []
    for line in r.stdout.splitlines():
        parts = line.split()
        if len(parts) >= 3 and parts[-2] not in ("U", "w", "v"):   # defined: T D B R W V u ...
            s = parts[-1]
            if s not in syms:
                syms.append(s)
    binds = dict(b.split("=", 1) for b in a.bind)
    mp = a.out + ".syms"
    with open(mp, "w") as f:
        for s in syms:
            f.write("%s %s\n" % (s, binds.get(s, a.prefix + s)))
        for s, t in binds.items():   # binds of undefined references (per-instance externals)
            if s not in syms:
                f.write("%s %s\n" % (s, t))
    r = subprocess.run([a.objdump, "-h", a.inp], capture_output=True, text=True)
    ren = []
    for line in r.stdout.splitlines():
        f = line.split()
        if len(f) > 2 and f[0].isdigit() and (f[1] == ".unit_header" or f[1].startswith((".api.", ".oscapi."))):
            ren.append("--rename-section=%s=.rodata.lgu%s" % (f[1], f[1]))
        elif a.iram and len(f) > 2 and f[0].isdigit() and (f[1].startswith((".text", ".literal"))):
            ren.append("--rename-section=%s=.iram1%s" % (f[1], f[1]))
    und = set(l.split()[-1] for l in subprocess.run([a.nm, "-u", a.inp], capture_output=True, text=True).stdout.splitlines() if l.strip())
    with open(mp, "a") as f:
        for u, t in (("atexit", "amyx_logue_no_atexit"), ("__cxa_atexit", "amyx_logue_no_cxa_atexit")):
            if u in und:
                f.write("%s %s\n" % (u, t))
    tmp = a.out + ".tmp.o" if a.ld else a.out
    r = subprocess.run([a.objcopy, "--redefine-syms=" + mp] + ren + [a.inp, tmp], capture_output=True, text=True)
    if r.returncode:
        sys.exit(r.stderr)
    if a.ld:
        p = a.prefix
        script = a.out + ".ld"
        with open(script, "w") as f:
            f.write("""SECTIONS {
  .data.lgu_state_%(p)s : ALIGN(16) {
    %(p)sstate_start = .;
    LONG(0)
    *(.data .data.* .sdata .sdata.*)
    . = ALIGN(16);
    %(p)sstate_end = .;
  }
  %(bss)s (NOLOAD) : ALIGN(16) {
    %(p)sbss_start = .;
    *(.bss .bss.* .sbss .sbss.* COMMON)
    . = ALIGN(16);
    %(p)sbss_end = .;
  }
  %(snap)s (NOLOAD) : ALIGN(16) {
    %(p)ssnap = .;
    . = . + SIZEOF(.data.lgu_state_%(p)s) + SIZEOF(%(bss)s);
  }
}
""" % {"p": p, "snap": (a.snap_section or ".bss.lgu_snap_") + p, "bss": (a.bss_section or ".bss.lgu_bss_") + p})
        r = subprocess.run([a.ld, "-r", "-T", script, "-o", a.out, tmp], capture_output=True, text=True)
        if r.returncode:
            sys.exit(r.stderr)
        os.remove(tmp)


if __name__ == "__main__":
    main()
