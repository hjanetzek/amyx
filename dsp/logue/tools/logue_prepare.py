#!/usr/bin/env python3
"""logue_prepare.py -- stage a logue SDK v2 unit (and the shared runtime) for a build.

  logue_prepare.py runtime --sdk SDK --out DIR
      copies logue-sdk/websim/dsp (the host/ESP implementations of the osc_api/fx_api
      runtime: LUTs, wavetables, noise) to DIR, patched (see below); prints the sources, one
      per line, as "shared PATH" (const LUTs/wavetables: compiled once) or "instance PATH"
      (osc_api.cpp, fx_api.cpp: they hold the noise generator state, so they are linked into
      every unit instance and prefixed with it)
  logue_prepare.py unit --dir UNITDIR --out DIR
      prints the unit's source files (*.c/*.cc/*.cpp in UNITDIR and UNITDIR/lib, without
      wasm.cc); unit.cc is replaced by a patched copy in DIR when it needs the init fix

Patches (build-time copies; the fetched checkouts stay untouched):
  all          drop the section(".oscapi.r0") etc. attributes (the NTS-1's linker-script
               placement; on the ESP such orphan sections would land in DRAM / as .data)
  osc_api.cpp  osc_white(): clamp the LUT argument (r < 0.005 indexes sqrtm2log_lut_f out of
               range: (uint32_t) of a negative float saturates on ARM, not on x86/Xtensa), and
               reseed a zero noise state (static-init order: a unit's static constructor may call
               osc_white() before the runtime's noise state is constructed)
  osc_api.cpp, fx_api.cpp  append amyx_logue_rt_reset_osc()/_fx(): reset the noise generator
               (s_noise_src) to its constructed state; the adapter calls it at init and
               reset, so a unit that draws noise (osc_white/fx_white, e.g. pluck) is
               reproducible: per instance, since these files are linked into every instance
  unit.cc      logue-sdk e78b16c samples waves/pluck: unit_init() never calls the processor's
               init() (only wasm.cc does), so the unit renders silence: inject the call
SPDX-License-Identifier: MIT
"""
import argparse
import glob
import os
import re
import shutil
import sys


def write_if_changed(path, text):
    if os.path.exists(path) and open(path).read() == text:
        return
    with open(path, "w") as f:
        f.write(text)


def runtime(a):
    src = os.path.join(a.sdk, "websim", "dsp")
    os.makedirs(a.out, exist_ok=True)
    out = []
    for f in sorted(os.listdir(src)):
        p = os.path.join(src, f)
        text = open(p, errors="replace").read()
        if f == "osc_api.cpp":
            n0 = text.count("osc_sqrtm2logf(r1f)")
            text = text.replace("osc_sqrtm2logf(r1f)", "osc_sqrtm2logf(r1f < 0.005f ? 0.005f : r1f)")
            text = text.replace("const q31_t r1 = rand(mState);",
                                "if (!mState) mState = DEFAULT_SEED; /* amyx: init order */\n    const q31_t r1 = rand(mState);")
            if n0 != 1 or "amyx: init order" not in text:
                sys.exit("logue_prepare: websim osc_api.cpp changed upstream; update the patch")
        if f in ("osc_api.cpp", "fx_api.cpp"):
            if "static __api_var NoiseFlt s_noise_src;" not in text:
                sys.exit("logue_prepare: websim %s changed upstream (s_noise_src); update the patch" % f)
            text += ('\n/* amyx: per-instance runtime reset (logue_prepare.py) */\n'
                     'extern "C" void amyx_logue_rt_reset_%s(void) { s_noise_src = NoiseFlt(); }\n' % f[:-8])
        text = re.sub(r'section\("\.[a-z0-9_.]+"\)\s*,\s*', "", text)
        text = re.sub(r',\s*section\("\.[a-z0-9_.]+"\)', "", text)
        text = re.sub(r'__attribute__\(\(\s*section\("\.[a-z0-9_.]+"\)\s*\)\)', "", text)
        if 'section("' in text:
            sys.exit("logue_prepare: %s: section attribute left" % f)
        write_if_changed(os.path.join(a.out, f), text)
        if f.endswith((".c", ".cpp")):
            kind = "instance" if f in ("osc_api.cpp", "fx_api.cpp") else "shared"
            out.append("%s %s" % (kind, os.path.join(a.out, f)))
    print("\n".join(out))


def unit(a):
    d = a.dir
    srcs = []
    for sub in ("", "lib"):
        for ext in ("*.c", "*.cc", "*.cpp"):
            srcs += sorted(glob.glob(os.path.join(d, sub, ext)))
    srcs = [s for s in srcs if os.path.basename(s) != "wasm.cc"]
    uc = os.path.join(d, "unit.cc")
    if os.path.exists(uc):
        text = open(uc).read()
        if "static Osc s_osc_instance" in text and "s_osc_instance.init(" not in text:
            fixed, n = re.subn(r"(\n  return k_unit_err_none;\n\})",
                               "\n  s_osc_instance.init(reinterpret_cast<float *>(desc->hooks.sdram_alloc ? "
                               "desc->hooks.sdram_alloc(s_osc_instance.getBufferSize() * sizeof(float)) : nullptr));"
                               " // amyx: init fix\\1", text, count=1)
            if n != 1:
                sys.exit("logue_prepare: %s: can't place the processor init() fix" % uc)
            os.makedirs(a.out, exist_ok=True)
            p = os.path.join(a.out, "unit.cc")
            write_if_changed(p, fixed)
            srcs = [p if s == uc else s for s in srcs]
    print("\n".join(srcs))


def main():
    ap = argparse.ArgumentParser()
    sp = ap.add_subparsers(dest="cmd", required=True)
    r = sp.add_parser("runtime")
    r.add_argument("--sdk", required=True)
    r.add_argument("--out", required=True)
    u = sp.add_parser("unit")
    u.add_argument("--dir", required=True)
    u.add_argument("--out", required=True)
    a = ap.parse_args()
    runtime(a) if a.cmd == "runtime" else unit(a)


if __name__ == "__main__":
    main()
