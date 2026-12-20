#!/usr/bin/env python3
"""mi_prepare.py -- stage the eurorack (MIT) sources of one MI-based plugin for a build.

  mi_prepare.py --src SRC --family plaits|rings --out DIR

SRC is the fetch dir (fetch.sh: SRC/eurorack = amyx-mi, the fork of pichenettes/eurorack with the
amyx changes as commits; SRC/stmlib). Prints lines "<kind> <path>":
  include  SRC/eurorack/amyx  first: the files amyx-mi carries (stmlib/utils/random.h, extended)
  include  SRC                (stmlib/...)
  include  SRC/eurorack       (plaits/..., rings/...)
  instance <file.cc>          code with state: compiled into every instance, symbols prefixed
  shared   <file.cc>          const tables only (resources, LUTs): compiled once
The source list is read from the module's own test makefile (CC_FILES), minus the test driver,
the user-data/bootloader receiver, and (rings) the string-synth easter-egg part.
(--out is unused since the sources are patched in the fork; kept for the callers.)
SPDX-License-Identifier: MIT
"""
import argparse
import os
import re
import sys

SHARED = {"resources.cc", "units.cc", "atan.cc"}
SKIP = {"plaits_test.cc", "rings_test.cc", "user_data_receiver.cc", "packet_decoder.cc",
        "string_synth_part.cc"}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--src", required=True)
    ap.add_argument("--family", required=True, choices=["plaits", "rings"])
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    er = os.path.join(a.src, "eurorack")
    if not os.path.exists(os.path.join(er, "amyx", "stmlib", "utils", "random.h")):
        sys.exit("mi_prepare: %s is not amyx-mi (the fork with the amyx changes): run dsp/mi/fetch.sh" % er)
    mk = open(os.path.join(er, a.family, "test", "makefile")).read()
    m = re.search(r"CC_FILES\s*=\s*((?:.*\\\n)*.*)", mk)
    files = re.findall(r"[\w.]+\.cc", m.group(1))
    pk = re.search(r"PACKAGES\s*=\s*(.*)", mk).group(1).split()
    # amyx-mi's amyx/ first: its stmlib/utils/random.h (extended) shadows stmlib's
    out = ["include " + os.path.join(er, "amyx"), "include " + a.src, "include " + er]
    for f in files:
        if f in SKIP:
            continue
        path = None
        for p in pk:
            base = a.src if p.startswith("stmlib") else er
            c = os.path.join(base, p, f)
            if os.path.exists(c):
                path = c
                break
        if not path:
            sys.exit("mi_prepare: %s: %s not found in %s" % (a.family, f, pk))
        out.append(("shared " if f in SHARED else "instance ") + path)
    print("\n".join(out))


if __name__ == "__main__":
    main()
