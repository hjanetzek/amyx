#!/usr/bin/env python3
"""check_ttl.py -- static checks of the generated LV2 bundles (amyx-lv2gen), run by
test_bitexact.sh:
  - presets (presets.ttl) set only control input ports of the plugin (no CV, no outputs, no
    mon_*, not latency);
  - lv2:default only on control inputs: hosts build the plugin's default state from every
    port's lv2:default (lilv_state_new_from_world on the plugin URI), and zynthian's jalv then
    complains about CV ports and outputs ("Preset control `cv_in_1' doesn't exist!").
  check_ttl.py LV2_DIR    exit 1 on a violation"""
import re
import sys
from pathlib import Path


def port_blocks(text):
    depth, start, i = 0, 0, 0
    while i < len(text):
        c = text[i]
        if c == '"':
            i = text.index('"', i + 1) + 1
            continue
        if c == "[":
            if depth == 0:
                start = i
            depth += 1
        elif c == "]":
            depth -= 1
            if depth == 0:
                yield text[start:i + 1]
        i += 1


def main(d):
    bad = 0
    bundles = sorted(Path(d).glob("*.lv2"))
    for b, ttl in [(b, t) for b in bundles for t in sorted(b.glob("*.ttl"))
                   if t.name not in ("manifest.ttl", "presets.ttl")]:   # the plugin and its variants
        text = ttl.read_text()
        ctl_in = set()
        for blk in port_blocks(text):
            sym = re.search(r'lv2:symbol "([^"]+)"', blk)
            if not sym or "lv2:index" not in blk:
                continue
            is_ctl_in = "lv2:InputPort" in blk and "lv2:ControlPort" in blk
            if is_ctl_in:
                ctl_in.add(sym.group(1))
            elif "lv2:default" in blk:
                print(f"FAIL {ttl.name}: lv2:default on non-control-input port {sym.group(1)}")
                bad = 1
        ps = b / "presets.ttl"
        n = 0
        if ps.exists():
            for s in re.findall(r'lv2:symbol "([^"]+)" ; pset:value', ps.read_text()):
                n += 1
                if s not in ctl_in:
                    print(f"FAIL {ps.name} ({b.name}): preset sets {s}, not a control input")
                    bad = 1
        print(f"  {'ok' if not bad else '..'}    {b.name}/{ttl.name}: {len(ctl_in)} control inputs, {n} preset values")
    if not bundles:
        print(f"FAIL no bundles in {d}")
        bad = 1
    return bad


if __name__ == "__main__":
    sys.exit(main(sys.argv[1]))
