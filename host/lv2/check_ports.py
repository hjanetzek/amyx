#!/usr/bin/env python3
"""check_ports.py -- a released LV2 URI's ports never change (host/lv2/README.md): the generated
TTLs against the port lists in host/lv2/ports/<ttl name>.ports, one line per port:
    <index> <symbol> <in|out> <control|audio|cv|atom>
plus a "class" and a "name" line (the plugin's lv2 classes and doap:name).
  check_ports.py LV2_DIR [REF_DIR]        exit 1 on a difference (a missing bundle is skipped)
  check_ports.py --write LV2_DIR [REF_DIR]   (re)write the lists from LV2_DIR (a new URI only!)"""
import re
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from check_ttl import port_blocks  # noqa: E402


def ports(ttl):
    text = ttl.read_text()
    out = []
    m = re.search(r'\n<[^>]+>\n    a (lv2:Plugin[^;]*);', text)
    out.append("class " + (m.group(1).strip() if m else "?"))
    m = re.search(r'doap:name "([^"]*)"', text)
    out.append("name " + (m.group(1) if m else "?"))
    rows = []
    for blk in port_blocks(text):
        idx = re.search(r"lv2:index (\d+)", blk)
        sym = re.search(r'lv2:symbol "([^"]+)"', blk)
        if not idx or not sym:
            continue
        d = "in" if "lv2:InputPort" in blk else "out"
        t = ("control" if "lv2:ControlPort" in blk else "audio" if "lv2:AudioPort" in blk
             else "cv" if "lv2:CVPort" in blk else "atom")
        rows.append((int(idx.group(1)), f"{idx.group(1)} {sym.group(1)} {d} {t}"))
    return out + [r for _, r in sorted(rows)]


def main(argv):
    write = "--write" in argv
    argv = [a for a in argv if a != "--write"]
    lv2 = Path(argv[0])
    ref = Path(argv[1]) if len(argv) > 1 else Path(__file__).resolve().parent / "ports"
    bad = 0
    if write:
        ref.mkdir(exist_ok=True)
        for ttl in sorted(lv2.glob("*.lv2/*.ttl")):
            if ttl.name not in ("manifest.ttl", "presets.ttl"):
                (ref / (ttl.stem + ".ports")).write_text("\n".join(ports(ttl)) + "\n")
                print(f"  wrote {ttl.stem}.ports")
        return 0
    for rf in sorted(ref.glob("*.ports")):
        found = list(lv2.glob(f"*.lv2/{rf.stem}.ttl"))
        if not found:
            print(f"  skip  {rf.stem} (not built)")
            continue
        want, have = rf.read_text().split("\n")[:-1], ports(found[0])
        if want == have:
            print(f"  ok    {rf.stem}: {len(have) - 2} ports as released")
        else:
            bad = 1
            print(f"  FAIL  {rf.stem}: the ports differ from {rf} (a released URI's ports never change):")
            for w in want:
                if w not in have:
                    print(f"          - {w}")
            for h in have:
                if h not in want:
                    print(f"          + {h}")
    return bad


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
