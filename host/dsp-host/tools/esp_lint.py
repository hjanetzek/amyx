#!/usr/bin/env python3
"""esp_lint.py -- static ESP32-S3 cross-check of DSP slot plugins (no board needed).

Compiles every plugin with the firmware's xtensa-esp32s3-elf-gcc flags (firmware/,
-O2 -mlongcalls -ffunction-sections ...), then reads the objects with nm/objdump and reports per
plugin and function:
  soft-double helpers (__adddf3, __muldf3, __extendsfdf2, ...)   FAIL inside process(), else WARN
  64-bit integer div/mod helpers (__udivdi3, __umoddi3, ...)     WARN (FAIL with --strict)
  soft single-float helpers (__divsf3: float '/' is a libgcc call on the S3, ~40 cycles) WARN
  libm calls (powf, expf, sinf, ...)                              WARN (per-sample? see amyx-dsp check)
  malloc/free/printf family                                        FAIL inside process(), else WARN
  mutable globals (.data/.bss)                                     FAIL (the contract forbids them)
  code (.text+.literal) and .rodata sizes                          info (IRAM/flash pressure)
"inside process()" = reachable from the descriptor's process pointer through the call graph
(relocations of each -ffunction-sections section; static helpers inlined by -O2 count as
process itself).

Logue units (--logue BUILD: an esp_logue/ cross build of dsp/logue/logue.list,
the same logue.cmake pipeline as the firmware): per instance <unit>_<k> the prefixed unit object
+ its glue + the adapter are analyzed; process() roots are amyx_logue_process and the instance's
unit_render (called through a pointer). Mutable globals inside the prefixed instance object are
the unit's singleton state, private to the instance by construction: whitelisted (listed as
"inst-state", sizes in DRAM); the adapter's init-time pointer is whitelisted too. The shared
runtime (websim LUTs/wavetables) must have none.

Usage (inside espressif/idf:v5.4.1, see esp_lint.sh):
  esp_lint.py --dsp dsp [--plugins-list FILE] [--extra DIR...] [--extra-dirs DIR...] [--out DIR] [--strict]
    --extra DIR       a single plugin directory (dir name = plugin name, its *.c/*.cpp/*.cc)
    --extra-dirs DIR  AMYX_EXTRA_PLUGIN_DIRS-style directories (dsp/extra_plugins.cmake): resolved
                      with cmake -P dsp/extra_plugins_manifest.cmake as the firmware build does
                      (plugins.list, <name>.cmake/plugin.cmake sources, include dirs, definitions,
                      options, the dirs' fp_modes.txt)
  esp_lint.py --dsp dsp --logue BUILD [--strict]
Exit status 1 on any FAIL.
"""
import argparse
import glob
import os
import re
import shutil
import subprocess
import sys

FLAGS = ("-mlongcalls -O2 -ffunction-sections -fdata-sections -fno-jump-tables -fno-tree-switch-conversion "
         "-fstrict-volatile-bitfields -mdisable-hardware-atomics -fno-builtin-memcpy -fno-builtin-memset "
         "-Wall -Wextra -Wno-unused-parameter -Wdouble-promotion -gdwarf-4").split()
CFLAGS = ["-std=gnu17"]
CXXFLAGS = ["-std=gnu++2b", "-fno-exceptions", "-fno-rtti"]
# per-plugin FP flags: dsp/fp_modes.txt (as fp_modes.cmake; --fp-mode overrides)
FP_FLAGS = {"strict": ["-ffp-contract=off", "-fno-fast-math", "-fno-unsafe-math-optimizations"],
            "contract": ["-ffp-contract=fast", "-fno-fast-math", "-fno-unsafe-math-optimizations"],
            "fast": ["-ffast-math", "-fno-finite-math-only", "-ffp-contract=fast"]}


def fp_mode(dsp, name, force, table=None):
    if force in FP_FLAGS:
        return force
    modes = {}
    with open(table or os.path.join(dsp, "fp_modes.txt")) as f:
        for line in f:
            t = line.split("#", 1)[0].split()
            if len(t) == 2:
                modes[t[0]] = t[1]
    return modes.get(name, modes["default"])

SOFT_DOUBLE = re.compile(r"^__(add|sub|mul|div|neg|cmp|eq|ne|lt|le|gt|ge|unord)df3?$|^__(extendsfdf2|truncdfsf2|"
                         r"fixdfsi|fixunsdfsi|fixdfdi|fixunsdfdi|floatsidf|floatunsidf|floatdidf|floatundidf)$")
# single-precision helpers that are library calls on the S3 FPU (no hardware divide/convert)
SOFT_FLOAT = re.compile(r"^__(divsf3|fixsfdi|fixunssfdi|floatdisf|floatundisf)$")
DIV64 = {"__udivdi3", "__umoddi3", "__divdi3", "__moddi3", "__udivmoddi4", "__divmoddi4"}
LIBM = re.compile(r"^(powf|expf|exp2f|expm1f|logf|log2f|log10f|log1pf|sinf|cosf|sincosf|tanf|tanhf|sinhf|coshf|"
                  r"asinf|acosf|atanf|atan2f|fmodf|sqrtf|cbrtf|floorf|ceilf|roundf|lrintf|lroundf|truncf|"
                  r"pow|exp|exp2|log|log2|log10|sin|cos|tan|tanh|atan2|fmod|sqrt|floor|ceil|round)$")
ALLOC = re.compile(r"^(malloc|calloc|realloc|free|heap_caps_\w+|printf|sprintf|snprintf|vsnprintf|fprintf|"
                   r"puts|putchar|esp_log_\w+|_printf_float|__ssputs_r|_svfprintf_r|_vfprintf_r)$")
# snprintf in param_str (UI, not real time) is fine; inside process it is not
PROC_FIELD_OFFSET = 44   # offsetof(amyx_dsp_plugin_t, process) on the 32-bit ESP (12th 32-bit field; API v3 added flags)


def tool(name):
    for d in glob.glob("/opt/esp/tools/xtensa-esp-elf/*/xtensa-esp-elf/bin"):
        p = os.path.join(d, "xtensa-esp32s3-elf-" + name)
        if os.path.exists(p):
            return p
    p = shutil.which("xtensa-esp32s3-elf-" + name)
    if not p:
        sys.exit("esp_lint: xtensa-esp32s3-elf-%s not found (run inside espressif/idf:v5.4.1, see esp_lint.sh)" % name)
    return p


def run(cmd):
    r = subprocess.run(cmd, capture_output=True, text=True)
    if r.returncode != 0:
        raise RuntimeError(" ".join(cmd) + "\n" + r.stderr)
    return r.stdout


def cmake_opts(opts, lang):
    """compile options as CMake would pass them for <lang>: $<$<COMPILE_LANGUAGE:L>:x> resolved,
    other generator expressions dropped (with a note)"""
    r = []
    for o in opts:
        m = re.fullmatch(r"\$<\$<COMPILE_LANGUAGE:([A-Za-z,]+)>:(.*)>", o)
        if m:
            if lang in m.group(1).split(","):
                r += [x for x in m.group(2).split(",") if x]
        elif "$<" in o:
            print("  note: option %s: generator expression not evaluated, skipped" % o)
        else:
            r.append(o)
    return r


def extra_dirs_units(dsp, dirs, out):
    """AMYX_EXTRA_PLUGIN_DIRS through dsp/extra_plugins_manifest.cmake (TARGET esp32s3)"""
    man = os.path.join(out, "extra_manifest.txt")
    r = subprocess.run(["cmake", "-DAMYX_EXTRA_PLUGIN_DIRS=" + ";".join(os.path.abspath(d) for d in dirs),
                        "-DOUT=" + man, "-DTARGET=esp32s3", "-P", os.path.join(dsp, "extra_plugins_manifest.cmake")],
                       capture_output=True, text=True)
    if r.returncode != 0:
        sys.exit("esp_lint: AMYX_EXTRA_PLUGIN_DIRS: %s%s" % (r.stdout, r.stderr))
    units, fptab, cur = [], None, None
    with open(man) as f:
        for line in f:
            k, _, v = line.rstrip("\n").partition(" ")
            if k == "fptable":
                fptab = v
            elif k == "plugin":
                cur = [v, None, [], [], [], [], fptab]
                units.append(cur)
            elif cur is not None and k in ("src", "inc", "def", "opt"):
                cur[{"src": 2, "inc": 3, "def": 4, "opt": 5}[k]].append(v)
    res = []
    for n, _, srcs, incs, defs, opts, ft in units:
        res.append((n, incs[0], srcs, incs, defs, opts, ft))
    return res


def read_list(path):
    names = []
    for line in open(path):
        line = line.split("#", 1)[0].strip()
        if line and line not in names:
            names.append(line)
    return names


def analyze(objs, name, roots=()):
    """per-object: sections, symbols, relocations -> function graph and findings"""
    funcs = {}      # function -> set(referenced symbols)
    defined = {}    # symbol -> function key (from its .text.<key> section)
    sizes = {"text": 0, "rodata": 0, "data": 0, "bss": 0}
    globals_mut = []
    desc_targets = {}
    for o in objs:
        # mutable globals: data/bss symbols (nm types d/D/b/B/s/S/g/G)
        for line in run([tool("nm"), "-S", "--defined-only", o]).splitlines():
            parts = line.split()
            if len(parts) == 4:
                _, size, t, sym = parts
                if t in "dDbBsSgG" and int(size, 16) > 0:
                    globals_mut.append((sym, "data" if t in "dDgG" else "bss", int(size, 16), o))
        # symbol -> section (prefixed objects: symbol names no longer match their section names)
        for line in run([tool("objdump"), "-t", o]).splitlines():
            m = re.match(r"^[0-9a-f]+\s.{7}\s(\S+)\s+[0-9a-f]+\s+(\S+)$", line)
            if m:
                sm = re.match(r"^(?:\.iram1)?\.(?:text|literal)\.(.+)$", m.group(1))
                if sm:
                    defined.setdefault(m.group(2), sm.group(1))
        for line in run([tool("size"), "-A", o]).splitlines():
            parts = line.split()
            if len(parts) < 2 or not parts[1].isdigit():
                continue
            sec, sz = parts[0], int(parts[1])
            if sec.startswith(".iram1."):
                sec = sec[6:]
            if sec.startswith(".text") or sec.startswith(".literal"):
                sizes["text"] += sz
            elif sec.startswith(".rodata"):
                sizes["rodata"] += sz
            elif sec.startswith(".data") or sec.startswith(".sdata"):
                sizes["data"] += sz
            elif sec.startswith(".bss") or sec.startswith(".sbss"):
                sizes["bss"] += sz
        # relocations per section: .text.f / .literal.f -> function f references symbol s
        cur = None
        for line in run([tool("objdump"), "-r", o]).splitlines():
            m = re.match(r"^RELOCATION RECORDS FOR \[(.+)\]:", line)
            if m:
                cur = m.group(1)
                continue
            m = re.match(r"^([0-9a-f]+)\s+(\S+)\s+(\S+?)(?:[+-]0x[0-9a-f]+)?$", line)
            if not m or not cur:
                continue
            off, sym = int(m.group(1), 16), m.group(3)
            fm = re.match(r"^(?:\.iram1)?\.(?:text|literal)\.(.+)$", cur)
            if fm:
                funcs.setdefault(fm.group(1), set()).add(sym)
            dm = re.match(r"^\.(?:data\.rel\.ro|rodata|data)(?:\.local)?\.(amyx_dsp_plugin_\w+)$", cur)
            if dm:
                desc_targets[off] = sym
    # resolve section-symbol references (".text.foo" -> foo)
    for f, refs in funcs.items():
        res = set()
        for r in refs:
            mm = re.match(r"^(?:\.iram1)?\.(?:text|literal)\.(.+)$", r)
            res.add(mm.group(1) if mm else defined.get(r, r))
        funcs[f] = res
    proc = desc_targets.get(PROC_FIELD_OFFSET)
    if proc:
        mm = re.match(r"^\.text\.(.+)$", proc)
        proc = mm.group(1) if mm else proc
    if proc:
        proc = defined.get(proc, proc)
    reach = set()
    if proc:
        stack = [proc] + [defined.get(r, r) for r in roots]
        while stack:
            f = stack.pop()
            if f in reach:
                continue
            reach.add(f)
            for r in funcs.get(f, ()):
                if r in funcs:
                    stack.append(r)
    return funcs, proc, reach, sizes, globals_mut


def classify(sym):
    if SOFT_DOUBLE.match(sym):
        return "soft-double"
    if SOFT_FLOAT.match(sym):
        return "soft-float"
    if sym in DIV64:
        return "div64"
    if LIBM.match(sym):
        return "libm"
    if ALLOC.match(sym):
        return "alloc/io"
    return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dsp", required=True)
    ap.add_argument("--plugins-list")
    ap.add_argument("--extra", nargs="*", default=[], help="extra plugin dirs (dir name = plugin name)")
    ap.add_argument("--extra-dirs", nargs="*", default=[],
                    help="AMYX_EXTRA_PLUGIN_DIRS-style dirs (plugins.list, plugin.cmake, fp_modes.txt)")
    ap.add_argument("--out", default="/tmp/amyx-esp-lint")
    ap.add_argument("--strict", action="store_true")
    ap.add_argument("--logue", help="esp_logue cross-build dir: lint the logue.list instances")
    ap.add_argument("--fp-mode", default="table", choices=["table", "strict", "contract", "fast"],
                    help="FP flags: fp_modes.txt per plugin (table) or one mode for all")
    a = ap.parse_args()
    dsp = os.path.abspath(a.dsp)
    if a.logue:
        return logue_main(a)
    names = read_list(a.plugins_list or os.path.join(dsp, "plugins.list"))
    os.makedirs(a.out, exist_ok=True)
    # (name, dir, sources, include dirs, definitions, options, fp table)
    units = []
    for n, d in [(n, os.path.join(dsp, "plugins", n)) for n in names] + \
            [(os.path.basename(d.rstrip("/")), d) for d in a.extra]:
        units.append((n, d, None, [d], [], [], None))
    if a.extra_dirs:
        units += extra_dirs_units(dsp, a.extra_dirs, a.out)
    gcc, gxx = tool("gcc"), tool("g++")
    print("esp_lint: %s (%s)" % (gcc, run([gcc, "-dumpversion"]).strip()))
    print("flags: " + " ".join(FLAGS))
    total_fail = 0
    rows = []
    for name, d, srcs, incs, defs, opts, fptab in units:
        if not os.path.isdir(d):
            print("%-14s missing directory %s" % (name, d))
            continue
        objs = []
        mode = fp_mode(dsp, name, a.fp_mode, fptab)
        fpf = FP_FLAGS[mode]
        if srcs is None:
            srcs = sorted(glob.glob(os.path.join(d, "*.c")) + glob.glob(os.path.join(d, "*.cpp")) + glob.glob(os.path.join(d, "*.cc")))
        for src in srcs:
            obj = os.path.join(a.out, name + "_" + os.path.basename(src) + ".o")
            cxx = not src.endswith(".c")
            lang_opts = cmake_opts(opts, "CXX" if cxx else "C")
            cmd = [gxx if cxx else gcc] + FLAGS + (CXXFLAGS if cxx else CFLAGS) + fpf + lang_opts + ["-I", dsp] + \
                [x for i in incs for x in ("-I", i)] + ["-D" + x for x in defs] + ["-c", src, "-o", obj]
            r = subprocess.run(cmd, capture_output=True, text=True)
            if r.returncode != 0:
                print("%-14s COMPILE FAIL\n%s" % (name, r.stderr))
                total_fail += 1
                objs = None
                break
            for w in r.stderr.splitlines():
                if "warning" in w:
                    print("  " + w)
            objs.append(obj)
        if not objs:
            continue
        funcs, proc, reach, sizes, gm = analyze(objs, name)
        # fused multiply-add contraction (gnu17 default -ffp-contract=fast): Xtensa madd.s/msub.s
        # round once, the host's separate mul + add twice -> no bit-exact host/board parity
        fma = sum(len(re.findall(r"\b(madd|msub)\.s\b", run([tool("objdump"), "-d", o]))) for o in objs)
        verdict = "ok"
        findings = []
        for f in sorted(funcs):
            for sym in sorted(funcs[f]):
                c = classify(sym)
                if not c:
                    continue
                inproc = f in reach
                sev = "WARN"
                if inproc and c in ("soft-double", "alloc/io"):
                    sev = "FAIL"
                if c == "div64" and inproc and a.strict:
                    sev = "FAIL"
                findings.append((sev, c, f, sym, inproc))
        for sym, sec, size, _ in gm:
            findings.append(("FAIL", "mutable global", sym, "%s %d B" % (sec, size), False))
        if fma and mode == "strict":   # a strict plugin must not contract (bit-exact host parity)
            findings.append(("WARN", "fma-contract", "*", "%d madd.s/msub.s in a strict build" % fma, False))
        if any(x[0] == "FAIL" for x in findings):
            verdict = "FAIL"
            total_fail += 1
        elif findings:
            verdict = "WARN"
        rows.append((name, verdict, sizes, proc))
        print("\n%-14s %-4s  code %5d B  rodata %5d B  data %d B  bss %d B  process=%s (%d functions reachable)  fp=%s (%d madd/msub)" %
              (name, verdict, sizes["text"], sizes["rodata"], sizes["data"], sizes["bss"], proc or "?", len(reach), mode, fma))
        for sev, c, f, sym, inproc in findings:
            print("  %-4s %-14s %-22s -> %-16s %s" % (sev, c, f, sym, "IN process() call graph" if inproc else ""))
    print("\nsummary:")
    for name, verdict, sizes, proc in rows:
        print("  %-14s %-4s code %5d B rodata %5d B" % (name, verdict, sizes["text"], sizes["rodata"]))
    return 1 if total_fail else 0


def report(name, findings, sizes, proc, reach, extra=""):
    verdict = "FAIL" if any(x[0] == "FAIL" for x in findings) else "WARN" if any(x[0] == "WARN" for x in findings) else "ok"
    print("\n%-16s %-4s  code %5d B  rodata %5d B  data %d B  bss %d B  process=%s (%d functions reachable)%s" %
          (name, verdict, sizes["text"], sizes["rodata"], sizes["data"], sizes["bss"], proc or "?", len(reach), extra))
    for sev, c, f, sym, inproc in findings:
        print("  %-4s %-14s %-34s -> %-16s %s" % (sev, c, f[:34], sym, "IN process() call graph" if inproc else ""))
    return verdict


def code_findings(funcs, reach, strict):
    out = []
    for f in sorted(funcs):
        for sym in sorted(funcs[f]):
            c = classify(sym)
            if not c:
                continue
            inproc = f in reach
            sev = "WARN"
            if inproc and c in ("soft-double", "alloc/io"):
                sev = "FAIL"
            if c == "div64" and inproc and strict:
                sev = "FAIL"
            if not inproc and (f.startswith("amyx_logue_") or f == "set_osc_pitch"):
                continue   # the adapter's control/UI paths (init, events, param_str): reviewed, not per block
            out.append((sev, c, f, sym, inproc))
    return out


def logue_main(a):
    b = os.path.abspath(a.logue)
    lb = os.path.join(b, "amyx_logue")
    descs = open(os.path.join(b, "descriptors.txt")).read().split(";")
    descs = [d.strip() for d in descs if d.strip()]
    objdir = os.path.join(b, "CMakeFiles", "amyx_logue_esp.dir")
    allobjs = [o for o in glob.glob(os.path.join(objdir, "**", "*.o*"), recursive=True) if o.endswith((".o", ".obj"))]
    adapter = [o for o in allobjs if re.search(r"logue_adapter\.c\.o(bj)?$", o)]
    runtime = [o for o in allobjs if os.sep + "runtime" + os.sep in o]
    print("esp_lint --logue: %s, %d instance(s)" % (b, len(descs)))
    rows = []
    # shared runtime: const tables only
    funcs, proc, reach, sizes, gm = analyze(runtime, "runtime")
    f = [("FAIL", "mutable global", sym, "%s %d B" % (sec, size), False) for sym, sec, size, _ in gm]
    rows.append(("(runtime)", report("logue runtime", f, sizes, "-", set(), "  [shared: websim LUTs/wavetables]"), sizes))
    for d in descs:
        inst = d[len("amyx_dsp_plugin_"):]
        unit, k = inst.rsplit("_", 1)
        io = os.path.join(lb, unit, "%s_%s.o" % (unit, k))
        glue = [o for o in allobjs if re.search(r"logue_%s\.c\.o(bj)?$" % inst, o)]
        objs = [io] + glue + adapter
        pre = "lgu_%s_%s_" % (unit, k)
        funcs, proc, reach, sizes, gm = analyze(objs, inst, roots=[pre + "unit_render"])
        findings = code_findings(funcs, reach, a.strict)
        inst_state = 0
        for sym, sec, size, o in gm:
            if o == io:
                inst_state += size
                findings.append(("info", "inst-state", sym, "%s %d B" % (sec, size), False))
            elif (o in adapter and sym == "g_init_st") or (o in glue and sym == "snap_done"):
                findings.append(("info", "whitelisted", sym, "%s %d B (init-time only)" % (sec, size), False))
            else:
                findings.append(("FAIL", "mutable global", sym, "%s %d B" % (sec, size), False))
        fma = sum(len(re.findall(r"\b(madd|msub)\.s\b", run([tool("objdump"), "-d", o]))) for o in objs)
        mode = fp_mode(a.dsp, unit, a.fp_mode)
        findings.append(("info", "fp", mode, "%d madd.s/msub.s" % fma, False))
        if fma and mode == "strict":
            findings.append(("WARN", "fma-contract", "*", "%d madd.s/msub.s in a strict build" % fma, False))
        rows.append((inst, report(inst, findings, sizes, proc, reach,
                                  "  [instance state %d B (+ the same as snapshot)]" % inst_state), sizes))
    # MI-based plugins: the instance object holds the glue too; process from its descriptor
    mf = os.path.join(b, "mi_descriptors.txt")
    mdescs = [d.strip() for d in open(mf).read().split(";") if d.strip()] if os.path.exists(mf) else []
    mshared = [o for o in allobjs if re.search(r"(resources|units|mi_common)\.c+\.o(bj)?$", os.path.basename(o))
               and os.sep + "amyx_logue" + os.sep not in o]
    if mdescs:
        funcs, proc, reach, sizes, gm = analyze(mshared, "mi shared")
        f = [("FAIL", "mutable global", sym, "%s %d B" % (sec, size), False) for sym, sec, size, _ in gm]
        rows.append(("(mi shared)", report("mi shared", f, sizes, "-", set(), "  [const tables: resources.cc, units.cc]"),
                     sizes))
    for d in mdescs:
        inst = d[len("amyx_dsp_plugin_"):]
        unit, k = inst.rsplit("_", 1)
        io = os.path.join(b, "amyx_mi", unit, "%s_%s.o" % (unit, k))
        funcs, proc, reach, sizes, gm = analyze([io], inst)
        findings = code_findings(funcs, reach, a.strict)
        inst_state = 0
        for sym, sec, size, o in gm:
            inst_state += size
            findings.append(("info", "inst-state", sym, "%s %d B" % (sec, size), False))
        fma = len(re.findall(r"\b(madd|msub)\.s\b", run([tool("objdump"), "-d", io])))
        mode = fp_mode(a.dsp, unit, a.fp_mode)
        findings.append(("info", "fp", mode, "%d madd.s/msub.s" % fma, False))
        if fma and mode == "strict":
            findings.append(("WARN", "fma-contract", "*", "%d madd.s/msub.s in a strict build" % fma, False))
        rows.append((inst, report(inst, findings, sizes, proc, reach,
                                  "  [instance state %d B (+ the same as snapshot)]" % inst_state), sizes))
    print("\nsummary:")
    for name, verdict, sizes in rows:
        print("  %-16s %-4s code %6d B rodata %6d B data %5d B bss %6d B" %
              (name, verdict, sizes["text"], sizes["rodata"], sizes["data"], sizes["bss"]))
    return 1 if any(v == "FAIL" for _, v, _ in rows) else 0


if __name__ == "__main__":
    sys.exit(main())
