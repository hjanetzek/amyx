#!/usr/bin/env python3
"""lint_plugins.py -- flag per-sample-loop code that is cheap on x86 but expensive on the ESP32-S3.

Scans the process() functions of DSP slot plugins (C/C++). Inside loops, directly or through
static helpers called from the loop (followed transitively), it warns about:
  - transcendental libm calls (powf, expf, exp2f, logf, log2f, log10f, sinf, cosf, tanf, tanhf,
    atan2f, fmodf, ...): software routines on the S3, ~50..200 cycles each
  - any double: math, literals without 'f', (double) casts (soft-float on the S3)
  - 64-bit division/modulo (uint64_t / int64_t / io->frame with / or %): __udivdi3/__umoddi3
    from libgcc, in flash
A warning is not always a bug (e.g. a call guarded by "only when a parameter changed"); mark a
line with  // lint-ok: <reason>  to accept it.
Usage: lint_plugins.py [--strict] DIR_OR_FILE...   (exit 1 with --strict if anything is flagged)
"""
import re
import sys
from pathlib import Path

TRANS = r'\b(powf|expf|exp2f|expm1f|logf|log2f|log10f|log1pf|sinf|cosf|tanf|tanhf|sinhf|coshf|asinf|acosf|atanf|atan2f|fmodf|cbrtf|pow|exp|log|sin|cos|tan|tanh|sqrt|fmod)\s*\('
DBL = r'(\bdouble\b|(?<![\w.])\d+\.\d*(?:[eE][-+]?\d+)?(?![fF\w])|(?<![\w.])\d+[eE][-+]?\d+(?![fF\w]))'
DIV64 = r'(uint64_t|int64_t|->frame|\.frame)[^;]*[/%]|[/%][^;]*(uint64_t|int64_t|->frame|\.frame)'


def strip_comments(src):
    src = re.sub(r'/\*.*?\*/', lambda m: '\n' * m.group(0).count('\n'), src, flags=re.S)
    out = []
    for line in src.split('\n'):
        ok = 'lint-ok' in line
        code = re.sub(r'//.*', '', line)
        code = re.sub(r'"(\\.|[^"\\])*"', '""', code)
        out.append((code, ok))
    return out


def match_brace(lines, li, ci):
    """from the '{' at (li, ci) return (end_line, end_col) of the matching '}'"""
    depth = 0
    for l in range(li, len(lines)):
        start = ci if l == li else 0
        for c in range(start, len(lines[l][0])):
            ch = lines[l][0][c]
            if ch == '{':
                depth += 1
            elif ch == '}':
                depth -= 1
                if depth == 0:
                    return l, c
    return len(lines) - 1, 0


def functions(lines):
    """name -> (first_line, last_line) of each function body"""
    fn = {}
    text = [l[0] for l in lines]
    for i, line in enumerate(text):
        m = re.match(r'^\s*(?:static\s+)?(?:inline\s+)?[\w\s\*]+?\b(\w+)\s*\([^;]*$', line)
        if not m or m.group(1) in ('if', 'for', 'while', 'switch', 'return'):
            continue
        for j in range(i, min(i + 4, len(text))):
            if '{' in text[j]:
                e, _ = match_brace(lines, j, text[j].index('{'))
                fn[m.group(1)] = (j, e)
                break
            if ';' in text[j]:
                break
    return fn


def loops(lines, a, b):
    """(first, last) line ranges of loop bodies within lines a..b"""
    res = []
    for i in range(a, b + 1):
        code = lines[i][0]
        m = re.search(r'\b(for|while)\s*\(', code)
        if not m:
            continue
        for j in range(i, min(b, i + 3) + 1):
            k = lines[j][0].find('{', m.end() if j == i else 0)
            if k >= 0:
                e, _ = match_brace(lines, j, k)
                res.append((i, e))
                break
            if j > i and lines[j][0].strip().endswith(';'):
                res.append((i, j))
                break
    return res


def lint_file(path):
    src = Path(path).read_text(errors='replace')
    lines = strip_comments(src)
    fns = functions(lines)
    # process functions: named in a descriptor (.process = fn), or by name
    procs = [m for m in re.findall(r'\.process\s*=\s*&?(\w+)', src) if m in fns]
    procs += [n for n in fns if ('process' in n.lower() or n == 'unit_render') and n not in procs]
    issues = []

    def scan(a, b, via, seen):
        for i in range(a, b + 1):
            code, ok = lines[i]
            if ok:
                continue
            for pat, what in ((TRANS, 'libm call'), (DBL, 'double'), (DIV64, '64-bit div/mod')):
                m = re.search(pat, code)
                if m:
                    issues.append((i + 1, what, m.group(0).strip(), via))
            for callee in re.findall(r'\b(\w+)\s*\(', code):
                if callee in fns and callee not in seen and callee not in procs:
                    fa, fb = fns[callee]
                    scan(fa, fb, via + ' -> ' + callee, seen | {callee})

    for p in procs:
        a, b = fns[p]
        for la, lb in loops(lines, a, b):
            scan(la, lb, p + ' (loop)', {p})
    seen = set()
    out = []
    for ln, what, tok, via in issues:
        key = (ln, what)
        if key in seen:
            continue
        seen.add(key)
        out.append('%s:%d: warning: %s "%s" in a per-sample loop [%s]' % (path, ln, what, tok, via))
    return out


def main():
    strict = '--strict' in sys.argv
    paths = [a for a in sys.argv[1:] if a != '--strict']
    files = []
    for p in paths:
        pp = Path(p)
        files += sorted(pp.rglob('*.c')) + sorted(pp.rglob('*.cpp')) + sorted(pp.rglob('*.cc')) if pp.is_dir() else [pp]
    n = 0
    for f in files:
        for w in lint_file(str(f)):
            print(w)
            n += 1
    print('lint_plugins: %d warning(s) in %d file(s)' % (n, len(files)))
    return 1 if strict and n else 0


if __name__ == '__main__':
    sys.exit(main())
