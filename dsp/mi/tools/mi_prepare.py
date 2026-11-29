#!/usr/bin/env python3
"""mi_prepare.py -- stage the eurorack (MIT) sources of one MI-based plugin for a build.

  mi_prepare.py --src SRC --family plaits|rings --out DIR

SRC is the fetch dir (fetch.sh: SRC/eurorack, SRC/stmlib). Prints lines "<kind> <path>":
  include  DIR/inc            put first on the include path (patched headers shadow the originals,
                              since MI includes everything by full path, "plaits/dsp/dsp.h")
  include  SRC                (stmlib/...)
  include  SRC/eurorack       (plaits/..., rings/...)
  instance <file.cc>          code with state: compiled into every instance, symbols prefixed
  shared   <file.cc>          const tables only (resources, LUTs): compiled once
The source list is read from the module's own test makefile (CC_FILES), minus the test driver,
the user-data/bootloader receiver, and (rings) the string-synth easter-egg part.

Patches (copies under DIR/inc; the fetched checkout stays untouched):
  rings/resources.{h,cc}  the table-of-tables pointer arrays (lookup_table_table[] etc.) become
                    "* const": they are never written, but as declared they'd be mutable .data
  plaits/dsp/voice.{h,cc}  the six-op banks (models 2..4) as three engine objects; API v4 background preparation: Voice::PrepareEngine() (an engine's
                    Init + LoadUserData + Reset off the audio thread, into a given allocator) and
                    Render() skipping its own reset for the prepared engine
  plaits/dsp/dsp.h  kCorrectedSampleRate 47872.34 (the module's STM32 I2S clock divider error)
                    -> 48000: we run at exactly 48 kHz; at 44.1 kHz the plugin retunes the note
                    (forced_48k, see macro_osc.cc)
SPDX-License-Identifier: MIT
"""
import argparse
import os
import re
import sys

SHARED = {"resources.cc", "units.cc", "atan.cc"}
SKIP = {"plaits_test.cc", "rings_test.cc", "user_data_receiver.cc", "packet_decoder.cc",
        "string_synth_part.cc"}


def write_if_changed(path, text):
    if os.path.exists(path) and open(path).read() == text:
        return
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w") as f:
        f.write(text)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--src", required=True)
    ap.add_argument("--family", required=True, choices=["plaits", "rings"])
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    er = os.path.join(a.src, "eurorack")
    mk = open(os.path.join(er, a.family, "test", "makefile")).read()
    m = re.search(r"CC_FILES\s*=\s*((?:.*\\\n)*.*)", mk)
    files = re.findall(r"[\w.]+\.cc", m.group(1))
    pk = re.search(r"PACKAGES\s*=\s*(.*)", mk).group(1).split()
    out = ["include " + os.path.join(a.out, "inc"), "include " + a.src, "include " + er]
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
    if a.family == "rings":
        for f in ("resources.h", "resources.cc"):
            t = open(os.path.join(er, "rings", f)).read()
            t2 = re.sub(r"^((?:extern )?const \w+)\* (lookup_table_\w*table)\[\]", r"\1* const \2[]", t, flags=re.M)
            if t2 == t:
                sys.exit("mi_prepare: rings/%s changed upstream; update the patch" % f)
            write_if_changed(os.path.join(a.out, "inc", "rings", f), t2)
        out = [("shared " + os.path.join(a.out, "inc", "rings", "resources.cc")) if l.endswith("rings/resources.cc") else l
               for l in out]
    if a.family == "plaits":
        p = os.path.join(er, "plaits", "dsp", "dsp.h")
        t = open(p).read()
        t2 = t.replace("kCorrectedSampleRate = 47872.34f;", "kCorrectedSampleRate = 48000.0f;  // amyx: exact 48 kHz")
        if t2 == t:
            sys.exit("mi_prepare: plaits/dsp/dsp.h changed upstream; update the patch")
        write_if_changed(os.path.join(a.out, "inc", "plaits", "dsp", "dsp.h"), t2)
        vh = open(os.path.join(er, "plaits", "dsp", "voice.h")).read()
        anchor = "  inline int active_engine() const { return previous_engine_index_; }"
        if anchor not in vh:
            sys.exit("mi_prepare: plaits/dsp/voice.h changed upstream; update the patch")
        vh = vh.replace(anchor, anchor + """
  // amyx (API v4 background preparation, mi/macro_osc.cc): Init + LoadUserData + Reset of an
  // engine off the audio thread, into its own allocator; Render() then skips its own reset
  void PrepareEngine(int index, stmlib::BufferAllocator* allocator);
  bool SameEngine(int a, int b) { return engines_.get(a) == engines_.get(b); }
  int prepared_index_ = -1;""")
        # the three six-op banks (models 2..4) as three engine objects instead of one registered 3x,
        # so a switch among them can be prepared in the background as well
        if "  SixOpEngine six_op_engine_;" not in vh:
            sys.exit("mi_prepare: plaits/dsp/voice.h changed upstream (six_op_engine_); update the patch")
        vh = vh.replace("  SixOpEngine six_op_engine_;", "  SixOpEngine six_op_engine_;\n  SixOpEngine six_op_engine_b_;  // amyx\n  SixOpEngine six_op_engine_c_;  // amyx")
        write_if_changed(os.path.join(a.out, "inc", "plaits", "dsp", "voice.h"), vh)
        vc = open(os.path.join(er, "plaits", "dsp", "voice.cc")).read()
        old = "  if (engine_index != previous_engine_index_ || reload_user_data_) {\n    UserData user_data;"
        if old not in vc or vc.count("}  // namespace plaits") != 1:
            sys.exit("mi_prepare: plaits/dsp/voice.cc changed upstream; update the patch")
        vc = vc.replace(old, """  if (engine_index != previous_engine_index_ && engine_index == prepared_index_ &&
      !reload_user_data_) {
    // amyx: prepared in the background (PrepareEngine)
    out_post_processor_.Reset();
    previous_engine_index_ = engine_index;
    prepared_index_ = -1;
  } else if (engine_index != previous_engine_index_ || reload_user_data_) {
    UserData user_data;""")
        vc = vc.replace("}  // namespace plaits", """void Voice::PrepareEngine(int index, BufferAllocator* allocator) {
  Engine* e = engines_.get(index);
  e->Init(allocator);
  UserData user_data;
  const uint8_t* data = user_data.ptr(index);
  if (!data && index >= 2 && index <= 4) {
    data = fm_patches_table[index - 2];
  }
  e->LoadUserData(data);
  e->Reset();
  // warm-up: a few chunks of silence-level rendering here, so that work engines defer to
  // their first Render() after a Reset (lazy table/filter setup) is done off the audio thread too
  float o[kMaxBlockSize], x[kMaxBlockSize];
  bool enveloped = false;
  EngineParameters p;
  p.trigger = TRIGGER_LOW;
  p.note = 48.0f;
  p.timbre = p.morph = p.harmonics = 0.5f;
  p.accent = 0.8f;
  for (int i = 0; i < 4; ++i) {
    e->Render(p, o, x, kMaxBlockSize, &enveloped);
  }
  prepared_index_ = index;
}

}  // namespace plaits""")
        six = "  engines_.RegisterInstance(&six_op_engine_, true, 1.0f, 1.0f);\n"
        if vc.count(six) != 3:
            sys.exit("mi_prepare: plaits/dsp/voice.cc changed upstream (six-op registration); update the patch")
        vc = vc.replace(six * 3, six + six.replace("six_op_engine_,", "six_op_engine_b_,") + six.replace("six_op_engine_,", "six_op_engine_c_,"))
        vcp = os.path.join(a.out, "inc", "plaits", "dsp", "voice.cc")
        write_if_changed(vcp, vc)
        out = [("instance " + vcp) if l.endswith("plaits/dsp/voice.cc") else l for l in out]
    print("\n".join(out))


if __name__ == "__main__":
    main()
