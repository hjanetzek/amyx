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
  rings/dsp/part.cc  the chord tables const (flash/rodata instead of internal RAM .data); the note
                    filter's rate and the string LFOs' increment per call from AMYX_RINGS_CHUNK
                    (16, modal_res's call size) instead of kMaxBlockSize (24, the module's); a3 from
                    the runtime rate
  rings/dsp/dsp.h   kSampleRate a runtime value (extern float, set by modal_res's init to the host's
                    rate), so the module runs at 44.1 kHz with its own time constants and tuning
  rings/dsp/part.h  Part's members public: modal_res renders the voices itself (API v6 parts,
                    Part::Process split into planning / per-voice parts / mix); model_gains_ const
                    (with the RNG streams in modal_res's mem, Rings has no writable globals left but
                    the process-wide kSampleRate)
  rings/dsp/plucker.h, rings/dsp/string.{h,cc}, stmlib/utils/random.h  a per-object RNG state
                    pointer (default: the global stream) instead of the global Random, so voices
                    can render concurrently with their own streams (voice 0 keeps the global one)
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
        # API v6 parts (modal_res.cc): Part public, per-object RNG streams
        def patch(rel, pairs, base=er):
            t = open(os.path.join(base, rel)).read()
            for old, new in pairs:
                if t.count(old) != 1:
                    sys.exit("mi_prepare: %s changed upstream (%r); update the patch" % (rel, old[:40]))
                t = t.replace(old, new)
            dst = os.path.join(a.out, "inc", rel)
            write_if_changed(dst, t)
            return dst
        patch("rings/dsp/part.h", [("\n private:\n  void ConfigureResonators();",
                                    "\n public:  // amyx: modal_res renders the voices itself (API v6 parts)\n"
                                    "  void ConfigureResonators();"),
                                   ("  static float model_gains_[RESONATOR_MODEL_LAST];",
                                    "  static const float model_gains_[RESONATOR_MODEL_LAST];  // amyx: const (never written)")])
        rng_member = ("  // amyx: the RNG stream this object draws from (default: the global one)\n"
                      "  uint32_t* rng_ = stmlib::Random::state_ptr();\n")
        rng_setter = "  void set_rng(uint32_t* state) { rng_ = state; }  // amyx\n"
        patch("rings/dsp/plucker.h", [("  void Trigger(float frequency, float cutoff, float position) {",
                                       rng_setter + "  void Trigger(float frequency, float cutoff, float position) {"),
                                      ("  DISALLOW_COPY_AND_ASSIGN(Plucker);", rng_member + "  DISALLOW_COPY_AND_ASSIGN(Plucker);"),
                                      ("Random::GetFloat()", "Random::GetFloat(rng_)")])
        patch("rings/dsp/string.h", [("namespace rings {", '#include "stmlib/utils/random.h"  // amyx\n\nnamespace rings {'),
                                     ("  void Init(bool enable_dispersion);",
                                      rng_setter + "  void Init(bool enable_dispersion);"),
                                     ("  DISALLOW_COPY_AND_ASSIGN(String);", rng_member + "  DISALLOW_COPY_AND_ASSIGN(String);")])
        scc = patch("rings/dsp/string.cc", [("Random::GetFloat()", "Random::GetFloat(rng_)")])
        # the chord tables are never written: const, so they go to flash (rodata), not 1.4 KiB
        # of internal RAM (.data) on the board -- both definitions (BRYAN_CHORDS or not)
        t = open(os.path.join(er, "rings/dsp/part.cc")).read()
        old = "\nfloat chords[kMaxPolyphony][11][8] = {"
        if t.count(old) != 2:
            sys.exit("mi_prepare: rings/dsp/part.cc changed upstream (chords); update the patch")
        pcc = os.path.join(a.out, "inc", "rings", "dsp", "part.cc")
        t = t.replace(old, "\nconst float chords[kMaxPolyphony][11][8] = {  // amyx: const")
        # the per-call rates: the module calls Part::Process every kMaxBlockSize (24) frames and
        # derives the note filter's rate and the string LFOs' increment from that; modal_res calls
        # it every AMYX_RINGS_CHUNK (16) frames (otherwise both ran 1.5x fast)
        for old2, new2 in (("      kSampleRate / kMaxBlockSize,\n      0.001f,",
                            "      kSampleRate / AMYX_RINGS_CHUNK,  // amyx: our call size\n      0.001f,"),
                           ("          float f_lfo = float(kMaxBlockSize) / float(kSampleRate);",
                            "          float f_lfo = float(AMYX_RINGS_CHUNK) / float(kSampleRate);  // amyx")):
            if t.count(old2) != 1:
                sys.exit("mi_prepare: rings/dsp/part.cc changed upstream (%r); update the patch" % old2[:40])
            t = t.replace(old2, new2)
        t = t.replace('#include "rings/dsp/part.h"', '#include "rings/dsp/part.h"\n\n'
                      '#ifndef AMYX_RINGS_CHUNK\n#define AMYX_RINGS_CHUNK 16  // amyx: frames per Part::Process call (modal_res kChunk)\n#endif', 1)
        if t.count("  reverb_.Init(reverb_buffer);") != 1:
            sys.exit("mi_prepare: rings/dsp/part.cc changed upstream (reverb_.Init); update the patch")
        t = t.replace("  reverb_.Init(reverb_buffer);",
                      "  if (reverb_buffer)  // amyx: no reverb RAM (modal_res AMYX_MODAL_RES_NO_REVERB)\n"
                      "    reverb_.Init(reverb_buffer);")
        if t.count("\nfloat Part::model_gains_[] = {") != 1:
            sys.exit("mi_prepare: rings/dsp/part.cc changed upstream (model_gains_); update the patch")
        t = t.replace("\nfloat Part::model_gains_[] = {", "\nconst float Part::model_gains_[] = {  // amyx: const")
        if t.count(") * a3;") != 2:
            sys.exit("mi_prepare: rings/dsp/part.cc changed upstream (a3); update the patch")
        t = t.replace(") * a3;", ") * (440.0f / kSampleRate);  // amyx: runtime rate")
        write_if_changed(pcc, t)
        # the sample rate at run time (modal_res init: the host's rate, 48000 or 44100): every time
        # constant and filter of the module follows it; a3 (440 Hz in cycles/sample) with it
        patch("rings/dsp/dsp.h", [("static const float kSampleRate = 48000.0f;\nconst float a3 = 440.0f / kSampleRate;",
                                   "// amyx: set at init (modal_res.cc defines it; one rate per process, the host's)\n"
                                   "extern float kSampleRate;\n// a3 = 440.0f / kSampleRate: computed where used (amyx)")])
        out = [("instance " + pcc) if l.endswith("rings/dsp/part.cc") else l for l in out]
        out = [("instance " + scc) if l.endswith("rings/dsp/string.cc") else l for l in out]
        patch("stmlib/utils/random.h", [("  static inline float GetFloat() {",
                                         "  // amyx: the same LCG on a given state (per-object streams)\n"
                                         "  static inline uint32_t* state_ptr() { return &rng_state_; }\n"
                                         "  static inline float GetFloat(uint32_t* state) {\n"
                                         "    *state = *state * 1664525L + 1013904223L;\n"
                                         "    return static_cast<float>(*state) / 4294967296.0f;\n"
                                         "  }\n\n"
                                         "  static inline float GetFloat() {")], base=a.src)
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
