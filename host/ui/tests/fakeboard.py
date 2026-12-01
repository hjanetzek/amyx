"""A fake board for the backend tests: the SysEx replies of the native firmware's DSP slot host
for two plugins (the formats of docs/amyboard/usb_interface.md, captured from a board), with
event-queue semantics: D V/K take effect at the next "block" (the next request), so a D V reply
still shows the old value, as on the board."""

import threading

PLUGINS = {
    "biquad_eq": ("masterfx", "name=biquad_eq;cat=masterfx;ver=2.0.0;license=MIT;desc=4-band EQ;api=6;events=sr;"
                  "presets=3:flat|smile|telephone;"
                  "p0=band1_type,,0,4,1,2,Band 1,in,;p1=band1_freq,Hz,20,20000,100,1,Band 1,in,;"
                  "p2=band1_gain,dB,-18,18,0,0,Band 1,in,;p3=band1_q,,0.1,10,0.7071,1,Band 1,in,;"
                  "p4=out_gain,dB,-24,12,0,0,Output,in,;p5=route,,0,2,0,2,Output,in,"),
    "modal_res_0": ("modfx", "name=modal_res_0;cat=modfx;ver=1.1.0;license=MIT;desc=resonator;api=6;events=nbsrg;"
                    "swap_blocks=96;presets=0;"
                    "p0=structure,,0,1,0.4,0,Resonator,in,;p1=model,,0,5,0,2,Model,in,;"
                    "p2=route,,0,2,0,2,Setup,in,;p3=model_active,,0,5,0,6,Monitor,out,"),
}
PRESETS = {"biquad_eq": {1: {"band1_gain": 4.0, "band1_freq": 120.0}}}
MODELS = ["Modal", "Sympathet.", "String", "FM Voice", "Symp. Q", "Str+Verb"]


def _params(spec):
    out = []
    for kv in spec.split(";"):
        k, _, v = kv.partition("=")
        if k.startswith("p") and k[1:].isdigit():
            f = v.split(",")
            out.append((f[0], float(f[4]), f[7] == "out"))
    return out


class FakeTransport:
    description = "fake board"

    def __init__(self):
        self.slots = {}          # slot -> {"plugin", "values", "queue", "fwd"}
        self.log = []            # (cmd, args)
        self.sent = []           # raw MIDI
        self.bend = 2.0
        self.lock = threading.Lock()

    def _block(self):   # apply queued events (the audio task's next block)
        for s in self.slots.values():
            for name, v in s["queue"]:
                s["values"][name] = v
            s["queue"] = []
            if "model_active" in s["values"]:
                s["values"]["model_active"] = s["values"]["model"]

    def _vals(self, s):
        out = []
        for name, v in s["values"].items():
            txt = MODELS[int(v)] if name in ("model", "model_active") else ""
            out.append(f"{name}={v:g}" + (f"|{txt}" if txt else ""))
        return ";".join(out)

    def request(self, cmd, args="", timeout_ms=2000):
        with self.lock:
            self.log.append((cmd, args))
            self._block()
            if cmd == "I":
                return "fw=amyboard-native fake;caps=rid,cv_in_cal,dsp;synth=none"
            a = args.split()
            op = a[0] if a else ""
            if op == "L":
                pl = ",".join(f"{n}:{c}:1.0.0" + (":lat=16" if n == "modal_res_0" else "") for n, (c, _) in PLUGINS.items())
                return f"n={len(PLUGINS)};plugins={pl};fp=table;block=32;slots=8"
            if op == "H":
                return "budget=160000;rate=48000;block=32;wdelay=1"
            if op == "S":
                parts = []
                for i in range(8):
                    s = self.slots.get(i)
                    parts.append(f"s{i}=-" if s is None else
                                 f"s{i}={s['plugin']},cat=x,core=1,mode=ser,state=on,est=10.00,mean=5.00,max=7.00,over=0,miss=0"
                                 )
                return ";".join(parts) + ";total=5.0/7.0;worker=0.0/0.0;miss=0;over=0"
            if op == "O":
                for kv in a[1:]:
                    if kv.startswith("bend="):
                        self.bend = float(kv[5:])
                return f"cap=src;bend={self.bend:g};wdelay=1"
            if op == "P":
                return PLUGINS[a[1]][1]
            slot = int(a[1]) if len(a) > 1 else -1
            if op == "A":
                if a[2] not in PLUGINS:
                    return f"error: no plugin '{a[2]}'"
                vals = {n: d for n, d, _ in _params(PLUGINS[a[2]][1])}
                for kv in a[3:]:
                    k, _, v = kv.partition("=")
                    if k in vals:
                        vals[k] = float(v)
                self.slots[slot] = {"plugin": a[2], "values": vals, "queue": [], "fwd": None}
                return f"ok slot={slot} plugin={a[2]} core=1 est=10.00%"
            s = self.slots.get(slot)
            if s is None:
                return f"error: slot {slot} empty"
            if op == "U":
                del self.slots[slot]
                return "ok"
            if op == "F":
                s["fwd"] = a[2:]
                return f"s{slot}={s['plugin']}"
            if op == "G":
                meters = ";@out_l=-12;@out_r=-14.5;@in_l=-20;@in_r=-20" if "meters=1" in a else ""
                return self._vals(s) + meters
            if op == "V":
                s["queue"].append((a[2], float(a[3])))
                return self._vals(s)
            if op == "K":
                for k, v in PRESETS.get(s["plugin"], {}).get(int(a[2]), {}).items():
                    s["queue"].append((k, v))
                return f"s{slot}={s['plugin']}"
            if op == "Z":
                return f"s{slot}={s['plugin']}"
            return "?"

    def send(self, data):
        self.sent.append(bytes(data))

    def close(self):
        pass
