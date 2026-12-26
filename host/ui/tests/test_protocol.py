from amyx_ui import protocol as P


def test_plugin_spec():
    s = P.parse_plugin("name=biquad_eq;cat=masterfx;ver=2.0.0;api=6;events=sr;presets=3:flat|smile|telephone;"
                       "p0=band1_type,,0,4,1,2,Band 1,in,;p1=band1_freq,Hz,20,20000,100,1,Band 1,in,120;"
                       "p14=model_active,,0,5,0,6,Monitor,out,3")
    assert s.name == "biquad_eq" and s.api == 6 and s.presets == ["flat", "smile", "telephone"]
    a, b, c = s.params
    assert (a.name, a.min, a.max, a.default, a.flags, a.group, a.output, a.value) == ("band1_type", 0, 4, 1, 2, "Band 1", False, None)
    assert b.unit == "Hz" and b.flags & P.PARAM_LOG and b.value == 120
    assert c.output and c.index == 14 and c.value == 3


def test_presets_without_names():
    assert P.parse_plugin("name=x;presets=2").presets == ["0", "1"]
    assert P.parse_plugin("name=x;presets=0").presets == []


def test_values_slots_list():
    v = P.parse_values("model=3|FM Voice;structure=0.4;route=0|Insert")
    assert v == {"model": (3.0, "FM Voice"), "structure": (0.4, None), "route": (0.0, "Insert")}
    slots, g = P.parse_slots("s0=modal_res_0,cat=modfx,core=1,est=71.67;s1=-;total=5.0/7.0")
    assert slots[0]["plugin"] == "modal_res_0" and slots[0]["est"] == "71.67" and slots[1] is None
    assert g["total"] == "5.0/7.0"
    g, pl = P.parse_list("n=2;plugins=gain:util:1.0.0:prof=1/2/3/4/c1/w1,modal_res_0:modfx:1.1.0:bg=96:lat=16;block=32")
    assert [p.name for p in pl] == ["gain", "modal_res_0"] and pl[1].extra["lat"] == "16" and g["block"] == "32"


def test_note_bytes():
    assert P.note_bytes(1, 60, 100) == bytes([0x90, 60, 100])
    assert P.note_bytes(16, 60, 0) == bytes([0x8F, 60, 0])


def test_param_info():   # API v8 labels (D I, paged)
    s = P.parse_plugin("name=am_reverb;api=8;info=1;p0=mix,,0,1,0.5,0,Reverb,in,;p1=time,,0,0.98,0.7,0,Reverb,in,")
    assert s.raw.get("info") == "1"
    assert P.parse_info("name=am_reverb;n=2;from=0;i0=Mix,,0:Dry|1:Wet;next=1", s) == 1
    assert P.parse_info("name=am_reverb;n=2;from=1;i1=Decay Time,Time,", s) is None
    a, b = s.params
    assert (a.label, a.short_label, a.points) == ("Mix", "", [(0.0, "Dry"), (1.0, "Wet")])
    assert (b.label, b.short_label, b.points) == ("Decay Time", "Time", [])


def test_plugin_pages():   # D P <plugin> <from> (params paged, API v10 boards) and display=
    t0 = "name=vs;api=10;display=Prophet Pad;np=3;from=0;p0=a,,0,1,0,0,,in,;p1=b,,0,1,0,0,,in,;next=2"
    s = P.parse_plugin(t0)
    assert s.display_name == "Prophet Pad" and P.next_page(t0) == 2 and len(s.params) == 2
    t1 = "name=vs;api=10;np=3;from=2;p2=c,,0,1,0,0,,in,"
    P.merge_plugin_page(s, t1)
    assert [p.name for p in s.params] == ["a", "b", "c"] and P.next_page(t1) is None
