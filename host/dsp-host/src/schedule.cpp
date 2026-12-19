// schedule.cpp -- see schedule.hpp
#include "schedule.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <sstream>
#include <stdexcept>

namespace amyx_dsp {

void split_slot_param(const std::string &s, std::string *slot, std::string *param)
{
    size_t d = s.rfind('.');
    if (d == std::string::npos)
        throw std::runtime_error("expected <slot>.<param>: '" + s + "'");
    *slot = s.substr(0, d);
    *param = s.substr(d + 1);
}

static Event midi_event(std::initializer_list<int> b, int slot = -1)
{
    Event e{};
    e.type = Event::Midi;
    e.slot = (int16_t)slot;
    for (int v : b)
        e.msg[e.len++] = (uint8_t)v;
    return e;
}

void Schedule::add_set(double t, const std::string &a)
{
    size_t eq = a.find('=');
    if (eq == std::string::npos)
        throw std::runtime_error("expected <slot>.<param>=<value>: '" + a + "'");
    Timed x{};
    x.t = t;
    x.e.type = Event::SetParam;
    x.e.value = strtof(a.c_str() + eq + 1, nullptr);
    x.slot_param = a.substr(0, eq);
    ev_.push_back(x);
    sorted_ = false;
}

void Schedule::add_script_line(const std::string &raw, int ln)
{
    std::string line = raw.substr(0, raw.find('#'));
    std::istringstream s(line);
    double t;
    std::string cmd;
    if (!(s >> t))
        return;   // empty / comment
    if (!(s >> cmd))
        throw std::runtime_error("line " + std::to_string(ln) + ": missing command");
    auto ch_of = [&](int def) {
        int c;
        return (s >> c) ? (c < 1 ? 1 : c > 16 ? 16 : c) : def;
    };
    Timed x{};
    x.t = t;
    if (cmd == "set") {
        std::string sp;
        float v;
        if (!(s >> sp >> v))
            throw std::runtime_error("line " + std::to_string(ln) + ": set <slot>.<param> <value>");
        add_set(t, sp + "=" + std::to_string(v));
        return;
    } else if (cmd == "ramp") {
        std::string sp;
        if (!(s >> sp >> x.from >> x.to >> x.dur))
            throw std::runtime_error("line " + std::to_string(ln) + ": ramp <slot>.<param> <from> <to> <seconds>");
        x.ramp = true;
        x.e.type = Event::SetParam;
        x.slot_param = sp;
    } else if (cmd.rfind("midi", 0) == 0) {
        x.e.type = Event::Midi;
        x.e.slot = -1;
        if (cmd.size() > 5 && cmd[4] == '@')
            x.slot_param = cmd.substr(5) + ".";   // resolved to a slot only
        std::string h;
        while (s >> h && x.e.len < sizeof x.e.msg)
            x.e.msg[x.e.len++] = (uint8_t)strtoul(h.c_str(), nullptr, 16);
    } else if (cmd == "note") {
        int note, vel;
        double len;
        if (!(s >> note >> vel >> len))
            throw std::runtime_error("line " + std::to_string(ln) + ": note <n> <vel> <seconds> [ch]");
        int c = ch_of(1) - 1;
        x.e = midi_event({0x90 | c, note & 127, vel & 127});
        ev_.push_back(x);
        Timed off{};
        off.t = t + len;
        off.e = midi_event({0x80 | c, note & 127, 0});
        ev_.push_back(off);
        sorted_ = false;
        return;
    } else if (cmd == "cc") {
        int num, val;
        if (!(s >> num >> val))
            throw std::runtime_error("line " + std::to_string(ln) + ": cc <num> <value> [ch]");
        x.e = midi_event({0xB0 | (ch_of(1) - 1), num & 127, val & 127});
    } else if (cmd == "bend") {
        int v;
        if (!(s >> v))
            throw std::runtime_error("line " + std::to_string(ln) + ": bend <-8192..8191> [ch]");
        v += 8192;
        v = v < 0 ? 0 : v > 16383 ? 16383 : v;
        x.e = midi_event({0xE0 | (ch_of(1) - 1), v & 127, v >> 7});
    } else if (cmd == "pressure") {   // channel pressure (MPE: a member channel's notes)
        int v;
        if (!(s >> v))
            throw std::runtime_error("line " + std::to_string(ln) + ": pressure <0..127> [ch]");
        x.e = midi_event({0xD0 | (ch_of(1) - 1), v & 127});
    } else if (cmd == "polyat") {     // poly aftertouch
        int note, v;
        if (!(s >> note >> v))
            throw std::runtime_error("line " + std::to_string(ln) + ": polyat <note> <0..127> [ch]");
        x.e = midi_event({0xA0 | (ch_of(1) - 1), note & 127, v & 127});
    } else if (cmd == "tempo") {
        x.e.type = Event::Tempo;
        if (!(s >> x.e.value))
            throw std::runtime_error("line " + std::to_string(ln) + ": tempo <bpm>");
    } else if (cmd == "preset") {
        std::string sl;
        int idx;
        if (!(s >> sl >> idx))
            throw std::runtime_error("line " + std::to_string(ln) + ": preset <slot> <index>");
        x.e.type = Event::Preset;
        x.e.index = (uint16_t)idx;
        x.slot_param = sl + ".";
    } else if (cmd == "sweep") {
        std::string sp;
        if (!(s >> sp >> x.from >> x.to >> x.dur))
            throw std::runtime_error("line " + std::to_string(ln) + ": sweep <slot>.<param|*> <from 0..1> <to 0..1> <seconds>");
        x.gen = Timed::Sweep;
        x.e.type = Event::SetParam;
        x.slot_param = sp;
    } else if (cmd == "steps") {
        std::string sp;
        if (!(s >> sp >> x.interval) || x.interval <= 0)
            throw std::runtime_error("line " + std::to_string(ln) + ": steps <slot>.<param|*stepped> <interval>");
        x.gen = Timed::Steps;
        x.e.type = Event::SetParam;
        x.slot_param = sp;
    } else if (cmd == "cv") {
        int ch;
        float v;
        if (!(s >> ch >> v))
            throw std::runtime_error("line " + std::to_string(ln) + ": cv <ch> <volts>");
        x.e.type = Event::Cv;
        x.e.index = (uint16_t)(ch & 1);
        x.e.value = v;
    } else if (cmd == "cvlfo") {
        int ch;
        double hz, dur, rate = 100;
        float lo, hi;
        std::string shape = "sine";
        if (!(s >> ch >> hz >> lo >> hi >> dur))
            throw std::runtime_error("line " + std::to_string(ln) + ": cvlfo <ch> <hz> <lo> <hi> <dur> [shape] [rate]");
        s >> shape >> rate;
        if (rate <= 0)
            rate = 100;
        uint32_t rnd = 12345u + (uint32_t)(t * 1000);
        float held = 0.5f;
        double last_step = -1;
        for (double u = 0; u < dur; u += 1.0 / rate) {
            double ph = fmod(u * hz, 1.0), y;
            if (shape == "square") y = ph < 0.5 ? 1.0 : 0.0;
            else if (shape == "saw") y = ph;
            else if (shape == "random") {
                double step = floor(u * hz);
                if (step != last_step) {
                    last_step = step;
                    rnd = rnd * 1664525u + 1013904223u;
                    held = (float)(rnd >> 8) / 16777216.0f;
                }
                y = held;
            } else y = 0.5 + 0.5 * sin(2 * M_PI * ph);
            Timed c{};
            c.t = t + u;
            c.e.type = Event::Cv;
            c.e.index = (uint16_t)(ch & 1);
            c.e.value = lo + (hi - lo) * (float)y;
            ev_.push_back(c);
        }
        sorted_ = false;
        return;
    } else if (cmd == "cvmap") {
        std::string src, sp;
        float lo, hi;
        if (!(s >> src >> sp >> lo >> hi) || (src != "cv0" && src != "cv1"))
            throw std::runtime_error("line " + std::to_string(ln) + ": cvmap <cv0|cv1> <slot>.<param|@N|@stepped0> <lo 0..1> <hi 0..1>");
        x.gen = Timed::CvMapGen;
        x.e.type = Event::CvMap;
        x.e.index = (uint16_t)(src == "cv1");
        x.from = lo;
        x.to = hi;
        x.slot_param = sp;
    } else if (cmd == "setopt") {
        std::string sp;
        float v;
        if (!(s >> sp >> v))
            throw std::runtime_error("line " + std::to_string(ln) + ": setopt <slot>.<param> <value>");
        x.gen = Timed::SetOpt;
        x.e.type = Event::SetParam;
        x.e.value = v;
        x.slot_param = sp;
    } else if (cmd == "phase") {
        std::string nm;
        if (!(s >> nm))
            throw std::runtime_error("line " + std::to_string(ln) + ": phase <name>");
        phases_.push_back({t, nm});
        std::stable_sort(phases_.begin(), phases_.end());
        return;
    } else if (cmd == "wiggle") {
        std::string sl;
        if (!(s >> sl >> x.interval >> x.count) || x.interval <= 0)
            throw std::runtime_error("line " + std::to_string(ln) + ": wiggle <slot> <interval> <count>");
        x.gen = Timed::Wiggle;
        x.e.type = Event::SetParam;
        x.slot_param = sl + ".*";
    } else if (cmd == "presets") {
        std::string sl;
        if (!(s >> sl >> x.interval) || x.interval <= 0)
            throw std::runtime_error("line " + std::to_string(ln) + ": presets <slot> <interval>");
        x.gen = Timed::Presets;
        x.e.type = Event::Preset;
        x.slot_param = sl + ".";
    } else if (cmd == "reset") {
        x.e.type = Event::Reset;
        x.e.slot = -1;
        std::string sl;
        if (s >> sl)
            x.slot_param = sl + ".";
    } else {
        throw std::runtime_error("line " + std::to_string(ln) + ": unknown command '" + cmd + "'");
    }
    ev_.push_back(x);
    sorted_ = false;
}

void Schedule::add_script_file(const std::string &path)
{
    std::ifstream f(path);
    if (!f)
        throw std::runtime_error("cannot open " + path);
    std::string line;
    int n = 0;
    while (std::getline(f, line))
        add_script_line(line, ++n);
}

// Standard MIDI File: tracks merged; tempo meta events honoured; channel messages and SysEx
void Schedule::add_midi_file(const std::string &path)
{
    std::ifstream f(path, std::ios::binary);
    if (!f)
        throw std::runtime_error("cannot open " + path);
    std::vector<uint8_t> d((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
    auto be32 = [&](size_t p) { return (uint32_t)d[p] << 24 | d[p + 1] << 16 | d[p + 2] << 8 | d[p + 3]; };
    if (d.size() < 14 || memcmp(d.data(), "MThd", 4))
        throw std::runtime_error(path + ": not a MIDI file");
    unsigned ntracks = (unsigned)(d[10] << 8 | d[11]), div = (unsigned)(d[12] << 8 | d[13]);
    if (div & 0x8000)
        throw std::runtime_error(path + ": SMPTE time division not supported");
    struct Raw { uint64_t tick; int order; std::vector<uint8_t> msg; bool tempo; uint32_t uspq; };
    std::vector<Raw> all;
    size_t pos = 8 + be32(4);
    int order = 0;
    for (unsigned tr = 0; tr < ntracks && pos + 8 <= d.size(); tr++) {
        if (memcmp(&d[pos], "MTrk", 4))
            throw std::runtime_error(path + ": bad track chunk");
        size_t end = pos + 8 + be32(pos + 4), p = pos + 8;
        if (end > d.size())
            end = d.size();
        uint64_t tick = 0;
        uint8_t run = 0;
        auto vlq = [&]() { uint32_t v = 0; uint8_t b; do { b = d[p++]; v = v << 7 | (b & 0x7F); } while ((b & 0x80) && p < end); return v; };
        while (p < end) {
            tick += vlq();
            if (p >= end)
                break;
            uint8_t st = d[p];
            if (st == 0xFF) {
                uint8_t type = d[p + 1];
                p += 2;
                uint32_t len = vlq();
                if (type == 0x51 && len == 3)
                    all.push_back({tick, order++, {}, true, (uint32_t)(d[p] << 16 | d[p + 1] << 8 | d[p + 2])});
                p += len;
                continue;
            }
            if (st == 0xF0 || st == 0xF7) {
                p++;
                uint32_t len = vlq();
                Raw r{tick, order++, {}, false, 0};
                if (st == 0xF0)
                    r.msg.push_back(0xF0);
                r.msg.insert(r.msg.end(), d.begin() + (long)p, d.begin() + (long)std::min(end, p + len));
                p += len;
                all.push_back(r);
                continue;
            }
            if (st & 0x80) {
                run = st;
                p++;
            }
            if (!run)
                break;
            int nd = ((run & 0xF0) == 0xC0 || (run & 0xF0) == 0xD0) ? 1 : 2;
            Raw r{tick, order++, {run}, false, 0};
            for (int k = 0; k < nd && p < end; k++)
                r.msg.push_back(d[p++]);
            all.push_back(r);
        }
        pos = end;
    }
    std::stable_sort(all.begin(), all.end(), [](const Raw &a, const Raw &b) { return a.tick < b.tick; });
    double uspq = 500000.0, t = 0;
    uint64_t last = 0;
    for (auto &r : all) {
        t += (double)(r.tick - last) * uspq / 1e6 / div;
        last = r.tick;
        if (r.tempo) {
            uspq = r.uspq;
            Timed x{};
            x.t = t;
            x.e.type = Event::Tempo;
            x.e.value = (float)(60e6 / uspq);
            ev_.push_back(x);
            continue;
        }
        Timed x{};
        x.t = t;
        x.e.type = Event::Midi;
        x.e.slot = -1;
        x.e.len = (uint8_t)std::min(r.msg.size(), sizeof x.e.msg);
        memcpy(x.e.msg, r.msg.data(), x.e.len);
        ev_.push_back(x);
    }
    sorted_ = false;
}

static Timed b_copy(const Timed &x, int slot)
{
    Timed b = x;
    b.e.slot = (int16_t)slot;
    b.slot_param.clear();
    b.gen = Timed::None;
    return b;
}

void Schedule::resolve(SlotHost &h)
{
    std::vector<Timed> out;
    for (auto &x : ev_) {
        if (x.slot_param.empty()) {
            out.push_back(x);
            continue;
        }
        std::string sl, pa;
        split_slot_param(x.slot_param, &sl, &pa);
        int s = h.find_slot(sl);
        if (s < 0)
            throw std::runtime_error("no slot '" + sl + "'");
        const amyx_dsp_plugin_t *p = h.slot((size_t)s).p;
        Timed b = x;
        b.e.slot = (int16_t)s;
        b.slot_param.clear();
        b.gen = Timed::None;
        if (x.gen == Timed::Presets) {   // every preset, one per interval (none: nothing)
            for (uint32_t k = 0; k < p->num_presets; k++) {
                Timed y = b;
                y.t = x.t + k * x.interval;
                y.e.index = (uint16_t)k;
                out.push_back(y);
            }
            continue;
        }
        if (x.gen == Timed::CvMapGen) {   // @N: the N-th continuous param; @stepped0: the first stepped
            int k = -1;
            if (pa.rfind("@stepped", 0) == 0 || pa[0] == '@') {
                bool st = pa.rfind("@stepped", 0) == 0;
                int want = atoi(pa.c_str() + (st ? 8 : 1)), n = 0;
                for (uint32_t i = 0; i < p->num_params && k < 0; i++)
                    if (!(p->params[i].flags & AMYX_DSP_PARAM_OUTPUT) &&
                        ((p->params[i].flags & AMYX_DSP_PARAM_STEPPED) != 0) == st && n++ == want)
                        k = (int)i;
            } else {
                k = h.find_param(s, pa);
            }
            if (k < 0)
                continue;   // the plugin has no such param: no map
            Timed y = b;
            y.e.msg[0] = (uint8_t)(k & 0xFF);
            y.e.msg[1] = (uint8_t)(k >> 8);
            const amyx_dsp_param_t &q = p->params[k];
            float lo = q.min + (q.max - q.min) * x.from, hi = q.min + (q.max - q.min) * x.to;   // normalized
            memcpy(&y.e.msg[2], &lo, 4);
            memcpy(&y.e.msg[6], &hi, 4);
            y.e.len = 10;
            out.push_back(y);
            continue;
        }
        if (x.gen == Timed::SetOpt) {
            int k = h.find_param(s, pa);
            if (k < 0)
                continue;
            Timed y = b;
            y.e.index = (uint16_t)k;
            out.push_back(y);
            continue;
        }
        if (x.e.type != Event::SetParam) {
            out.push_back(b);
            continue;
        }
        std::vector<uint32_t> idx;
        if (pa == "*" || pa == "*stepped") {
            for (uint32_t k = 0; k < p->num_params; k++)
                if (!(p->params[k].flags & AMYX_DSP_PARAM_OUTPUT) &&
                    (pa == "*" || (p->params[k].flags & AMYX_DSP_PARAM_STEPPED)))
                    idx.push_back(k);
        } else {
            int k = h.find_param(s, pa);
            if (k < 0)
                throw std::runtime_error("slot '" + sl + "' has no parameter '" + pa + "'");
            idx.push_back((uint32_t)k);
        }
        double t = x.t;
        if (x.gen == Timed::Wiggle) {
            std::vector<uint32_t> cont;
            for (uint32_t k : idx)
                if (!(p->params[k].flags & AMYX_DSP_PARAM_STEPPED))
                    cont.push_back(k);
            for (int c = 0; c < x.count && !cont.empty(); c++) {
                uint32_t k = cont[(size_t)c % cont.size()];
                const amyx_dsp_param_t &q = p->params[k];
                float d = 0.1f * (q.max - q.min) * ((c / (int)cont.size()) % 2 ? -1.0f : 1.0f);
                float a = q.def, b = q.def + d;
                b = b < q.min ? q.min : b > q.max ? q.max : b;
                Timed y = b_copy(x, s);
                y.e.index = (uint16_t)k;
                y.ramp = true;
                y.t = x.t + c * x.interval;
                y.from = a;
                y.to = b;
                y.dur = 1.0;
                out.push_back(y);
                y.t += 1.5;
                y.from = b;
                y.to = a;
                out.push_back(y);
            }
            continue;
        }
        for (uint32_t k : idx) {
            const amyx_dsp_param_t &q = p->params[k];
            Timed y = b;
            y.e.index = (uint16_t)k;
            if (x.gen == Timed::Sweep) {
                y.ramp = true;
                y.from = q.min + (q.max - q.min) * x.from;
                y.to = q.min + (q.max - q.min) * x.to;
                out.push_back(y);
            } else if (x.gen == Timed::Wiggle) {
                // handled below (round robin over the continuous params)
            } else if (x.gen == Timed::Steps) {
                int lo = (int)ceilf(q.min), hi = (int)floorf(q.max);
                for (int v = lo; v <= hi && v - lo < 256; v++) {
                    y.t = t;
                    y.e.value = (float)v;
                    out.push_back(y);
                    t += x.interval;
                }
                y.t = t;
                y.e.value = q.def;   // back to the default
                out.push_back(y);
            } else {
                out.push_back(y);
            }
        }
    }
    ev_ = out;
    sorted_ = false;
}

void Schedule::run_until(SlotHost &h, uint64_t frame)
{
    run_until(h, frame, nullptr);
}

void Schedule::run_until(SlotHost &h, uint64_t frame, const std::function<void(const Event &)> &sink)
{
    if (!sorted_) {
        std::stable_sort(ev_.begin(), ev_.end(), [](const Timed &a, const Timed &b) { return a.t < b.t; });
        sorted_ = true;
        next_ = 0;
    }
    double now = (double)frame / h.sample_rate();
    while (next_ < ev_.size() && ev_[next_].t <= now + 1e-9) {
        const Timed &x = ev_[next_++];
        if (x.ramp)
            active_ramps_.push_back(x);
        else if (sink)
            sink(x.e);
        else
            h.apply(x.e);
    }
    for (size_t i = 0; i < active_ramps_.size();) {
        Timed &r = active_ramps_[i];
        double u = r.dur > 0 ? (now - r.t) / r.dur : 1.0;
        if (u > 1.0)
            u = 1.0;
        float v = r.from + (r.to - r.from) * (float)u;
        if (sink) {
            Event e = r.e;
            e.value = v;
            sink(e);
        } else {
            h.set_param_now(r.e.slot, r.e.index, v);
        }
        if (u >= 1.0)
            active_ramps_.erase(active_ramps_.begin() + (long)i);
        else
            i++;
    }
}

void Schedule::scale_time(double f)
{
    for (auto &ph : phases_)
        ph.first *= f;
    for (auto &x : ev_) {
        x.t *= f;
        x.dur *= f;
        x.interval *= f;
    }
    sorted_ = false;
}

std::vector<std::pair<double, Event>> Schedule::take(Event::Type type)
{
    std::vector<std::pair<double, Event>> r;
    std::vector<Timed> keep;
    for (auto &x : ev_)
        if (!x.ramp && x.e.type == type)
            r.push_back({x.t, x.e});
        else
            keep.push_back(x);
    ev_ = keep;
    sorted_ = false;
    std::stable_sort(r.begin(), r.end(), [](const std::pair<double, Event> &a, const std::pair<double, Event> &b) {
        return a.first < b.first;
    });
    return r;
}

double Schedule::end_time() const
{
    double t = 0;
    for (auto &x : ev_)
        t = std::max(t, x.t + (x.ramp ? x.dur : 0));
    return t;
}

} // namespace amyx_dsp
