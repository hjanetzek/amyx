// schedule.cpp -- see schedule.hpp
#include "schedule.hpp"

#include <algorithm>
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

void Schedule::resolve(SlotHost &h)
{
    for (auto &x : ev_) {
        if (x.slot_param.empty())
            continue;
        std::string sl, pa;
        split_slot_param(x.slot_param, &sl, &pa);
        int s = h.find_slot(sl);
        if (s < 0)
            throw std::runtime_error("no slot '" + sl + "'");
        x.e.slot = (int16_t)s;
        if (x.e.type == Event::SetParam) {
            int p = h.find_param(s, pa);
            if (p < 0)
                throw std::runtime_error("slot '" + sl + "' has no parameter '" + pa + "'");
            x.e.index = (uint16_t)p;
        }
        x.slot_param.clear();
    }
}

void Schedule::run_until(SlotHost &h, uint64_t frame)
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
        else
            h.apply(x.e);
    }
    for (size_t i = 0; i < active_ramps_.size();) {
        Timed &r = active_ramps_[i];
        double u = r.dur > 0 ? (now - r.t) / r.dur : 1.0;
        if (u > 1.0)
            u = 1.0;
        h.set_param_now(r.e.slot, r.e.index, r.from + (r.to - r.from) * (float)u);
        if (u >= 1.0)
            active_ramps_.erase(active_ramps_.begin() + (long)i);
        else
            i++;
    }
}

double Schedule::end_time() const
{
    double t = 0;
    for (auto &x : ev_)
        t = std::max(t, x.t + (x.ramp ? x.dur : 0));
    return t;
}

} // namespace amyx_dsp
