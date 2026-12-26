// libamyx: SysEx control client (F0 00 03 45 'z' 'X' <cmd> ... F7 on cable 0)
#include "amyx/amyx.hpp"

#include <cctype>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <map>
#include <mutex>
#include <random>
#include <set>

namespace amyx {

static const uint8_t kPrefix[6] = {0xF0, 0x00, 0x03, 0x45, 'z', 'X'};

KeyValues parse_kv(const std::string &text, const char *seps)
{
    KeyValues kv;
    size_t i = 0;
    while (i <= text.size()) {
        size_t j = text.find_first_of(seps, i);
        if (j == std::string::npos)
            j = text.size();
        std::string e = text.substr(i, j - i);
        size_t eq = e.find('=');
        if (eq != std::string::npos)
            kv[e.substr(0, eq)] = e.substr(eq + 1);
        i = j + 1;
    }
    return kv;
}

static unsigned long ul(const KeyValues &kv, const char *k)
{
    auto it = kv.find(k);
    return it == kv.end() ? 0 : strtoul(it->second.c_str(), nullptr, 10);
}
static std::string str(const KeyValues &kv, const char *k)
{
    auto it = kv.find(k);
    return it == kv.end() ? std::string() : it->second;
}
// "a-b" or "a/b/c" -> numbers
static void nums(const std::string &s, unsigned long *out, int n, char sep)
{
    size_t i = 0;
    for (int k = 0; k < n; k++) {
        out[k] = strtoul(s.c_str() + i, nullptr, 10);
        size_t j = s.find(sep, i);
        if (j == std::string::npos)
            break;
        i = j + 1;
    }
}

std::string CvConfig::out_src(int i) const { return i >= 0 && i < 2 ? str(out[i], "src") : ""; }
std::string CvConfig::in_mode(int i) const { return i >= 0 && i < 2 ? str(in[i], "mode") : ""; }

// Request ids (firmware caps "rid"): a request starts with '@' id_hi id_lo (7 bits each) after
// the prefix and the reply echoes them, so replies are matched by id even with several clients
// (threads, Control objects, processes) on one board. Ids start at a per-object random value.
// Firmware without ids answers '@' with a plain "?" reply: Control then falls back to the legacy
// format (requests serialized, replies matched by command byte) for the rest of its life.
struct Control::Impl {
    MidiPort *port = nullptr;
    int listener = 0;
    std::mutex req_mtx;                 // legacy mode: one request in flight
    std::mutex mtx;
    std::condition_variable cv;
    std::deque<std::pair<char, std::string>> replies;       // legacy (no id)
    std::map<unsigned, std::pair<char, std::string>> by_id; // id -> reply, for waiting requests
    std::set<unsigned> waiting;
    unsigned next_id = 0;
    int mode = 0;                       // 0 = unknown (probe with an id), 1 = ids, 2 = legacy
    unsigned long foreign = 0;          // replies with ids of other clients (seen and ignored)

    void on_msg(const uint8_t *m, size_t n)
    {
        if (n < 8 || memcmp(m, kPrefix, 6) != 0 || m[n - 1] != 0xF7)
            return;
        std::lock_guard<std::mutex> l(mtx);
        if (m[6] == '@') {
            if (n < 11)
                return;
            unsigned id = ((unsigned)m[7] << 7) | m[8];
            if (!waiting.count(id)) {
                foreign++;
                return;
            }
            by_id[id] = {(char)m[9], std::string((const char *)m + 10, n - 11)};
        } else {
            replies.emplace_back((char)m[6], std::string((const char *)m + 7, n - 8));
            if (replies.size() > 32)
                replies.pop_front();
        }
        cv.notify_all();
    }

    std::vector<uint8_t> build(char cmd, const std::string &args, int id)
    {
        std::vector<uint8_t> msg(kPrefix, kPrefix + 6);
        if (id >= 0) {
            msg.push_back('@');
            msg.push_back((uint8_t)((id >> 7) & 0x7F));
            msg.push_back((uint8_t)(id & 0x7F));
        }
        msg.push_back((uint8_t)cmd);
        for (char c : args)
            msg.push_back((uint8_t)(c & 0x7F));
        msg.push_back(0xF7);
        return msg;
    }

    [[noreturn]] static void timeout_error(char cmd, std::chrono::milliseconds t)
    {
        throw Timeout(std::string("no reply to control command '") + cmd + "' within " + std::to_string(t.count()) +
                      " ms (expander firmware? cable 0 reachable?)");
    }

    // With an id. Returns false if the firmware answered with a legacy '?' (no id support).
    bool request_id(char cmd, const std::string &args, std::chrono::milliseconds t, std::string &out)
    {
        unsigned id;
        {
            std::lock_guard<std::mutex> l(mtx);
            id = next_id++ & 0x3FFF;
            waiting.insert(id);
            by_id.erase(id);
            if (mode == 0)
                replies.clear();
        }
        port->send(build(cmd, args, (int)id));
        std::unique_lock<std::mutex> l(mtx);
        auto end = std::chrono::steady_clock::now() + t;
        for (;;) {
            auto it = by_id.find(id);
            if (it != by_id.end()) {
                auto r = it->second;
                by_id.erase(it);
                waiting.erase(id);
                mode = 1;
                if (r.first == '?')
                    throw Error(std::string("board: unknown command '") + cmd + "'");
                if (r.first != cmd)
                    throw Error(std::string("board: reply '") + r.first + "' to command '" + cmd + "'");
                out = r.second;
                return true;
            }
            if (mode == 0) {
                for (auto &r : replies)
                    if (r.first == '?') {   // '@' itself was unknown: old firmware
                        waiting.erase(id);
                        replies.clear();
                        mode = 2;
                        return false;
                    }
            }
            if (cv.wait_until(l, end) == std::cv_status::timeout && by_id.find(id) == by_id.end()) {
                waiting.erase(id);
                timeout_error(cmd, t);
            }
        }
    }

    std::string request_legacy(char cmd, const std::string &args, std::chrono::milliseconds t)
    {
        std::lock_guard<std::mutex> rl(req_mtx);
        {
            std::lock_guard<std::mutex> l(mtx);
            replies.clear();   // drop stale replies (e.g. of a request that timed out)
        }
        port->send(build(cmd, args, -1));
        std::unique_lock<std::mutex> l(mtx);
        auto end = std::chrono::steady_clock::now() + t;
        for (;;) {
            while (!replies.empty()) {
                auto r = replies.front();
                replies.pop_front();
                if (r.first == cmd)
                    return r.second;
                if (r.first == '?')
                    throw Error(std::string("board: unknown command '") + cmd + "'");
            }
            if (cv.wait_until(l, end) == std::cv_status::timeout && replies.empty())
                timeout_error(cmd, t);
        }
    }
};

Control::Control(MidiPort &port) : d_(new Impl)
{
    if (!port.is_open() || port.role() != Role::Synth)
        throw Error("Control needs an open Synth (cable 0) MidiPort with input and output");
    d_->port = &port;
    std::random_device rd;
    d_->next_id = rd() & 0x3FFF;
    Impl *d = d_.get();
    d_->listener = port.add_listener([d](const uint8_t *m, size_t n) { d->on_msg(m, n); });
}

Control::~Control()
{
    if (d_->port)
        d_->port->remove_listener(d_->listener);
}

std::string Control::request(char cmd, const std::string &args) { return request(cmd, args, timeout); }

std::string Control::request(char cmd, const std::string &args, std::chrono::milliseconds t)
{
    int mode;
    {
        std::lock_guard<std::mutex> l(d_->mtx);
        mode = d_->mode;
    }
    if (mode == 0) {
        // first request: probe with an id under the legacy lock, so a fallback cannot race
        std::lock_guard<std::mutex> rl(d_->req_mtx);
        std::string out;
        if (d_->request_id(cmd, args, t, out))
            return out;
        mode = 2;
    }
    if (mode == 1) {
        std::string out;
        d_->request_id(cmd, args, t, out);
        return out;
    }
    return d_->request_legacy(cmd, args, t);
}

bool Control::uses_request_ids() const
{
    std::lock_guard<std::mutex> l(d_->mtx);
    return d_->mode == 1;
}

unsigned long Control::foreign_replies() const
{
    std::lock_guard<std::mutex> l(d_->mtx);
    return d_->foreign;
}

BoardInfo Control::info()
{
    BoardInfo i;
    i.raw = parse_kv(request('I'));
    i.firmware = str(i.raw, "fw");
    i.date = str(i.raw, "date");
    i.mode = str(i.raw, "mode");
    i.partition = str(i.raw, "part");
    i.block = (int)ul(i.raw, "block");
    i.dma_blocks = (int)ul(i.raw, "dma");
    i.cables = (int)ul(i.raw, "cables");
    i.rate = (unsigned)ul(i.raw, "rate");
    return i;
}

BoardStats Control::stats(bool reset)
{
    BoardStats s;
    s.raw = parse_kv(request('S', reset ? "R" : ""));
    unsigned long v[3] = {0, 0, 0};
    nums(str(s.raw, "alt"), v, 2, '/');
    s.alt_out = (unsigned)v[0];
    s.alt_in = (unsigned)v[1];
    nums(str(s.raw, "out_ring"), v, 2, '-');
    s.out_ring_min = v[0];
    s.out_ring_max = v[1];
    nums(str(s.raw, "in_ring"), v, 2, '-');
    s.in_ring_min = v[0];
    s.in_ring_max = v[1];
    s.out_under = ul(s.raw, "out_under");
    s.out_over = ul(s.raw, "out_over");
    s.in_under = ul(s.raw, "in_under");
    s.in_over = ul(s.raw, "in_over");
    s.corr_ppm = strtol(str(s.raw, "corr").c_str(), nullptr, 10);
    nums(str(s.raw, "rx"), s.rx, 3, '/');
    nums(str(s.raw, "tx"), s.tx, 3, '/');
    s.din_rx = ul(s.raw, "din_rx");
    s.din_tx = ul(s.raw, "din_tx");
    nums(str(s.raw, "drop"), v, 2, '/');
    s.drop_synth = v[0];
    s.drop_tx = v[1];
    return s;
}

static AudioSettings audio_from(const std::string &text)
{
    if (text.rfind("error", 0) == 0)
        throw Error("board: " + text);
    AudioSettings a;
    a.raw = parse_kv(text);
    a.mix = str(a.raw, "mix");
    a.ch34 = str(a.raw, "ch34");
    a.source = str(a.raw, "source");
    a.prefill = (unsigned)ul(a.raw, "prefill");
    a.in_target = (unsigned)ul(a.raw, "in_target");
    a.alt_out = (unsigned)ul(a.raw, "alt_out");
    a.alt_in = (unsigned)ul(a.raw, "alt_in");
    return a;
}

AudioSettings Control::audio() { return audio_from(request('A')); }
AudioSettings Control::audio_set(const std::string &kv) { return audio_from(request('A', kv)); }
AudioSettings Control::audio_set(const KeyValues &kv)
{
    std::string t;
    for (auto &e : kv)
        t += (t.empty() ? "" : ";") + e.first + "=" + e.second;
    return audio_set(t);
}

CvConfig Control::cv_config()
{
    CvConfig c;
    c.text = request('C', "G");
    // "o0=pitch,ch=1,...;o1=...;i0=...;i1=..."
    KeyValues top = parse_kv(c.text, ";");
    for (auto &e : top) {
        if (e.first.size() != 2 || (e.first[1] != '0' && e.first[1] != '1'))
            continue;
        int idx = e.first[1] - '0';
        std::string v = e.second;
        size_t comma = v.find(',');
        KeyValues kv = parse_kv(comma == std::string::npos ? "" : v.substr(comma + 1), ",");
        std::string head = v.substr(0, comma);
        if (e.first[0] == 'o') {
            kv["src"] = head;
            c.out[idx] = kv;
        } else if (e.first[0] == 'i') {
            kv["mode"] = head;
            c.in[idx] = kv;
        }
    }
    return c;
}

void Control::cv_set(const std::string &text)
{
    std::string r = request('C', "S" + text);
    if (r != "ok")
        throw Error("board: " + r);
}

void Control::cv_save()
{
    std::string r = request('C', "W", std::chrono::milliseconds(3000));
    if (r != "saved")
        throw Error("board: " + r);
}

std::string Control::cv_calibrate(int ch, double lo, double hi)
{
    char a[96];
    snprintf(a, sizeof a, "K%d,%.6f,%.6f", ch, lo, hi);
    std::string r = request('C', a);
    if (r.rfind("ok", 0) != 0)
        throw Error("board: cv calibrate: " + r + " (ch 0/1, m_hi > m_lo)");
    return r;
}

void Control::cv_ref(int ch, double v)
{
    char a[64];
    snprintf(a, sizeof a, "R%d,%.6f", ch, v);
    std::string r = request('C', a);
    if (r != "ok")
        throw Error("board: cv ref: " + r);
}

CvStats Control::cv_stats()
{
    CvStats s;
    s.raw = parse_kv(request('C', "T"));
    s.rx = ul(s.raw, "rx");
    s.tx = ul(s.raw, "tx");
    s.dac = ul(s.raw, "dac");
    s.dac_err = ul(s.raw, "dac_err");
    s.coalesced = ul(s.raw, "coalesced");
    s.render = ul(s.raw, "render");
    s.conflicts = ul(s.raw, "conflicts");
    s.limited = ul(s.raw, "limited");
    s.writer_max_us = ul(s.raw, "writer_max_us");
    return s;
}

MidiRouting Control::midi_routing() { return midi_routing_set(""); }

MidiRouting Control::midi_routing_set(const std::string &kv)
{
    std::string r = request('M', kv);
    if (r.rfind("error", 0) == 0)
        throw Error("board: " + r);
    MidiRouting m;
    m.raw = parse_kv(r);
    m.din_to_synth = ul(m.raw, "din_to_synth") != 0;
    m.amy_to_din = ul(m.raw, "amy_to_din") != 0;
    return m;
}

MidiRouting Control::midi_routing_set(std::optional<bool> din_to_synth, std::optional<bool> amy_to_din)
{
    std::string kv;
    if (din_to_synth)
        kv += std::string("din_to_synth=") + (*din_to_synth ? "1" : "0");
    if (amy_to_din)
        kv += std::string(kv.empty() ? "" : ";") + "amy_to_din=" + (*amy_to_din ? "1" : "0");
    return midi_routing_set(kv);
}

static CvCalibration cal_from(const std::string &text)
{
    if (text.rfind("error", 0) == 0)
        throw Error("board: " + text);
    CvCalibration c;
    KeyValues kv = parse_kv(text);
    const char *keys[4] = {"out0", "out1", "in0", "in1"};
    for (int i = 0; i < 4; i++) {
        CvCalibration::Entry &e = i < 2 ? c.out[i] : c.in[i - 2];
        std::string v = str(kv, keys[i]);
        if (v.empty())
            throw Error("board: unexpected calibration reply '" + text + "'");
        e.gain = strtod(v.c_str(), nullptr);
        size_t p1 = v.find(','), p2 = v.find(',', p1 + 1);
        e.offset = p1 == std::string::npos ? 0 : strtod(v.c_str() + p1 + 1, nullptr);
        e.valid = p2 != std::string::npos && atoi(v.c_str() + p2 + 1) != 0;
    }
    c.text = text;
    return c;
}

CvCalibration Control::cv_calibration() { return cal_from(request('C', "L")); }

CvCalibration Control::cv_calibrate_in_auto(int mask)
{
    return cal_from(request('C', "A" + std::to_string(mask), std::chrono::milliseconds(3000)));
}

std::string Control::cv_calibrate_in_point(int ch, int point, double volts)
{
    char a[64];
    snprintf(a, sizeof a, "P%d,%d,%.6f", ch, point, volts);
    std::string r = request('C', a, std::chrono::milliseconds(3000));
    if (r.rfind("error", 0) == 0)
        throw Error("board: cv-in calibration point: " + r +
                    " (-1: bad channel/point, volts > +6.3 or point 1 without point 0; -3: implausible fit; -4: no ADC reads)");
    return r;
}

CvCalibration Control::cv_calibration_clear(bool output, int ch)
{
    return cal_from(request('C', std::string("X") + (output ? "o" : "i") + std::to_string(ch)));
}

// ---- DSP slots ----
static std::string dsp_req(Control &c, const std::string &args, std::chrono::milliseconds t = std::chrono::milliseconds(3000))
{
    std::string r = c.request('D', args, t);
    if (r.rfind("error", 0) == 0)
        throw Error("board: dsp: " + r);
    return r;
}

KeyValues Control::dsp_summary() { return parse_kv(dsp_req(*this, "L")); }

std::vector<std::string> Control::dsp_plugins()
{
    std::vector<std::string> v;
    std::string list = str(dsp_summary(), "plugins");
    size_t i = 0;
    while (i < list.size()) {
        size_t j = list.find(',', i);
        if (j == std::string::npos)
            j = list.size();
        std::string e = list.substr(i, j - i);
        v.push_back(e.substr(0, e.find(':')));
        i = j + 1;
    }
    return v;
}

static std::vector<std::string> split(const std::string &s, char sep)
{
    std::vector<std::string> v;
    size_t i = 0;
    while (i <= s.size()) {
        size_t j = s.find(sep, i);
        if (j == std::string::npos)
            j = s.size();
        v.push_back(s.substr(i, j - i));
        i = j + 1;
    }
    return v;
}

DspPluginInfo Control::dsp_plugin(const std::string &name)
{
    DspPluginInfo p;
    p.raw = parse_kv(dsp_req(*this, "P " + name));
    // the params come in pages (next=<k> when the reply was full: D P <plugin> <k>)
    for (int guard = 0; guard < 64 && p.raw.count("next"); guard++) {
        size_t nx = (size_t)ul(p.raw, "next");
        KeyValues more = parse_kv(dsp_req(*this, "P " + name + " " + std::to_string(nx)));
        p.raw.erase("next");
        for (auto &kv : more)
            if ((kv.first.size() > 1 && kv.first[0] == 'p' && isdigit((unsigned char)kv.first[1])) || kv.first == "next")
                p.raw[kv.first] = kv.second;
        if (more.count("next") && (size_t)ul(more, "next") <= nx)
            break;
    }
    p.name = str(p.raw, "name");
    p.display_name = str(p.raw, "display");
    p.category = str(p.raw, "cat");
    p.version = str(p.raw, "ver");
    p.license = str(p.raw, "license");
    p.description = str(p.raw, "desc");
    p.events = str(p.raw, "events");
    p.api = (unsigned)ul(p.raw, "api");
    p.slot = p.raw.count("slot") ? (int)ul(p.raw, "slot") : -1;
    std::string pr = str(p.raw, "presets");
    size_t colon = pr.find(':');
    if (colon != std::string::npos)
        p.presets = split(pr.substr(colon + 1), '|');
    for (int k = 0;; k++) {
        auto it = p.raw.find("p" + std::to_string(k));
        if (it == p.raw.end())
            break;
        auto f = split(it->second, ',');
        DspParam q;
        q.name = f.size() > 0 ? f[0] : "";
        q.unit = f.size() > 1 ? f[1] : "";
        q.min = f.size() > 2 ? atof(f[2].c_str()) : 0;
        q.max = f.size() > 3 ? atof(f[3].c_str()) : 0;
        q.def = f.size() > 4 ? atof(f[4].c_str()) : 0;
        q.flags = f.size() > 5 ? (unsigned)atoi(f[5].c_str()) : 0;
        q.group = f.size() > 6 ? f[6] : "";
        q.output = f.size() > 7 ? f[7] == "out" : (q.flags & 4) != 0;
        q.has_value = f.size() > 8 && !f[8].empty();
        q.value = q.has_value ? atof(f[8].c_str()) : 0;
        p.params.push_back(q);
    }
    // API v8 labels: D I, paged (next=<k> when the reply was full)
    if (str(p.raw, "info") == "1") {
        size_t from = 0;
        for (int guard = 0; guard < 64 && from < p.params.size(); guard++) {
            KeyValues kv = parse_kv(dsp_req(*this, "I " + name + " " + std::to_string(from)));
            for (size_t k = from; k < p.params.size(); k++) {
                auto it = kv.find("i" + std::to_string(k));
                if (it == kv.end())
                    break;
                auto f = split(it->second, ',');
                DspParam &q = p.params[k];
                q.label = f.size() > 0 ? f[0] : "";
                q.short_label = f.size() > 1 ? f[1] : "";
                if (f.size() > 2 && !f[2].empty())
                    for (auto &pt : split(f[2], '|')) {
                        size_t c = pt.find(':');
                        if (c != std::string::npos)
                            q.points.emplace_back(atof(pt.substr(0, c).c_str()), pt.substr(c + 1));
                    }
            }
            if (!kv.count("next"))
                break;
            size_t nx = (size_t)ul(kv, "next");
            if (nx <= from)
                break;
            from = nx;
        }
    }
    return p;
}

DspStatus Control::dsp_status()
{
    DspStatus st;
    st.raw = parse_kv(dsp_req(*this, "S"));
    for (int i = 0;; i++) {
        auto it = st.raw.find("s" + std::to_string(i));
        if (it == st.raw.end())
            break;
        DspSlot s;
        s.index = i;
        std::string v = it->second;
        size_t comma = v.find(',');
        s.plugin = v.substr(0, comma);
        s.loaded = s.plugin != "-";
        if (!s.loaded)
            s.plugin.clear();
        s.raw = parse_kv(comma == std::string::npos ? "" : v.substr(comma + 1), ",");
        s.category = str(s.raw, "cat");
        s.mode = str(s.raw, "mode");
        s.state = str(s.raw, "state");
        s.core = (int)ul(s.raw, "core");
        s.bypass = ul(s.raw, "bypass") != 0;
        s.auto_bypassed = ul(s.raw, "auto") != 0;
        s.forward = ul(s.raw, "fwd") != 0;
        s.mpe = s.raw.count("mpe") ? atoi(str(s.raw, "mpe").c_str()) : -1;
        s.est = atof(str(s.raw, "est").c_str());
        s.mean = atof(str(s.raw, "mean").c_str());
        s.max = atof(str(s.raw, "max").c_str());
        s.overruns = ul(s.raw, "over");
        s.misses = ul(s.raw, "miss");
        s.auto_count = ul(s.raw, "autocount");
        s.queue_drops = ul(s.raw, "qdrop");
        s.split = str(s.raw, "split");
        s.est0 = atof(str(s.raw, "est0").c_str());
        s.c0 = atof(str(s.raw, "c0").c_str());
        s.wait = atof(str(s.raw, "wait").c_str());
        s.part_late = ul(s.raw, "part_late");
        s.steals = ul(s.raw, "steals");
        s.split_off = ul(s.raw, "split_off");
        s.frames_load = strtoull(str(s.raw, "frames_load").c_str(), nullptr, 10);
        s.frames_reset = strtoull(str(s.raw, "frames_reset").c_str(), nullptr, 10);
        st.slots.push_back(s);
    }
    auto pair = [&](const char *k, double &a, double &b) {
        std::string v = str(st.raw, k);
        a = atof(v.c_str());
        size_t sl = v.find('/');
        b = sl == std::string::npos ? 0 : atof(v.c_str() + sl + 1);
    };
    pair("total", st.total, st.total_max);
    pair("worker", st.worker, st.worker_max);
    st.worker_misses = ul(st.raw, "miss");
    st.overrun_blocks = ul(st.raw, "over");
    st.capture = str(st.raw, "cap");
    st.bend_range = atof(str(st.raw, "bend").c_str());
    st.usb_out_frames = strtoull(str(st.raw, "usb_out_frames").c_str(), nullptr, 10);
    st.frames_sampled = ul(st.raw, "frames_sampled") != 0;
    return st;
}

std::string Control::dsp_load(int slot, const std::string &plugin, int core, bool parallel, bool forward,
                              const std::string &init, bool measure, bool mpe)
{
    std::string a = "A" + std::to_string(slot) + " " + plugin;
    if (core >= 0)
        a += " core=" + std::to_string(core ? 1 : 0);
    if (parallel)
        a += " mode=par";
    if (forward)
        a += " fwd=1";
    if (measure)
        a += " measure=1";
    if (mpe)
        a += " mpe=1";
    if (!init.empty())
        a += " " + init;
    return dsp_req(*this, a, std::chrono::milliseconds(5000));
}

void Control::dsp_unload(int slot) { dsp_req(*this, "U" + std::to_string(slot)); }

KeyValues Control::dsp_set(int slot, const std::string &param, double value)
{
    char v[48];
    snprintf(v, sizeof v, "%.9g", value);
    return parse_kv(dsp_req(*this, "V" + std::to_string(slot) + " " + param + " " + v));
}

KeyValues Control::dsp_params(int slot, bool meters)
{
    return parse_kv(dsp_req(*this, "G" + std::to_string(slot) + (meters ? " meters=1" : "")));
}

std::vector<std::string> Control::dsp_enum(const std::string &plugin, const std::string &param, int *from,
                                           bool *truncated)
{
    KeyValues kv = parse_kv(dsp_req(*this, "E " + plugin + " " + param));
    std::vector<std::string> v;
    int n = (int)ul(kv, "n");
    for (int k = 0; k < n; k++)
        v.push_back(str(kv, ("v" + std::to_string(k)).c_str()));
    if (from)
        *from = atoi(str(kv, "from").c_str());
    if (truncated)
        *truncated = ul(kv, "truncated") != 0;
    return v;
}
void Control::dsp_bypass(int slot, bool on) { dsp_req(*this, "B" + std::to_string(slot) + " " + (on ? "1" : "0")); }
void Control::dsp_forward(int slot, bool on, int channel, int mpe)
{
    dsp_req(*this, "F" + std::to_string(slot) + " " + (on ? "1" : "0") + (channel ? " " + std::to_string(channel) : "") +
                       (mpe >= 0 ? std::string(" mpe=") + (mpe ? "1" : "0") : std::string()));
}
void Control::dsp_preset(int slot, int preset) { dsp_req(*this, "K" + std::to_string(slot) + " " + std::to_string(preset)); }
void Control::dsp_reset(int slot) { dsp_req(*this, "Z" + std::to_string(slot)); }

int Control::dsp_map(const std::string &kv)
{
    std::string r = dsp_req(*this, "M " + kv);
    size_t p = r.find("map=");
    return p == std::string::npos ? -1 : atoi(r.c_str() + p + 4);
}

std::string Control::dsp_maps() { return dsp_req(*this, "M"); }
void Control::dsp_unmap(int index) { dsp_req(*this, index < 0 ? std::string("X*") : "X" + std::to_string(index)); }
KeyValues Control::dsp_options(const std::string &kv) { return parse_kv(dsp_req(*this, "O " + kv)); }
void Control::dsp_reset_stats() { dsp_req(*this, "R"); }

DspCycles Control::dsp_cycles(int slot)
{
    DspCycles c;
    c.raw = parse_kv(dsp_req(*this, slot < 0 ? std::string("H") : "H" + std::to_string(slot)));
    for (auto &e : c.raw) {
        if (e.first.size() < 2 || e.first[0] != 'h' || !isdigit((unsigned char)e.first[1]))
            continue;
        DspSlotCycles s;
        s.slot = atoi(e.first.c_str() + 1);
        size_t comma = e.second.find(',');
        s.plugin = e.second.substr(0, comma);
        KeyValues kv = parse_kv(comma == std::string::npos ? "" : e.second.substr(comma + 1), ",");
        s.core = (int)ul(kv, "core");
        s.blocks = ul(kv, "n");
        s.mean = ul(kv, "mean");
        s.p99 = ul(kv, "p99");
        s.max = ul(kv, "max");
        s.misses = ul(kv, "miss");
        s.swaps = ul(kv, "swaps");
        s.late_swaps = ul(kv, "late");
        s.bg_max = ul(kv, "bg_max");
        s.split = str(kv, "split");
        if (!s.split.empty()) {   // c0=<mean>/<p99>/<max>
            auto f = split(str(kv, "c0"), '/');
            s.c0_mean = f.size() > 0 ? strtoul(f[0].c_str(), nullptr, 10) : 0;
            s.c0_p99 = f.size() > 1 ? strtoul(f[1].c_str(), nullptr, 10) : 0;
            s.c0_max = f.size() > 2 ? strtoul(f[2].c_str(), nullptr, 10) : 0;
            s.part_p99 = ul(kv, "part");
            s.part_max = ul(kv, "part_max");
            s.mix_p99 = ul(kv, "mix");
            s.mix_max = ul(kv, "mix_max");
            s.wait_p99 = ul(kv, "wait");
            s.wait_max = ul(kv, "wait_max");
            s.part_late = ul(kv, "part_late");
            s.steals = ul(kv, "steals");
            s.split_off = ul(kv, "split_off");
        }
        c.slots.push_back(s);
    }
    c.budget = ul(c.raw, "budget");
    c.rate = (unsigned)ul(c.raw, "rate");
    c.block = (unsigned)ul(c.raw, "block");
    c.wdelay = (unsigned)ul(c.raw, "wdelay");
    return c;
}

void Control::dsp_cycles_reset(int slot)
{
    std::string r = dsp_req(*this, slot < 0 ? std::string("H R *") : "H R " + std::to_string(slot));
    (void)r;
}

std::string Control::reboot(Reboot kind)
{
    switch (kind) {
    case Reboot::Plain: return request('R');
    case Reboot::Bootloader: return request('B', "0");
    case Reboot::OtherSlot: {
        std::string r = request('B', "1");
        if (r.rfind("error", 0) == 0)
            throw Error("board: " + r);
        return r;
    }
    }
    return "";
}

} // namespace amyx
