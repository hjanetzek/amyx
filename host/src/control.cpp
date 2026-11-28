// libamyx: SysEx control client (F0 00 03 45 'z' 'X' <cmd> ... F7 on cable 0)
#include "amyx/amyx.hpp"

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
