// libamyx: board discovery (sysfs/procfs + ALSA ctl and sequencer queries; no PCM/rawmidi open)
#include "amyx/amyx.hpp"

#include "amyx_card.h"

#include <algorithm>
#include <alsa/asoundlib.h>

#include <climits>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <sstream>
#include <thread>
#include <unistd.h>

namespace amyx {

const char *version() { return "0.5.0"; }

const char *role_name(Role r)
{
    switch (r) {
    case Role::Synth: return "synth";
    case Role::Din: return "din";
    case Role::Cv: return "cv";
    }
    return "?";
}

std::optional<Role> role_from_name(const std::string &s)
{
    std::string l;
    for (char c : s)
        l += (char)tolower((unsigned char)c);
    if (l == "synth" || l == "0") return Role::Synth;
    if (l == "din" || l == "1") return Role::Din;
    if (l == "cv" || l == "2") return Role::Cv;
    return std::nullopt;
}

std::string MidiPortInfo::rawmidi_name() const
{
    return "hw:" + std::to_string(card) + "," + std::to_string(rawmidi_device) + "," + std::to_string(subdevice);
}

std::string Board::pcm_name() const { return "hw:CARD=" + id + ",DEV=0"; }

const MidiPortInfo *Board::port(Role r) const
{
    for (auto &p : midi)
        if (p.role == r)
            return &p;
    return nullptr;
}

static std::string slurp(const std::string &path)
{
    std::ifstream f(path);
    std::stringstream ss;
    ss << f.rdbuf();
    return ss.str();
}

// "Channels: N" per direction in /proc/asound/cardN/stream0 (max over the alt settings), and
// the "Rates:" lists (union over the alts); rate = the single common rate, if there is one
static void stream_channels(int card, unsigned *out, unsigned *in, std::vector<unsigned> *rates, unsigned *rate)
{
    std::istringstream s(slurp("/proc/asound/card" + std::to_string(card) + "/stream0"));
    std::string line;
    int dir = -1;
    *out = *in = 0;
    std::vector<unsigned> rd[2];
    while (std::getline(s, line)) {
        if (line.rfind("Playback:", 0) == 0) dir = 0;
        else if (line.rfind("Capture:", 0) == 0) dir = 1;
        auto r = line.find("Rates:");
        if (r != std::string::npos && dir >= 0) {
            std::istringstream rs(line.substr(r + 6));
            std::string tok;
            while (std::getline(rs, tok, ',')) {
                unsigned v = (unsigned)atoi(tok.c_str());
                if (v && std::find(rd[dir].begin(), rd[dir].end(), v) == rd[dir].end())
                    rd[dir].push_back(v);
            }
        }
        auto p = line.find("Channels:");
        if (p != std::string::npos && dir >= 0) {
            unsigned c = (unsigned)atoi(line.c_str() + p + 9);
            unsigned *t = dir == 0 ? out : in;
            if (c > *t) *t = c;
        }
    }
    rates->clear();
    for (int k = 0; k < 2; k++)
        for (unsigned v : rd[k])
            if (std::find(rates->begin(), rates->end(), v) == rates->end())
                rates->push_back(v);
    std::sort(rates->begin(), rates->end());
    std::vector<unsigned> common;
    for (unsigned v : rd[0])
        if (rd[1].empty() || std::find(rd[1].begin(), rd[1].end(), v) != rd[1].end())
            common.push_back(v);
    if (rd[0].empty())
        common = rd[1];
    *rate = common.size() == 1 ? common[0] : 0;
}

static Role role_for(const std::string &subname, int sub)
{
    std::string l;
    for (char c : subname)
        l += (char)tolower((unsigned char)c);
    if (l.find("synth") != std::string::npos) return Role::Synth;
    if (l.find("din") != std::string::npos) return Role::Din;
    if (l.find(" cv") != std::string::npos || l.find("cv") == 0) return Role::Cv;
    return (Role)(sub < 3 ? sub : 0);
}

static void rawmidi_ports(Board &b)
{
    snd_ctl_t *ctl;
    std::string hw = "hw:" + std::to_string(b.card);
    if (snd_ctl_open(&ctl, hw.c_str(), SND_CTL_NONBLOCK) < 0)
        return;
    snd_rawmidi_info_t *ri;
    snd_rawmidi_info_alloca(&ri);
    int dev = -1;
    while (snd_ctl_rawmidi_next_device(ctl, &dev) >= 0 && dev >= 0) {
        for (int sub = 0; sub < 16; sub++) {
            snd_rawmidi_info_set_device(ri, (unsigned)dev);
            snd_rawmidi_info_set_subdevice(ri, sub);
            snd_rawmidi_info_set_stream(ri, SND_RAWMIDI_STREAM_OUTPUT);
            if (snd_ctl_rawmidi_info(ctl, ri) < 0) {
                snd_rawmidi_info_set_stream(ri, SND_RAWMIDI_STREAM_INPUT);
                if (snd_ctl_rawmidi_info(ctl, ri) < 0)
                    break;
            }
            if ((unsigned)sub >= snd_rawmidi_info_get_subdevices_count(ri))
                break;
            MidiPortInfo p;
            p.card = b.card;
            p.rawmidi_device = dev;
            p.subdevice = sub;
            p.name = snd_rawmidi_info_get_subdevice_name(ri);
            p.role = role_for(p.name, sub);
            b.midi.push_back(p);
        }
        break; // the expander has one rawmidi device
    }
    snd_ctl_close(ctl);
}

// Sequencer ports of the card's kernel client (snd-seq-midi), in port order = cable order.
static void seq_ports(std::vector<Board> &boards)
{
    snd_seq_t *seq;
    if (snd_seq_open(&seq, "default", SND_SEQ_OPEN_DUPLEX, SND_SEQ_NONBLOCK) < 0)
        return;
    snd_seq_client_info_t *ci;
    snd_seq_port_info_t *pi;
    snd_seq_client_info_alloca(&ci);
    snd_seq_port_info_alloca(&pi);
    snd_seq_client_info_set_client(ci, -1);
    while (snd_seq_query_next_client(seq, ci) >= 0) {
        int card = snd_seq_client_info_get_card(ci);
        int client = snd_seq_client_info_get_client(ci);
        for (auto &b : boards) {
            if (b.card != card)
                continue;
            snd_seq_port_info_set_client(pi, client);
            snd_seq_port_info_set_port(pi, -1);
            while (snd_seq_query_next_port(seq, pi) >= 0) {
                int port = snd_seq_port_info_get_port(pi);
                // snd-seq-midi: port N = rawmidi subdevice N (of rawmidi device 0)
                for (auto &m : b.midi)
                    if (m.subdevice == port) {
                        m.seq_client = client;
                        m.seq_port = port;
                    }
            }
        }
    }
    snd_seq_close(seq);
}

std::vector<Board> discover()
{
    std::vector<Board> out;
    amyx_card cards[32];
    int n = amyx_card_list(cards, 32);
    for (int i = 0; i < n; i++) {
        const amyx_card &c = cards[i];
        if (!c.is_amyboard)
            continue;
        Board b;
        b.card = c.index;
        b.id = c.id;
        b.name = c.name;
        b.serial = c.usb_serial;
        b.usb_product = c.usb_product;
        b.usb_manufacturer = c.usb_manufacturer;
        b.vid = c.usb_vid;
        b.pid = c.usb_pid;
        b.bcd = c.usb_bcd;
        b.expander = c.usb_vid == kUsbVendor && c.usb_pid == kExpanderProduct;
        char link[PATH_MAX];
        std::string dev = "/sys/class/sound/card" + std::to_string(c.index) + "/device/..";
        if (realpath(dev.c_str(), link)) {
            const char *s = strrchr(link, '/');
            b.usb_path = s ? s + 1 : link;
        }
        std::string base = "/proc/asound/card" + std::to_string(c.index);
        b.pcm_playback = access((base + "/pcm0p").c_str(), F_OK) == 0;
        b.pcm_capture = access((base + "/pcm0c").c_str(), F_OK) == 0;
        stream_channels(c.index, &b.max_out_channels, &b.max_in_channels, &b.rates, &b.rate);
        rawmidi_ports(b);
        std::sort(b.midi.begin(), b.midi.end(),
                  [](const MidiPortInfo &x, const MidiPortInfo &y) { return (int)x.role < (int)y.role; });
        out.push_back(b);
    }
    seq_ports(out);
    return out;
}

static bool matches(const Board &b, const std::string &sel)
{
    if (sel.empty())
        return true;
    if (b.serial == sel || b.id == sel || std::to_string(b.card) == sel)
        return true;
    return sel.size() >= 4 && b.serial.compare(0, sel.size(), sel) == 0;
}

std::optional<Board> find_board(const std::string &sel)
{
    std::vector<Board> all = discover();
    std::optional<Board> hit;
    for (auto &b : all)
        if (matches(b, sel)) {
            if (hit && !sel.empty() && hit->serial != b.serial)
                throw Error("board selector '" + sel + "' is ambiguous");
            if (!hit)
                hit = b;
        }
    return hit;
}

Board wait_for_board(const std::string &sel, std::chrono::milliseconds timeout, bool need_midi)
{
    auto end = std::chrono::steady_clock::now() + timeout;
    for (;;) {
        for (auto &b : discover())
            if (matches(b, sel) && b.pcm_playback && b.pcm_capture &&
                (!need_midi || (b.midi.size() >= 3 && (b.midi[0].seq_client >= 0 || access("/dev/snd/seq", F_OK) != 0))))
                return b;
        if (std::chrono::steady_clock::now() >= end)
            throw Timeout("no AMYboard" + (sel.empty() ? std::string() : " '" + sel + "'") + " appeared within " +
                          std::to_string(timeout.count()) + " ms");
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
    }
}

} // namespace amyx
