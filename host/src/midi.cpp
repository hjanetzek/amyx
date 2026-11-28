// libamyx: MIDI ports by role (RtMidi on the ALSA sequencer, or ALSA rawmidi)
#include "amyx/amyx.hpp"

#include "amyx_midi.h"

#include <RtMidi.h>

#include <atomic>
#include <mutex>
#include <thread>
#include <utility>

namespace amyx {

const char *midi_api_name(MidiApi a)
{
    switch (a) {
    case MidiApi::Auto: return "auto";
    case MidiApi::Seq: return "seq";
    case MidiApi::RawMidi: return "rawmidi";
    }
    return "?";
}

struct MidiPort::Impl {
    MidiApi api = MidiApi::Auto;
    Role role = Role::Synth;
    std::string desc;
    bool open = false;
    std::unique_ptr<RtMidiIn> sin;
    std::unique_ptr<RtMidiOut> sout;
    amyx_midi raw{};
    bool raw_open = false;
    std::thread reader;
    std::atomic<bool> stop{false};
    MidiParser in_parser, out_parser;
    std::mutex send_mtx, lst_mtx;
    std::vector<std::pair<int, MidiFn>> listeners;
    int next_id = 1;

    void dispatch(const uint8_t *m, size_t n)
    {
        std::lock_guard<std::mutex> l(lst_mtx);
        for (auto &e : listeners)
            e.second(m, n);
    }

    static void seq_cb(double, std::vector<unsigned char> *msg, void *ud)
    {
        if (msg && !msg->empty())
            static_cast<Impl *>(ud)->dispatch(msg->data(), msg->size());
    }

    template <class T> static int find_seq(T &m, const MidiPortInfo &p)
    {
        // RtMidi ALSA port names end with " <client>:<port>"
        std::string suffix = " " + std::to_string(p.seq_client) + ":" + std::to_string(p.seq_port);
        for (unsigned i = 0; i < m.getPortCount(); i++) {
            std::string n = m.getPortName(i);
            if (n.size() >= suffix.size() && n.compare(n.size() - suffix.size(), suffix.size(), suffix) == 0)
                return (int)i;
        }
        return -1;
    }

    void open_seq(const MidiPortInfo &p, bool input, bool output)
    {
        if (p.seq_client < 0)
            throw Error("no ALSA sequencer port for " + p.name + " (kernel without CONFIG_SND_SEQUENCER / snd-seq-midi?)");
        try {
            if (input) {
                sin = std::make_unique<RtMidiIn>(RtMidi::LINUX_ALSA, "libamyx", 1000);
                int i = find_seq(*sin, p);
                if (i < 0)
                    throw Error("sequencer port " + std::to_string(p.seq_client) + ":" + std::to_string(p.seq_port) + " not found");
                sin->ignoreTypes(false, false, false);
                sin->setCallback(&Impl::seq_cb, this);
                sin->openPort((unsigned)i, std::string("libamyx ") + role_name(p.role) + " in");
            }
            if (output) {
                sout = std::make_unique<RtMidiOut>(RtMidi::LINUX_ALSA, "libamyx");
                int i = find_seq(*sout, p);
                if (i < 0)
                    throw Error("sequencer port " + std::to_string(p.seq_client) + ":" + std::to_string(p.seq_port) + " not found");
                sout->openPort((unsigned)i, std::string("libamyx ") + role_name(p.role) + " out");
            }
        } catch (const RtMidiError &e) {
            sin.reset();
            sout.reset();
            throw Error("rtmidi: " + e.getMessage());
        } catch (...) {
            sin.reset();
            sout.reset();
            throw;
        }
        api = MidiApi::Seq;
        desc = "seq " + std::to_string(p.seq_client) + ":" + std::to_string(p.seq_port) + " " + p.name;
    }

    void open_raw(const MidiPortInfo &p, bool input, bool output)
    {
        int dirs = (input ? AMYX_MIDI_IN : 0) | (output ? AMYX_MIDI_OUT : 0);
        int e = amyx_midi_open(&raw, p.card, p.rawmidi_device, p.subdevice, dirs);
        if (e < 0)
            throw Error("rawmidi " + p.rawmidi_name() + ": " + snd_strerror(e) +
                        (e == -EBUSY ? " (a sequencer client or another program holds it)" : ""));
        raw_open = true;
        api = MidiApi::RawMidi;
        desc = "rawmidi " + p.rawmidi_name() + " " + p.name;
        if (input) {
            stop = false;
            reader = std::thread([this] {
                while (!stop.load()) {
                    long n = amyx_midi_poll(&raw, 50, [](void *u, const uint8_t *d, size_t len) {
                        Impl *self = static_cast<Impl *>(u);
                        self->in_parser.feed(d, len, [self](const uint8_t *m, size_t k) { self->dispatch(m, k); });
                    }, this);
                    if (n < 0) // device gone (reboot / unplug): stop reading
                        break;
                }
            });
        }
    }
};

MidiPort::MidiPort() : d_(new Impl) {}
MidiPort::~MidiPort() { close(); }

void MidiPort::open(const Board &board, Role role, MidiApi api, bool input, bool output)
{
    close();
    const MidiPortInfo *p = board.port(role);
    if (!p)
        throw Error(std::string("board ") + board.id + " has no " + role_name(role) + " MIDI port");
    d_->role = role;
    if (api == MidiApi::Seq || (api == MidiApi::Auto && p->seq_client >= 0)) {
        try {
            d_->open_seq(*p, input, output);
        } catch (const Error &) {
            if (api == MidiApi::Seq)
                throw;
            d_->open_raw(*p, input, output);
        }
    } else {
        d_->open_raw(*p, input, output);
    }
    d_->open = true;
}

void MidiPort::close()
{
    if (!d_)
        return;
    d_->stop = true;
    if (d_->reader.joinable())
        d_->reader.join();
    if (d_->raw_open) {
        amyx_midi_close(&d_->raw);
        d_->raw_open = false;
    }
    if (d_->sin) {
        d_->sin->cancelCallback();
        d_->sin->closePort();
    }
    d_->sin.reset();
    d_->sout.reset();
    d_->open = false;
}

bool MidiPort::is_open() const { return d_->open; }
MidiApi MidiPort::api() const { return d_->api; }
Role MidiPort::role() const { return d_->role; }
std::string MidiPort::description() const { return d_->desc; }

void MidiPort::send(const uint8_t *data, size_t len)
{
    std::lock_guard<std::mutex> l(d_->send_mtx);
    if (!d_->open)
        throw Error("MidiPort::send: not open");
    if (d_->api == MidiApi::RawMidi) {
        long w = amyx_midi_send(&d_->raw, data, len, 2000);
        if (w < 0)
            throw Error(std::string("rawmidi send: ") + snd_strerror((int)w));
        return;
    }
    if (!d_->sout)
        throw Error("MidiPort::send: opened without output");
    try {
        d_->out_parser.feed(data, len, [this](const uint8_t *m, size_t k) { d_->sout->sendMessage(m, k); });
    } catch (const RtMidiError &e) {
        throw Error("rtmidi send: " + e.getMessage());
    }
}

static uint8_t ch_bits(int ch) { return (uint8_t)((ch < 1 ? 0 : ch > 16 ? 15 : ch - 1) & 0x0F); }

void MidiPort::note_on(int ch, int note, int vel) { send({(uint8_t)(0x90 | ch_bits(ch)), (uint8_t)(note & 0x7F), (uint8_t)(vel & 0x7F)}); }
void MidiPort::note_off(int ch, int note) { send({(uint8_t)(0x80 | ch_bits(ch)), (uint8_t)(note & 0x7F), 0}); }
void MidiPort::cc(int ch, int num, int value) { send({(uint8_t)(0xB0 | ch_bits(ch)), (uint8_t)(num & 0x7F), (uint8_t)(value & 0x7F)}); }
void MidiPort::pitch_bend(int ch, int value)
{
    int v = value + 8192;
    v = v < 0 ? 0 : v > 16383 ? 16383 : v;
    send({(uint8_t)(0xE0 | ch_bits(ch)), (uint8_t)(v & 0x7F), (uint8_t)(v >> 7)});
}

int MidiPort::add_listener(MidiFn fn)
{
    std::lock_guard<std::mutex> l(d_->lst_mtx);
    int id = d_->next_id++;
    d_->listeners.emplace_back(id, std::move(fn));
    return id;
}

void MidiPort::remove_listener(int id)
{
    std::lock_guard<std::mutex> l(d_->lst_mtx);
    for (auto it = d_->listeners.begin(); it != d_->listeners.end(); ++it)
        if (it->first == id) {
            d_->listeners.erase(it);
            return;
        }
}

} // namespace amyx
