// amyx_rtmidi.cpp - see amyx_rtmidi.h
#include "amyx_rtmidi.h"

#include <RtMidi.h>

#include <chrono>
#include <cstdio>
#include <memory>
#include <string>
#include <thread>
#include <vector>

struct amyx_rtmidi {
    std::unique_ptr<RtMidiIn> in;
    std::unique_ptr<RtMidiOut> out;
    std::string name;
};

template <class T> static int find_port(T &m, const char *match, int index, std::string *name)
{
    int seen = 0;
    for (unsigned i = 0; i < m.getPortCount(); i++) {
        std::string n = m.getPortName(i);
        if (n.find(match) == std::string::npos)
            continue;
        if (seen++ == index) {
            *name = n;
            return (int)i;
        }
    }
    return -1;
}

extern "C" amyx_rtmidi *amyx_rtmidi_open(const char *match, int index, int dirs, char *err, size_t errlen)
{
    try {
        auto m = std::make_unique<amyx_rtmidi>();
        if (dirs & 1) {
            m->in = std::make_unique<RtMidiIn>(RtMidi::LINUX_ALSA, "amyx-test", 1000);
            int p = find_port(*m->in, match, index, &m->name);
            if (p < 0) {
                snprintf(err, errlen, "rtmidi: no input port #%d matching \"%s\"", index, match);
                return nullptr;
            }
            m->in->ignoreTypes(false, false, false); // deliver sysex, timing, active sensing
            m->in->openPort((unsigned)p, "amyx-test in");
        }
        if (dirs & 2) {
            m->out = std::make_unique<RtMidiOut>(RtMidi::LINUX_ALSA, "amyx-test");
            int p = find_port(*m->out, match, index, &m->name);
            if (p < 0) {
                snprintf(err, errlen, "rtmidi: no output port #%d matching \"%s\"", index, match);
                return nullptr;
            }
            m->out->openPort((unsigned)p, "amyx-test out");
        }
        return m.release();
    } catch (const RtMidiError &e) {
        snprintf(err, errlen, "rtmidi: %s", e.getMessage().c_str());
        return nullptr;
    }
}

extern "C" const char *amyx_rtmidi_port_name(const amyx_rtmidi *m)
{
    return m->name.c_str();
}

static size_t msg_len(const uint8_t *d, size_t left)
{
    uint8_t s = d[0];
    if (s == 0xf0) {
        size_t i = 1;
        while (i < left && d[i] != 0xf7)
            i++;
        return i < left ? i + 1 : left;
    }
    if (s >= 0xf8 || s == 0xf6 || s == 0xf4 || s == 0xf5)
        return 1;
    if (s == 0xf1 || s == 0xf3)
        return 2;
    if (s == 0xf2)
        return 3;
    if ((s & 0xf0) == 0xc0 || (s & 0xf0) == 0xd0)
        return 2;
    return 3;
}

extern "C" long amyx_rtmidi_send(amyx_rtmidi *m, const uint8_t *data, size_t len)
{
    if (!m->out)
        return -1;
    try {
        size_t i = 0;
        while (i < len) {
            if (data[i] < 0x80)
                return -2; // running status / stray data byte: not supported here
            size_t n = msg_len(data + i, len - i);
            if (n > len - i)
                n = len - i;
            m->out->sendMessage(data + i, n);
            i += n;
        }
        return (long)len;
    } catch (const RtMidiError &e) {
        fprintf(stderr, "rtmidi: %s\n", e.getMessage().c_str());
        return -3;
    }
}

extern "C" long amyx_rtmidi_poll(amyx_rtmidi *m, int timeout_ms, amyx_rtmidi_rx_cb cb, void *user)
{
    if (!m->in)
        return -1;
    auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
    std::vector<unsigned char> msg;
    long total = 0;
    for (;;) {
        m->in->getMessage(&msg);
        if (!msg.empty()) {
            cb(user, msg.data(), msg.size());
            total += (long)msg.size();
            continue;
        }
        if (total || std::chrono::steady_clock::now() >= end)
            return total;
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
}

extern "C" void amyx_rtmidi_close(amyx_rtmidi *m)
{
    delete m;
}

extern "C" void amyx_rtmidi_list(void)
{
    try {
        RtMidiIn in(RtMidi::LINUX_ALSA, "amyx-test-list");
        RtMidiOut out(RtMidi::LINUX_ALSA, "amyx-test-list");
        for (unsigned i = 0; i < in.getPortCount(); i++)
            printf("    in  %u \"%s\"\n", i, in.getPortName(i).c_str());
        for (unsigned i = 0; i < out.getPortCount(); i++)
            printf("    out %u \"%s\"\n", i, out.getPortName(i).c_str());
    } catch (const RtMidiError &e) {
        printf("    rtmidi: %s\n", e.getMessage().c_str());
    }
}
