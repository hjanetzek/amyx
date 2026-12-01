// libamyx: the C API (include/amyx/amyx_c.h) over amyx::Control
#include "amyx/amyx_c.h"

#include <cstring>
#include <string>

#include "amyx/amyx.hpp"

struct amyx_ctl {
    amyx::MidiPort port;
    amyx::Control *ctl = nullptr;
    std::string desc;
    ~amyx_ctl() { delete ctl; }
};

static void put(char *out, size_t outlen, const std::string &s)
{
    if (!out || !outlen)
        return;
    size_t n = s.size() < outlen - 1 ? s.size() : outlen - 1;
    memcpy(out, s.data(), n);
    out[n] = 0;
}

extern "C" amyx_ctl *amyx_ctl_open(const char *sel, char *err, size_t errlen)
{
    amyx_ctl *c = nullptr;
    try {
        auto b = amyx::find_board(sel ? sel : "");
        if (!b) {
            put(err, errlen, "no AMYboard found");
            return nullptr;
        }
        c = new amyx_ctl;
        c->port.open(*b, amyx::Role::Synth);
        c->ctl = new amyx::Control(c->port);
        c->desc = c->port.description();
        put(err, errlen, "");
        return c;
    } catch (const std::exception &e) {
        put(err, errlen, e.what());
        delete c;
        return nullptr;
    }
}

extern "C" void amyx_ctl_close(amyx_ctl *c) { delete c; }

extern "C" long amyx_ctl_request(amyx_ctl *c, char cmd, const char *args, int timeout_ms, char *out, size_t outlen)
{
    if (!c || !c->ctl)
        return AMYX_C_ERROR;
    try {
        std::string r = c->ctl->request(cmd, args ? args : "", std::chrono::milliseconds(timeout_ms > 0 ? timeout_ms : 1000));
        put(out, outlen, r);
        return (long)r.size();
    } catch (const amyx::Timeout &e) {
        put(out, outlen, e.what());
        return AMYX_C_TIMEOUT;
    } catch (const std::exception &e) {
        put(out, outlen, e.what());
        return AMYX_C_ERROR;
    }
}

extern "C" int amyx_ctl_send(amyx_ctl *c, const uint8_t *data, size_t len)
{
    if (!c)
        return AMYX_C_ERROR;
    try {
        c->port.send(data, len);
        return 0;
    } catch (const std::exception &) {
        return AMYX_C_ERROR;
    }
}

extern "C" const char *amyx_ctl_description(amyx_ctl *c) { return c ? c->desc.c_str() : ""; }

extern "C" int amyx_ctl_uses_request_ids(amyx_ctl *c) { return c && c->ctl && c->ctl->uses_request_ids() ? 1 : 0; }
