/* amyx_card.c - see amyx_card.h */
#include "amyx_card.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <sys/stat.h>
#include <time.h>

static bool read_line(const char *path, char *buf, size_t len)
{
    FILE *f = fopen(path, "r");
    if (!f)
        return false;
    bool ok = fgets(buf, (int)len, f) != NULL;
    fclose(f);
    if (!ok)
        return false;
    buf[strcspn(buf, "\r\n")] = 0;
    return true;
}

static unsigned read_hex(const char *path)
{
    char b[32];
    return read_line(path, b, sizeof b) ? (unsigned)strtoul(b, NULL, 16) : 0;
}

bool amyx_card_info(int index, amyx_card *c)
{
    char path[256];
    memset(c, 0, sizeof *c);
    c->index = index;
    snprintf(path, sizeof path, "/sys/class/sound/card%d/id", index);
    if (!read_line(path, c->id, sizeof c->id))
        return false;
    /* For snd-usb-audio, .../cardN/device is the USB interface; its parent is
     * the USB device that carries idVendor etc. */
    const char *base = "/sys/class/sound/card%d/device/../%s";
    snprintf(path, sizeof path, base, index, "idVendor");
    c->usb_vid = read_hex(path);
    if (c->usb_vid) {
        snprintf(path, sizeof path, base, index, "idProduct");
        c->usb_pid = read_hex(path);
        snprintf(path, sizeof path, base, index, "bcdDevice");
        c->usb_bcd = read_hex(path);
        snprintf(path, sizeof path, base, index, "product");
        read_line(path, c->usb_product, sizeof c->usb_product);
        snprintf(path, sizeof path, base, index, "manufacturer");
        read_line(path, c->usb_manufacturer, sizeof c->usb_manufacturer);
        snprintf(path, sizeof path, base, index, "serial");
        read_line(path, c->usb_serial, sizeof c->usb_serial);
    }
    /* card name: " N [id       ]: driver - name" in /proc/asound/cards */
    FILE *f = fopen("/proc/asound/cards", "r");
    if (f) {
        char line[256];
        while (fgets(line, sizeof line, f)) {
            char *end;
            long n = strtol(line, &end, 10);
            if (end == line || n != index || *end != ' ')
                continue;
            char *dash = strstr(end, " - ");
            if (dash) {
                snprintf(c->name, sizeof c->name, "%s", dash + 3);
                c->name[strcspn(c->name, "\r\n")] = 0;
            }
            break;
        }
        fclose(f);
    }
    if (!c->name[0])
        snprintf(c->name, sizeof c->name, "%s", c->id);
    c->is_amyboard = strncasecmp(c->id, "AMYboard", 8) == 0 || c->usb_vid == AMYX_USB_VID;
    return true;
}

int amyx_card_list(amyx_card *out, int max)
{
    int n = 0;
    for (int i = 0; i < 32 && n < max; i++)
        if (amyx_card_info(i, &out[n]))
            n++;
    return n;
}

bool amyx_card_find(const char *sel, amyx_card *out)
{
    amyx_card cards[32];
    int n = amyx_card_list(cards, 32);
    for (int i = 0; i < n; i++) {
        if (sel) {
            char *end;
            long idx = strtol(sel, &end, 10);
            bool numeric = *sel && *end == 0;
            if ((numeric && idx == cards[i].index) || (!numeric && strcmp(sel, cards[i].id) == 0)) {
                *out = cards[i];
                return true;
            }
        } else if (cards[i].is_amyboard) {
            *out = cards[i];
            return true;
        }
    }
    return false;
}

bool amyx_pcm_proc_read(int card, bool playback, const char *file, char *buf, size_t len)
{
    char path[128];
    snprintf(path, sizeof path, "/proc/asound/card%d/pcm0%c/sub0/%s", card, playback ? 'p' : 'c', file);
    FILE *f = fopen(path, "r");
    if (!f)
        return false;
    size_t n = fread(buf, 1, len - 1, f);
    fclose(f);
    buf[n] = 0;
    return true;
}

bool amyx_pcm_proc_compact(int card, bool playback, const char *file, char *out, size_t len)
{
    char buf[2048];
    if (!amyx_pcm_proc_read(card, playback, file, buf, sizeof buf))
        return false;
    size_t o = 0;
    for (char *p = buf; *p && o + 2 < len; p++) {
        if (*p == '\n')
            out[o++] = ' ';
        else if (*p == ':' && p[1] == ' ') {
            out[o++] = '=';
            while (p[1] == ' ')
                p++;
        } else if (*p == ' ' && (p[1] == ' ' || p[1] == ':'))
            continue;
        else
            out[o++] = *p;
    }
    while (o && out[o - 1] == ' ')
        o--;
    out[o] = 0;
    return true;
}

static bool pid_is_ours(long pid)
{
    char p[64];
    struct stat st;
    snprintf(p, sizeof p, "/proc/self/task/%ld", pid);
    return pid > 0 && stat(p, &st) == 0;
}

bool amyx_pcm_check_owner(int card, bool playback, int wait_ms, char *err, size_t errlen)
{
    long pid = -1;
    char state[64] = "?";
    for (int t = 0; t <= wait_ms; t += 10) {
        char buf[1024];
        pid = -1;
        if (amyx_pcm_proc_read(card, playback, "status", buf, sizeof buf)) {
            char *s = strstr(buf, "state:");
            if (s) {
                s += 6;
                while (*s == ' ')
                    s++;
                snprintf(state, sizeof state, "%.*s", (int)strcspn(s, "\n"), s);
            } else
                snprintf(state, sizeof state, "%.*s", (int)strcspn(buf, "\n"), buf);
            char *o = strstr(buf, "owner_pid");
            o = o ? strchr(o, ':') : NULL;
            pid = o ? strtol(o + 1, NULL, 10) : 0;
        }
        if (pid_is_ours(pid))
            return true;
        struct timespec ts = {0, 10 * 1000 * 1000};
        nanosleep(&ts, NULL);
    }
    if (err && errlen)
        snprintf(err, errlen, "%s: /proc/asound/card%d/pcm0%c/sub0 is not opened by this process (owner_pid=%ld, state=%s) "
                 "- the backend did not open the card's hw device", playback ? "playback" : "recording", card,
                 playback ? 'p' : 'c', pid, state);
    return false;
}

static long field(const char *buf, const char *key)
{
    const char *p = strstr(buf, key);
    if (!p)
        return 0;
    p = strchr(p, ':');
    return p ? strtol(p + 1, NULL, 10) : 0;
}

bool amyx_pcm_status_read(int card, bool playback, amyx_pcm_status *st)
{
    char buf[1024];
    memset(st, 0, sizeof *st);
    if (!amyx_pcm_proc_read(card, playback, "status", buf, sizeof buf) || !strstr(buf, "state:"))
        return false;
    st->running = strstr(buf, "RUNNING") != NULL;
    st->avail = field(buf, "\navail ");
    if (!st->avail)
        st->avail = field(buf, "avail ");
    st->avail_max = field(buf, "avail_max");
    st->delay = field(buf, "delay");
    st->hw_ptr = field(buf, "hw_ptr");
    st->appl_ptr = field(buf, "appl_ptr");
    return true;
}

long amyx_pcm_buffer_size(int card, bool playback)
{
    char buf[1024];
    if (!amyx_pcm_proc_read(card, playback, "hw_params", buf, sizeof buf))
        return 0;
    return field(buf, "buffer_size");
}
