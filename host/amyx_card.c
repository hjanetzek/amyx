/* amyx_card.c - see amyx_card.h */
#include "amyx_card.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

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
