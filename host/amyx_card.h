/* amyx_card.h - locate AMYboard ALSA cards without opening any device node.
 *
 * Detection reads only sysfs/procfs (/sys/class/sound/cardN/...), so it is safe
 * to run while another process owns the card. */
#ifndef AMYX_CARD_H
#define AMYX_CARD_H

#include <stdbool.h>

#define AMYX_USB_VID 0xcaf0

typedef struct {
    int index;            /* ALSA card index (hw:N) */
    char id[64];          /* ALSA card id (hw:CARD=<id>), e.g. "AMYboard" */
    char name[96];        /* ALSA card name (from /proc/asound/cards), e.g. "AMYboard" */
    unsigned usb_vid;     /* 0 if not a USB card */
    unsigned usb_pid;
    unsigned usb_bcd;     /* bcdDevice */
    char usb_product[128];
    char usb_manufacturer[128];
    char usb_serial[128];
    bool is_amyboard;     /* id starts with "AMYboard" or USB VID == 0xcaf0 */
} amyx_card;

/* Fill info for ALSA card `index` from sysfs. Returns false if the card does not exist. */
bool amyx_card_info(int index, amyx_card *out);

/* Enumerate all ALSA cards (0..31) into out[]; returns the number found. */
int amyx_card_list(amyx_card *out, int max);

/* Find an AMYboard card. If `id_or_index` is non-NULL, it selects a card by
 * ALSA id (exact) or by numeric index, and the card need not look like an
 * AMYboard (explicit override). Otherwise the first card with is_amyboard is
 * returned. Returns false if nothing matches. */
bool amyx_card_find(const char *id_or_index, amyx_card *out);

#endif
