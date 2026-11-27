/* amyx_card.h - locate AMYboard ALSA cards without opening any device node.
 *
 * Detection reads only sysfs/procfs (/sys/class/sound/cardN/...), so it is safe
 * to run while another process owns the card. */
#ifndef AMYX_CARD_H
#define AMYX_CARD_H

#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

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

/* /proc/asound/card<card>/pcm0{p,c}/sub0/<file> (file = "status", "hw_params", "sw_params"). */
bool amyx_pcm_proc_read(int card, bool playback, const char *file, char *buf, size_t len);
/* Same, compacted to one line "key=value key=value ...". */
bool amyx_pcm_proc_compact(int card, bool playback, const char *file, char *out, size_t len);
/* Parse status: returns false if closed/unavailable. Reading resets the
 * kernel's avail_max, so periodic sampling gives the max since the last read. */
typedef struct {
    long avail, avail_max, delay, hw_ptr, appl_ptr;
    bool running;
} amyx_pcm_status;
bool amyx_pcm_status_read(int card, bool playback, amyx_pcm_status *st);
/* buffer_size from hw_params, or 0 */
long amyx_pcm_buffer_size(int card, bool playback);

/* Wait up to wait_ms for the substream's owner_pid to be a thread of this
 * process. Proves the stream really opened the card's hw device. */
bool amyx_pcm_check_owner(int card, bool playback, int wait_ms, char *err, size_t errlen);

#ifdef __cplusplus
}
#endif

#endif
