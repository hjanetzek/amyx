/* amyx_midi.h - minimal ALSA rawmidi wrapper for the AMYboard's USB-MIDI cables.
 *
 * snd-usb-audio exposes each USB-MIDI cable as a subdevice of rawmidi device 0
 * on the card: hw:CARD=AMYboard,0,<cable> (0 = Synth, 1 = DIN, 2 = CV once the
 * firmware has 3 cables). Ports are opened non-blocking; the caller polls
 * from its own thread with amyx_midi_poll(). */
#ifndef AMYX_MIDI_H
#define AMYX_MIDI_H

#include <alsa/asoundlib.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

enum { AMYX_MIDI_IN = 1, AMYX_MIDI_OUT = 2 };

typedef struct {
    snd_rawmidi_t *in, *out;
    int card, device, sub;
    char alsa_name[64]; /* "hw:<card>,<device>,<sub>" */
    char sub_name[64];  /* subdevice name from the driver (may be empty) */
} amyx_midi;

typedef void (*amyx_midi_rx_cb)(void *user, const uint8_t *data, size_t len);

/* Open card/device/subdevice for AMYX_MIDI_IN and/or AMYX_MIDI_OUT.
 * Returns 0 or a negative errno (e.g. -EBUSY if another client has it). */
int amyx_midi_open(amyx_midi *m, int card, int device, int sub, int dirs);

/* Find the subdevice of `device` on `card` whose name contains `name`
 * (case-insensitive) and open it. Returns 0, -ENOENT or a negative errno. */
int amyx_midi_open_by_name(amyx_midi *m, int card, int device, const char *name, int dirs);

/* Write all bytes (polls while the kernel buffer is full, up to timeout_ms
 * total) and drain. Returns bytes written or a negative errno. */
long amyx_midi_send(amyx_midi *m, const uint8_t *data, size_t len, int timeout_ms);

/* Wait up to timeout_ms for input; deliver everything available to cb.
 * Returns bytes delivered (0 on timeout) or a negative errno. */
long amyx_midi_poll(amyx_midi *m, int timeout_ms, amyx_midi_rx_cb cb, void *user);

void amyx_midi_close(amyx_midi *m);

#ifdef __cplusplus
}
#endif

#endif
