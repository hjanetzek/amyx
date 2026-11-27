/* amyx_rtmidi.h - C API over RtMidi (ALSA sequencer) with the same shape as
 * amyx_midi.h, as the alternative to rawmidi. Ports are selected by a name
 * substring (the ALSA card name, e.g. "AMYboard") plus an index among the
 * matching ports (= USB-MIDI cable / rawmidi subdevice order). */
#ifndef AMYX_RTMIDI_H
#define AMYX_RTMIDI_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct amyx_rtmidi amyx_rtmidi;
typedef void (*amyx_rtmidi_rx_cb)(void *user, const uint8_t *data, size_t len);

/* dirs: 1 = in, 2 = out (same values as AMYX_MIDI_IN/OUT). */
amyx_rtmidi *amyx_rtmidi_open(const char *match, int index, int dirs, char *err, size_t errlen);
const char *amyx_rtmidi_port_name(const amyx_rtmidi *m);
/* Splits data into complete MIDI messages and sends each. Returns bytes sent or <0. */
long amyx_rtmidi_send(amyx_rtmidi *m, const uint8_t *data, size_t len);
/* Wait up to timeout_ms; deliver each queued message to cb. Returns bytes delivered. */
long amyx_rtmidi_poll(amyx_rtmidi *m, int timeout_ms, amyx_rtmidi_rx_cb cb, void *user);
void amyx_rtmidi_close(amyx_rtmidi *m);
void amyx_rtmidi_list(void);

#ifdef __cplusplus
}
#endif
#endif
