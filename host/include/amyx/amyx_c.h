/* amyx_c.h -- a small C API over libamyx's SysEx control client (amyx::Control on the Synth
 * cable), for language bindings (the Python UI, tools/amyboard-usbif/ui, loads it with ctypes).
 * Same protocol and request ids as amyx::Control; several clients may share one board. */
#ifndef AMYX_C_H
#define AMYX_C_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct amyx_ctl amyx_ctl;

/* Opens the board's Synth cable (sel: "" = the first board, else as amyx::find_board).
 * NULL on failure, with the reason in err. */
amyx_ctl *amyx_ctl_open(const char *sel, char *err, size_t errlen);
void amyx_ctl_close(amyx_ctl *c);

/* One request: cmd + ASCII args, reply text into out (NUL-terminated, truncated to outlen).
 * Returns the full reply length, AMYX_C_TIMEOUT, or AMYX_C_ERROR (a '?' reply or another
 * failure; the message in out). */
enum { AMYX_C_TIMEOUT = -1, AMYX_C_ERROR = -2 };
long amyx_ctl_request(amyx_ctl *c, char cmd, const char *args, int timeout_ms, char *out, size_t outlen);

/* Raw MIDI bytes on the Synth cable (complete messages, e.g. note on/off). 0 or AMYX_C_ERROR. */
int amyx_ctl_send(amyx_ctl *c, const uint8_t *data, size_t len);

/* "seq 32:0 AMYboard Synth" etc. (static per handle) */
const char *amyx_ctl_description(amyx_ctl *c);

/* 1 once the board answered with request ids (expander/native firmware with caps "rid") */
int amyx_ctl_uses_request_ids(amyx_ctl *c);

#ifdef __cplusplus
}
#endif

#endif
