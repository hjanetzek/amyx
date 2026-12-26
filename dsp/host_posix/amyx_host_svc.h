// amyx_host_svc.h -- the API v10 host services (amyx_dsp_host_t) for POSIX hosts: the LV2 wrapper
// and the host harness (SlotHost). SPDX-License-Identifier: MIT
//
//   - files: read-only under a data root (default $AMYX_DATA_DIR, else
//     ${XDG_DATA_HOME:-~/.local/share}/amyx), paths checked (relative, no "..");
//   - shared blocks: one registry per process image (per LV2 .so, as the wrapper links this
//     statically with hidden symbols), a mutex + condition variable; the fill runs on the caller's
//     thread outside the lock, concurrent callers of the same key wait for it;
//   - per instance: the references it holds (released by amyx_hsvc_release), its last status;
//   - the audio-side check: a host marks its audio thread(s) (amyx_hsvc_audio_enter/leave);
//     a service called there fails (-1 / NULL / ignored) and counts in amyx_hsvc_violations().
#ifndef AMYX_HOST_SVC_H
#define AMYX_HOST_SVC_H

#include "amyx_dsp.h"

#ifdef __cplusplus
extern "C" {
#endif

#define AMYX_HSVC_ROOT_MAX 1024
#define AMYX_HSVC_LABEL_MAX 32

struct amyx_hsvc_ref;
typedef struct amyx_hsvc {
    amyx_dsp_host_t table;              // what the plugin gets (table.ctx = this)
    char root[AMYX_HSVC_ROOT_MAX];      // the data root, no trailing '/'
    char label[AMYX_HSVC_LABEL_MAX];    // for messages ("[label] ...")
    char status[AMYX_DSP_STATUS_MAX];   // the last status ("" = none); read with amyx_hsvc_status
    unsigned status_seq;                // incremented by every status() call
    void (*on_status)(void *user, const char *label, const char *text);   // NULL: stderr
    void *user;
    struct amyx_hsvc_ref *refs;         // the shared blocks this instance holds
    unsigned nrefs, caprefs;
} amyx_hsvc_t;

// root NULL or "": the default root (above). label: the instance's name for messages.
void amyx_hsvc_init(amyx_hsvc_t *h, const char *root, const char *label);
// the default data root into buf (as amyx_hsvc_init(NULL) uses)
void amyx_hsvc_default_root(char *buf, size_t len);
// drops every shared reference the instance still holds (when the host frees the instance)
void amyx_hsvc_release(amyx_hsvc_t *h);
// the last status, copied (thread-safe); returns status_seq
unsigned amyx_hsvc_status(amyx_hsvc_t *h, char *buf, size_t len);

// the calling thread runs audio (process, events, parts) between enter and leave (nestable)
void amyx_hsvc_audio_enter(void);
void amyx_hsvc_audio_leave(void);
// services called from a marked audio thread since the start of the process
unsigned long amyx_hsvc_violations(void);
// the shared registry: blocks and total bytes allocated now (tests)
unsigned amyx_hsvc_shared_count(size_t *bytes);

#ifdef __cplusplus
}
#endif
#endif
