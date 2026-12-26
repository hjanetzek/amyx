// dsp_host_svc.h -- API v10 host services on the board (dsp_host_svc.c). Not part of any API.
#ifndef AMYX_DSP_HOST_SVC_H
#define AMYX_DSP_HOST_SVC_H

#include <stddef.h>
#include <stdint.h>
#include "amyx_dsp.h"

#define DSP_SHARED_MAX 16   // shared blocks (keys) at once

typedef struct {
    amyx_dsp_host_t t;               // t.ctx = this
    int slot;                        // for the log (-1: a scratch instance)
    char status[AMYX_DSP_STATUS_MAX];
    uint16_t refs[DSP_SHARED_MAX];   // references this instance holds per shared entry
} dsp_hsvc_t;

void dsp_svc_init(void);
// (re)opens the table for an instance: drops what it held, clears the status
const amyx_dsp_host_t *dsp_svc_open(dsp_hsvc_t *h, int slot);
void dsp_svc_release(dsp_hsvc_t *h);   // drops every reference (unload, re-init)
void dsp_svc_status(dsp_hsvc_t *h, char *out, size_t len);
unsigned dsp_svc_shared(size_t *bytes);   // blocks in use, their bytes

#endif
