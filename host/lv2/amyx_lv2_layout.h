/* amyx_lv2_layout.h -- the LV2 port layout of an amyx_dsp plugin (4h), shared by the wrapper
 * (amyx_lv2.c, at run time) and the TTL generator (amyx-dsp lv2), so both always agree.
 * SPDX-License-Identifier: MIT
 *
 * Ports, in index order (stable as long as the plugin only appends params):
 *   1. one control input per input param, in param order -- except
 *      - "route": the LV2 wrapper always runs the plugin as an insert (stereo in -> stereo
 *        out), so route is fixed to the plugin's insert value and not a port
 *      - board-CV-only params (amyx_lv2_board_only): the wrapper has no CV inputs; the plugin
 *        keeps their default
 *   2. "midi_in": atom sequence (MIDI, time:Position), if the plugin takes notes, MIDI or tempo
 *   3. "in_l", "in_r": audio inputs, unless bus_in is AMYX_DSP_BUS_NONE (oscillators)
 *   4. "out_l", "out_r": audio outputs
 *   5. "bend_range": control input (semitones), if the plugin has pitch_bend
 *   6. one control output "mon_<name>" per output param (AMYX_DSP_PARAM_OUTPUT), in param order
 *   7. meters (computed by the wrapper): "mon_in_l", "mon_in_r" (with audio inputs),
 *      "mon_out_l", "mon_out_r": peak dBFS, -60..+6, 300 ms hold then 60 dB/s decay
 *   8. "latency": control output (lv2:reportsLatency), if latency > 0 or the plugin has the API
 *      v10 latency_now (the port then follows it)
 *   9. "cv_in_1", "cv_in_2": CV inputs (-1..1), unless the plugin declares AMYX_DSP_FLAG_NO_CV_IN;
 *      "cv_out_1", "cv_out_2": CV outputs (volts, -10..+10), only with AMYX_DSP_FLAG_CV_OUT (the
 *      board's two CV ins and outs; group "CV")
 *  10. "late" input params: input params that come after an output param in the descriptor (a
 *      plugin's outputs are its last params, so these are params appended in a later version,
 *      e.g. modal_res 1.2 note_mode): one control input each, in param order -- here, so every
 *      port of an older version keeps its index
 *  11. with cv_params (AMYX_LV2_CV_PARAMS, generator --cv-params): one control input per
 *      board-CV-only param (amyx_lv2_board_only, e.g. macro_osc cv1_dest/cv2_dest), in param
 *      order -- appended here, not at their descriptor position, so every other index is the
 *      same with and without them
 *  12. "mpe_bend_range": control input (semitones, 0..96, default 48), if the plugin has the API v9
 *      per-note events: the MPE member channels' bend range (an RPN 0 overrides it until the port
 *      changes); in the wrapper's Setup group with bend_range
 *  13. "status": control output (0/1), if the plugin has the API v10 init_ex: 1 while the plugin
 *      reports a status (amyx_dsp_host_t.status: "MISSING: ...", "loading 40%"; the text goes to
 *      the host's log)
 *
 * Variants (amyx_lv2_variant_t): further LV2 plugins from the same amyx plugin, in the same
 * bundle and binary (lv2_descriptor(1..)), each with its own URI (<base URI>_<suffix>), class and
 * name, optionally without audio inputs (no_audio_in), and with params fixed to a value (fixed:
 * "name=value,..."; set at instantiate, no port: like route). The same rules number a variant's
 * ports; the base plugin (variant NULL) is unaffected. A released URI's ports never change, so a
 * new arrangement is a new variant.
 */
#ifndef AMYX_LV2_LAYOUT_H
#define AMYX_LV2_LAYOUT_H

#include <ctype.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "amyx_dsp.h"

#define AMYX_LV2_MAX_PARAMS 256
#define AMYX_LV2_MAX_PORTS (AMYX_LV2_MAX_PARAMS + 32)
/* the cv_in ports are -1..1 (symmetric: hosts treat them as bipolar, 1.0 = full amount); the plugin
 * gets volts (amyx_dsp.h: +-5 V = full scale), port x AMYX_LV2_CV_IN_VOLTS */
#define AMYX_LV2_CV_IN_VOLTS 5.0f

typedef struct {
    const char *suffix;      /* URI and TTL name: <plugin>_<suffix> */
    const char *name;        /* doap:name ("" = derived as for the base plugin) */
    const char *lv2_class;   /* e.g. "lv2:InstrumentPlugin" ("" = as the base plugin) */
    int no_audio_in;         /* 1: no audio input ports (the plugin's inputs read silence) */
    const char *fixed;       /* "param=value,...": fixed, no port ("" = none) */
} amyx_lv2_variant_t;

/* the fixed value of param `name` in variant v (1, *val) or 0 */
static inline int amyx_lv2_fixed(const amyx_lv2_variant_t *v, const char *name, float *val)
{
    if (!v || !v->fixed)
        return 0;
    size_t n = strlen(name);
    for (const char *c = v->fixed; *c;) {
        const char *e = strchr(c, '=');
        if (!e)
            break;
        if ((size_t)(e - c) == n && !strncmp(c, name, n)) {
            if (val) {
                char *end;
                *val = strtof(e + 1, &end);
            }
            return 1;
        }
        const char *nx = strchr(e, ',');
        if (!nx)
            break;
        c = nx + 1;
    }
    return 0;
}

typedef struct {
    uint32_t n_ports;
    int32_t param_port[AMYX_LV2_MAX_PARAMS];   /* port of param i (input or output), -1 = none */
    int32_t route_param, route_value;          /* the fixed route (-1 = none) */
    int32_t midi_in, in_l, in_r, out_l, out_r, bend_range, mpe_bend_range;
    int32_t mon_in_l, mon_in_r, mon_out_l, mon_out_r, latency;
    int32_t cv_in[2], cv_out[2];
    int32_t status;
} amyx_lv2_layout_t;

static inline int amyx_lv2_has_midi(const amyx_dsp_plugin_t *p)
{
    return p->note_on || p->midi || p->tempo || p->pitch_bend || (p->api_version >= 9 && p->note_on_ex);
}

static inline int amyx_lv2_has_audio_in(const amyx_dsp_plugin_t *p)
{
    return !(p->bus_in & AMYX_DSP_BUS_NONE);
}

/* params that only mean something with the board's CV inputs (cv1_dest, cv2_dest): no port,
 * the plugin keeps the default. AMYX_DSP_PARAM_CV; the name rule cv<digit>_* is the fallback for
 * older plugins */
static inline int amyx_lv2_board_only(const amyx_dsp_param_t *q)
{
#ifdef AMYX_DSP_PARAM_CV
    if (q->flags & AMYX_DSP_PARAM_CV)
        return 1;
#endif
    return q->name && q->name[0] == 'c' && q->name[1] == 'v' && isdigit((unsigned char)q->name[2]) &&
           q->name[3] == '_';
}

/* the route value whose label contains "insert" (case-insensitive), else 0. mem: an
 * initialized instance (param_str may look at its state) */
static inline int32_t amyx_lv2_insert_route(const amyx_dsp_plugin_t *p, uint32_t ri, void *mem)
{
    const amyx_dsp_param_t *q = &p->params[ri];
    if (!p->param_str)
        return 0;
    for (int v = (int)q->min; v <= (int)q->max && v < 16; v++) {
        char buf[48] = "";
        p->param_str(mem, ri, (float)v, buf, sizeof buf);
        for (char *c = buf; *c; c++)
            *c = (char)tolower((unsigned char)*c);
        if (strstr(buf, "insert"))
            return v;
    }
    return 0;
}

/* mem: an initialized instance (for the insert route's label); cv_params: ports for the
 * board-CV-only params (after the CV ports) */
static inline void amyx_lv2_layout_v(const amyx_dsp_plugin_t *p, void *mem, int cv_params,
                                     const amyx_lv2_variant_t *var, amyx_lv2_layout_t *L)
{
    memset(L, 0, sizeof *L);
    const int audio_in = amyx_lv2_has_audio_in(p) && !(var && var->no_audio_in);
    L->route_param = -1;
    uint32_t k = 0;
    uint32_t first_out = p->num_params;   /* input params after the first output: "late" (group 10) */
    for (uint32_t i = 0; i < p->num_params; i++)
        if (p->params[i].flags & AMYX_DSP_PARAM_OUTPUT) {
            first_out = i;
            break;
        }
    for (uint32_t i = 0; i < p->num_params && i < AMYX_LV2_MAX_PARAMS; i++) {
        L->param_port[i] = -1;
        if ((p->params[i].flags & AMYX_DSP_PARAM_OUTPUT) || i > first_out)
            continue;
        if (!strcmp(p->params[i].name, "route")) {
            L->route_param = (int32_t)i;
            continue;
        }
        if (amyx_lv2_board_only(&p->params[i]) || amyx_lv2_fixed(var, p->params[i].name, NULL))
            continue;
        L->param_port[i] = (int32_t)k++;
    }
    L->midi_in = amyx_lv2_has_midi(p) ? (int32_t)k++ : -1;
    if (audio_in) {
        L->in_l = (int32_t)k++;
        L->in_r = (int32_t)k++;
    } else {
        L->in_l = L->in_r = -1;
    }
    L->out_l = (int32_t)k++;
    L->out_r = (int32_t)k++;
    L->bend_range = p->pitch_bend ? (int32_t)k++ : -1;
    for (uint32_t i = 0; i < p->num_params && i < AMYX_LV2_MAX_PARAMS; i++)
        if (p->params[i].flags & AMYX_DSP_PARAM_OUTPUT)
            L->param_port[i] = (int32_t)k++;
    if (audio_in) {
        L->mon_in_l = (int32_t)k++;
        L->mon_in_r = (int32_t)k++;
    } else {
        L->mon_in_l = L->mon_in_r = -1;
    }
    L->mon_out_l = (int32_t)k++;
    L->mon_out_r = (int32_t)k++;
    L->latency = p->latency || (p->api_version >= 10 && p->latency_now) ? (int32_t)k++ : -1;
    const int cv_in = !(p->flags & AMYX_DSP_FLAG_NO_CV_IN), cv_out = (p->flags & AMYX_DSP_FLAG_CV_OUT) != 0;
    L->cv_in[0] = cv_in ? (int32_t)k++ : -1;
    L->cv_in[1] = cv_in ? (int32_t)k++ : -1;
    L->cv_out[0] = cv_out ? (int32_t)k++ : -1;
    L->cv_out[1] = cv_out ? (int32_t)k++ : -1;
    for (uint32_t i = first_out + 1; i < p->num_params && i < AMYX_LV2_MAX_PARAMS; i++)
        if (!(p->params[i].flags & AMYX_DSP_PARAM_OUTPUT) && strcmp(p->params[i].name, "route") &&
            !amyx_lv2_board_only(&p->params[i]) && !amyx_lv2_fixed(var, p->params[i].name, NULL))
            L->param_port[i] = (int32_t)k++;
    for (uint32_t i = 0; cv_params && i < p->num_params && i < AMYX_LV2_MAX_PARAMS; i++)
        if (!(p->params[i].flags & AMYX_DSP_PARAM_OUTPUT) && strcmp(p->params[i].name, "route") &&
            amyx_lv2_board_only(&p->params[i]) && !amyx_lv2_fixed(var, p->params[i].name, NULL))
            L->param_port[i] = (int32_t)k++;
    L->mpe_bend_range = p->api_version >= 9 && p->note_on_ex ? (int32_t)k++ : -1;
    L->status = p->api_version >= 10 && p->init_ex ? (int32_t)k++ : -1;
    L->n_ports = k;
    L->route_value = L->route_param >= 0 ? amyx_lv2_insert_route(p, (uint32_t)L->route_param, mem) : 0;
}

static inline void amyx_lv2_layout(const amyx_dsp_plugin_t *p, void *mem, int cv_params, amyx_lv2_layout_t *L)
{
    amyx_lv2_layout_v(p, mem, cv_params, NULL, L);
}

#endif
