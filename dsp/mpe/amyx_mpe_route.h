/* amyx_mpe_route.h -- the amyx convention for routing per-voice MPE sources (pressure, timbre,
 * per-note CCs) onto a voice's sound parameters, for every amyx synth that takes the API v9
 * per-note events (first: modal_res 1.5). Plain C99, header only, no state.
 *
 * Params (a plugin's names and labels, group "MPE" / "MPE CC1..3"):
 *   mpe_pressure_dest / mpe_pressure_amount   "Pressure To" / "Pressure Amt"
 *   mpe_timbre_dest / mpe_timbre_amount       "Timbre To" / "Timbre Amt"
 *   mpe_cc<n>_number / _dest / _amount        "CC<n> Number" / "CC<n> To" / "CC<n> Amt", n = 1..3
 * *_dest: enum amyx_mpe_dest (labels amyx_mpe_dest_label); *_amount: -1..1 (the sign inverts).
 *
 * Sources: pressure and the CCs are unipolar (0..1, rest at 0); timbre (MPE CC 74, BRIGHTNESS) is
 * bipolar around 0.5 (pass value - 0.5); a CV input is bipolar -1..1 (cv_in / 5 V, clamped; the
 * same destinations, e.g. modal_res 1.6's cv_in<k>_dest / _amount, global for every voice). Several sources on one destination add up (amount x
 * source), the plugin clamps the parameter afterwards.
 *
 * Destinations and their full-scale depth (a summed modulation S, amount 1 x source 1):
 *   Damping     S > 0: damping moves 0.85 x S of the way toward 0.995 (sustain); S < 0: toward 0
 *   Brightness  brightness + 0.5 x S
 *   Position    position + 0.5 x S
 *   Structure   structure + 0.5 x S
 *   Volume      a gain 0..1 per source: amount > 0 swells (source 0: 1 - amount, full: unity),
 *               amount < 0 attenuates (full source: 1 + amount); several multiply
 *   Bright+Pos  brightness + 0.9 x S, position + 0.15 x S (+-0.45 / +-0.075 for timbre: modal_res
 *               1.3's CC 74 mapping)
 * SPDX-License-Identifier: MIT */
#ifndef AMYX_MPE_ROUTE_H
#define AMYX_MPE_ROUTE_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

enum amyx_mpe_dest {
    AMYX_MPE_DEST_OFF = 0,
    AMYX_MPE_DEST_DAMPING,
    AMYX_MPE_DEST_BRIGHTNESS,
    AMYX_MPE_DEST_POSITION,
    AMYX_MPE_DEST_STRUCTURE,
    AMYX_MPE_DEST_VOLUME,
    AMYX_MPE_DEST_BRIGHT_POS,
    AMYX_MPE_DEST_N
};

#define AMYX_MPE_DEPTH_DAMPING 0.85f        /* of the way toward AMYX_MPE_DAMPING_MAX */
#define AMYX_MPE_DAMPING_MAX 0.995f
#define AMYX_MPE_DEPTH_PARAM 0.5f           /* brightness, position, structure */
#define AMYX_MPE_DEPTH_BP_BRIGHTNESS 0.9f
#define AMYX_MPE_DEPTH_BP_POSITION 0.15f

static inline const char *amyx_mpe_dest_label(int d)
{
    static const char *const l[AMYX_MPE_DEST_N] = {"Off", "Damping", "Brightness", "Position",
                                                   "Structure", "Volume", "Bright+Pos"};
    return d >= 0 && d < AMYX_MPE_DEST_N ? l[d] : "";
}

/* one voice's modulation: the summed S per destination (sum[]) and the Volume gain */
typedef struct {
    float sum[AMYX_MPE_DEST_N];
    float gain;
    uint8_t used;           /* bit d: destination d got a non-zero contribution */
} amyx_mpe_mod_t;

static inline void amyx_mpe_mod_init(amyx_mpe_mod_t *m)
{
    for (int d = 0; d < AMYX_MPE_DEST_N; d++)
        m->sum[d] = 0.0f;
    m->gain = 1.0f;
    m->used = 0;
}

/* one source: x = its value; kind AMYX_MPE_SRC_UNIPOLAR (0..1: pressure, CCs),
 * AMYX_MPE_SRC_BIPOLAR (value - 0.5: timbre) or AMYX_MPE_SRC_CV (-1..1) */
enum { AMYX_MPE_SRC_UNIPOLAR = 0, AMYX_MPE_SRC_BIPOLAR = 1, AMYX_MPE_SRC_CV = 2 };
static inline void amyx_mpe_mod_add(amyx_mpe_mod_t *m, int dest, float amount, float x, int kind)
{
    if (dest <= AMYX_MPE_DEST_OFF || dest >= AMYX_MPE_DEST_N || amount == 0.0f)
        return;
    if (dest == AMYX_MPE_DEST_VOLUME) {
        float u = kind == AMYX_MPE_SRC_BIPOLAR ? x + 0.5f : kind == AMYX_MPE_SRC_CV ? 0.5f * (x + 1.0f) : x;   /* 0..1 */
        float g = amount >= 0.0f ? 1.0f + amount * (u - 1.0f) : 1.0f + amount * u;
        m->gain *= g < 0.0f ? 0.0f : g;
        m->used |= (uint8_t)(1u << dest);
        return;
    }
    float c = amount * x;
    if (c == 0.0f)
        return;
    m->sum[dest] += c;
    m->used |= (uint8_t)(1u << dest);
}

/* the convention's Damping move (S = sum[AMYX_MPE_DEST_DAMPING]) */
static inline float amyx_mpe_damping(float damping, float s)
{
    if (s > 0.0f)
        return damping + (AMYX_MPE_DAMPING_MAX - damping) * AMYX_MPE_DEPTH_DAMPING * s;
    if (s < 0.0f)
        return damping + damping * AMYX_MPE_DEPTH_DAMPING * s;
    return damping;
}

#ifdef __cplusplus
}
#endif
#endif
