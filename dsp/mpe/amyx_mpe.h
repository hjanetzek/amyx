/* amyx_mpe.h -- MIDI (and MPE) -> the API v9 per-note events (amyx_dsp.h: note_on_ex, note_off_ex,
 * note_expr), for every host: the board's slot forwarding, the LV2 wrapper, the host harness. A
 * plugin never sees MPE. Plain C99, no allocation; one amyx_mpe_t per plugin instance (~0.5 KB).
 *
 * MPE (MIDI Polyphonic Expression 1.0):
 *   - zones from the MPE Configuration Message (RPN 6 on channel 1 = lower zone, 16 = upper zone;
 *     the data entry MSB = the number of member channels, 0 = no zone). Before any MCM: a lower
 *     zone with 15 members (master channel 1, members 2..16).
 *   - member channels: pitch bend -> TUNING of that channel's notes (+-48 semitones, or what RPN 0
 *     on a member channel sets for its zone), channel pressure -> PRESSURE, CC 74 -> BRIGHTNESS
 *     (0..1); a note starting on a member channel gets the channel's current values.
 *   - master channels and channels outside the zones (any channel when mpe is off): their notes
 *     are ordinary voices; pitch bend -> the global bend (out->bend, normalized: the host scales it
 *     by its own bend range, as before), channel pressure -> PRESSURE of every voice (note_id -1),
 *     CCs -> out->midi as before.
 *   - poly aftertouch (any channel) -> PRESSURE of that key's note.
 *   - CC 120/123 (any channel) -> out->all_off, and the note table is cleared.
 * So the default is harmless for plain keyboards: notes on any channel play; only bend/pressure/
 * CC 74 on channels 2..16 become per-note expression.
 * With mpe = 0 there are no zones (the MCM is ignored): plain MIDI with synthesized note ids.
 * note_cc (plugins with AMYX_DSP_FLAG_NOTE_CC: amyx_mpe_init_for): the CCs other than the ones
 * kept here (amyx_mpe_cc_kept: bank, data entry/RPN/NRPN, sustain, channel mode, member CC 74)
 * become note_expr kinds AMYX_DSP_NOTE_EXPR_CC_BASE + cc (value / 127): a member channel's per
 * note, the others' with note_id -1; they then don't reach out->midi.
 * The member channels' bend range: 48 by default, amyx_mpe_set_bend_range() (the hosts' MPE
 * bend range setting) sets every member's; an RPN 0 on a member overrides its zone's until then.
 * Note ids are 0, 1, 2, ... (never reused while the table runs; wrap at 2^31).
 * SPDX-License-Identifier: MIT */
#ifndef AMYX_MPE_H
#define AMYX_MPE_H

#include <stdint.h>
#include "amyx_dsp.h"

#ifdef __cplusplus
extern "C" {
#endif

#define AMYX_MPE_MAX_NOTES 32   /* sounding notes tracked (the oldest is forgotten beyond) */
#define AMYX_MPE_CC_MEM 8       /* per-note CCs remembered per member channel (initial values) */

typedef struct {
    void *ctx;
    void (*note_on)(void *ctx, const amyx_dsp_note_t *n);
    void (*note_off)(void *ctx, const amyx_dsp_note_t *n);
    void (*expr)(void *ctx, int32_t note_id, uint32_t expr, float value);
    void (*bend)(void *ctx, float norm);                 /* global bend, -1..1 (x the host's range) */
    void (*all_off)(void *ctx);
    void (*midi)(void *ctx, const uint8_t *msg, uint32_t len);   /* everything else */
} amyx_mpe_out_t;

typedef struct {
    int32_t id;
    uint32_t age;
    uint8_t key, ch, used;
} amyx_mpe_note_t;

typedef struct amyx_mpe_s {
    uint8_t mpe;                    /* 1: zones (MCM; default lower zone, 15 members); 0: plain MIDI */
    uint8_t lower, upper;           /* member channels of the lower/upper zone (0 = no zone) */
    uint8_t rpn_msb[16], rpn_lsb[16], rpn_sel[16];
    uint8_t data_msb[16];
    float range[16];                /* member channels: pitch bend range, semitones */
    uint16_t bend[16];
    uint8_t press[16], cc74[16], has74[16];
    amyx_mpe_note_t notes[AMYX_MPE_MAX_NOTES];
    int32_t next_id;
    uint32_t clock;
    uint8_t note_cc;                /* the plugin takes per-note CCs (AMYX_DSP_FLAG_NOTE_CC) */
    /* note_cc: the last values of up to AMYX_MPE_CC_MEM per-note CCs per member channel (the
     * most recently used numbers), delivered to a note starting on that channel right after its
     * note-on (MPE: a voice's initial values come before its note-on); reset by CC 121 and MCM */
    uint8_t cc_num[16][AMYX_MPE_CC_MEM], cc_val[16][AMYX_MPE_CC_MEM], cc_n[16];
    float bend_range;               /* the host's member bend range (amyx_mpe_set_bend_range) */
} amyx_mpe_t;

void amyx_mpe_init(amyx_mpe_t *m, int mpe);
/* amyx_mpe_init + the plugin's options (note_cc from AMYX_DSP_FLAG_NOTE_CC) and a member bend range */
void amyx_mpe_init_for(amyx_mpe_t *m, int mpe, const amyx_dsp_plugin_t *p, float bend_range);
/* every member channel's bend range (semitones); overrides earlier RPN 0 */
void amyx_mpe_set_bend_range(amyx_mpe_t *m, float semitones);
/* 1: a CC the translator keeps as before (never a per-note CC kind) */
int amyx_mpe_cc_kept(int cc, int member);
/* one MIDI message (status byte first; running status is not supported) */
void amyx_mpe_midi(amyx_mpe_t *m, const uint8_t *msg, uint32_t len, const amyx_mpe_out_t *out);
/* 0 = an ordinary channel (master, outside the zones, mpe off), 1 = a member channel (ch 0..15) */
int amyx_mpe_is_member(const amyx_mpe_t *m, int ch);

#ifdef __cplusplus
}
#endif
#endif
