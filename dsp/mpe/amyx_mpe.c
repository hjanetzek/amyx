/* amyx_mpe.c -- MIDI/MPE -> per-note events (amyx_mpe.h). SPDX-License-Identifier: MIT */
#include "amyx_mpe.h"

#include <string.h>

#define MEMBER_RANGE 48.0f   /* MPE: the default pitch bend range of member channels */

static void zones_reset_ranges(amyx_mpe_t *m)
{
    for (int c = 0; c < 16; c++)
        m->range[c] = m->bend_range;
}

void amyx_mpe_set_bend_range(amyx_mpe_t *m, float semitones)
{
    m->bend_range = semitones;
    zones_reset_ranges(m);
}

int amyx_mpe_cc_kept(int cc, int member)
{
    return cc == 0 || cc == 32 || cc == 6 || cc == 38 || (cc >= 96 && cc <= 101) || cc == 64 || cc >= 120 ||
           (member && cc == 74);
}

void amyx_mpe_init_for(amyx_mpe_t *m, int mpe, const amyx_dsp_plugin_t *p, float bend_range)
{
    amyx_mpe_init(m, mpe);
    m->note_cc = p && p->api_version >= 9 && (p->flags & AMYX_DSP_FLAG_NOTE_CC) ? 1 : 0;
    amyx_mpe_set_bend_range(m, bend_range);
}

void amyx_mpe_init(amyx_mpe_t *m, int mpe)
{
    memset(m, 0, sizeof *m);
    m->mpe = mpe ? 1 : 0;
    m->lower = m->mpe ? 15 : 0;
    m->upper = 0;
    m->bend_range = MEMBER_RANGE;
    for (int c = 0; c < 16; c++) {
        m->rpn_msb[c] = m->rpn_lsb[c] = 127;
        m->bend[c] = 8192;
    }
    zones_reset_ranges(m);
}

int amyx_mpe_is_member(const amyx_mpe_t *m, int ch)
{
    if (!m->mpe)
        return 0;
    if (m->lower && ch >= 1 && ch <= m->lower)
        return 1;
    if (m->upper && ch <= 14 && ch >= 15 - m->upper)
        return 1;
    return 0;
}

static float bend_norm(uint16_t v) { return ((float)v - 8192.0f) / 8192.0f; }

static amyx_mpe_note_t *find(amyx_mpe_t *m, uint8_t ch, uint8_t key)
{
    for (int i = 0; i < AMYX_MPE_MAX_NOTES; i++)
        if (m->notes[i].used && m->notes[i].ch == ch && m->notes[i].key == key)
            return &m->notes[i];
    return 0;
}

static void note_off(amyx_mpe_note_t *n, float rel, const amyx_mpe_out_t *o)
{
    amyx_dsp_note_t e = { n->id, n->key, n->ch, rel };
    n->used = 0;
    if (o->note_off)
        o->note_off(o->ctx, &e);
}

static void per_note(const amyx_mpe_t *m, const amyx_mpe_note_t *n, int what, const amyx_mpe_out_t *o)
{   /* a member channel's state -> the note: what = 1 tuning, 2 pressure, 4 brightness */
    if (!o->expr)
        return;
    int c = n->ch;
    if (what & 1)
        o->expr(o->ctx, n->id, AMYX_DSP_NOTE_EXPR_TUNING, bend_norm(m->bend[c]) * m->range[c]);
    if (what & 2)
        o->expr(o->ctx, n->id, AMYX_DSP_NOTE_EXPR_PRESSURE, (float)m->press[c] / 127.0f);
    if (what & 4)
        o->expr(o->ctx, n->id, AMYX_DSP_NOTE_EXPR_BRIGHTNESS, (float)m->cc74[c] / 127.0f);
}

static void channel_expr(const amyx_mpe_t *m, int c, int what, const amyx_mpe_out_t *o)
{
    for (int i = 0; i < AMYX_MPE_MAX_NOTES; i++)
        if (m->notes[i].used && m->notes[i].ch == c)
            per_note(m, &m->notes[i], what, o);
}

/* note_cc: a member channel's last value of a per-note CC (the most recent AMYX_MPE_CC_MEM numbers) */
static void cc_remember(amyx_mpe_t *m, int c, uint8_t num, uint8_t val)
{
    int n = m->cc_n[c], k;
    for (k = 0; k < n && m->cc_num[c][k] != num; k++) {
    }
    if (k == n) {   /* new: append, or drop the least recently used (index 0) */
        if (n == AMYX_MPE_CC_MEM) {
            for (int j = 1; j < n; j++) {
                m->cc_num[c][j - 1] = m->cc_num[c][j];
                m->cc_val[c][j - 1] = m->cc_val[c][j];
            }
            k = n - 1;
        } else {
            m->cc_n[c] = (uint8_t)++n;
        }
    } else {        /* known: move to the end (most recent) */
        for (int j = k + 1; j < n; j++) {
            m->cc_num[c][j - 1] = m->cc_num[c][j];
            m->cc_val[c][j - 1] = m->cc_val[c][j];
        }
        k = n - 1;
    }
    m->cc_num[c][k] = num;
    m->cc_val[c][k] = val;
}

static void mcm(amyx_mpe_t *m, int c, int members)
{
    for (int k = 0; k < 16; k++)   /* the remembered per-note CCs start over */
        m->cc_n[k] = 0;   /* MPE Configuration Message: zones never overlap (the other zone shrinks) */
    if (members > 15)
        members = 15;
    if (c == 0) {
        m->lower = (uint8_t)members;
        if (m->lower + m->upper > 14)
            m->upper = (uint8_t)(m->lower >= 14 ? 0 : 14 - m->lower);
    } else {
        m->upper = (uint8_t)members;
        if (m->lower + m->upper > 14)
            m->lower = (uint8_t)(m->upper >= 14 ? 0 : 14 - m->upper);
    }
    zones_reset_ranges(m);
}

static void rpn_data(amyx_mpe_t *m, int c, int lsb_cents, const amyx_mpe_out_t *o)
{
    (void)o;
    if (m->rpn_sel[c] != 1)
        return;
    if (m->rpn_msb[c] == 0 && m->rpn_lsb[c] == 6 && m->mpe && (c == 0 || c == 15) && lsb_cents < 0) {
        mcm(m, c, m->data_msb[c]);
    } else if (m->rpn_msb[c] == 0 && m->rpn_lsb[c] == 0 && amyx_mpe_is_member(m, c)) {
        /* pitch bend sensitivity of a member channel: applies to every member of its zone */
        float r = (float)m->data_msb[c] + (lsb_cents >= 0 ? (float)lsb_cents / 100.0f : 0.0f);
        int lo = c <= m->lower ? 1 : 15 - m->upper, hi = c <= m->lower ? m->lower : 14;
        for (int k = lo; k <= hi; k++)
            m->range[k] = r;
    }
}

void amyx_mpe_midi(amyx_mpe_t *m, const uint8_t *msg, uint32_t len, const amyx_mpe_out_t *o)
{
    if (len == 0)
        return;
    uint8_t st = msg[0];
    if (st < 0x80 || st >= 0xF0) {   /* system messages: as they are */
        if (o->midi)
            o->midi(o->ctx, msg, len);
        return;
    }
    int type = st & 0xF0, c = st & 0x0F;
    int member = amyx_mpe_is_member(m, c);
    if (type == 0x90 && len >= 3 && msg[2] > 0) {
        amyx_mpe_note_t *n = find(m, (uint8_t)c, msg[1]);
        if (n)   /* the same key again without a note-off: the old note ends */
            note_off(n, 0.5f, o);
        int k = 0;
        for (int i = 0; i < AMYX_MPE_MAX_NOTES; i++) {   /* a free entry, else the oldest */
            if (!m->notes[i].used) {
                k = i;
                break;
            }
            if (m->notes[i].age < m->notes[k].age)
                k = i;
        }
        n = &m->notes[k];
        n->used = 1;
        n->id = m->next_id;
        m->next_id = m->next_id == 0x7FFFFFFF ? 0 : m->next_id + 1;
        n->key = msg[1];
        n->ch = (uint8_t)c;
        n->age = m->clock++;
        amyx_dsp_note_t e = { n->id, n->key, n->ch, (float)msg[2] / 127.0f };
        if (o->note_on)
            o->note_on(o->ctx, &e);
        if (member) {   /* the channel's current state is the note's initial expression */
            per_note(m, n, (m->bend[c] != 8192 ? 1 : 0) | (m->press[c] ? 2 : 0) | (m->has74[c] ? 4 : 0), o);
            for (int k = 0; m->note_cc && o->expr && k < m->cc_n[c]; k++)
                o->expr(o->ctx, n->id, AMYX_DSP_NOTE_EXPR_CC_BASE + m->cc_num[c][k], (float)m->cc_val[c][k] / 127.0f);
        }
    } else if ((type == 0x80 || type == 0x90) && len >= 3) {
        amyx_mpe_note_t *n = find(m, (uint8_t)c, msg[1]);
        if (n)
            note_off(n, type == 0x80 && msg[2] > 0 ? (float)msg[2] / 127.0f : 0.5f, o);
    } else if (type == 0xE0 && len >= 3) {
        m->bend[c] = (uint16_t)(msg[2] << 7 | msg[1]);
        if (member)
            channel_expr(m, c, 1, o);
        else if (o->bend)
            o->bend(o->ctx, bend_norm(m->bend[c]));
    } else if (type == 0xD0 && len >= 2) {
        m->press[c] = msg[1];
        if (member)
            channel_expr(m, c, 2, o);
        else if (o->expr)
            o->expr(o->ctx, -1, AMYX_DSP_NOTE_EXPR_PRESSURE, (float)msg[1] / 127.0f);
    } else if (type == 0xA0 && len >= 3) {
        amyx_mpe_note_t *n = find(m, (uint8_t)c, msg[1]);
        if (n && o->expr)
            o->expr(o->ctx, n->id, AMYX_DSP_NOTE_EXPR_PRESSURE, (float)msg[2] / 127.0f);
    } else if (type == 0xB0 && len >= 3) {
        uint8_t num = msg[1], val = msg[2];
        if (num == 101) { m->rpn_msb[c] = val; m->rpn_sel[c] = 1; }
        else if (num == 100) { m->rpn_lsb[c] = val; m->rpn_sel[c] = 1; }
        else if (num == 99 || num == 98) m->rpn_sel[c] = 0;   /* NRPN: not ours */
        else if (num == 6) { m->data_msb[c] = val; rpn_data(m, c, -1, o); }
        else if (num == 38) rpn_data(m, c, val, o);
        if (num == 121)   /* reset all controllers: the remembered per-note CCs too */
            m->cc_n[c] = 0;
        if (num == 120 || num == 123) {
            for (int i = 0; i < AMYX_MPE_MAX_NOTES; i++)
                m->notes[i].used = 0;
            if (o->all_off)
                o->all_off(o->ctx);
            return;
        }
        if (num == 74 && member) {
            m->cc74[c] = val;
            m->has74[c] = 1;
            channel_expr(m, c, 4, o);
            return;
        }
        if (m->note_cc && !amyx_mpe_cc_kept(num, member)) {   /* per-note CCs: the channel's notes / every voice */
            if (o->expr) {
                uint32_t k = AMYX_DSP_NOTE_EXPR_CC_BASE + num;
                float v = (float)val / 127.0f;
                if (member) {
                    cc_remember(m, c, num, val);
                    for (int i = 0; i < AMYX_MPE_MAX_NOTES; i++)
                        if (m->notes[i].used && m->notes[i].ch == c)
                            o->expr(o->ctx, m->notes[i].id, k, v);
                } else {
                    o->expr(o->ctx, -1, k, v);
                }
            }
            return;
        }
        if (o->midi)
            o->midi(o->ctx, msg, len);
    } else if (o->midi) {
        o->midi(o->ctx, msg, len);
    }
}
