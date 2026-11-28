// cv_midi.c -- AMYboard USB expander mode: MIDI <-> CV engine (Phase 3).
//
// Built only with -DAMYBOARD_EXPANDER=1. Plain C (ESP-IDF), no MicroPython APIs.
//
// Contexts:
//   cv_midi_rx_packet()   usb_midi task (core 0): cable-2 MIDI -> output values
//   cv_writer_task        core 0: the only GP8413 writer (I2C_NUM_0, addr 0x58);
//                         merges updates (latest value per channel wins) and
//                         runs timed pulses (clock, gate retrigger)
//   cv_in_task            core 0: woken by cv_read_task after each published
//                         ADS1015 pair (every 2 ms in expander mode) -> cable 2
//   cv_midi_render_out()  AMY render task (external_cv_render): non-blocking now
//
// Config text (tulip.cv_midi(), SysEx 'C' 'S'), ';'-separated entries:
//   oN=<src>[,key=val...]   N = 0 (CV out 1) or 1 (CV out 2)
//     src: off | pitch | gate | velocity | cc | pitchbend | aftertouch | clock
//     ch=0..16 (0 = omni)   prio=last|low|high   ref=<note at 0 V> (60)
//     bend=<semitones> (2)  v=<gate/clock volts> (5)  retrig=0|1 (1)
//     cc=<0..127>  cc14=0|1  lo=<volts> hi=<volts>  (cc range; defaults 0..10)
//     div=<clock ticks per pulse, 24 PPQN> (6)  pw=<pulse ms> (5)
//   iN=<mode>[,key=val...]  N = 0 (CV in 1) or 1 (CV in 2)
//     mode: off | cc | pitchbend | note | gate
//     ch=1..16 (1)  cc=<n> (74/75)  cc14=0|1  lo= hi= (volts for 0..max, -5..5)
//     ref=<note at 0 V> (60)  gatein=0|1|2 (note mode: 0 = send on change,
//     1/2 = gated by CV in 1/2 above thr)  thr=<V> (1)  hyst=<V> (0.2)
//     note=<gate note> (60)  rate=<max msgs/s> (200)
// Defaults: o0=pitch,ch=1; o1=gate,ch=1; i0=off; i1=off.

#include "py/mpconfig.h"

#if MICROPY_HW_ENABLE_USBDEV && defined(AMYBOARD_USB_EXPANDER)

#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/i2c.h"
#include "esp_task.h"
#include "esp_timer.h"
#include "nvs.h"
#include "tusb.h"
#include "usb_midi.h"
#include "usb_audio.h"
#include "cv_midi.h"

#define GP8413_ADDR 0x58

enum { SRC_OFF, SRC_PITCH, SRC_GATE, SRC_VELOCITY, SRC_CC, SRC_PITCHBEND, SRC_AFTERTOUCH, SRC_CLOCK, SRC_N };
static const char *const src_names[SRC_N] = { "off", "pitch", "gate", "velocity", "cc", "pitchbend", "aftertouch", "clock" };
enum { IN_OFF, IN_CC, IN_PITCHBEND, IN_NOTE, IN_GATE, IN_N };
static const char *const in_names[IN_N] = { "off", "cc", "pitchbend", "note", "gate" };
static const char *const prio_names[3] = { "last", "low", "high" };

typedef struct {
    uint8_t src, ch, prio, ref, retrig, cc, cc14, div, pw_ms;
    float bend, gate_v, lo, hi;
} out_cfg_t;

typedef struct {
    uint8_t mode, ch, cc, cc14, ref, gatein, note;
    uint16_t rate;
    float lo, hi, thr, hyst;
} in_cfg_t;

typedef struct {
    out_cfg_t out[2];
    in_cfg_t in[2];
} cfg_t;

static cfg_t cfg;
static cv_midi_stats_t cstats;

typedef struct {
    float gain, offset;   // actual = gain * nominal + offset
    uint8_t valid;
} cal_t;
static cal_t cal[2] = { { 1, 0, 0 }, { 1, 0, 0 } };

static void cfg_defaults(void) {
    memset(&cfg, 0, sizeof(cfg));
    for (int i = 0; i < 2; i++) {
        out_cfg_t *o = &cfg.out[i];
        o->ch = 1; o->prio = 0; o->ref = 60; o->retrig = 1; o->cc = 1; o->div = 6; o->pw_ms = 5;
        o->bend = 2; o->gate_v = 5; o->lo = 0; o->hi = 10;
        in_cfg_t *n = &cfg.in[i];
        n->ch = 1; n->cc = 74 + i; n->ref = 60; n->note = 60; n->rate = 200;
        n->lo = -5; n->hi = 5; n->thr = 1; n->hyst = 0.2f;
    }
    cfg.out[0].src = SRC_PITCH;
    cfg.out[1].src = SRC_GATE;
}

//--------------------------------------------------------------------+
// CV writer: the only GP8413 writer
//--------------------------------------------------------------------+
typedef struct {
    int32_t target;       // DAC code to write
    int32_t written;      // last written code (-1 = never)
    bool dirty;
    int64_t pend_at;      // timed update (0 = none): at this time, target = pend_code
    int32_t pend_code;
} wch_t;
static wch_t wch[2] = { { 0, -1, false, 0, 0 }, { 0, -1, false, 0, 0 } };
static portMUX_TYPE wmux = portMUX_INITIALIZER_UNLOCKED;
static TaskHandle_t writer_task, in_task;

static int32_t volts_to_code(uint8_t ch, float volts) {
    float nominal = volts;
    if (cal[ch].valid && cal[ch].gain > 0.5f && cal[ch].gain < 2.0f) {
        nominal = (volts - cal[ch].offset) / cal[ch].gain;
    }
    // GP8413 15-bit, output stage: code 0 -> -10 V, 0x7FFF -> +10 V (as amyboard.cv_out()).
    float c = (nominal + 10.0f) / 20.0f * 32768.0f;
    int32_t code = (int32_t)lrintf(c);
    if (code < 0) code = 0;
    if (code > 0x7FFF) code = 0x7FFF;
    return code;
}

static void set_code(uint8_t ch, int32_t code, bool cancel_pending) {
    portENTER_CRITICAL(&wmux);
    if (wch[ch].dirty) {
        cstats.dac_coalesced++;
    }
    wch[ch].target = code;
    wch[ch].dirty = true;
    if (cancel_pending) {
        wch[ch].pend_at = 0;
    }
    portEXIT_CRITICAL(&wmux);
    if (writer_task) {
        xTaskNotifyGive(writer_task);
    }
}

// code now, then pend_code after ms milliseconds.
static void set_pulse(uint8_t ch, int32_t code, int32_t pend_code, uint32_t ms) {
    portENTER_CRITICAL(&wmux);
    wch[ch].target = code;
    wch[ch].dirty = true;
    wch[ch].pend_at = esp_timer_get_time() + (int64_t)ms * 1000;
    wch[ch].pend_code = pend_code;
    portEXIT_CRITICAL(&wmux);
    if (writer_task) {
        xTaskNotifyGive(writer_task);
    }
}

static void out_volts(uint8_t ch, float v) {
    set_code(ch, volts_to_code(ch, v), true);
}

void cv_midi_out_volts(uint8_t channel, float volts) {
    if (channel < 2) {
        out_volts(channel, volts);
    }
}

static volatile bool in_cal_busy;   // auto CV-in calibration owns both outputs

bool cv_midi_render_out(uint8_t channel, float volts) {
    if (channel > 1 || in_cal_busy) {
        return false;
    }
    if (cfg.out[channel].src != SRC_OFF) {
        cstats.render_conflicts++;
        return false;
    }
    cstats.render_writes++;
    // Unchanged values are frequent (one per AMY block): skip them cheaply.
    int32_t code = volts_to_code(channel, volts);
    if (code == wch[channel].target && !wch[channel].dirty) {
        return true;
    }
    set_code(channel, code, true);
    return true;
}

// Python amyboard.cv_out() in expander builds: through the writer (calibrated),
// never direct I2C. A cable-2 mapping owns the channel and wins.
bool cv_midi_user_out(uint8_t channel, float volts) {
    if (channel > 1 || in_cal_busy) {
        return false;
    }
    if (cfg.out[channel].src != SRC_OFF) {
        cstats.user_conflicts++;
        return false;
    }
    cstats.user_writes++;
    set_code(channel, volts_to_code(channel, volts), true);
    return true;
}

void cv_midi_cal_ref(uint8_t channel, float nominal_v) {
    if (channel > 1) {
        return;
    }
    float c = (nominal_v + 10.0f) / 20.0f * 32768.0f;
    int32_t code = (int32_t)lrintf(c);
    if (code < 0) code = 0;
    if (code > 0x7FFF) code = 0x7FFF;
    set_code(channel, code, true);
}

static void cv_writer_task(void *arg) {
    (void)arg;
    for (;;) {
        TickType_t wait = portMAX_DELAY;
        int64_t now = esp_timer_get_time();
        int64_t next = 0;
        portENTER_CRITICAL(&wmux);
        for (int ch = 0; ch < 2; ch++) {
            if (wch[ch].pend_at) {
                if (now >= wch[ch].pend_at) {
                    wch[ch].target = wch[ch].pend_code;
                    wch[ch].dirty = true;
                    wch[ch].pend_at = 0;
                } else if (!next || wch[ch].pend_at < next) {
                    next = wch[ch].pend_at;
                }
            }
        }
        portEXIT_CRITICAL(&wmux);
        int64_t t0 = esp_timer_get_time();
        bool d[2];
        int32_t code[2];
        portENTER_CRITICAL(&wmux);
        for (int ch = 0; ch < 2; ch++) {
            d[ch] = wch[ch].dirty && wch[ch].target != wch[ch].written;
            code[ch] = wch[ch].target;
            wch[ch].dirty = false;
        }
        portEXIT_CRITICAL(&wmux);
        if (d[0] && d[1]) {
            // Both channels pending: one write, register 0x02 with auto-increment
            // (verified on the GP8413: 0x02/0x03 = ch 1, 0x04/0x05 = ch 2).
            uint8_t b[5] = { 0x02, (uint8_t)(code[0] & 0xFF), (uint8_t)((code[0] >> 8) & 0xFF),
                             (uint8_t)(code[1] & 0xFF), (uint8_t)((code[1] >> 8) & 0xFF) };
            int64_t w0 = esp_timer_get_time();
            if (i2c_master_write_to_device(I2C_NUM_0, GP8413_ADDR, b, 5, pdMS_TO_TICKS(10)) == ESP_OK) {
                wch[0].written = code[0];
                wch[1].written = code[1];
                cstats.dac_writes += 2;
                cstats.dac_pair_writes++;
                cstats.i2c_pair_us += (uint32_t)(esp_timer_get_time() - w0);
            } else {
                cstats.dac_errors++;
            }
        } else {
            for (int ch = 0; ch < 2; ch++) {
                if (!d[ch]) {
                    continue;
                }
                uint8_t b[3] = { (uint8_t)(ch == 0 ? 0x02 : 0x04), (uint8_t)(code[ch] & 0xFF), (uint8_t)((code[ch] >> 8) & 0xFF) };
                int64_t w0 = esp_timer_get_time();
                if (i2c_master_write_to_device(I2C_NUM_0, GP8413_ADDR, b, 3, pdMS_TO_TICKS(10)) == ESP_OK) {
                    wch[ch].written = code[ch];
                    cstats.dac_writes++;
                    cstats.dac_single_writes++;
                    cstats.i2c_single_us += (uint32_t)(esp_timer_get_time() - w0);
                } else {
                    cstats.dac_errors++;
                }
            }
        }
        uint32_t dt = (uint32_t)(esp_timer_get_time() - t0);
        if (dt > cstats.writer_max_us) {
            cstats.writer_max_us = dt;
        }
        if (next) {
            int64_t us = next - esp_timer_get_time();
            wait = us <= 0 ? 0 : pdMS_TO_TICKS((us + 999) / 1000);
            if (wait == 0 && us > 0) {
                wait = 1;
            }
        }
        if (wait) {
            ulTaskNotifyTake(pdTRUE, wait);
        }
    }
}

//--------------------------------------------------------------------+
// MIDI (cable 2) -> CV
//--------------------------------------------------------------------+
#define MAX_HELD 16
typedef struct {
    uint8_t notes[MAX_HELD], vels[MAX_HELD], n;
    uint8_t last_note, last_vel;
    uint16_t bend;
    uint8_t pressure;
    uint8_t cc[128];
    uint8_t cc_lsb[32];
} chstate_t;
static chstate_t chst[16];
static uint8_t last_ch;          // channel of the latest channel message (omni outputs)
static uint32_t clock_ticks;

static bool ch_match(const out_cfg_t *o, uint8_t ch) {
    return o->ch == 0 || o->ch == ch + 1;
}

static int pick_note(const chstate_t *s, uint8_t prio) {
    if (s->n == 0) {
        return -1;
    }
    if (prio == 0) {
        return s->notes[s->n - 1];
    }
    int best = s->notes[0];
    for (int i = 1; i < s->n; i++) {
        if (prio == 1 ? s->notes[i] < best : s->notes[i] > best) {
            best = s->notes[i];
        }
    }
    return best;
}

static void update_pitch(uint8_t o, const chstate_t *s) {
    const out_cfg_t *c = &cfg.out[o];
    int note = pick_note(s, c->prio);
    if (note < 0) {
        note = s->last_note;   // hold the last pitch after release
    }
    float semis = (float)note - (float)c->ref + ((float)s->bend - 8192.0f) / 8192.0f * c->bend;
    out_volts(o, semis / 12.0f);
}

static void apply_cc(uint8_t o, const chstate_t *s) {
    const out_cfg_t *c = &cfg.out[o];
    float x;
    if (c->cc14 && c->cc < 32) {
        x = (float)((s->cc[c->cc] << 7) | s->cc_lsb[c->cc]) / 16383.0f;
    } else {
        x = (float)s->cc[c->cc] / 127.0f;
    }
    out_volts(o, c->lo + x * (c->hi - c->lo));
}

void cv_midi_rx_packet(const uint8_t packet[4]) {
    cstats.rx_events++;
    uint8_t st = packet[1];
    if (st == 0xF8) {            // clock
        clock_ticks++;
        for (int o = 0; o < 2; o++) {
            const out_cfg_t *c = &cfg.out[o];
            if (c->src == SRC_CLOCK && c->div && (clock_ticks % c->div) == 1 % c->div) {
                set_pulse(o, volts_to_code(o, c->gate_v), volts_to_code(o, 0), c->pw_ms);
            }
        }
        return;
    }
    if (st == 0xFA) {            // start: next clock is the first tick of a pulse
        clock_ticks = 0;
        return;
    }
    if (st < 0x80 || st >= 0xF0) {
        return;
    }
    uint8_t ch = st & 0x0F, type = st & 0xF0, d1 = packet[2] & 0x7F, d2 = packet[3] & 0x7F;
    chstate_t *s = &chst[ch];
    last_ch = ch;
    if (type == 0x90 && d2 == 0) {
        type = 0x80;
    }
    switch (type) {
        case 0x90: {
            bool was_held = s->n > 0;
            for (int i = 0; i < s->n; i++) {      // re-press: move to the top
                if (s->notes[i] == d1) {
                    memmove(&s->notes[i], &s->notes[i + 1], s->n - i - 1);
                    memmove(&s->vels[i], &s->vels[i + 1], s->n - i - 1);
                    s->n--;
                    break;
                }
            }
            if (s->n == MAX_HELD) {
                memmove(&s->notes[0], &s->notes[1], MAX_HELD - 1);
                memmove(&s->vels[0], &s->vels[1], MAX_HELD - 1);
                s->n--;
            }
            s->notes[s->n] = d1; s->vels[s->n] = d2; s->n++;
            s->last_note = d1; s->last_vel = d2;
            for (int o = 0; o < 2; o++) {
                const out_cfg_t *c = &cfg.out[o];
                if (!ch_match(c, ch)) continue;
                if (c->src == SRC_PITCH) update_pitch(o, s);
                else if (c->src == SRC_VELOCITY) out_volts(o, (float)d2 * 8.0f / 127.0f);
                else if (c->src == SRC_GATE) {
                    int32_t hi = volts_to_code(o, c->gate_v);
                    if (was_held && c->retrig) {
                        set_pulse(o, volts_to_code(o, 0), hi, 2);   // 2 ms low, then high
                    } else {
                        set_code(o, hi, true);
                    }
                }
            }
            break;
        }
        case 0x80: {
            for (int i = 0; i < s->n; i++) {
                if (s->notes[i] == d1) {
                    memmove(&s->notes[i], &s->notes[i + 1], s->n - i - 1);
                    memmove(&s->vels[i], &s->vels[i + 1], s->n - i - 1);
                    s->n--;
                    break;
                }
            }
            for (int o = 0; o < 2; o++) {
                const out_cfg_t *c = &cfg.out[o];
                if (!ch_match(c, ch)) continue;
                if (c->src == SRC_PITCH && s->n) update_pitch(o, s);   // fall back to the held note
                else if (c->src == SRC_GATE && s->n == 0) set_code(o, volts_to_code(o, 0), true);
            }
            break;
        }
        case 0xB0:
            if (d1 == 123 || d1 == 120) {            // all notes / sound off
                s->n = 0;
                for (int o = 0; o < 2; o++) {
                    if (cfg.out[o].src == SRC_GATE && ch_match(&cfg.out[o], ch)) {
                        set_code(o, volts_to_code(o, 0), true);
                    }
                }
            }
            if (d1 >= 32 && d1 < 64) {
                s->cc_lsb[d1 - 32] = d2;
            } else {
                s->cc[d1] = d2;
                if (d1 < 32) {
                    s->cc_lsb[d1] = 0;   // a new MSB resets the LSB (MIDI 1.0)
                }
            }
            for (int o = 0; o < 2; o++) {
                const out_cfg_t *c = &cfg.out[o];
                if (c->src == SRC_CC && ch_match(c, ch) && (d1 == c->cc || (c->cc14 && d1 == c->cc + 32))) {
                    apply_cc(o, s);
                }
            }
            break;
        case 0xE0:
            s->bend = (uint16_t)(d1 | (d2 << 7));
            for (int o = 0; o < 2; o++) {
                const out_cfg_t *c = &cfg.out[o];
                if (!ch_match(c, ch)) continue;
                if (c->src == SRC_PITCHBEND) out_volts(o, ((float)s->bend - 8192.0f) / 8192.0f * 5.0f);
                else if (c->src == SRC_PITCH) update_pitch(o, s);
            }
            break;
        case 0xD0:
            s->pressure = d1;
            for (int o = 0; o < 2; o++) {
                if (cfg.out[o].src == SRC_AFTERTOUCH && ch_match(&cfg.out[o], ch)) {
                    out_volts(o, (float)d1 * 8.0f / 127.0f);
                }
            }
            break;
        default:
            break;
    }
}

//--------------------------------------------------------------------+
// CV in -> MIDI (cable 2)
//--------------------------------------------------------------------+
extern float cv_input_hook(uint16_t channel);

typedef struct {
    int32_t last_val;        // last sent value (cc/pb), -1 = none
    int last_note;           // sounding note, -1 = none
    bool gate;
    int64_t last_tx;
} in_state_t;
static in_state_t inst[2] = { { -1, -1, false, 0 }, { -1, -1, false, 0 } };

static void send3(uint8_t a, uint8_t b, uint8_t c) {
    uint8_t ev[1][4] = { { (uint8_t)((AMYX_MIDI_CABLE_CV << 4) | (a >> 4)), a, b, c } };
    usb_midi_send_packets((const uint8_t (*)[4])ev, 1);
    cstats.tx_events++;
}

static bool rate_ok(uint8_t i, int64_t now) {
    uint16_t r = cfg.in[i].rate ? cfg.in[i].rate : 200;
    if (now - inst[i].last_tx < 1000000 / r) {
        cstats.tx_rate_limited++;
        return false;
    }
    inst[i].last_tx = now;
    return true;
}

static void cv_in_pass(void) {
    int64_t now = esp_timer_get_time();
    float v[2] = { cv_input_hook(0), cv_input_hook(1) };
    for (uint8_t i = 0; i < 2; i++) {
        const in_cfg_t *c = &cfg.in[i];
        in_state_t *s = &inst[i];
        uint8_t mch = (uint8_t)((c->ch ? c->ch : 1) - 1);
        switch (c->mode) {
            case IN_CC:
            case IN_PITCHBEND: {
                float lo = c->mode == IN_PITCHBEND ? -5.0f : c->lo, hi = c->mode == IN_PITCHBEND ? 5.0f : c->hi;
                float x = (v[i] - lo) / (hi - lo);
                if (x < 0) x = 0;
                if (x > 1) x = 1;
                bool fine = c->mode == IN_PITCHBEND || c->cc14;
                float fv = x * (fine ? 16383.0f : 127.0f);
                int32_t val = (int32_t)lrintf(fv);
                // Deadband: ~1 ADS1015 LSB (8 mV of 10 V) is ~13 counts at 14 bits;
                // at 7 bits require crossing 0.6 LSB past the last value (hysteresis).
                bool changed = s->last_val < 0 ||
                    (fine ? abs(val - s->last_val) >= 16 : fabsf(fv - (float)s->last_val) > 0.6f);
                if (!changed || !rate_ok(i, now)) {
                    break;
                }
                s->last_val = val;
                if (c->mode == IN_PITCHBEND) {
                    send3(0xE0 | mch, val & 0x7F, (val >> 7) & 0x7F);
                } else if (c->cc14 && c->cc < 32) {
                    send3(0xB0 | mch, c->cc, (val >> 7) & 0x7F);
                    send3(0xB0 | mch, c->cc + 32, val & 0x7F);
                } else {
                    send3(0xB0 | mch, c->cc, val & 0x7F);
                }
                break;
            }
            case IN_NOTE: {
                float semis = v[i] * 12.0f;
                bool gated = true;
                if (c->gatein == 1 || c->gatein == 2) {
                    gated = v[c->gatein - 1] > c->thr;
                }
                int want = -1;
                if (gated) {
                    int cur = s->last_note;
                    // hysteresis: keep the current note while within 0.5 + 0.2 semitone
                    if (cur >= 0 && fabsf(semis - (float)(cur - c->ref)) < 0.7f) {
                        want = cur;
                    } else {
                        want = c->ref + (int)lrintf(semis);
                        if (want < 0) want = 0;
                        if (want > 127) want = 127;
                    }
                }
                if (want != s->last_note) {
                    if (!rate_ok(i, now)) break;
                    if (s->last_note >= 0) send3(0x80 | mch, (uint8_t)s->last_note, 0);
                    if (want >= 0) send3(0x90 | mch, (uint8_t)want, 100);
                    s->last_note = want;
                }
                break;
            }
            case IN_GATE: {
                bool g = s->gate ? v[i] > c->thr - c->hyst / 2 : v[i] > c->thr + c->hyst / 2;
                if (g != s->gate) {
                    s->gate = g;          // gates are never rate-limited away
                    s->last_tx = now;
                    send3((g ? 0x90 : 0x80) | mch, c->note, g ? 100 : 0);
                }
                break;
            }
            default:
                break;
        }
    }
}

void cv_midi_pair_published(void) {
    if (in_task) {
        xTaskNotifyGive(in_task);
    }
}

static void cv_in_task(void *arg) {
    (void)arg;
    for (;;) {
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(50));
        if ((cfg.in[0].mode || cfg.in[1].mode) && tud_mounted() && !in_cal_busy) {
            cv_in_pass();
        }
    }
}

//--------------------------------------------------------------------+
// Config text
//--------------------------------------------------------------------+
static int find_name(const char *const *names, int n, const char *s) {
    for (int i = 0; i < n; i++) {
        if (!strcmp(names[i], s)) return i;
    }
    return -1;
}

int cv_midi_set_config(const char *text, char *err, size_t errlen) {
    cfg_t nc = cfg;
    char buf[400];
    strncpy(buf, text, sizeof(buf) - 1);
    buf[sizeof(buf) - 1] = 0;
    char *save1 = NULL;
    for (char *ent = strtok_r(buf, ";", &save1); ent; ent = strtok_r(NULL, ";", &save1)) {
        while (*ent == ' ') ent++;
        if (!*ent) continue;
        char *save2 = NULL;
        char *head = strtok_r(ent, ",", &save2);
        char *eq = strchr(head, '=');
        if (!eq || strlen(head) < 3 || (head[0] != 'o' && head[0] != 'i') || (head[1] != '0' && head[1] != '1')) {
            snprintf(err, errlen, "bad entry '%s'", head);
            return -1;
        }
        int idx = head[1] - '0';
        bool isout = head[0] == 'o';
        int m = isout ? find_name(src_names, SRC_N, eq + 1) : find_name(in_names, IN_N, eq + 1);
        if (m < 0) {
            snprintf(err, errlen, "unknown %s '%s'", isout ? "source" : "mode", eq + 1);
            return -1;
        }
        if (isout) nc.out[idx].src = (uint8_t)m; else nc.in[idx].mode = (uint8_t)m;
        for (char *kv = strtok_r(NULL, ",", &save2); kv; kv = strtok_r(NULL, ",", &save2)) {
            char *e = strchr(kv, '=');
            if (!e) { snprintf(err, errlen, "bad key '%s'", kv); return -1; }
            *e = 0;
            const char *k = kv, *val = e + 1;
            float f = strtof(val, NULL);
            int iv = atoi(val);
            if (isout) {
                out_cfg_t *o = &nc.out[idx];
                if (!strcmp(k, "ch")) o->ch = (uint8_t)(iv < 0 ? 0 : iv > 16 ? 16 : iv);
                else if (!strcmp(k, "prio")) { int p = find_name(prio_names, 3, val); if (p < 0) { snprintf(err, errlen, "bad prio"); return -1; } o->prio = (uint8_t)p; }
                else if (!strcmp(k, "ref")) o->ref = (uint8_t)(iv & 0x7F);
                else if (!strcmp(k, "bend")) o->bend = f;
                else if (!strcmp(k, "v")) o->gate_v = f;
                else if (!strcmp(k, "retrig")) o->retrig = iv != 0;
                else if (!strcmp(k, "cc")) o->cc = (uint8_t)(iv & 0x7F);
                else if (!strcmp(k, "cc14")) o->cc14 = iv != 0;
                else if (!strcmp(k, "lo")) o->lo = f;
                else if (!strcmp(k, "hi")) o->hi = f;
                else if (!strcmp(k, "div")) o->div = (uint8_t)(iv < 1 ? 1 : iv > 96 ? 96 : iv);
                else if (!strcmp(k, "pw")) o->pw_ms = (uint8_t)(iv < 1 ? 1 : iv > 100 ? 100 : iv);
                else { snprintf(err, errlen, "unknown key '%s'", k); return -1; }
            } else {
                in_cfg_t *n = &nc.in[idx];
                if (!strcmp(k, "ch")) n->ch = (uint8_t)(iv < 1 ? 1 : iv > 16 ? 16 : iv);
                else if (!strcmp(k, "cc")) n->cc = (uint8_t)(iv & 0x7F);
                else if (!strcmp(k, "cc14")) n->cc14 = iv != 0;
                else if (!strcmp(k, "lo")) n->lo = f;
                else if (!strcmp(k, "hi")) n->hi = f;
                else if (!strcmp(k, "ref")) n->ref = (uint8_t)(iv & 0x7F);
                else if (!strcmp(k, "gatein")) n->gatein = (uint8_t)(iv < 0 ? 0 : iv > 2 ? 2 : iv);
                else if (!strcmp(k, "thr")) n->thr = f;
                else if (!strcmp(k, "hyst")) n->hyst = f;
                else if (!strcmp(k, "note")) n->note = (uint8_t)(iv & 0x7F);
                else if (!strcmp(k, "rate")) n->rate = (uint16_t)(iv < 1 ? 1 : iv > 1000 ? 1000 : iv);
                else { snprintf(err, errlen, "unknown key '%s'", k); return -1; }
            }
        }
        if (!isout && nc.in[idx].hi == nc.in[idx].lo) { snprintf(err, errlen, "lo == hi"); return -1; }
    }
    cfg = nc;
    for (int i = 0; i < 2; i++) {
        inst[i].last_val = -1; inst[i].last_note = -1; inst[i].gate = false;
    }
    return 0;
}

void cv_midi_get_config(char *out, size_t len) {
    size_t n = 0;
    for (int i = 0; i < 2 && n < len; i++) {
        const out_cfg_t *o = &cfg.out[i];
        n += snprintf(out + n, len - n, "o%d=%s,ch=%d,prio=%s,ref=%d,bend=%g,v=%g,retrig=%d,cc=%d,cc14=%d,lo=%g,hi=%g,div=%d,pw=%d;",
                      i, src_names[o->src], o->ch, prio_names[o->prio], o->ref, (double)o->bend, (double)o->gate_v,
                      o->retrig, o->cc, o->cc14, (double)o->lo, (double)o->hi, o->div, o->pw_ms);
    }
    for (int i = 0; i < 2 && n < len; i++) {
        const in_cfg_t *c = &cfg.in[i];
        n += snprintf(out + n, len - n, "i%d=%s,ch=%d,cc=%d,cc14=%d,lo=%g,hi=%g,ref=%d,gatein=%d,thr=%g,hyst=%g,note=%d,rate=%d%s",
                      i, in_names[c->mode], c->ch, c->cc, c->cc14, (double)c->lo, (double)c->hi, c->ref, c->gatein,
                      (double)c->thr, (double)c->hyst, c->note, c->rate, i == 0 ? ";" : "");
    }
}

//--------------------------------------------------------------------+
// Calibration + NVS
//--------------------------------------------------------------------+
int cv_midi_calibrate(uint8_t channel, float m_lo, float m_hi) {
    if (channel > 1 || m_hi <= m_lo) {
        return -1;
    }
    cal[channel].gain = (m_hi - m_lo) / 10.0f;
    cal[channel].offset = (m_hi + m_lo) / 2.0f;
    cal[channel].valid = 1;
    return 0;
}

void cv_midi_cal_clear(uint8_t channel) {
    if (channel < 2) {
        cal[channel] = (cal_t){ 1, 0, 0 };
    }
}

void cv_midi_get_cal(uint8_t channel, float *gain, float *offset, bool *valid) {
    if (channel > 1) return;
    *gain = cal[channel].gain; *offset = cal[channel].offset; *valid = cal[channel].valid;
}

//--------------------------------------------------------------------+
// CV-in calibration: actual = gain * nominal + offset, per input. nominal is
// amyboard_support.c's fixed ADS1015 mapping (raw = 20080 + 2003*V). Applied
// in cv_midi_in_correct() at publish time, so cv_input_hook() / tulip.cv_in()
// / AMY / CV-in -> MIDI all see calibrated volts.
//--------------------------------------------------------------------+
static cal_t in_cal[2] = { { 1, 0, 0 }, { 1, 0, 0 } };
static float in_pt_nom[2], in_pt_act[2];   // manual point 0 (per channel)
static bool in_pt_set[2];
// Averaging capture, filled from cv_read_task.
static volatile int cap_want;     // pairs still to capture (0 = idle)
static float cap_sum[2];
static volatile int cap_got;

float cv_midi_in_correct(uint8_t ch, float nominal) {
    if (cap_want > 0) {
        cap_sum[ch] += nominal;
        if (ch == 1) {
            cap_got++;
            cap_want--;
        }
    }
    const cal_t *c = &in_cal[ch];
    return c->valid ? c->gain * nominal + c->offset : nominal;
}

// Average of n published pairs (nominal volts). Any task; blocks ~2 ms per pair.
static int in_capture(int n, float out[2]) {
    cap_want = 0;
    cap_sum[0] = cap_sum[1] = 0;
    cap_got = 0;
    cap_want = n;
    for (int t = 0; t < 100 && cap_want > 0; t++) {
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    if (cap_want > 0 || cap_got < n) {
        cap_want = 0;
        return -1;   // no ADC reads (I2C not up, or both inputs overridden)
    }
    out[0] = cap_sum[0] / n;
    out[1] = cap_sum[1] / n;
    return 0;
}

static int in_cal_set(uint8_t ch, float n_lo, float a_lo, float n_hi, float a_hi) {
    if (n_hi - n_lo < 1.0f || a_hi - a_lo < 1.0f) {
        return -1;
    }
    float g = (a_hi - a_lo) / (n_hi - n_lo);
    float o = a_lo - g * n_lo;
    if (g < 0.8f || g > 1.25f || fabsf(o) > 1.0f) {
        return -3;   // implausible: not looped / wrong voltage
    }
    in_cal[ch] = (cal_t){ g, o, 1 };
    return 0;
}

// Manual: apply a known voltage (meter) to input ch, then call with point 0 at
// a low voltage and point 1 at a high one (>= 1 V apart, <= +6.3 V: the ADC
// window). Point 1 computes the calibration. 0 ok, -1 bad args/points,
// -3 implausible, -4 no ADC reads.
int cv_midi_in_cal_point(uint8_t ch, int point, float volts) {
    if (ch > 1 || point < 0 || point > 1 || volts > 6.3f || volts < -10.0f) {
        return -1;
    }
    float m[2];
    if (in_capture(64, m) != 0) {
        return -4;
    }
    if (point == 0) {
        in_pt_nom[ch] = m[ch];
        in_pt_act[ch] = volts;
        in_pt_set[ch] = true;
        return 0;
    }
    if (!in_pt_set[ch]) {
        return -1;
    }
    in_pt_set[ch] = false;
    if (volts < in_pt_act[ch]) {
        return in_cal_set(ch, m[ch], volts, in_pt_nom[ch], in_pt_act[ch]);
    }
    return in_cal_set(ch, in_pt_nom[ch], in_pt_act[ch], m[ch], volts);
}

// Automatic: CV out N patched to CV in N. Drives the (calibrated, if saved)
// outputs to -4 V and +5 V -- inside the ADC window (<= +6.3 V) -- and fits the
// inputs to them. mask: bit 0 = in 1, bit 1 = in 2. Blocks ~0.3 s; outputs
// return to their previous codes afterwards. Returns 0 or a negative error
// (-3: an input did not follow its output, i.e. not looped).
int cv_midi_in_cal_auto(uint8_t mask) {
    static const float ref[2] = { -4.0f, 5.0f };
    if (!(mask & 3) || in_cal_busy) {
        return -1;
    }
    in_cal_busy = true;
    uint8_t src[2] = { cfg.out[0].src, cfg.out[1].src };
    int32_t prev[2] = { wch[0].target, wch[1].target };
    cfg.out[0].src = cfg.out[1].src = SRC_OFF;   // mapping engine leaves the outputs alone
    float m[2][2];
    int r = 0;
    for (int k = 0; k < 2 && r == 0; k++) {
        for (int ch = 0; ch < 2; ch++) {
            if (mask & (1 << ch)) {
                set_code(ch, volts_to_code(ch, ref[k]), true);
            }
        }
        if (writer_task) xTaskNotifyGive(writer_task);
        vTaskDelay(pdMS_TO_TICKS(40));   // DAC + output stage + 2 ADC periods
        r = in_capture(48, m[k]) == 0 ? 0 : -4;
    }
    cal_t old[2] = { in_cal[0], in_cal[1] };
    for (int ch = 0; ch < 2 && r == 0; ch++) {
        if (mask & (1 << ch)) {
            r = in_cal_set(ch, m[0][ch], ref[0], m[1][ch], ref[1]);
        }
    }
    if (r != 0) {
        in_cal[0] = old[0];
        in_cal[1] = old[1];
    }
    for (int ch = 0; ch < 2; ch++) {
        set_code(ch, prev[ch], true);
    }
    if (writer_task) xTaskNotifyGive(writer_task);
    cfg.out[0].src = src[0];
    cfg.out[1].src = src[1];
    in_cal_busy = false;
    return r;
}

void cv_midi_in_cal_clear(uint8_t ch) {
    if (ch < 2) {
        in_cal[ch] = (cal_t){ 1, 0, 0 };
        in_pt_set[ch] = false;
    }
}

void cv_midi_get_in_cal(uint8_t ch, float *gain, float *offset, bool *valid) {
    if (ch > 1) return;
    *gain = in_cal[ch].gain; *offset = in_cal[ch].offset; *valid = in_cal[ch].valid;
}

static int cal_text(char *out, size_t outlen) {
    return snprintf(out, outlen, "out0=%g,%g,%d;out1=%g,%g,%d;in0=%g,%g,%d;in1=%g,%g,%d",
        (double)cal[0].gain, (double)cal[0].offset, cal[0].valid, (double)cal[1].gain, (double)cal[1].offset, cal[1].valid,
        (double)in_cal[0].gain, (double)in_cal[0].offset, in_cal[0].valid,
        (double)in_cal[1].gain, (double)in_cal[1].offset, in_cal[1].valid);
}

int cv_midi_save(bool force) {
    usb_audio_stats_t a;
    usb_audio_get_stats(&a);
    if (!force && (a.alt_in || a.alt_out)) {
        return -2;   // a flash write now would stall the USB ISR and drop audio
    }
    nvs_handle_t h;
    if (nvs_open("amyx_cv", NVS_READWRITE, &h) != ESP_OK) {
        return -1;
    }
    char text[400];
    cv_midi_get_config(text, sizeof(text));
    esp_err_t e = nvs_set_blob(h, "cal", cal, sizeof(cal));
    if (e == ESP_OK) e = nvs_set_blob(h, "cal_in", in_cal, sizeof(in_cal));
    if (e == ESP_OK) e = nvs_set_str(h, "cfg", text);
    if (e == ESP_OK) e = nvs_commit(h);
    nvs_close(h);
    return e == ESP_OK ? 0 : -1;
}

static void load_nvs(void) {
    nvs_handle_t h;
    if (nvs_open("amyx_cv", NVS_READONLY, &h) != ESP_OK) {
        return;
    }
    cal_t c[2];
    size_t sz = sizeof(c);
    if (nvs_get_blob(h, "cal", c, &sz) == ESP_OK && sz == sizeof(c)) {
        memcpy(cal, c, sizeof(cal));
    }
    sz = sizeof(c);
    if (nvs_get_blob(h, "cal_in", c, &sz) == ESP_OK && sz == sizeof(c)) {
        memcpy(in_cal, c, sizeof(in_cal));
    }
    char text[400];
    sz = sizeof(text);
    if (nvs_get_str(h, "cfg", text, &sz) == ESP_OK) {
        char err[64];
        cv_midi_set_config(text, err, sizeof(err));
    }
    nvs_close(h);
}

//--------------------------------------------------------------------+
// SysEx: F0 00 03 45 'z' 'X' 'C' <sub> [text] F7
//   'G' get config   'S' <text> set   'W' save (refused while streaming)
//   'K' <ch>,<lo>,<hi> calibrate   'R' <ch>,<volts> output a nominal reference
//   'T' stats   'L' list calibrations   'X' o<ch>|i<ch> clear one
//   'A' [mask] auto CV-in calibration   'P' <ch>,<0|1>,<volts> manual CV-in point
//--------------------------------------------------------------------+
void cv_midi_ctrl(const uint8_t *p, uint32_t n, char *out, size_t outlen) {
    char arg[400];
    uint32_t al = n > 1 ? n - 1 : 0;
    if (al >= sizeof(arg)) al = sizeof(arg) - 1;
    memcpy(arg, p + 1, al);
    arg[al] = 0;
    switch (n ? p[0] : 0) {
        case 'G': cv_midi_get_config(out, outlen); break;
        case 'S': {
            char err[64] = "";
            if (cv_midi_set_config(arg, err, sizeof(err)) == 0) snprintf(out, outlen, "ok");
            else snprintf(out, outlen, "error: %s", err);
            break;
        }
        case 'W': {
            int r = cv_midi_save(false);
            snprintf(out, outlen, r == 0 ? "saved" : r == -2 ? "refused: USB audio is streaming" : "error");
            break;
        }
        case 'K': {
            int ch = 0; float lo = 0, hi = 0;
            if (sscanf(arg, "%d,%f,%f", &ch, &lo, &hi) == 3 && cv_midi_calibrate((uint8_t)ch, lo, hi) == 0)
                snprintf(out, outlen, "ok gain=%g offset=%g", (double)cal[ch].gain, (double)cal[ch].offset);
            else snprintf(out, outlen, "error");
            break;
        }
        case 'R': {
            int ch = 0; float v = 0;
            if (sscanf(arg, "%d,%f", &ch, &v) == 2) { cv_midi_cal_ref((uint8_t)ch, v); snprintf(out, outlen, "ok"); }
            else snprintf(out, outlen, "error");
            break;
        }
        case 'L': cal_text(out, outlen); break;
        case 'A': {   // 'A' [mask]: auto CV-in calibration through the loop cables (1, 2, 3 = both)
            int mask = al ? atoi(arg) : 3;
            int r = cv_midi_in_cal_auto((uint8_t)mask);
            if (r == 0) cal_text(out, outlen);
            else snprintf(out, outlen, "error %d: %s", r, r == -3 ? "input did not follow (CV out N -> CV in N patched?)"
                                                    : r == -4 ? "no ADC reads" : "bad mask");
            break;
        }
        case 'P': {   // 'P' <ch>,<point 0|1>,<volts>: manual CV-in point (known voltage at the input)
            int ch = 0, pt = 0; float v = 0;
            int r = sscanf(arg, "%d,%d,%f", &ch, &pt, &v) == 3 ? cv_midi_in_cal_point((uint8_t)ch, pt, v) : -1;
            if (r == 0 && pt == 1) cal_text(out, outlen);
            else if (r == 0) snprintf(out, outlen, "ok point 0");
            else snprintf(out, outlen, "error %d", r);
            break;
        }
        case 'X': {   // 'X' o<ch> | i<ch>: clear a calibration (RAM; 'W' to store)
            int ch = al > 1 ? arg[1] - '0' : -1;
            if (ch < 0 || ch > 1 || (arg[0] != 'o' && arg[0] != 'i')) { snprintf(out, outlen, "error"); break; }
            if (arg[0] == 'o') cv_midi_cal_clear((uint8_t)ch); else cv_midi_in_cal_clear((uint8_t)ch);
            cal_text(out, outlen);
            break;
        }
        case 'T':
            snprintf(out, outlen, "rx=%lu;tx=%lu;dac=%lu;dac_err=%lu;coalesced=%lu;render=%lu;conflicts=%lu;limited=%lu;writer_max_us=%lu;"
                "single=%lu;pair=%lu;single_us=%lu;pair_us=%lu;user=%lu;user_conflicts=%lu",
                (unsigned long)cstats.rx_events, (unsigned long)cstats.tx_events, (unsigned long)cstats.dac_writes,
                (unsigned long)cstats.dac_errors, (unsigned long)cstats.dac_coalesced, (unsigned long)cstats.render_writes,
                (unsigned long)cstats.render_conflicts, (unsigned long)cstats.tx_rate_limited, (unsigned long)cstats.writer_max_us,
                (unsigned long)cstats.dac_single_writes, (unsigned long)cstats.dac_pair_writes,
                (unsigned long)(cstats.dac_single_writes ? cstats.i2c_single_us / cstats.dac_single_writes : 0),
                (unsigned long)(cstats.dac_pair_writes ? cstats.i2c_pair_us / cstats.dac_pair_writes : 0),
                (unsigned long)cstats.user_writes, (unsigned long)cstats.user_conflicts);
            break;
        default: snprintf(out, outlen, "error: unknown CV command"); break;
    }
}

void cv_midi_get_stats(cv_midi_stats_t *out) { *out = cstats; }
void cv_midi_reset_stats(void) { memset(&cstats, 0, sizeof(cstats)); }

// Started at boot from usb_init() (usb_midi_boot_check), so the writer also
// serves AMY's external_cv_render without a USB host.
void cv_midi_start(void) {
    if (writer_task) {
        return;
    }
    cfg_defaults();
    load_nvs();
    xTaskCreatePinnedToCore(cv_writer_task, "cv_writer", 3072, NULL, ESP_TASK_PRIO_MAX - 4, &writer_task, 0);
    xTaskCreatePinnedToCore(cv_in_task, "cv_in", 3072, NULL, ESP_TASK_PRIO_MAX - 5, &in_task, 0);
}

#endif // MICROPY_HW_ENABLE_USBDEV && AMYBOARD_USB_EXPANDER
