// cv_midi.h -- AMYboard USB expander mode: MIDI <-> CV engine (Phase 3).
//
// Plain C, no MicroPython APIs. Built only with -DAMYBOARD_EXPANDER=1.
//
// - USB-MIDI cable 2 ("AMYboard CV") -> CV out 1/2 (GP8413), per output one of
//   pitch / gate / velocity / cc / pitchbend / aftertouch / clock.
// - CV in 1/2 (ADS1015, published by cv_read_task) -> cable 2 as
//   cc / pitchbend / note / gate.
// - One CV writer task owns all GP8413 writes; AMY's external_cv_render path
//   (set_cv_out / external_map) goes through it too.
// - Config is a text string, the same for Python (tulip.cv_midi()) and SysEx
//   (F0 00 03 45 'z' 'X' 'C' ...):
//     o0=pitch,ch=1,prio=last,ref=60,bend=2;o1=gate,ch=1,v=5,retrig=1;i0=off;i1=off
//   See cv_midi.c for all keys.

#ifndef AMYBOARD_CV_MIDI_H
#define AMYBOARD_CV_MIDI_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

typedef struct {
    uint32_t rx_events;         // cable-2 MIDI events handled
    uint32_t dac_writes;        // GP8413 writes done by the writer task
    uint32_t dac_errors;        // GP8413 writes that failed
    uint32_t dac_coalesced;     // updates merged before they were written
    uint32_t render_writes;     // values from AMY's external_cv_render
    uint32_t render_conflicts;  // external_cv_render values dropped: channel owned by cable 2
    uint32_t tx_events;         // CV-in -> MIDI events sent on cable 2
    uint32_t tx_rate_limited;   // CV-in changes held back by the rate limit
    uint32_t writer_max_us;     // longest writer pass (I2C)
} cv_midi_stats_t;

void cv_midi_get_stats(cv_midi_stats_t *out);
void cv_midi_reset_stats(void);

// Config as text. Returns 0 on success, else -1 and an error in err.
int cv_midi_set_config(const char *text, char *err, size_t errlen);
void cv_midi_get_config(char *out, size_t len);

// Calibration (CV out): with the nominal output at -5 V and +5 V the user
// measured lo_v / hi_v at the jack (meter). cv_midi_cal_ref() outputs a
// nominal (uncalibrated) voltage for that measurement.
void cv_midi_cal_ref(uint8_t channel, float nominal_v);
int cv_midi_calibrate(uint8_t channel, float measured_at_minus5, float measured_at_plus5);
void cv_midi_cal_clear(uint8_t channel);
void cv_midi_get_cal(uint8_t channel, float *gain, float *offset, bool *valid);
// Stores calibration + config to NVS. Refuses (returns -2) while USB audio is
// streaming unless force: flash writes stall the USB ISR (not in IRAM).
int cv_midi_save(bool force);

// Direct volts out through the writer (calibrated). Any task.
void cv_midi_out_volts(uint8_t channel, float volts);

// For amy_connector.c's external_cv_render (AMY render task): returns false if
// the channel is owned by a cable-2 mapping (value dropped and counted).
bool cv_midi_render_out(uint8_t channel, float volts);

// Text control command (SysEx 'C' sub-commands); reply written to out.
void cv_midi_ctrl(const uint8_t *p, uint32_t n, char *out, size_t outlen);

#endif // AMYBOARD_CV_MIDI_H
