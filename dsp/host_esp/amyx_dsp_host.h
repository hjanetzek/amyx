// amyx_dsp_host.h -- DSP slot host for the ESP32-S3 native expander firmware
// (plan Phase 4c). Hosts amyx_dsp.h plugins between usb_audio_block_in() and
// the DAC write.
//
// Topology (per block, BLOCK = AMYX_BLOCK_FRAMES frames, float busses):
//   1. Busses: in[] = ADC L/R, USB OUT 1..4; out[] pre-filled with the dry
//      routing: DAC = USB 1/2 (+ 3/4 with ch34=dry), USB IN 1/2 = the IN source
//      (adc / loopback / sine).
//   2. Inline slots (core 1, the audio task), in slot order:
//        mode=ser (default): in series on the output busses -- each slot sees
//                            the busses as the previous slot left them;
//        mode=par:           runs on a copy of the busses as they were before
//                            the inline chain; its change (out - copy) is added
//                            after the serial slots.
//   3. Worker slots (core=0): a core-0 task runs them in series on the busses
//      the inline chain produced, one block behind: block k's output is the
//      worker's result for block k-1 (+1 block latency while any worker slot is
//      loaded). A missed deadline outputs the current (non-worker) busses and
//      counts a miss.
//   4. Busses -> DAC (S16 << 16, never exact zero); USB IN 1/2 -> the IN ring
//      (or, with cap=dac, a copy of the DAC bus: device-compare mode).
//
// Memory: a PSRAM arena (mem) and an internal-SRAM arena (fast_mem), each split
// into one region per slot; a slot's region is reset (zeroed bump allocator)
// whenever that slot is (re)loaded.
//
// Control (any task, e.g. the SysEx handler): amyx_dsp_ctrl(); MIDI from
// cable 0 via amyx_dsp_midi_in().
#ifndef AMYX_DSP_HOST_H
#define AMYX_DSP_HOST_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

void amyx_dsp_host_init(void);   // arenas + worker task; once at boot

// Audio task, once per block. active(): true if the host takes this block
// (then call usb_audio_set_in_hold(true) before usb_audio_block_in(), and
// amyx_dsp_host_block() instead of usb_audio_block_out()).
bool amyx_dsp_host_active(void);
const int32_t *amyx_dsp_host_block(const int32_t *adc);   // returns the DAC block

// SysEx 'D' text interface (usb_midi.c); returns 0 or -1 (error text in out).
int amyx_dsp_ctrl(const char *text, char *out, size_t outlen);
// Per-slot cycle stats for the 'S' reply: appends "dsp=..." (no leading ';').
void amyx_dsp_stats_text(char *out, size_t outlen);
// Cable-0 USB-MIDI event (non-control). Returns true if a map or slot took it.
bool amyx_dsp_midi_in(const uint8_t ev[4]);

#endif
