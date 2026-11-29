// usb_midi.h -- AMYboard USB expander mode: 3-cable USB-MIDI (Phase 2).
//
// Only used when built with -DAMYBOARD_EXPANDER=1 (AMYBOARD_USB_EXPANDER).
// Plain C, no MicroPython APIs (Python wrappers live in modtulip.c).
//
//   cable 0 "AMYboard Synth": host <-> AMY (and the SysEx control channel)
//   cable 1 "AMYboard DIN":   host <-> TRS MIDI jacks (UART1), thru
//   cable 2 "AMYboard CV":    host <-> MIDI<->CV engine (cv_midi.c)

#ifndef AMYBOARD_USB_MIDI_H
#define AMYBOARD_USB_MIDI_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#define AMYX_MIDI_CABLES        3
#define AMYX_MIDI_CABLE_SYNTH   0
#define AMYX_MIDI_CABLE_DIN     1
#define AMYX_MIDI_CABLE_CV      2

#define AMYX_EP_MIDI_OUT        0x04
#define AMYX_EP_MIDI_IN         0x84

// Jack string descriptor indices (after the audio ones, usb_audio.h).
#define AMYX_STR_MIDI_SYNTH     9
#define AMYX_STR_MIDI_DIN       10
#define AMYX_STR_MIDI_CV        11

typedef struct {
    uint32_t rx_packets[AMYX_MIDI_CABLES];  // host -> device, per cable
    uint32_t tx_packets[AMYX_MIDI_CABLES];  // device -> host, per cable
    uint32_t rx_bad_cable;      // packets for cables >= AMYX_MIDI_CABLES (dropped)
    uint32_t rx_paused;         // times the OUT EP was held (rx ring full) -> host NAKed
    uint32_t synth_dropped;     // cable-0 packets dropped (AMY's queue full)
    uint32_t synth_ignored;     // native firmware: cable-0 non-control packets (no synth)
    uint32_t tx_dropped;        // packets dropped because the TX ring was full
    uint32_t din_rx_bytes;      // TRS MIDI in bytes seen
    uint32_t din_tx_bytes;      // bytes sent to the TRS MIDI out from cable 1
    uint32_t ctrl_cmds;         // SysEx control commands handled
    uint32_t ctrl_bad;          // unknown / malformed control commands
    uint32_t task_max_us;       // longest packet-processing pass in the MIDI task
} usb_midi_stats_t;

typedef struct {
    bool din_to_synth;          // TRS MIDI in also goes to AMY (default off: thru only)
    bool amy_to_din;            // AMY's own MIDI out goes to the TRS out (default off in expander mode)
} usb_midi_config_t;

void usb_midi_start(void);   // creates the MIDI tasks (idempotent; called on mount)
void usb_midi_get_stats(usb_midi_stats_t *out);
void usb_midi_reset_stats(void);
void usb_midi_get_config(usb_midi_config_t *cfg);
void usb_midi_set_config(const usb_midi_config_t *cfg);
int usb_midi_ctrl(const char *text, char *out, size_t outlen);
// TRS MIDI in bytes (UART1) -> cable 1; returns true if they also go to the synth.
bool usb_midi_din_rx(const uint8_t *buf, uint32_t n);
// Reboot into the ROM USB download mode (via the RTC flag, see usb_midi_boot_check()).
void usb_midi_reboot_to_rom_bootloader(void);   // SysEx 'M' text interface

// Called by amyx_iso_xfer_isr() (usb_audio.c) for the MIDI bulk EPs, in the
// USB ISR. Returns true if consumed.
bool usb_midi_xfer_isr(uint8_t rhport, uint8_t ep_addr, uint8_t const *data, uint16_t len);

// Queue raw USB-MIDI packets / a byte stream to the host on a cable. Any task.
// Returns the number of packets / bytes accepted.
uint32_t usb_midi_send_packets(const uint8_t (*packets)[4], uint32_t n);
uint32_t usb_midi_send_stream(uint8_t cable, const uint8_t *bytes, uint32_t len);

// Phase 3 hook: cable-2 packets from the host (in the MIDI task). Weak default
// loops them back.
void cv_midi_rx_packet(const uint8_t packet[4]);

#endif // AMYBOARD_USB_MIDI_H
