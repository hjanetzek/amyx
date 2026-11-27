// usb_audio.h -- AMYboard USB expander mode: UAC2 audio function.
//
// Only used when built with -DAMYBOARD_EXPANDER=1 (defines AMYBOARD_USB_EXPANDER).
// Shared between the descriptor (mp_usbd_descriptor.c), the class callbacks
// (usb_audio.c) and the Python binding (tulip.usb_audio_stats() in modtulip.c).
//
// Phase 0 (see usb-expander-plan.md): S16_LE, 2 channels, 44100 Hz fixed,
// implicit feedback. Audio is dummy: a 440 Hz sine goes to the host on the
// capture (IN) stream, and whatever the host plays (OUT) is discarded.

#ifndef AMYBOARD_USB_AUDIO_H
#define AMYBOARD_USB_AUDIO_H

#include <stdint.h>

#define AMYX_SAMPLE_RATE        44100
#define AMYX_N_CHANNELS         2
#define AMYX_BYTES_PER_SAMPLE   2
#define AMYX_BYTES_PER_FRAME    (AMYX_N_CHANNELS * AMYX_BYTES_PER_SAMPLE)
// TUD_AUDIO_EP_SIZE(44100, 2, 2): one frame more than ceil(44.1) per 1 ms USB frame.
#define AMYX_EP_SIZE            184

// Interface numbers in the expander configuration descriptor.
#define AMYX_ITF_CDC            0   // + 1 = CDC data
#define AMYX_ITF_AUDIO_CONTROL  2
#define AMYX_ITF_AUDIO_OUT      3   // host -> device (playback); must directly precede AUDIO_IN
#define AMYX_ITF_AUDIO_IN       4   // device -> host (capture), implicit feedback for AUDIO_OUT
#define AMYX_ITF_MIDI           5   // + 1 = MIDI streaming
#define AMYX_ITF_TOTAL          7

// Endpoints. IN EPs 0x81, 0x82, 0x83, 0x84 = all 4 non-EP0 IN EPs of the S3.
#define AMYX_EP_AUDIO_OUT       0x03
#define AMYX_EP_AUDIO_IN        0x83

// UAC2 entity IDs (arbitrary, unique within the function).
#define AMYX_ENTITY_CLOCK           0x04
#define AMYX_ENTITY_PLAY_IT         0x01   // USB streaming in
#define AMYX_ENTITY_PLAY_OT         0x03   // line out
#define AMYX_ENTITY_REC_IT          0x11   // line in
#define AMYX_ENTITY_REC_OT          0x13   // USB streaming out

// External terminal type "Line Connector" (USB Audio Terminal Types 2.0, 0x0603).
#define AMYX_TERM_TYPE_LINE_CONNECTOR 0x0603

// String descriptor indices beyond the MicroPython built-ins (USBD_STR_MSC = 5).
#define AMYX_STR_AUDIO          6
#define AMYX_STR_AUDIO_OUT      7
#define AMYX_STR_AUDIO_IN       8

typedef struct {
    uint8_t alt_out;            // current alt setting of the playback AS interface
    uint8_t alt_in;             // current alt setting of the capture AS interface
    uint32_t set_itf_count;     // SET_INTERFACE requests on the AS interfaces
    uint32_t req_rejected;      // class requests we stalled
    uint32_t last_set_freq;     // last SET CUR sampling frequency (0 = never)
    // OUT (host -> device, playback)
    uint32_t out_packets;       // packets received
    uint32_t out_bytes;
    uint32_t out_frames;        // out_bytes / 4
    uint32_t out_odd_packets;   // packets whose size isn't a whole number of frames
    uint16_t out_pkt_min;       // smallest / largest packet since last reset (bytes)
    uint16_t out_pkt_max;
    uint32_t out_usb_frames_missed; // USB frames without a received packet, while streaming
    uint32_t out_incomplete;    // OUT packets after which GINTSTS.incompISOOUT was latched
                                // (>= 1 incomplete iso OUT frame since the previous one), while streaming
    uint32_t out_task_packets;  // packets that went through tud_task (before ISR hand-over)
    // IN (device -> host, capture; implicit feedback for OUT)
    uint32_t in_packets;        // packets queued
    uint32_t in_frames;         // audio frames queued
    uint32_t in_short_writes;   // FIFO took fewer bytes than offered
    uint32_t in_fifo_leftover;  // FIFO wasn't empty when a new packet was queued
    uint32_t in_usb_frames_missed;  // USB frames without a packet sent, while streaming
    uint32_t in_incomplete;     // IN packets after which GINTSTS.IISOIXFR was latched, while streaming
} usb_audio_stats_t;

typedef struct {
    uint8_t dir;          // 0 = OUT, 1 = IN
    uint8_t eo_pre;       // EPCTL.EONUM in the completion callback (before re-arm)
    uint8_t eo_post;      // EPCTL.EONUM after re-arm (= target frame parity)
    uint8_t incomplete;   // GINTSTS bits 20 (IISOIXFR) / 21 (incompISOOUT) >> 20
    uint16_t fn_pre;      // USB frame number in the completion callback
    uint16_t fn_post;     // USB frame number after re-arm
} usb_audio_trace_t;

void usb_audio_get_stats(usb_audio_stats_t *out);
// Copies up to max trace entries (oldest first); returns the number copied.
uint32_t usb_audio_get_trace(usb_audio_trace_t *out, uint32_t max);
void usb_audio_reset_stats(void);

#endif // AMYBOARD_USB_AUDIO_H
