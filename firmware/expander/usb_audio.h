// usb_audio.h -- AMYboard USB expander mode: UAC2 audio function.
//
// Only used in the expander builds (amyx_port.h: -DAMYBOARD_EXPANDER=1, or the
// native firmware with -DAMYX_NATIVE=1).
// Shared between the descriptor (mp_usbd_descriptor.c), the class callbacks
// (usb_audio.c) and the Python binding (tulip.usb_audio_stats() in modtulip.c).
//
// S16_LE, 2 channels, 44100 Hz fixed, implicit feedback (see usb-expander-plan.md).
// Phase 1 audio path: USB OUT -> ring -> mixed into AMY's I2S output (PCM5101A);
// PCM9211 I2S input -> ring -> USB IN. The I2S clock is the master; the IN
// packet size is steered from the IN ring level, and the host mirrors it on OUT.

#ifndef AMYBOARD_USB_AUDIO_H
#define AMYBOARD_USB_AUDIO_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

// 44100: the PCM9211 is the I2S master from its 22.5792 MHz crystal (default).
// 48000: native firmware only, the ESP32-S3 is the I2S master (Phase 4e).
#ifndef AMYX_SAMPLE_RATE
#define AMYX_SAMPLE_RATE        44100
#endif
#define AMYX_N_CHANNELS         2
#define AMYX_BYTES_PER_SAMPLE   2
#define AMYX_BYTES_PER_FRAME    (AMYX_N_CHANNELS * AMYX_BYTES_PER_SAMPLE)
// Frames per 1 ms packet: nominal AMYX_FRAMES_NOM (44 / 48); the max is
// TUD_AUDIO_EP_SIZE's one frame more than ceil(rate / 1000): 46 / 49.
#define AMYX_FRAMES_NOM         (AMYX_SAMPLE_RATE / 1000)
#define AMYX_FRAMES_MAX         ((AMYX_SAMPLE_RATE + 999) / 1000 + 1)
// TUD_AUDIO_EP_SIZE(rate, 2, 2): 184 at 44.1 kHz, 196 at 48 kHz.
#define AMYX_EP_SIZE            (AMYX_FRAMES_MAX * 4)
// OUT alt 2: 4 channels (OUT 1/2 = dry to the DAC, OUT 3/4 = FX send / extra).
#define AMYX_OUT_MAX_CHANNELS   4
#define AMYX_EP_OUT4_SIZE       (AMYX_FRAMES_MAX * 8)   // TUD_AUDIO_EP_SIZE(rate, 2, 4): 368 / 392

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
    // OUT (host -> device, playback) USB side
    uint32_t out_packets;       // packets received
    uint32_t out_bytes;
    uint32_t out_frames;        // out_bytes / 4
    uint32_t out_odd_packets;   // packets whose size isn't a whole number of frames
    uint16_t out_pkt_min;       // smallest / largest packet since last reset (bytes)
    uint16_t out_pkt_max;
    uint32_t out_usb_frames_missed; // USB frames without a received packet, while streaming
    uint32_t out_incomplete;    // OUT packets after which GINTSTS.incompISOOUT was latched, while streaming
    uint32_t out_task_packets;  // packets that went through tud_task (before ISR hand-over)
    // OUT ring (ISR producer -> I2S write consumer), frames
    uint32_t out_ring_fill;     // fill at the last consumer pop (before popping)
    uint32_t out_ring_min;      // min / max of that while playing since reset
    uint32_t out_ring_max;
    uint32_t out_underruns;     // pops that found less than a block (silence inserted, re-prefill)
    uint32_t out_silence_frames;// frames of silence inserted by underruns
    uint32_t out_overruns;      // packets dropped because the ring was full
    uint32_t out_dropped_frames;
    uint32_t out_trim_frames;
    uint32_t out_rearm_late;    // OUT completions handled after the next SOF (EP retargeted to the current frame)   // frames dropped at playout start to land exactly on the prefill
    uint32_t out_played_frames; // frames taken from the ring by the consumer
    uint32_t out_starts;        // prefill -> playing transitions
    // IN (device -> host, capture; implicit feedback for OUT)
    uint32_t in_packets;        // packets queued
    uint32_t in_frames;         // audio frames queued
    uint32_t in_short_writes;   // FIFO took fewer bytes than offered
    uint32_t in_fifo_leftover;  // FIFO wasn't empty when a new packet was queued
    uint32_t in_usb_frames_missed;  // USB frames without a packet sent, while streaming
    uint32_t in_incomplete;     // IN packets after which GINTSTS.IISOIXFR was latched, while streaming
    // IN ring (I2S read producer -> ISR consumer), frames
    uint32_t in_ring_fill;      // fill after the last IN packet
    uint32_t in_ring_min;       // min / max of that while running since reset
    uint32_t in_ring_max;
    uint32_t in_ring_avg;       // smoothed fill (IIR, ~1 s), what the steering uses
    uint32_t in_underruns;      // IN packets that found less than n frames (zero-padded, re-prefill)
    uint32_t in_overruns;       // producer blocks dropped (ring full) while streaming
    uint32_t in_silence_frames; // frames sent as silence (prefill + underrun padding)
    uint32_t in_starts;
    uint32_t in_trim_frames;    // frames dropped at IN start to land exactly on in_target
    uint32_t in_rearm_late;     // IN completions handled after the next SOF (EP retargeted)
    int32_t in_corr_ppm;        // current IN packet-rate correction, ppm (+ = more frames)
    int32_t in_corr_min;        // min / max while running since reset
    int32_t in_corr_max;
    uint32_t in_n44, in_n45;    // packets of AMYX_FRAMES_NOM / +1 frames (44/45 at 44.1 kHz, 48/49 at 48 kHz)
    // I2S side
    uint32_t i2s_blocks_out;    // blocks written to the DAC by AMY's fill task
    uint32_t i2s_blocks_in;     // blocks read from the ADC
    uint32_t i2s_rd_wait_us;    // last read's wait for the RX DMA
    uint32_t i2s_wr_wait_us;    // last write's wait for a free TX DMA descriptor
    uint32_t i2s_wr_wait_max_us;
    uint32_t i2s_period_max_us; // longest gap between two block reads (nominal: one block)
    uint32_t i2s_late_blocks;   // reads more than 1.5 blocks after the previous one
    uint32_t i2s_lost_blocks;   // blocks lost in stalls longer than the DMA queue (rings resynced)
    uint32_t i2s_short_reads;
    uint32_t i2s_short_writes;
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

// Runtime configuration (tulip.usb_audio()).
#define AMYX_MIX_USB_AMY  0     // DAC = sat(AMY + USB)  (default)
#define AMYX_MIX_USB_ONLY 1     // DAC = USB
#define AMYX_MIX_AMY_ONLY 2     // DAC = AMY (USB OUT still consumed, discarded)
#define AMYX_SRC_ADC      0     // USB IN = PCM9211 input, raw (default)
#define AMYX_SRC_LOOPBACK 1     // USB IN = USB OUT, via the rings, clocked by I2S (no codecs)
#define AMYX_SRC_SINE     2     // USB IN = 440 Hz -12 dBFS test sine, clocked by I2S
#define AMYX_CH34_AMY     0     // OUT 3/4 -> AMY's AUDIO_EXT0/1 oscillators (default)
#define AMYX_CH34_DRY     1     // OUT 3/4 -> mixed straight into the DAC with OUT 1/2
#define AMYX_CH34_OFF     2     // OUT 3/4 ignored
typedef struct {
    uint8_t mix;
    uint8_t in_source;
    uint8_t ch34;
    uint16_t out_prefill;       // frames in the OUT ring before playout starts
    uint16_t in_target;         // IN ring average fill the steering aims for (frames)
} usb_audio_config_t;
void usb_audio_get_config(usb_audio_config_t *cfg);
void usb_audio_set_config(const usb_audio_config_t *cfg);  // values are clamped
// Text config for the SysEx channel ('zX' 'A' [text]): "mix=..;ch34=..;source=..;prefill=N;in_target=N".
// Empty text only reads. Returns 0 or -1 (error text in out).
int usb_audio_ctrl(const char *text, char *out, size_t outlen);
// Copies up to max trace entries (oldest first); returns the number copied.
uint32_t usb_audio_get_trace(usb_audio_trace_t *out, uint32_t max);
void usb_audio_reset_stats(void);

// I2S block hooks, once per block in this order (block = AMYX_BLOCK_FRAMES
// stereo frames of 32-bit slots, MSB-aligned). The dev build calls them from
// its I2S wrappers in AMY's fill task, the native firmware from its audio task.
//   block_in:  after the RX read (t0/t1: before/after the read, esp_timer us).
//              Takes this block's OUT from the ring and pushes the ADC (or
//              loopback/sine) block to the IN ring.
//   block_out: returns the block to write: synth with OUT mixed in, or USB
//              only when synth is NULL.
//   block_written: after the TX write (wait_us: time blocked in the write).
void usb_audio_block_in(const int32_t *adc, size_t bytes_read, int64_t t0, int64_t t1);
const int32_t *usb_audio_block_out(const int32_t *synth);
void usb_audio_block_written(size_t bytes_written, uint32_t wait_us);

// DSP slot host (native firmware), between block_in and the write:
//   block_usb:       this block's USB OUT 1/2 and 3/4 (packed S16 stereo,
//                    BLOCK frames, zero past the returned count of real frames)
//   block_in_frames: the block that goes to USB IN (adc / loopback / sine)
//   set_in_hold:     true = block_in leaves the IN push to block_in_push()
//   block_out_external: the caller writes its own DAC block (stats only)
uint32_t usb_audio_block_usb(const uint32_t **ch12, const uint32_t **ch34);
uint8_t usb_audio_alt_out(void);   // the playback AS interface's alt setting (0 = not streaming)
// This block's USB OUT data: the stream index (frames since the OUT stream start) of its first
// frame, and the frames taken (*got; the rest of the block is silence)
uint32_t usb_audio_out_pos(uint32_t *got);
void usb_audio_stream_diag(uint32_t d[5]);   // debug: dropall, trim, overrun frames, packets before the first pop, head base
const uint32_t *usb_audio_block_in_frames(void);
void usb_audio_set_in_hold(bool hold);
void usb_audio_block_in_push(const uint32_t *frames);
void usb_audio_block_out_external(void);

#endif // AMYBOARD_USB_AUDIO_H
