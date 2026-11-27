// usb_audio.c -- AMYboard USB expander mode: UAC2 class callbacks (Phase 0).
//
// Built only with -DAMYBOARD_EXPANDER=1. Dummy audio:
//   - capture (IN, EP 0x83): a phase-continuous 440 Hz sine at about -12 dBFS
//     on both channels, S16_LE stereo, 44 or 45 frames per 1 ms USB frame
//     from a 44.1 frames/ms accumulator;
//   - playback (OUT, EP 0x03): drained from TinyUSB's FIFO and discarded,
//     with counters.
// The IN endpoint doubles as implicit feedback for the OUT stream, so the
// host paces playback from the number of frames we send per packet.
//
// All callbacks run from tud_task(), which MicroPython runs from its
// scheduler (shared/tinyusb/mp_usbd.c), i.e. on the same task that services
// tulip.usb_audio_stats() -- no locking needed.

#include "py/mpconfig.h"

#if MICROPY_HW_ENABLE_USBDEV && defined(AMYBOARD_USB_EXPANDER)

#include <math.h>
#include <string.h>
#include "tusb.h"
#include "usb_audio.h"

//--------------------------------------------------------------------+
// DWC2 registers we peek/poke directly. Base as in tinyusb
// portable/synopsys/dwc2/dwc2_esp32.h.
//--------------------------------------------------------------------+
#define DWC2_BASE           0x60080000UL
#define DWC2_REG(off)       (*(volatile uint32_t *)(DWC2_BASE + (off)))
#define DWC2_GINTSTS        DWC2_REG(0x014)
#define DWC2_DSTS           DWC2_REG(0x808)
#define DWC2_DIEPCTL(n)     DWC2_REG(0x900 + 0x20 * (n))
#define DWC2_DOEPCTL(n)     DWC2_REG(0xB00 + 0x20 * (n))
#define GINTSTS_IISOIXFR    (1u << 20)   // incomplete isochronous IN
#define GINTSTS_INCOMPISOOUT (1u << 21)  // incomplete isochronous OUT
#define EPCTL_EONUM         (1u << 16)   // even/odd frame of the iso EP (read)

static inline uint32_t usb_frame_number(void) {
    return (DWC2_DSTS >> 8) & 0x3FFF;
}

// Signed difference of two 14-bit frame numbers.
static inline int32_t frame_diff(uint32_t a, uint32_t b) {
    return (int32_t)(((a - b + 0x2000) & 0x3FFF)) - 0x2000;
}

// Note on iso timing: dcd_dwc2.c arms an iso EP for the frame *after* the one
// it is armed in, and our EPs are re-armed from tud_task(), i.e. from the
// MicroPython scheduler (lowest-priority task on core 1, preempted by AMY's
// fill-buffer task once per AMY block). A re-arm that slips past a SOF loses
// that frame's packet. Phase 0 leaves this as is; the counters and the trace
// below quantify it. TODO(Phase 1): service the iso EPs from the ISR / a
// high-priority task.

// Debug trace of the last AMYX_TRACE_N packet completions:
// dir (0 = OUT, 1 = IN), frame at completion callback (before re-arm),
// EONUM before re-arm, frame after re-arm, EONUM after re-arm, GINTSTS incomplete bits.
#define AMYX_TRACE_N 64
static usb_audio_trace_t trace[AMYX_TRACE_N];
static uint32_t trace_pos;
static usb_audio_trace_t *trace_cur[2];

static void trace_pre(uint8_t dir, volatile uint32_t *ctl) {
    usb_audio_trace_t *t = &trace[trace_pos++ % AMYX_TRACE_N];
    t->dir = dir;
    t->fn_pre = (uint16_t)usb_frame_number();
    t->eo_pre = (*ctl & EPCTL_EONUM) ? 1 : 0;
    t->incomplete = (uint8_t)((DWC2_GINTSTS >> 20) & 3);
    t->fn_post = 0xFFFF;
    t->eo_post = 0xFF;
    trace_cur[dir] = t;
}

static void trace_post(uint8_t dir, volatile uint32_t *ctl) {
    usb_audio_trace_t *t = trace_cur[dir];
    if (t) {
        t->fn_post = (uint16_t)usb_frame_number();
        t->eo_post = (*ctl & EPCTL_EONUM) ? 1 : 0;
        trace_cur[dir] = NULL;
    }
}

uint32_t usb_audio_get_trace(usb_audio_trace_t *out, uint32_t max) {
    uint32_t n = trace_pos < AMYX_TRACE_N ? trace_pos : AMYX_TRACE_N;
    if (n > max) {
        n = max;
    }
    for (uint32_t i = 0; i < n; i++) {
        out[i] = trace[(trace_pos - n + i) % AMYX_TRACE_N];
    }
    return n;
}

#define SINE_FREQ_HZ   440.0f
#define SINE_AMPLITUDE 8231.0f   // 32767 * 10^(-12/20)

static usb_audio_stats_t stats = { .out_pkt_min = 0xFFFF };

typedef struct {
    int32_t last_fn;        // USB frame number at the previous packet, -1 = none
    uint32_t elapsed;       // sum of frame deltas since stream start / stats reset
    uint32_t measured;      // packets counted into elapsed
} ep_timing_t;

static ep_timing_t in_t = { -1, 0, 0 };
static ep_timing_t out_t = { -1, 0, 0 };

// Stream (re)start: forget the previous packet's frame, keep the totals.
static void timing_restart(ep_timing_t *t) {
    t->last_fn = -1;
}

static void timing_packet(ep_timing_t *t) {
    int32_t fn = (int32_t)usb_frame_number();
    if (t->last_fn >= 0) {
        int32_t d = frame_diff((uint32_t)fn, (uint32_t)t->last_fn);
        if (d > 0) {
            t->elapsed += (uint32_t)d;
        }
        t->measured++;
    }
    t->last_fn = fn;
}

static uint32_t timing_missed(const ep_timing_t *t) {
    return t->elapsed > t->measured ? t->elapsed - t->measured : 0;
}

// IN stream state
static uint32_t in_accum;        // frame accumulator, in 1/1000 frames
static float in_phase;           // radians, kept in [0, 2pi)
static int16_t in_buf[(AMYX_EP_SIZE / 2)];

// OUT stream state
static uint8_t out_buf[AMYX_EP_SIZE];

void usb_audio_reset_stats(void) {
    uint8_t alt_out = stats.alt_out, alt_in = stats.alt_in;
    memset(&stats, 0, sizeof(stats));
    stats.alt_out = alt_out;
    stats.alt_in = alt_in;
    stats.out_pkt_min = 0xFFFF;
    in_t.last_fn = -1;
    in_t.elapsed = in_t.measured = 0;
    out_t.last_fn = -1;
    out_t.elapsed = out_t.measured = 0;
}

void usb_audio_get_stats(usb_audio_stats_t *out) {
    *out = stats;
    if (out->out_pkt_min == 0xFFFF) {
        out->out_pkt_min = 0;
    }
    out->in_usb_frames_missed = timing_missed(&in_t);
    out->out_usb_frames_missed = timing_missed(&out_t);
}

//--------------------------------------------------------------------+
// Class-specific entity requests (only the clock source has controls)
//--------------------------------------------------------------------+

bool tud_audio_get_req_entity_cb(uint8_t rhport, tusb_control_request_t const *p_request) {
    audio_control_request_t const *req = (audio_control_request_t const *)p_request;

    if (req->bEntityID == AMYX_ENTITY_CLOCK) {
        if (req->bControlSelector == AUDIO_CS_CTRL_SAM_FREQ) {
            if (req->bRequest == AUDIO_CS_REQ_CUR) {
                audio_control_cur_4_t cur = { .bCur = (int32_t)tu_htole32(AMYX_SAMPLE_RATE) };
                return tud_audio_buffer_and_schedule_control_xfer(rhport, p_request, &cur, sizeof(cur));
            }
            if (req->bRequest == AUDIO_CS_REQ_RANGE) {
                audio_control_range_4_n_t(1) range = {
                    .wNumSubRanges = tu_htole16(1),
                    .subrange[0] = {
                        .bMin = (int32_t)tu_htole32(AMYX_SAMPLE_RATE),
                        .bMax = (int32_t)tu_htole32(AMYX_SAMPLE_RATE),
                        .bRes = 0,
                    },
                };
                return tud_audio_buffer_and_schedule_control_xfer(rhport, p_request, &range, sizeof(range));
            }
        } else if (req->bControlSelector == AUDIO_CS_CTRL_CLK_VALID &&
                   req->bRequest == AUDIO_CS_REQ_CUR) {
            audio_control_cur_1_t valid = { .bCur = 1 };
            return tud_audio_buffer_and_schedule_control_xfer(rhport, p_request, &valid, sizeof(valid));
        }
    }
    stats.req_rejected++;
    return false; // STALL
}

bool tud_audio_set_req_entity_cb(uint8_t rhport, tusb_control_request_t const *p_request, uint8_t *buf) {
    (void)rhport;
    audio_control_request_t const *req = (audio_control_request_t const *)p_request;

    // Both clock controls are read-only in the descriptor, but tolerate a host
    // that sets the frequency we already run at.
    if (req->bEntityID == AMYX_ENTITY_CLOCK &&
        req->bControlSelector == AUDIO_CS_CTRL_SAM_FREQ &&
        req->bRequest == AUDIO_CS_REQ_CUR &&
        req->wLength == sizeof(audio_control_cur_4_t)) {
        uint32_t freq = tu_le32toh(((audio_control_cur_4_t const *)buf)->bCur);
        stats.last_set_freq = freq;
        if (freq == AMYX_SAMPLE_RATE) {
            return true;
        }
    }
    stats.req_rejected++;
    return false; // STALL
}

//--------------------------------------------------------------------+
// Interface alt settings (stream start / stop)
//--------------------------------------------------------------------+

static void track_alt(tusb_control_request_t const *p_request, bool closing) {
    uint8_t itf = tu_u16_low(tu_le16toh(p_request->wIndex));
    uint8_t alt = closing ? 0 : tu_u16_low(tu_le16toh(p_request->wValue));
    if (itf == AMYX_ITF_AUDIO_OUT) {
        stats.alt_out = alt;
        timing_restart(&out_t);
    } else if (itf == AMYX_ITF_AUDIO_IN) {
        stats.alt_in = alt;
        timing_restart(&in_t);
    }
}

bool tud_audio_set_itf_close_EP_cb(uint8_t rhport, tusb_control_request_t const *p_request) {
    (void)rhport;
    track_alt(p_request, true);
    return true;
}

bool tud_audio_set_itf_cb(uint8_t rhport, tusb_control_request_t const *p_request) {
    (void)rhport;
    stats.set_itf_count++;
    track_alt(p_request, false);
    return true;
}

static void poll_incomplete(void) {
    uint32_t g = DWC2_GINTSTS & (GINTSTS_IISOIXFR | GINTSTS_INCOMPISOOUT);
    if (g) {
        if (g & GINTSTS_IISOIXFR) {
            stats.in_incomplete++;
        }
        if (g & GINTSTS_INCOMPISOOUT) {
            stats.out_incomplete++;
        }
        DWC2_GINTSTS = g; // write-1-to-clear; TinyUSB doesn't use these bits
    }
}

//--------------------------------------------------------------------+
// IN (capture): pre_load is called before every IN packet is queued. With
// CFG_TUD_AUDIO_EP_IN_FLOW_CONTROL = 0, audiod_tx_done_cb() then sends
// min(FIFO count, ep size) bytes, i.e. exactly what we write here.
// It's also called once from SET_INTERFACE (first packet, before
// tud_audio_set_itf_cb).
//--------------------------------------------------------------------+

bool tud_audio_tx_done_pre_load_cb(uint8_t rhport, uint8_t func_id, uint8_t ep_in, uint8_t cur_alt_setting) {
    (void)rhport;
    (void)func_id;
    if (cur_alt_setting == 0) {
        return true;
    }
    trace_pre(1, &DWC2_DIEPCTL(ep_in & 0x0F));
    poll_incomplete();
    timing_packet(&in_t);

    tu_fifo_t *ff = tud_audio_get_ep_in_ff();
    if (ff && tu_fifo_count(ff)) {
        // Should never happen: every packet drains what the previous call wrote.
        stats.in_fifo_leftover++;
        tu_fifo_clear(ff);
    }

    in_accum += AMYX_SAMPLE_RATE;        // frames * 1000 per ms
    uint32_t n = in_accum / 1000;        // 44 or 45
    in_accum -= n * 1000;

    const float dphi = 2.0f * (float)M_PI * SINE_FREQ_HZ / (float)AMYX_SAMPLE_RATE;
    for (uint32_t i = 0; i < n; i++) {
        int16_t s = (int16_t)lrintf(SINE_AMPLITUDE * sinf(in_phase));
        in_buf[2 * i] = s;
        in_buf[2 * i + 1] = s;
        in_phase += dphi;
        if (in_phase >= 2.0f * (float)M_PI) {
            in_phase -= 2.0f * (float)M_PI;
        }
    }
    uint16_t want = (uint16_t)(n * AMYX_BYTES_PER_FRAME);
    uint16_t wrote = tud_audio_write(in_buf, want);
    if (wrote < want) {
        stats.in_short_writes++;
    }
    stats.in_packets++;
    stats.in_frames += wrote / AMYX_BYTES_PER_FRAME;
    return true;
}

bool tud_audio_tx_done_post_load_cb(uint8_t rhport, uint16_t n_bytes_copied, uint8_t func_id, uint8_t ep_in, uint8_t cur_alt_setting) {
    (void)rhport;
    (void)n_bytes_copied;
    (void)func_id;
    if (cur_alt_setting != 0) {
        trace_post(1, &DWC2_DIEPCTL(ep_in & 0x0F));
    }
    return true;
}

//--------------------------------------------------------------------+
// OUT (playback): drain and discard. pre_read runs before the EP is
// re-armed, post_read after.
//--------------------------------------------------------------------+

bool tud_audio_rx_done_pre_read_cb(uint8_t rhport, uint16_t n_bytes_received, uint8_t func_id, uint8_t ep_out, uint8_t cur_alt_setting) {
    (void)rhport;
    (void)n_bytes_received;
    (void)func_id;
    (void)cur_alt_setting;
    trace_pre(0, &DWC2_DOEPCTL(ep_out & 0x0F));
    return true;
}

bool tud_audio_rx_done_post_read_cb(uint8_t rhport, uint16_t n_bytes_received, uint8_t func_id, uint8_t ep_out, uint8_t cur_alt_setting) {
    (void)rhport;
    (void)func_id;
    (void)cur_alt_setting;

    trace_post(0, &DWC2_DOEPCTL(ep_out & 0x0F));
    poll_incomplete();
    timing_packet(&out_t);

    stats.out_packets++;
    if (n_bytes_received % AMYX_BYTES_PER_FRAME) {
        stats.out_odd_packets++;
    }
    if (n_bytes_received < stats.out_pkt_min) {
        stats.out_pkt_min = n_bytes_received;
    }
    if (n_bytes_received > stats.out_pkt_max) {
        stats.out_pkt_max = n_bytes_received;
    }

    uint16_t got;
    while ((got = tud_audio_read(out_buf, sizeof(out_buf))) > 0) {
        stats.out_bytes += got;
    }
    stats.out_frames = stats.out_bytes / AMYX_BYTES_PER_FRAME;
    return true;
}

#endif // MICROPY_HW_ENABLE_USBDEV && AMYBOARD_USB_EXPANDER
