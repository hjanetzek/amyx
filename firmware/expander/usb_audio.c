// usb_audio.c -- AMYboard USB expander mode: UAC2 class callbacks + ISR-level
// iso streaming (Phase 0).
//
// Built only with -DAMYBOARD_EXPANDER=1. Dummy audio:
//   - capture (IN, EP 0x83): a phase-continuous 440 Hz sine at about -12 dBFS
//     on both channels, S16_LE stereo, 44 or 45 frames per 1 ms USB frame
//     from a 44.1 frames/ms accumulator;
//   - playback (OUT, EP 0x03): received and discarded, with counters.
// The IN endpoint doubles as implicit feedback for the OUT stream, so the
// host paces playback from the number of frames we send per packet.
//
// Timing. DWC2 (slave mode) holds one armed transfer per iso EP, and the dcd
// arms it for the frame after the one it is armed in. TinyUSB's audio class
// re-arms from tud_task(), which MicroPython runs from its scheduler (the
// lowest-priority task on core 1), and every time that latency crossed a SOF
// a frame was lost (13-24% of IN frames, ~25% of OUT packets; the host also
// mirrors missing IN packets as missing OUT packets). So once a stream is
// running, its EP completions are taken in the USB ISR instead
// (amyx_iso_xfer_isr(), called by the patched usb_dcd_dwc2.c) and the next
// packet is armed right there, in the same frame. TinyUSB's audio class still
// owns everything else: descriptors, SET_INTERFACE, EP activation, the first
// packet of each stream, and the stream stop (after which the hook declines
// and completions go back to the class, which then stops re-arming).
//
// Context: the tud_audio_*_cb callbacks run from tud_task (MicroPython task);
// amyx_iso_xfer_isr() runs in the USB interrupt on core 1 -- integer only, no
// FPU. Shared counters are 32-bit (atomic loads/stores); the stats reset and
// snapshot mask interrupts briefly.

#include "py/mpconfig.h"

#if MICROPY_HW_ENABLE_USBDEV && defined(AMYBOARD_USB_EXPANDER)

#include <math.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "tusb.h"
#include "device/dcd.h"
#include "usb_audio.h"

//--------------------------------------------------------------------+
// DWC2 registers we read directly. Base as in tinyusb
// portable/synopsys/dwc2/dwc2_esp32.h.
//--------------------------------------------------------------------+
#define DWC2_BASE           0x60080000UL
#define DWC2_REG(off)       (*(volatile uint32_t *)(DWC2_BASE + (off)))
#define DWC2_GINTSTS        DWC2_REG(0x014)
#define DWC2_DSTS           DWC2_REG(0x808)
#define DWC2_DIEPCTL(n)     DWC2_REG(0x900 + 0x20 * (n))
#define DWC2_DOEPCTL(n)     DWC2_REG(0xB00 + 0x20 * (n))
#define GINTSTS_IISOIXFR    (1u << 20)   // incomplete isochronous IN (latched, not used by TinyUSB)
#define GINTSTS_INCOMPISOOUT (1u << 21)  // incomplete isochronous OUT (ditto)
#define EPCTL_EONUM         (1u << 16)   // even/odd frame of the iso EP

// DSTS.FNSOF is 14 bits wide, but at Full Speed the frame number is the
// 11-bit SOF frame number (wraps at 2048).
static inline uint32_t usb_frame_number(void) {
    return (DWC2_DSTS >> 8) & 0x7FF;
}

// Frames from b to a.
static inline uint32_t frame_delta(uint32_t a, uint32_t b) {
    return (a - b) & 0x7FF;
}

static usb_audio_stats_t stats = { .out_pkt_min = 0xFFFF };

// Streams handed over to the ISR. Set from the task callbacks once TinyUSB has
// activated the EP, cleared when the host closes the stream.
static volatile bool in_isr_active;
static volatile bool out_isr_active;
static int32_t in_last_fn = -1;   // USB frame of the previous IN/OUT completion (ISR)
static int32_t out_last_fn = -1;

//--------------------------------------------------------------------+
// Debug trace of the last AMYX_TRACE_N ISR completions.
//--------------------------------------------------------------------+
#define AMYX_TRACE_N 64
static usb_audio_trace_t trace[AMYX_TRACE_N];
static uint32_t trace_pos;

static inline usb_audio_trace_t *trace_pre(uint8_t dir, uint32_t fn, volatile uint32_t *ctl, uint32_t incomplete) {
    usb_audio_trace_t *t = &trace[trace_pos++ % AMYX_TRACE_N];
    t->dir = dir;
    t->fn_pre = (uint16_t)fn;
    t->eo_pre = (*ctl & EPCTL_EONUM) ? 1 : 0;
    t->incomplete = (uint8_t)(incomplete >> 20);
    return t;
}

static inline void trace_post(usb_audio_trace_t *t, volatile uint32_t *ctl) {
    t->fn_post = (uint16_t)usb_frame_number();
    t->eo_post = (*ctl & EPCTL_EONUM) ? 1 : 0;
}

uint32_t usb_audio_get_trace(usb_audio_trace_t *out, uint32_t max) {
    uint32_t irq = portSET_INTERRUPT_MASK_FROM_ISR();
    uint32_t n = trace_pos < AMYX_TRACE_N ? trace_pos : AMYX_TRACE_N;
    if (n > max) {
        n = max;
    }
    for (uint32_t i = 0; i < n; i++) {
        out[i] = trace[(trace_pos - n + i) % AMYX_TRACE_N];
    }
    portCLEAR_INTERRUPT_MASK_FROM_ISR(irq);
    return n;
}

//--------------------------------------------------------------------+
// Sine generator, integer only (runs in the ISR).
//--------------------------------------------------------------------+
#define SINE_TAB_BITS  10
#define SINE_TAB_N     (1u << SINE_TAB_BITS)
#define SINE_AMPLITUDE 8231.0f            // 32767 * 10^(-12/20)
// 440 Hz: round(440 * 2^32 / 44100); frequency error < 1e-5 Hz.
#define SINE_PHASE_INC 42852282u

static int16_t sine_tab[SINE_TAB_N + 1];
static bool sine_tab_ready;
static uint32_t in_phase;          // 32-bit phase accumulator
static uint32_t in_accum;          // frame accumulator, in 1/1000 frames

static void sine_tab_init(void) {  // task context (uses the FPU)
    if (sine_tab_ready) {
        return;
    }
    for (uint32_t i = 0; i <= SINE_TAB_N; i++) {
        sine_tab[i] = (int16_t)lrintf(SINE_AMPLITUDE * sinf(2.0f * (float)M_PI * (float)i / (float)SINE_TAB_N));
    }
    sine_tab_ready = true;
}

// Fills buf with the next 44 or 45 stereo frames; returns the frame count.
static uint32_t gen_packet(int16_t *buf) {
    in_accum += AMYX_SAMPLE_RATE;        // frames * 1000 per ms
    uint32_t n = in_accum / 1000;        // 44 or 45
    in_accum -= n * 1000;
    for (uint32_t i = 0; i < n; i++) {
        uint32_t idx = in_phase >> (32 - SINE_TAB_BITS);
        int32_t frac = (int32_t)((in_phase >> (32 - SINE_TAB_BITS - 15)) & 0x7FFF);
        int32_t a = sine_tab[idx], b = sine_tab[idx + 1];
        int16_t s = (int16_t)(a + (((b - a) * frac) >> 15));
        buf[2 * i] = s;
        buf[2 * i + 1] = s;
        in_phase += SINE_PHASE_INC;
    }
    return n;
}

static int16_t in_isr_buf[2][AMYX_EP_SIZE / 2];
static uint8_t in_isr_buf_idx;
static uint8_t out_isr_buf[AMYX_EP_SIZE];
static uint8_t out_task_buf[AMYX_EP_SIZE];

//--------------------------------------------------------------------+
// Stats
//--------------------------------------------------------------------+

void usb_audio_reset_stats(void) {
    uint32_t irq = portSET_INTERRUPT_MASK_FROM_ISR();
    uint8_t alt_out = stats.alt_out, alt_in = stats.alt_in;
    memset(&stats, 0, sizeof(stats));
    stats.alt_out = alt_out;
    stats.alt_in = alt_in;
    stats.out_pkt_min = 0xFFFF;
    in_last_fn = -1;
    out_last_fn = -1;
    portCLEAR_INTERRUPT_MASK_FROM_ISR(irq);
}

void usb_audio_get_stats(usb_audio_stats_t *out) {
    uint32_t irq = portSET_INTERRUPT_MASK_FROM_ISR();
    *out = stats;
    portCLEAR_INTERRUPT_MASK_FROM_ISR(irq);
    if (out->out_pkt_min == 0xFFFF) {
        out->out_pkt_min = 0;
    }
}

static void count_out_packet(uint16_t len) {
    stats.out_packets++;
    stats.out_bytes += len;
    stats.out_frames = stats.out_bytes / AMYX_BYTES_PER_FRAME;
    if (len % AMYX_BYTES_PER_FRAME) {
        stats.out_odd_packets++;
    }
    if (len < stats.out_pkt_min) {
        stats.out_pkt_min = len;
    }
    if (len > stats.out_pkt_max) {
        stats.out_pkt_max = len;
    }
}

//--------------------------------------------------------------------+
// ISR path (called from usb_dcd_dwc2.c on every non-EP0 XFRC)
//--------------------------------------------------------------------+

bool amyx_iso_xfer_isr(uint8_t rhport, uint8_t ep_addr, uint8_t const *data, uint16_t len) {
    if (ep_addr == AMYX_EP_AUDIO_OUT) {
        if (!out_isr_active) {
            return false;
        }
        uint32_t fn = usb_frame_number();
        uint32_t inc = DWC2_GINTSTS & GINTSTS_INCOMPISOOUT;
        if (inc) {
            DWC2_GINTSTS = inc;  // write-1-to-clear
            stats.out_incomplete++;
        }
        if (out_last_fn >= 0) {
            uint32_t d = frame_delta(fn, (uint32_t)out_last_fn);
            if (d > 1) {
                stats.out_usb_frames_missed += d - 1;
            }
        }
        out_last_fn = (int32_t)fn;
        usb_audio_trace_t *t = trace_pre(0, fn, &DWC2_DOEPCTL(AMYX_EP_AUDIO_OUT & 0x0F), inc);

        // Phase 0: data is discarded. Phase 1 pushes it into the DAC ring here.
        (void)data;
        count_out_packet(len);

        dcd_edpt_xfer(rhport, AMYX_EP_AUDIO_OUT, out_isr_buf, AMYX_EP_SIZE);
        trace_post(t, &DWC2_DOEPCTL(AMYX_EP_AUDIO_OUT & 0x0F));
        return true;
    }

    if (ep_addr == AMYX_EP_AUDIO_IN) {
        if (!in_isr_active) {
            return false;
        }
        uint32_t fn = usb_frame_number();
        uint32_t inc = DWC2_GINTSTS & GINTSTS_IISOIXFR;
        if (inc) {
            DWC2_GINTSTS = inc;
            stats.in_incomplete++;
        }
        if (in_last_fn >= 0) {
            uint32_t d = frame_delta(fn, (uint32_t)in_last_fn);
            if (d > 1) {
                stats.in_usb_frames_missed += d - 1;
            }
        }
        in_last_fn = (int32_t)fn;
        usb_audio_trace_t *t = trace_pre(1, fn, &DWC2_DIEPCTL(AMYX_EP_AUDIO_IN & 0x0F), inc);

        // Alternate buffers: the TX FIFO is filled from xfer->buffer later in
        // this same interrupt (TXFE), but don't rely on it.
        int16_t *buf = in_isr_buf[in_isr_buf_idx ^= 1];
        uint32_t n = gen_packet(buf);
        stats.in_packets++;
        stats.in_frames += n;

        dcd_edpt_xfer(rhport, AMYX_EP_AUDIO_IN, (uint8_t *)buf, (uint16_t)(n * AMYX_BYTES_PER_FRAME));
        trace_post(t, &DWC2_DIEPCTL(AMYX_EP_AUDIO_IN & 0x0F));
        return true;
    }

    return false;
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

static void set_stream(uint8_t itf, uint8_t alt) {
    if (itf == AMYX_ITF_AUDIO_OUT) {
        stats.alt_out = alt;
        if (alt) {
            // The EP was activated and its first transfer armed by TinyUSB
            // just before this callback; hand the following ones to the ISR.
            uint32_t irq = portSET_INTERRUPT_MASK_FROM_ISR();
            out_last_fn = -1;
            DWC2_GINTSTS = GINTSTS_INCOMPISOOUT;
            out_isr_active = true;
            portCLEAR_INTERRUPT_MASK_FROM_ISR(irq);
        } else {
            out_isr_active = false;
        }
    } else if (itf == AMYX_ITF_AUDIO_IN) {
        stats.alt_in = alt;
        if (!alt) {
            in_isr_active = false;
        }
        // IN is handed to the ISR in tud_audio_tx_done_pre_load_cb (before
        // TinyUSB queues the first packet).
    }
}

bool tud_audio_set_itf_close_EP_cb(uint8_t rhport, tusb_control_request_t const *p_request) {
    (void)rhport;
    set_stream(tu_u16_low(tu_le16toh(p_request->wIndex)), 0);
    return true;
}

bool tud_audio_set_itf_cb(uint8_t rhport, tusb_control_request_t const *p_request) {
    (void)rhport;
    stats.set_itf_count++;
    set_stream(tu_u16_low(tu_le16toh(p_request->wIndex)), tu_u16_low(tu_le16toh(p_request->wValue)));
    return true;
}

//--------------------------------------------------------------------+
// Task path: the first packet of each IN stream (queued by TinyUSB from
// SET_INTERFACE), and any OUT packets that complete before the stream is
// handed to the ISR. With CFG_TUD_AUDIO_EP_IN_FLOW_CONTROL = 0,
// audiod_tx_done_cb() sends min(FIFO count, ep size), i.e. what we write.
//--------------------------------------------------------------------+

bool tud_audio_tx_done_pre_load_cb(uint8_t rhport, uint8_t func_id, uint8_t ep_in, uint8_t cur_alt_setting) {
    (void)rhport;
    (void)func_id;
    (void)ep_in;
    if (cur_alt_setting == 0) {
        return true;
    }
    sine_tab_init();

    tu_fifo_t *ff = tud_audio_get_ep_in_ff();
    if (ff && tu_fifo_count(ff)) {
        stats.in_fifo_leftover++;
        tu_fifo_clear(ff);
    }

    int16_t buf[AMYX_EP_SIZE / 2];
    uint32_t irq = portSET_INTERRUPT_MASK_FROM_ISR();
    uint32_t n = gen_packet(buf);
    in_last_fn = -1;
    DWC2_GINTSTS = GINTSTS_IISOIXFR;
    in_isr_active = true;   // completions of this packet onward: ISR
    portCLEAR_INTERRUPT_MASK_FROM_ISR(irq);

    uint16_t want = (uint16_t)(n * AMYX_BYTES_PER_FRAME);
    uint16_t wrote = tud_audio_write(buf, want);
    if (wrote < want) {
        stats.in_short_writes++;
    }
    stats.in_packets++;
    stats.in_frames += wrote / AMYX_BYTES_PER_FRAME;
    return true;
}

bool tud_audio_rx_done_post_read_cb(uint8_t rhport, uint16_t n_bytes_received, uint8_t func_id, uint8_t ep_out, uint8_t cur_alt_setting) {
    (void)rhport;
    (void)func_id;
    (void)ep_out;
    (void)cur_alt_setting;
    uint32_t irq = portSET_INTERRUPT_MASK_FROM_ISR();
    count_out_packet(n_bytes_received);
    stats.out_task_packets++;
    portCLEAR_INTERRUPT_MASK_FROM_ISR(irq);
    while (tud_audio_read(out_task_buf, sizeof(out_task_buf)) > 0) {
    }
    return true;
}

#endif // MICROPY_HW_ENABLE_USBDEV && AMYBOARD_USB_EXPANDER
