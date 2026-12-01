// usb_audio.c -- AMYboard USB expander mode: UAC2 class callbacks, ISR-level
// iso streaming and the audio path to/from AMY's I2S (Phase 1).
//
// Built only with -DAMYBOARD_EXPANDER=1.
//
// Data flow (S16_LE stereo, 44.1 kHz):
//
//   USB OUT (EP 0x03) --ISR--> out_ring --AMY fill task, I2S write--> mix --> PCM5101A
//   PCM9211 --AMY fill task, I2S read--> in_ring --ISR--> USB IN (EP 0x83)
//
// Hook points (no amy change): the expander build links with
// -Wl,--wrap=i2s_channel_read/-Wl,--wrap=i2s_channel_write. On AMYboard the only
// I2S user is AMY's fill task (amy/src/i2s.c, esp_fill_audio_buffer_task):
// every AMY block it reads one block of raw ADC samples (32-bit slots) and,
// after rendering, writes one block of 32-bit DAC samples (AMY's int16 << 16).
// The wrappers see exactly those blocks:
//   - read: after the real read, the raw ADC block (before any AMY
//     processing) is converted to S16 and pushed into in_ring;
//   - write: AMY_BLOCK_SIZE frames are popped from out_ring and mixed into a
//     copy of AMY's block (saturating, gain 1.0) before the real write.
// So the PCM9211 I2S clock (the ESP32 is I2S slave on AMYboard) is the master
// for both rings.
//
// Clock: the USB side can't be slaved to I2S directly, so the IN packet size
// (44 or 45 frames) is steered from in_ring's smoothed fill level: a bounded
// (+-1000 ppm) proportional correction on the nominal 44.1 frames/ms. Only
// packet sizes change, never the sample stream, so there's nothing audible.
// Under implicit feedback the host sends OUT packets with the sizes of the IN
// packets it received, so out_ring receives what I2S consumes and stays level.
//
// USB timing: DWC2 holds one armed transfer per iso EP and arms it for the next
// frame, so iso completions are taken in the USB ISR (amyx_iso_xfer_isr(),
// called by the patched usb_dcd_dwc2.c) and re-armed there, in the same frame.
// TinyUSB's audio class owns control, SET_INTERFACE, EP activation, the first
// packet of each stream and the stream stop.
//
// Contexts: tud_audio_*_cb run from tud_task (MicroPython task or, in the
// native firmware, its USB task; core 1); amyx_iso_xfer_isr() in the USB
// interrupt (core 1, integer only, no FPU); the block hooks in the I2S block
// loop (AMY's fill task through the I2S wrappers, or the native audio task).
//
// Native firmware (AMYX_NATIVE, amyx_port.h): no AMY. Its block loop calls
// usb_audio_block_in() / usb_audio_block_out() / usb_audio_block_written()
// itself (the same code the dev build's wrappers call); OUT 1/2 (and 3/4 with
// ch34=dry) go to the DAC, ch34=amy and the AMY mix modes are refused.
// Each ring has exactly one producer and one consumer; indices are free-running
// 32-bit counters published with release/acquire atomics.

#include "amyx_port.h"

#if AMYX_ENABLED

#include <math.h>
#include <string.h>
#include <stdlib.h>
#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "driver/i2s_std.h"
#include "esp_timer.h"
#include "tusb.h"
#include "device/dcd.h"
#include "usb_audio.h"
#include "usb_midi.h"

#if AMYX_HAVE_AMY
_Static_assert(AMY_NCHANS == AMYX_N_CHANNELS, "AMY must be stereo");
_Static_assert(AMY_SAMPLE_RATE == AMYX_SAMPLE_RATE, "AMY must run at 44.1 kHz");
#endif

#define BLOCK_FRAMES      AMYX_BLOCK_FRAMES
#define I2S_BLOCK_BYTES   (BLOCK_FRAMES * AMYX_N_CHANNELS * sizeof(int32_t))
// +64 prefill: in the dev build OUT is taken in the I2S read wrapper, before
// AMY renders the block (see cfg below). Without AMY there's no render time.
#if AMYX_HAVE_AMY
#define OUT_PREFILL_RENDER 64
#else
#define OUT_PREFILL_RENDER 0
#endif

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

static inline uint32_t frame_delta(uint32_t a, uint32_t b) {
    return (a - b) & 0x7FF;
}

static usb_audio_stats_t stats = { .out_pkt_min = 0xFFFF, .out_ring_min = 0xFFFFFFFF, .in_ring_min = 0xFFFFFFFF };

static usb_audio_config_t cfg = {
#if AMYX_HAVE_AMY
    .mix = AMYX_MIX_USB_AMY,
    .ch34 = AMYX_CH34_AMY,
#else
    .mix = AMYX_MIX_USB_ONLY,
    .ch34 = AMYX_CH34_DRY,
#endif
    .in_source = AMYX_SRC_ADC,
    // Defaults scale with the AMY block (a pop takes a whole block, a push
    // adds one): at least half a block or ~2 ms (96 frames, two USB packets
    // plus scheduling jitter) of margin, whichever is larger.
    // +64: OUT is taken in the I2S read wrapper, i.e. before AMY renders the
    // block (Phase 1b, so OUT 3/4 reach AMY in the same block), which samples
    // the ring up to a render time earlier than the write wrapper did.
    .out_prefill = BLOCK_FRAMES + (BLOCK_FRAMES / 2 > 96 ? BLOCK_FRAMES / 2 : 96) + OUT_PREFILL_RENDER,
    .in_target = (BLOCK_FRAMES + BLOCK_FRAMES / 4 > BLOCK_FRAMES / 2 + 128) ?
                 BLOCK_FRAMES + BLOCK_FRAMES / 4 : BLOCK_FRAMES / 2 + 128,
};

//--------------------------------------------------------------------+
// SPSC frame rings (one frame = L | R << 16, i.e. the S16_LE byte order)
//--------------------------------------------------------------------+
#define OUT_RING_N 2048u   // 46 ms
#define IN_RING_N  2048u

typedef struct {
    uint32_t head;   // written by the producer only
    uint32_t tail;   // written by the consumer only
} ring_idx_t;

// OUT ring frames are 4 channels (8 bytes: ch1 | ch2 << 16, ch3 | ch4 << 16);
// 2-ch packets (alt 1) are stored with ch3/4 = 0.
static uint64_t out_ring[OUT_RING_N];
static uint32_t in_ring[IN_RING_N];
static ring_idx_t out_ri, in_ri;

static inline uint32_t ring_fill(ring_idx_t *r) {
    uint32_t h = __atomic_load_n(&r->head, __ATOMIC_ACQUIRE);
    uint32_t t = __atomic_load_n(&r->tail, __ATOMIC_ACQUIRE);
    return h - t;
}

// Producer side.
static inline void ring_write(uint32_t *buf, uint32_t size, ring_idx_t *r, const void *src, uint32_t n) {
    uint32_t h = r->head;
    uint32_t i = h & (size - 1);
    uint32_t first = size - i < n ? size - i : n;
    memcpy(&buf[i], src, first * 4);
    if (n > first) {
        memcpy(&buf[0], (const uint8_t *)src + first * 4, (n - first) * 4);
    }
    __atomic_store_n(&r->head, h + n, __ATOMIC_RELEASE);
}

// 8-byte-frame variants for the 4-ch OUT ring.
static inline void ring_write64(uint64_t *buf, uint32_t size, ring_idx_t *r, const void *src, uint32_t n) {
    uint32_t h = r->head;
    uint32_t i = h & (size - 1);
    uint32_t first = size - i < n ? size - i : n;
    memcpy(&buf[i], src, first * 8);
    if (n > first) {
        memcpy(&buf[0], (const uint8_t *)src + first * 8, (n - first) * 8);
    }
    __atomic_store_n(&r->head, h + n, __ATOMIC_RELEASE);
}

static inline void ring_read64(uint64_t *buf, uint32_t size, ring_idx_t *r, void *dst, uint32_t n) {
    uint32_t t = r->tail;
    uint32_t i = t & (size - 1);
    uint32_t first = size - i < n ? size - i : n;
    memcpy(dst, &buf[i], first * 8);
    if (n > first) {
        memcpy((uint8_t *)dst + first * 8, &buf[0], (n - first) * 8);
    }
    __atomic_store_n(&r->tail, t + n, __ATOMIC_RELEASE);
}

// Consumer side.
static inline void ring_read(uint32_t *buf, uint32_t size, ring_idx_t *r, void *dst, uint32_t n) {
    uint32_t t = r->tail;
    uint32_t i = t & (size - 1);
    uint32_t first = size - i < n ? size - i : n;
    memcpy(dst, &buf[i], first * 4);
    if (n > first) {
        memcpy((uint8_t *)dst + first * 4, &buf[0], (n - first) * 4);
    }
    __atomic_store_n(&r->tail, t + n, __ATOMIC_RELEASE);
}

static inline void ring_drop_all(ring_idx_t *r) {   // consumer side
    __atomic_store_n(&r->tail, __atomic_load_n(&r->head, __ATOMIC_ACQUIRE), __ATOMIC_RELEASE);
}

//--------------------------------------------------------------------+
// Stream state shared between the contexts
//--------------------------------------------------------------------+

// Streams handed over to the ISR. Set from the task callbacks once TinyUSB has
// activated the EP, cleared when the host closes the stream.
static volatile bool in_isr_active;
static volatile bool out_isr_active;
static volatile uint32_t out_gen;   // bumped on every OUT stream start (consumer resyncs)
// Stream position of the consumed frames (DSP host, compare protocol): out_ri.head at the stream
// start = stream frame 0; each pop records the stream index of its first frame (ring tail - base:
// trims, drop-alls and overrun-dropped packets are accounted for by the ring indices themselves)
static volatile uint32_t out_head_base;
static uint32_t out_pop_idx, out_pop_got;
// stream-start diagnostics (since the last OUT stream start): frames dropped by the consumer's
// gen resync, trimmed to the prefill, dropped by ring overruns; packets before the first pop
static uint32_t sd_dropall, sd_trim, sd_overrun, sd_pkts, sd_first_pop_seen;
static volatile uint32_t in_gen;    // bumped on every IN stream start (ISR resyncs)
static int32_t in_last_fn = -1;     // USB frame of the previous IN/OUT completion (ISR)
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
// Stats / config
//--------------------------------------------------------------------+

void usb_audio_reset_stats(void) {
    uint32_t irq = portSET_INTERRUPT_MASK_FROM_ISR();
    usb_audio_stats_t keep = stats;
    memset(&stats, 0, sizeof(stats));
    stats.alt_out = keep.alt_out;
    stats.alt_in = keep.alt_in;
    stats.out_ring_fill = keep.out_ring_fill;
    stats.in_ring_fill = keep.in_ring_fill;
    stats.in_ring_avg = keep.in_ring_avg;
    stats.in_corr_ppm = keep.in_corr_ppm;
    stats.in_corr_min = keep.in_corr_ppm;
    stats.in_corr_max = keep.in_corr_ppm;
    stats.out_pkt_min = 0xFFFF;
    stats.out_ring_min = 0xFFFFFFFF;
    stats.in_ring_min = 0xFFFFFFFF;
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
    if (out->out_ring_min == 0xFFFFFFFF) {
        out->out_ring_min = 0;
    }
    if (out->in_ring_min == 0xFFFFFFFF) {
        out->in_ring_min = 0;
    }
}

void usb_audio_get_config(usb_audio_config_t *c) {
    *c = cfg;
}

void usb_audio_set_config(const usb_audio_config_t *c) {
    usb_audio_config_t n = *c;
    if (n.mix > AMYX_MIX_AMY_ONLY) {
        n.mix = AMYX_MIX_USB_AMY;
    }
    if (n.ch34 > AMYX_CH34_OFF) {
        n.ch34 = AMYX_CH34_AMY;
    }
    if (n.in_source > AMYX_SRC_SINE) {
        n.in_source = AMYX_SRC_ADC;
    }
#if !AMYX_HAVE_AMY
    n.mix = AMYX_MIX_USB_ONLY;            // no synth to mix with
    if (n.ch34 == AMYX_CH34_AMY) {
        n.ch34 = AMYX_CH34_DRY;
    }
#endif
    // A pop takes a whole block, so playout needs at least a block buffered;
    // leave room for a block of jitter on top of the prefill.
    if (n.out_prefill < BLOCK_FRAMES) {
        n.out_prefill = BLOCK_FRAMES;
    }
    if (n.out_prefill > OUT_RING_N - 2 * BLOCK_FRAMES) {
        n.out_prefill = OUT_RING_N - 2 * BLOCK_FRAMES;
    }
    // The IN ring gets a block at a time and gives ~44 frames/ms, so its average
    // sits half a block above its minimum.
    if (n.in_target < BLOCK_FRAMES / 2 + 64) {
        n.in_target = BLOCK_FRAMES / 2 + 64;
    }
    if (n.in_target > IN_RING_N - 2 * BLOCK_FRAMES) {
        n.in_target = IN_RING_N - 2 * BLOCK_FRAMES;
    }
    bool src_changed = n.in_source != cfg.in_source;
    cfg = n;
    if (src_changed) {
        out_head_base = out_ri.head;
        out_gen++;   // loopback moves the OUT consumer; restart its prefill
    }
}

static volatile uint8_t out_frame_bytes;   // defined below (OUT alt)

static const char *const mix_names[] = { "usb+amy", "usb_only", "amy_only" };
static const char *const src_names_a[] = { "adc", "loopback", "sine" };
static const char *const ch34_names[] = { "amy", "dry", "off" };

int usb_audio_ctrl(const char *text, char *out, size_t outlen) {
    usb_audio_config_t c = cfg;
    char buf[160];
    strncpy(buf, text, sizeof(buf) - 1);
    buf[sizeof(buf) - 1] = 0;
    char *save = NULL;
    for (char *kv = strtok_r(buf, ";,", &save); kv; kv = strtok_r(NULL, ";,", &save)) {
        char *e = strchr(kv, '=');
        if (!e) {
            snprintf(out, outlen, "error: bad '%s'", kv);
            return -1;
        }
        *e = 0;
        const char *k = kv, *v = e + 1;
        int found = -1;
        if (!strcmp(k, "mix")) {
            for (int i = 0; i < 3; i++) if (!strcmp(v, mix_names[i])) found = i;
            if (found >= 0) c.mix = (uint8_t)found;
        } else if (!strcmp(k, "ch34")) {
            for (int i = 0; i < 3; i++) if (!strcmp(v, ch34_names[i])) found = i;
            if (found >= 0) c.ch34 = (uint8_t)found;
        } else if (!strcmp(k, "source")) {
            for (int i = 0; i < 3; i++) if (!strcmp(v, src_names_a[i])) found = i;
            if (found >= 0) c.in_source = (uint8_t)found;
        } else if (!strcmp(k, "prefill")) {
            c.out_prefill = (uint16_t)atoi(v); found = 0;
        } else if (!strcmp(k, "in_target")) {
            c.in_target = (uint16_t)atoi(v); found = 0;
        }
        if (found < 0) {
            snprintf(out, outlen, "error: bad '%s=%s'", k, v);
            return -1;
        }
#if !AMYX_HAVE_AMY
        if ((!strcmp(k, "mix") && c.mix != AMYX_MIX_USB_ONLY) || (!strcmp(k, "ch34") && c.ch34 == AMYX_CH34_AMY)) {
            snprintf(out, outlen, "error: '%s=%s' needs AMY (native firmware: mix=usb_only, ch34=dry|off)", k, v);
            return -1;
        }
#endif
    }
    usb_audio_set_config(&c);
    snprintf(out, outlen, "mix=%s;ch34=%s;source=%s;prefill=%u;in_target=%u;alt_out=%u;alt_in=%u",
             mix_names[cfg.mix], ch34_names[cfg.ch34], src_names_a[cfg.in_source],
             cfg.out_prefill, cfg.in_target, stats.alt_out, stats.alt_in);
    return 0;
}

static void count_out_packet(uint16_t len) {
    uint8_t fb = out_frame_bytes ? out_frame_bytes : 4;
    stats.out_packets++;
    stats.out_bytes += len;
    stats.out_frames += len / fb;
    if (len % fb) {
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
// IN packet size steering (ISR)
//--------------------------------------------------------------------+
#define STEER_MAX_PPM   1000      // bound of the correction
#define STEER_KP_Q8     (4 << 8)  // ppm per frame of average-fill error
#define STEER_AVG_SHIFT 10        // IIR time constant ~1024 packets = ~1 s

static uint32_t in_accum;         // micro-frames
static int32_t in_avg_q8 = -1;    // smoothed in_ring fill, frames << 8; -1 = not running
static uint32_t in_seen_gen;

// Packet-size range under the +-1000 ppm steering: 44..45 at 44.1 kHz,
// 47..49 at 48 kHz (nominal exactly 48, so the correction goes both ways).
#define STEER_N_LO ((uint32_t)((uint64_t)AMYX_SAMPLE_RATE * (1000000 - STEER_MAX_PPM) / 1000000000))
#define STEER_N_HI ((uint32_t)(((uint64_t)AMYX_SAMPLE_RATE * (1000000 + STEER_MAX_PPM) + 999999999) / 1000000000))

static uint32_t steer_next_frames(void) {
    in_accum += (uint32_t)AMYX_SAMPLE_RATE * 1000u + (uint32_t)((stats.in_corr_ppm * (AMYX_SAMPLE_RATE / 100)) / 10);
    uint32_t n = in_accum / 1000000u;
    in_accum -= n * 1000000u;
    // UAC2 at Full Speed: every packet is within one slot of the nominal rate
    // (44/45 frames at 44.1 kHz), never anything else -- the correction only
    // moves the ratio. With |ppm| <= 1000 the accumulator can't leave that
    // range; this is a guard.
    if (n < STEER_N_LO) {
        n = STEER_N_LO;
        in_accum = 0;
    } else if (n > STEER_N_HI) {
        n = STEER_N_HI;
        in_accum = 0;
    }
    return n;
}

static void steer_update(uint32_t fill_after) {
    int32_t f_q8 = (int32_t)(fill_after << 8);
    if (in_avg_q8 < 0) {
        in_avg_q8 = f_q8;
    } else {
        in_avg_q8 += (f_q8 - in_avg_q8) >> STEER_AVG_SHIFT;
    }
    int32_t err_q8 = in_avg_q8 - (int32_t)(cfg.in_target << 8);
    int32_t ppm = (int32_t)(((int64_t)err_q8 * STEER_KP_Q8) >> 16);
    if (ppm > STEER_MAX_PPM) {
        ppm = STEER_MAX_PPM;
    } else if (ppm < -STEER_MAX_PPM) {
        ppm = -STEER_MAX_PPM;
    }
    stats.in_corr_ppm = ppm;
    stats.in_ring_avg = (uint32_t)(in_avg_q8 >> 8);
    if (ppm < stats.in_corr_min) {
        stats.in_corr_min = ppm;
    }
    if (ppm > stats.in_corr_max) {
        stats.in_corr_max = ppm;
    }
}

// Fills buf with the next IN packet from in_ring; returns its frame count.
static uint32_t in_next_packet(uint32_t *buf) {
    if (in_seen_gen != in_gen) {
        // New stream: start from fresh data and prefill.
        in_seen_gen = in_gen;
        ring_drop_all(&in_ri);
        in_avg_q8 = -1;
        in_accum = 0;
        stats.in_corr_ppm = 0;   // no state carried over from the previous stream
    }
    uint32_t n = steer_next_frames();
    uint32_t fill = ring_fill(&in_ri);
    if (in_avg_q8 < 0) {
        // Prefilling: silence of nominal size until the ring reaches the target.
        // The ring is filled a block at a time, so this test fires right after
        // a block was pushed, i.e. at the top of the fill sawtooth, whose
        // average is half a block lower: start at in_target + BLOCK/2 so the
        // average starts on target.
        uint32_t start = cfg.in_target + BLOCK_FRAMES / 2;
        if (fill < start) {
            memset(buf, 0, n * 4);
            stats.in_silence_frames += n;
            return n;
        }
        // The ring grows a block at a time, so it crosses the target anywhere
        // up to a block above it. Re-centre once, before the first real packet,
        // by dropping whole frames: the steering then starts at zero error
        // instead of slewing a start offset out at its rate limit.
        if (fill > start) {
            __atomic_store_n(&in_ri.tail, in_ri.tail + (fill - start), __ATOMIC_RELEASE);
            stats.in_trim_frames += fill - start;
            fill = start;
        }
        stats.in_starts++;
    }
    uint32_t got = fill < n ? fill : n;
    ring_read(in_ring, IN_RING_N, &in_ri, buf, got);
    if (got < n) {
        memset(&buf[got], 0, (n - got) * 4);
        stats.in_underruns++;
        stats.in_silence_frames += n - got;
        in_avg_q8 = -1;   // re-prefill
        stats.in_ring_fill = 0;
        return n;
    }
    uint32_t after = fill - n;
    stats.in_ring_fill = after;
    if (after < stats.in_ring_min) {
        stats.in_ring_min = after;
    }
    if (after > stats.in_ring_max) {
        stats.in_ring_max = after;
    }
    steer_update(after);
    return n;
}

//--------------------------------------------------------------------+
// ISR path (called from usb_dcd_dwc2.c on every non-EP0 XFRC)
//--------------------------------------------------------------------+

// dcd_edpt_xfer() arms an iso EP for the frame after the current one. That
// is right when the completion is handled in the frame the packet went in.
// But the host may put the transaction late in the frame (seen with plain
// alsa-utils, big URBs, behind a TT hub), and then the completion interrupt
// can land just after the next SOF: "next frame" is then one too late, that
// frame is lost on both IN and OUT, the IN ring grows (the host also mirrors
// the missing IN packet as a missing OUT packet) and the steering saturates.
// Fix: the EP's EONUM after completion is the parity of the frame it just went
// in; if we're no longer in that frame, retarget to the current one -- its
// transaction is still to come, since we're right after its SOF.
// Only SEVNFRM/SODDFRM are written (EPENA/EPDIS/xNAK as 0: no effect).
#define EPCTL_SEVNFRM (1u << 28)
#define EPCTL_SODDFRM (1u << 29)
#define EPCTL_WRITE_MASK ~((1u << 31) | (1u << 30) | (1u << 27) | (1u << 26) | EPCTL_SEVNFRM | EPCTL_SODDFRM)
static inline bool iso_retarget_if_late(volatile uint32_t *ctl, uint32_t sent_parity) {
    uint32_t now = usb_frame_number() & 1;
    if (now == sent_parity) {
        return false;
    }
    *ctl = (*ctl & EPCTL_WRITE_MASK) | (now ? EPCTL_SODDFRM : EPCTL_SEVNFRM);
    return true;
}

static uint32_t in_isr_buf[2][AMYX_EP_SIZE / 4];
static uint8_t in_isr_buf_idx;
static uint32_t out_isr_buf[AMYX_EP_OUT4_SIZE / 4];
static uint64_t out_isr_frames[AMYX_EP_OUT4_SIZE / 4];   // 2-ch packet expanded to 4-ch frames
// Current OUT alt: frame size and max packet (set from SET_INTERFACE, read by the ISR).
static volatile uint8_t out_frame_bytes = 4;   // (declared above)
static volatile uint16_t out_ep_size = AMYX_EP_SIZE;
static uint8_t out_task_buf[AMYX_EP_SIZE];

bool amyx_iso_xfer_isr(uint8_t rhport, uint8_t ep_addr, uint8_t const *data, uint16_t len) {
    if (ep_addr == AMYX_EP_MIDI_OUT || ep_addr == AMYX_EP_MIDI_IN) {
        return usb_midi_xfer_isr(rhport, ep_addr, data, len);
    }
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

        count_out_packet(len);
        if (!sd_first_pop_seen) sd_pkts++;
        uint8_t fb = out_frame_bytes;
        uint32_t frames = len / fb;
        if (frames) {
            if (OUT_RING_N - ring_fill(&out_ri) < frames) {
                stats.out_overruns++;
                stats.out_dropped_frames += frames;
                sd_overrun += frames;
            } else if (fb == 8) {
                ring_write64(out_ring, OUT_RING_N, &out_ri, data, frames);
            } else {
                for (uint32_t i = 0; i < frames; i++) {
                    uint32_t f;
                    memcpy(&f, data + 4 * i, 4);
                    out_isr_frames[i] = f;   // ch3/4 = 0
                }
                ring_write64(out_ring, OUT_RING_N, &out_ri, out_isr_frames, frames);
            }
        }

        dcd_edpt_xfer(rhport, AMYX_EP_AUDIO_OUT, (uint8_t *)out_isr_buf, out_ep_size);
        if (iso_retarget_if_late(&DWC2_DOEPCTL(AMYX_EP_AUDIO_OUT & 0x0F), t->eo_pre)) {
            stats.out_rearm_late++;
        }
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
        uint32_t *buf = in_isr_buf[in_isr_buf_idx ^= 1];
        uint32_t n = in_next_packet(buf);
        stats.in_packets++;
        stats.in_frames += n;
        if (n == AMYX_FRAMES_NOM) {
            stats.in_n44++;
        } else if (n == AMYX_FRAMES_NOM + 1) {
            stats.in_n45++;
        }

        dcd_edpt_xfer(rhport, AMYX_EP_AUDIO_IN, (uint8_t *)buf, (uint16_t)(n * AMYX_BYTES_PER_FRAME));
        if (iso_retarget_if_late(&DWC2_DIEPCTL(AMYX_EP_AUDIO_IN & 0x0F), t->eo_pre)) {
            stats.in_rearm_late++;
        }
        trace_post(t, &DWC2_DIEPCTL(AMYX_EP_AUDIO_IN & 0x0F));
        return true;
    }

    return false;
}

//--------------------------------------------------------------------+
// I2S block loop side: block hooks (AMY's fill task through the I2S
// wrappers below, or the native firmware's audio task)
//--------------------------------------------------------------------+

static uint32_t out_seen_gen;
static bool out_playing;
static uint32_t frame_buf[BLOCK_FRAMES];      // fill task scratch (one block of S16 frames)
static uint64_t frame4_buf[BLOCK_FRAMES];     // one block of 4-ch OUT frames
static uint32_t dry_buf[BLOCK_FRAMES];        // OUT 1/2 of this block, for the write wrapper
static uint32_t ch34_buf[BLOCK_FRAMES];       // OUT 3/4 of this block
static uint32_t dry_got;                      // frames of real data in dry_buf/ch34_buf
static bool in_hold;                          // DSP host pushes the IN block itself
#if AMYX_HAVE_AMY
static int16_t amy_ext_buf[BLOCK_FRAMES * AMYX_N_CHANNELS];
static bool amy_ext_zero = true;              // AMY's external input currently all zeros
#endif
static int32_t mix_buf[BLOCK_FRAMES * AMYX_N_CHANNELS];

// Takes up to BLOCK_FRAMES frames from out_ring into frame4_buf, handling
// prefill and underruns. Returns the frames taken; the rest is silence.
static uint32_t out_consume_block(void) {
    out_pop_got = 0;
    if (!out_isr_active) {
        out_playing = false;
        if (ring_fill(&out_ri)) {
            sd_dropall += ring_fill(&out_ri);
            ring_drop_all(&out_ri);
        }
        stats.out_ring_fill = 0;
        return 0;
    }
    if (out_seen_gen != out_gen) {
        out_seen_gen = out_gen;
        sd_dropall += ring_fill(&out_ri);
        ring_drop_all(&out_ri);
        out_playing = false;
    }
    uint32_t fill = ring_fill(&out_ri);
    stats.out_ring_fill = fill;
    if (!out_playing) {
        if (fill < cfg.out_prefill) {
            return 0;
        }
        // The fill grows by about a block between two pops, so it crosses the
        // prefill level anywhere up to a block above it. Drop the excess (from
        // the very start of the stream / after an underrun, before anything is
        // played) so playout always starts exactly at the prefill: that fixes
        // the playback latency at prefill + I2S DMA, independent of the start phase.
        uint32_t excess = fill - cfg.out_prefill;
        if (excess) {
            __atomic_store_n(&out_ri.tail, out_ri.tail + excess, __ATOMIC_RELEASE);
            stats.out_trim_frames += excess;
            if (!sd_first_pop_seen) sd_trim += excess;
            fill = cfg.out_prefill;
        }
        out_playing = true;
        stats.out_starts++;
    }
    if (fill < stats.out_ring_min) {
        stats.out_ring_min = fill;
    }
    if (fill > stats.out_ring_max) {
        stats.out_ring_max = fill;
    }
    uint32_t got = fill < BLOCK_FRAMES ? fill : BLOCK_FRAMES;
    out_pop_idx = out_ri.tail - out_head_base;
    out_pop_got = got;
    if (got) sd_first_pop_seen = 1;
    ring_read64(out_ring, OUT_RING_N, &out_ri, frame4_buf, got);
    stats.out_played_frames += got;
    if (got < BLOCK_FRAMES) {
        stats.out_underruns++;
        stats.out_silence_frames += BLOCK_FRAMES - got;
        out_playing = false;   // re-prefill
    }
    return got;
}

static inline int16_t s32_to_s16(int32_t x) {
    // Round to nearest, saturating (the top 16 bits of a 32-bit slot are the S16 sample).
    int64_t r = ((int64_t)x + 0x8000) >> 16;
    return r > 32767 ? 32767 : (int16_t)r;
}

static void in_push_block(const uint32_t *frames) {
    if (!in_isr_active) {
        return;   // no IN stream; the ISR drops whatever is left when one starts
    }
    if (IN_RING_N - ring_fill(&in_ri) < BLOCK_FRAMES) {
        if (in_avg_q8 >= 0) {
            stats.in_overruns++;   // only count once the ISR is draining (not during its resync)
        }
        return;
    }
    ring_write(in_ring, IN_RING_N, &in_ri, frames, BLOCK_FRAMES);
}

// Test sine for AMYX_SRC_SINE (task context): 440 Hz, -12 dBFS, phase continuous.
#define SINE_TAB_BITS  10
#define SINE_TAB_N     (1u << SINE_TAB_BITS)
#define SINE_PHASE_INC ((uint32_t)(440.0 * 4294967296.0 / AMYX_SAMPLE_RATE + 0.5))   // 42852282 at 44.1 kHz
static int16_t sine_tab[SINE_TAB_N + 1];
static bool sine_tab_ready;
static uint32_t sine_phase;

static void sine_block(uint32_t *frames) {
    if (!sine_tab_ready) {
        for (uint32_t i = 0; i <= SINE_TAB_N; i++) {
            sine_tab[i] = (int16_t)lrintf(8231.0f * sinf(2.0f * (float)M_PI * (float)i / (float)SINE_TAB_N));
        }
        sine_tab_ready = true;
    }
    for (uint32_t i = 0; i < BLOCK_FRAMES; i++) {
        uint32_t idx = sine_phase >> (32 - SINE_TAB_BITS);
        int32_t frac = (int32_t)((sine_phase >> (32 - SINE_TAB_BITS - 15)) & 0x7FFF);
        int32_t a = sine_tab[idx], b = sine_tab[idx + 1];
        uint16_t s = (uint16_t)(int16_t)(a + (((b - a) * frac) >> 15));
        frames[i] = (uint32_t)s | ((uint32_t)s << 16);
        sine_phase += SINE_PHASE_INC;
    }
}

// I2S timing (fill task): how long the reads/writes wait on the DMA, and the
// loop period. A write that waits means the TX DMA queue is full, i.e. a
// written block plays about AMY_I2S_DMA_BLOCKS blocks later.
#define BLOCK_US ((int64_t)BLOCK_FRAMES * 1000000 / AMYX_SAMPLE_RATE)
static int64_t last_read_t;

void usb_audio_block_in(const int32_t *adc, size_t bytes_read, int64_t t0, int64_t t1) {
    stats.i2s_rd_wait_us = (uint32_t)(t1 - t0);
    if (last_read_t) {
        uint32_t period = (uint32_t)(t1 - last_read_t);
        if (period > stats.i2s_period_max_us) {
            stats.i2s_period_max_us = period;
        }
        if (period > BLOCK_US + BLOCK_US / 2) {
            stats.i2s_late_blocks++;   // a block came back late: the fill loop fell behind
        }
        // A stall longer than the RX DMA queue (e.g. a flash write: no task runs
        // while the cache is off) loses whole blocks on both sides, while USB
        // kept streaming. Resync the rings to the wall clock, or the OUT ring
        // keeps the extra frames (latency grows until it overflows) and the IN
        // ring the missing ones.
        uint32_t lost = (uint32_t)((period + BLOCK_US / 2) / BLOCK_US);
        lost = lost > AMYX_DMA_BLOCKS ? lost - AMYX_DMA_BLOCKS : 0;
        if (lost) {
            uint32_t frames = lost * BLOCK_FRAMES;
            stats.i2s_lost_blocks += lost;
            if (out_playing) {
                uint32_t f = ring_fill(&out_ri);
                uint32_t drop = f > BLOCK_FRAMES ? f - BLOCK_FRAMES : 0;
                if (drop > frames) drop = frames;
                __atomic_store_n(&out_ri.tail, out_ri.tail + drop, __ATOMIC_RELEASE);
            }
            if (in_isr_active && in_avg_q8 >= 0) {
                memset(frame_buf, 0, sizeof(frame_buf));
                for (uint32_t i = 0; i < lost && IN_RING_N - ring_fill(&in_ri) >= BLOCK_FRAMES; i++) {
                    ring_write(in_ring, IN_RING_N, &in_ri, frame_buf, BLOCK_FRAMES);
                }
            }
        }
    }
    last_read_t = t1;
    if (bytes_read != I2S_BLOCK_BYTES) {
        stats.i2s_short_reads++;
    }
    stats.i2s_blocks_in++;
    // OUT: one block for all channels, taken here -- before AMY renders this
    // block -- so OUT 3/4 reach AMY's AUDIO_EXT0/1 oscillators in the same
    // block whose output gets OUT 1/2 mixed in by the write wrapper (sample
    // aligned, no extra block of latency for either).
    dry_got = out_consume_block();
    for (uint32_t i = 0; i < BLOCK_FRAMES; i++) {
        uint64_t f = i < dry_got ? frame4_buf[i] : 0;
        dry_buf[i] = (uint32_t)f;
        ch34_buf[i] = (uint32_t)(f >> 32);
    }
#if AMYX_HAVE_AMY
    if (cfg.ch34 == AMYX_CH34_AMY && dry_got) {
        for (uint32_t i = 0; i < BLOCK_FRAMES; i++) {
            amy_ext_buf[2 * i] = (int16_t)(ch34_buf[i] & 0xFFFF);
            amy_ext_buf[2 * i + 1] = (int16_t)(ch34_buf[i] >> 16);
        }
        amy_set_external_input_buffer(amy_ext_buf);   // copied into AMY's block; read by this block's render
        amy_ext_zero = false;
    } else if (!amy_ext_zero) {
        memset(amy_ext_buf, 0, sizeof(amy_ext_buf));
        amy_set_external_input_buffer(amy_ext_buf);
        amy_ext_zero = true;
    }
#endif
    switch (cfg.in_source) {
        case AMYX_SRC_LOOPBACK:
            memcpy(frame_buf, dry_buf, sizeof(frame_buf));
            break;
        case AMYX_SRC_SINE:
            sine_block(frame_buf);
            break;
        default: {
            // Raw ADC (32-bit slots, MSB-aligned), before any AMY processing.
            for (uint32_t i = 0; i < BLOCK_FRAMES; i++) {
                uint16_t l = (uint16_t)s32_to_s16(adc[2 * i]);
                uint16_t rr = (uint16_t)s32_to_s16(adc[2 * i + 1]);
                frame_buf[i] = (uint32_t)l | ((uint32_t)rr << 16);
            }
            break;
        }
    }
    if (!in_hold) {
        in_push_block(frame_buf);
    }
}

// DSP slot host hooks (native firmware): this block's data between
// usb_audio_block_in() and the write.
uint32_t usb_audio_block_usb(const uint32_t **ch12, const uint32_t **ch34) {
    *ch12 = dry_buf;
    *ch34 = ch34_buf;
    return dry_got;
}

uint32_t usb_audio_out_pos(uint32_t *got) {
    *got = out_pop_got;
    return out_pop_idx;
}

void usb_audio_stream_diag(uint32_t d[5]) {
    d[0] = sd_dropall; d[1] = sd_trim; d[2] = sd_overrun; d[3] = sd_pkts; d[4] = out_head_base;
}

uint8_t usb_audio_alt_out(void) {
    return stats.alt_out;
}

const uint32_t *usb_audio_block_in_frames(void) {
    return frame_buf;
}

void usb_audio_set_in_hold(bool hold) {
    in_hold = hold;
}

void usb_audio_block_in_push(const uint32_t *frames) {
    in_push_block(frames);
}

void usb_audio_block_out_external(void) {
    stats.i2s_blocks_out++;
}

void usb_audio_block_written(size_t bytes_written, uint32_t wait_us) {
    stats.i2s_wr_wait_us = wait_us;
    if (wait_us > stats.i2s_wr_wait_max_us) {
        stats.i2s_wr_wait_max_us = wait_us;
    }
    if (bytes_written != I2S_BLOCK_BYTES) {
        stats.i2s_short_writes++;
    }
}

// Block to write to the DAC: synth (32-bit slots, AMY's int16 << 16) with this
// block's OUT mixed in, or NULL for no synth (native firmware: USB only).
const int32_t *usb_audio_block_out(const int32_t *synth) {
    stats.i2s_blocks_out++;
    uint32_t got = dry_got;   // this block's OUT, taken in usb_audio_block_in()
    bool usb_only = synth == NULL || cfg.mix == AMYX_MIX_USB_ONLY;
    if (cfg.in_source == AMYX_SRC_LOOPBACK || got == 0 || cfg.mix == AMYX_MIX_AMY_ONLY) {
        // Loopback: OUT goes to USB IN instead (consumed in block_in).
        if (synth) {
            return synth;
        }
        got = 0;   // no synth: write the near-silence below
    }
    // AMY's block: int16 << 16 per 32-bit slot. USB: S16 -> << 16, gain 1.0.
    bool dry34 = cfg.ch34 == AMYX_CH34_DRY;
    for (uint32_t i = 0; i < BLOCK_FRAMES; i++) {
        uint32_t f = i < got ? dry_buf[i] : 0;
        int32_t u[2] = { (int32_t)(int16_t)(f & 0xFFFF) << 16, (int32_t)(int16_t)(f >> 16) << 16 };
        if (dry34 && i < got) {
            // OUT 3/4 straight to the DAC too (saturating).
            uint32_t g = ch34_buf[i];
            for (int c = 0; c < 2; c++) {
                int64_t sum = (int64_t)u[c] + ((int32_t)(int16_t)(c ? g >> 16 : g & 0xFFFF) << 16);
                u[c] = sum > INT32_MAX ? INT32_MAX : sum < INT32_MIN ? INT32_MIN : (int32_t)sum;
            }
        }
        for (int c = 0; c < 2; c++) {
            int32_t v;
            if (usb_only) {
                // Like AMY: never send exact zero, the PCM510x mutes after ~1024 zeros.
                v = u[c] ? u[c] : (1 << 16);
            } else {
                int64_t sum = (int64_t)synth[2 * i + c] + u[c];
                v = sum > INT32_MAX ? INT32_MAX : sum < INT32_MIN ? INT32_MIN : (int32_t)sum;
            }
            mix_buf[2 * i + c] = v;
        }
    }
    return mix_buf;
}

#if AMYX_HAVE_AMY
// Dev build: AMY's fill task does the block loop; its I2S calls are linked
// through these wrappers (-Wl,--wrap=i2s_channel_read/-Wl,--wrap=i2s_channel_write).
esp_err_t __real_i2s_channel_read(i2s_chan_handle_t handle, void *dest, size_t size, size_t *bytes_read, uint32_t timeout_ms);
esp_err_t __real_i2s_channel_write(i2s_chan_handle_t handle, const void *src, size_t size, size_t *bytes_written, uint32_t timeout_ms);

esp_err_t __wrap_i2s_channel_read(i2s_chan_handle_t handle, void *dest, size_t size, size_t *bytes_read, uint32_t timeout_ms) {
    int64_t t0 = esp_timer_get_time();
    esp_err_t r = __real_i2s_channel_read(handle, dest, size, bytes_read, timeout_ms);
    if (size != I2S_BLOCK_BYTES) {
        return r;
    }
    usb_audio_block_in((const int32_t *)dest, bytes_read ? *bytes_read : size, t0, esp_timer_get_time());
    return r;
}

esp_err_t __wrap_i2s_channel_write(i2s_chan_handle_t handle, const void *src, size_t size, size_t *bytes_written, uint32_t timeout_ms) {
    if (size != I2S_BLOCK_BYTES) {
        return __real_i2s_channel_write(handle, src, size, bytes_written, timeout_ms);
    }
    const int32_t *blk = usb_audio_block_out((const int32_t *)src);
    int64_t t0 = esp_timer_get_time();
    esp_err_t r = __real_i2s_channel_write(handle, blk, size, bytes_written, timeout_ms);
    usb_audio_block_written(bytes_written ? *bytes_written : size, (uint32_t)(esp_timer_get_time() - t0));
    return r;
}
#endif // AMYX_HAVE_AMY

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
        out_frame_bytes = alt == 2 ? 8 : 4;
        out_ep_size = alt == 2 ? AMYX_EP_OUT4_SIZE : AMYX_EP_SIZE;
        if (alt) {
            // The EP was activated and its first transfer armed by TinyUSB
            // just before this callback; hand the following ones to the ISR.
            uint32_t irq = portSET_INTERRUPT_MASK_FROM_ISR();
            out_last_fn = -1;
            DWC2_GINTSTS = GINTSTS_INCOMPISOOUT;
            out_head_base = out_ri.head;
            sd_dropall = sd_trim = sd_overrun = sd_pkts = sd_first_pop_seen = 0;
            out_gen++;
            out_isr_active = true;
            portCLEAR_INTERRUPT_MASK_FROM_ISR(irq);
        } else {
            out_isr_active = false;
        }
    } else if (itf == AMYX_ITF_AUDIO_IN) {
        stats.alt_in = alt;
        if (!alt) {
            stats.in_ring_fill = 0;
            in_avg_q8 = -1;   // stopped: don't count the producer's overruns until the next start
        }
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
// SET_INTERFACE; silence of nominal size), and any OUT packets that complete
// before the stream is handed to the ISR (discarded). With
// CFG_TUD_AUDIO_EP_IN_FLOW_CONTROL = 0, audiod_tx_done_cb() sends
// min(FIFO count, ep size), i.e. what we write.
//--------------------------------------------------------------------+

bool tud_audio_tx_done_pre_load_cb(uint8_t rhport, uint8_t func_id, uint8_t ep_in, uint8_t cur_alt_setting) {
    (void)rhport;
    (void)func_id;
    (void)ep_in;
    if (cur_alt_setting == 0) {
        return true;
    }

    tu_fifo_t *ff = tud_audio_get_ep_in_ff();
    if (ff && tu_fifo_count(ff)) {
        stats.in_fifo_leftover++;
        tu_fifo_clear(ff);
    }

    static const uint32_t silence[AMYX_FRAMES_NOM] = { 0 };
    uint32_t irq = portSET_INTERRUPT_MASK_FROM_ISR();
    in_last_fn = -1;
    DWC2_GINTSTS = GINTSTS_IISOIXFR;
    in_gen++;
    in_isr_active = true;   // completions of this packet onward: ISR
    portCLEAR_INTERRUPT_MASK_FROM_ISR(irq);

    uint16_t want = (uint16_t)sizeof(silence);
    uint16_t wrote = tud_audio_write(silence, want);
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

#endif // AMYX_ENABLED
