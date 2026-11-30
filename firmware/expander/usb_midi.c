// usb_midi.c -- AMYboard USB expander mode: 3-cable USB-MIDI (Phase 2).
//
// Built only with -DAMYBOARD_EXPANDER=1. Plain C (ESP-IDF + TinyUSB), no
// MicroPython APIs.
//
// Bulk EP servicing off the MicroPython scheduler: like the audio iso EPs, the
// MIDI bulk EPs (OUT 0x04, IN 0x84) are serviced from the USB ISR
// (usb_midi_xfer_isr(), via amyx_iso_xfer_isr() and the patched dcd):
//   - OUT: each completed packet (up to 16 USB-MIDI events) is copied into
//     rx_ring and the EP is re-armed in the ISR. If rx_ring can't take another
//     full packet, the EP is left un-armed (the host gets NAKs, i.e. real flow
//     control) until the MIDI task has drained it.
//   - IN: events queued with usb_midi_send_*() go into tx_ring (multi-producer,
//     under tx_mux); whoever finds the EP idle arms it, and each IN completion
//     arms the next up-to-16 events from the ISR.
// TinyUSB's MIDI class still opens the EPs (and arms the first OUT transfer);
// after that, its FIFOs aren't used. tud_task (in MicroPython's scheduler) is
// out of the MIDI data path, so GC pauses don't delay MIDI.
//
// Demux (usb_midi_task, core 0): by cable number in each event header.
//   cable 0 -> AMY: a ring that AMY's own MIDI task reads through the wrapped
//              tud_midi_n_available/tud_midi_n_packet_read (-Wl,--wrap), so AMY
//              only ever sees cable 0. SysEx F0 00 03 45 'z' 'X' ... F7 is the
//              expander control channel and is consumed here (see ctrl_*).
//   cable 1 -> TRS MIDI out (UART1), via din_tx_task.
//   cable 2 -> cv_midi_rx_packet() (Phase 3; weak default: loop back).
// AMY's output (tud_midi_n_stream_write, wrapped) goes to cable 0.
// TRS MIDI in: AMY's MIDI task reads UART1 with uart_read_bytes (wrapped): the
// bytes are encoded as USB-MIDI events on cable 1 (running status, real-time,
// SysEx handled), and only passed on to AMY if din_to_synth is set.
//
// Native firmware (AMYX_NATIVE, amyx_port.h): no AMY. Cable 0 carries only
// the SysEx control channel (other cable-0 traffic is dropped and counted in
// synth_ignored); its own UART task feeds usb_midi_din_rx(); DIN out is a
// plain uart_write_bytes; din_to_synth/amy_to_din don't exist ('M' refused).

#include "amyx_port.h"

#if AMYX_ENABLED

#include <string.h>
#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "driver/uart.h"
#include "esp_timer.h"
#include "esp_system.h"
#include "esp_app_desc.h"
#include "esp_ota_ops.h"
#include "esp_attr.h"
#include "esp_rom_sys.h"
#include "esp_task.h"
#include "soc/rtc_cntl_reg.h"
#include "esp32s3/rom/usb/usb_dc.h"
#include "esp32s3/rom/usb/usb_persist.h"
#include "esp32s3/rom/usb/chip_usb_dw_wrapper.h"
#include "tusb.h"
#include "device/dcd.h"
#include "usb_audio.h"
#include "usb_midi.h"
#include "cv_midi.h"

#define DIN_UART UART_NUM_1        // AMY's MIDI UART on AMYboard (esp_get_uart(1))

static usb_midi_stats_t mstats;
// amy_to_din defaults off in expander mode (user decision 2026-11-28): with the
// TRS jack used as cable 1 (DIN thru), AMY's own MIDI output would otherwise be
// mixed into it. tulip.usb_midi(amy_to_din=True) turns it back on.
static usb_midi_config_t mcfg = { .din_to_synth = false, .amy_to_din = false };

//--------------------------------------------------------------------+
// Rings of 4-byte USB-MIDI events. rx: ISR -> task. syn: task -> AMY task.
// tx: any task -> ISR (producers serialized by tx_mux).
//--------------------------------------------------------------------+
#define RX_N   256u
#define SYN_N  512u
#define TX_N   1024u
typedef struct { uint32_t head, tail; } ridx_t;
static uint32_t rx_ring[RX_N], syn_ring[SYN_N], tx_ring[TX_N];
static ridx_t rx_ri, syn_ri, tx_ri;
static portMUX_TYPE tx_mux = portMUX_INITIALIZER_UNLOCKED;

static inline uint32_t rfill(ridx_t *r) {
    return __atomic_load_n(&r->head, __ATOMIC_ACQUIRE) - __atomic_load_n(&r->tail, __ATOMIC_ACQUIRE);
}
static inline void rput(uint32_t *buf, uint32_t n, ridx_t *r, uint32_t v) {
    buf[r->head & (n - 1)] = v;
    __atomic_store_n(&r->head, r->head + 1, __ATOMIC_RELEASE);
}
static inline uint32_t rget(uint32_t *buf, uint32_t n, ridx_t *r) {
    uint32_t v = buf[r->tail & (n - 1)];
    __atomic_store_n(&r->tail, r->tail + 1, __ATOMIC_RELEASE);
    return v;
}

// The SysEx control channel runs in this task, incl. the DSP slot host's loads
// (plugin init + cost measurement run plugin code here): native builds need more.
// 8 KB: the measured high-water mark is ~3.8 KB (loads of macro_osc/modal_res/am_reverb,
// D commands; `D N` reports it), so 2x margin; 12 KB starved internal RAM (4i).
#if AMYX_HAVE_AMY
#define USB_MIDI_TASK_STACK 4096
#else
#define USB_MIDI_TASK_STACK 8192
#endif
static TaskHandle_t midi_task_handle;
static TaskHandle_t din_task_handle;

//--------------------------------------------------------------------+
// EP servicing
//--------------------------------------------------------------------+
static uint32_t out_buf[16];
static uint32_t in_buf[16];
static volatile bool rx_held;      // OUT EP not re-armed (rx_ring full)
static volatile bool tx_busy;      // IN EP armed
static uint8_t usb_rhport;

// Arms the IN EP with the next events, if any. Caller holds tx_mux.
static void tx_arm_locked(void) {
    uint32_t n = rfill(&tx_ri);
    if (n == 0 || !tud_mounted()) {
        tx_busy = false;
        return;
    }
    if (n > 16) {
        n = 16;
    }
    for (uint32_t i = 0; i < n; i++) {
        in_buf[i] = rget(tx_ring, TX_N, &tx_ri);
    }
    tx_busy = true;
    dcd_edpt_xfer(usb_rhport, AMYX_EP_MIDI_IN, (uint8_t *)in_buf, (uint16_t)(n * 4));
}

bool usb_midi_xfer_isr(uint8_t rhport, uint8_t ep_addr, uint8_t const *data, uint16_t len) {
    usb_rhport = rhport;
    if (ep_addr == AMYX_EP_MIDI_OUT) {
        uint32_t n = len / 4;
        for (uint32_t i = 0; i < n; i++) {
            uint32_t v;
            memcpy(&v, data + 4 * i, 4);
            if ((v & 0x0F) == 0 && (v >> 8) == 0) {
                continue;   // padding / empty event
            }
            if (rfill(&rx_ri) < RX_N) {
                rput(rx_ring, RX_N, &rx_ri, v);
            }
        }
        if (RX_N - rfill(&rx_ri) >= 16) {
            dcd_edpt_xfer(rhport, AMYX_EP_MIDI_OUT, (uint8_t *)out_buf, sizeof(out_buf));
        } else {
            rx_held = true;
            mstats.rx_paused++;
        }
        if (midi_task_handle) {
            BaseType_t woken = pdFALSE;
            vTaskNotifyGiveFromISR(midi_task_handle, &woken);
            portYIELD_FROM_ISR(woken);
        }
        return true;
    }
    if (ep_addr == AMYX_EP_MIDI_IN) {
        portENTER_CRITICAL_ISR(&tx_mux);
        tx_arm_locked();
        portEXIT_CRITICAL_ISR(&tx_mux);
        return true;
    }
    return false;
}

static uint32_t tx_push(const uint8_t (*packets)[4], uint32_t n) {
    uint32_t done = 0;
    portENTER_CRITICAL(&tx_mux);
    while (done < n && rfill(&tx_ri) < TX_N) {
        uint32_t v;
        memcpy(&v, packets[done], 4);
        rput(tx_ring, TX_N, &tx_ri, v);
        uint8_t cable = packets[done][0] >> 4;
        if (cable < AMYX_MIDI_CABLES) {
            mstats.tx_packets[cable]++;
        }
        done++;
    }
    if (!tx_busy) {
        tx_arm_locked();
    }
    portEXIT_CRITICAL(&tx_mux);
    return done;
}

uint32_t usb_midi_send_packets(const uint8_t (*packets)[4], uint32_t n) {
    uint32_t done = tx_push(packets, n);
    mstats.tx_dropped += n - done;
    return done;
}

void usb_midi_start(void);

void tud_mount_cb(void) {
    usb_midi_start();
    // A bus reset drops any IN transfer in flight without a completion.
    portENTER_CRITICAL(&tx_mux);
    tx_busy = false;
    tx_arm_locked();
    portEXIT_CRITICAL(&tx_mux);
}

void tud_umount_cb(void) {
    portENTER_CRITICAL(&tx_mux);
    tx_busy = false;
    portEXIT_CRITICAL(&tx_mux);
}

//--------------------------------------------------------------------+
// Byte stream -> USB-MIDI events, per cable (running status, real-time
// anywhere, SysEx in 3-byte chunks).
//--------------------------------------------------------------------+
typedef struct {
    uint8_t status;     // running status (channel voice), 0 = none
    uint8_t buf[3];
    uint8_t idx;
    uint8_t need;       // data bytes for the current message
    bool sysex;
} enc_t;

static enc_t enc[AMYX_MIDI_CABLES];

// Encodes one byte; returns 1 and fills ev if an event is complete.
static int enc_byte(enc_t *e, uint8_t cable, uint8_t b, uint8_t ev[4]) {
    uint8_t c = (uint8_t)(cable << 4);
    if (b >= 0xF8) {                       // real-time: immediately, even mid-message
        ev[0] = c | 0x0F; ev[1] = b; ev[2] = 0; ev[3] = 0;
        return 1;
    }
    if (b == 0xF0) {
        e->sysex = true; e->status = 0;
        e->buf[0] = b; e->idx = 1;
        return 0;
    }
    if (b == 0xF7) {
        if (!e->sysex) {
            return 0;
        }
        e->buf[e->idx++] = b;
        ev[0] = c | (e->idx == 1 ? 0x05 : e->idx == 2 ? 0x06 : 0x07);
        ev[1] = e->buf[0]; ev[2] = e->idx > 1 ? e->buf[1] : 0; ev[3] = e->idx > 2 ? e->buf[2] : 0;
        e->sysex = false; e->idx = 0;
        return 1;
    }
    if (b & 0x80) {                        // other status: ends any SysEx
        e->sysex = false;
        if (b >= 0xF1) {                   // system common, cancels running status
            e->status = 0;
            if (b == 0xF6) {
                ev[0] = c | 0x05; ev[1] = b; ev[2] = 0; ev[3] = 0;
                e->idx = 0;
                return 1;
            }
            e->buf[0] = b; e->idx = 1;
            e->need = (b == 0xF2) ? 2 : (b == 0xF1 || b == 0xF3) ? 1 : 0;
            if (e->need == 0) {            // F4/F5 undefined: drop
                e->idx = 0;
            }
            return 0;
        }
        e->status = b;
        e->buf[0] = b; e->idx = 1;
        e->need = ((b & 0xF0) == 0xC0 || (b & 0xF0) == 0xD0) ? 1 : 2;
        return 0;
    }
    // data byte
    if (e->sysex) {
        e->buf[e->idx++] = b;
        if (e->idx == 3) {
            ev[0] = c | 0x04; ev[1] = e->buf[0]; ev[2] = e->buf[1]; ev[3] = e->buf[2];
            e->idx = 0;
            return 1;
        }
        return 0;
    }
    if (e->idx == 0) {
        if (!e->status) {
            return 0;                      // stray data byte
        }
        e->buf[0] = e->status; e->idx = 1;
        e->need = ((e->status & 0xF0) == 0xC0 || (e->status & 0xF0) == 0xD0) ? 1 : 2;
    }
    e->buf[e->idx++] = b;
    if (e->idx == e->need + 1) {
        uint8_t st = e->buf[0];
        uint8_t cin = (st >= 0xF0) ? (e->need == 2 ? 0x03 : 0x02) : (st >> 4);
        ev[0] = c | cin; ev[1] = st; ev[2] = e->buf[1]; ev[3] = e->need == 2 ? e->buf[2] : 0;
        e->idx = 0;
        return 1;
    }
    return 0;
}

// Multi-producer per cable is not supported (one encoder state per cable);
// cable 0 is AMY's, cable 1 the DIN reader, cable 2 the CV engine.
static SemaphoreHandle_t stream_mutex[AMYX_MIDI_CABLES];

uint32_t usb_midi_send_stream(uint8_t cable, const uint8_t *bytes, uint32_t len) {
    if (cable >= AMYX_MIDI_CABLES) {
        return 0;
    }
    // One encoder per cable, and several tasks write cable 0 (AMY's MIDI out
    // from its tasks, MicroPython's tulip.midi_out, control replies): serialize
    // whole writes so messages don't interleave or corrupt the running state.
    SemaphoreHandle_t mx = stream_mutex[cable];
    if (mx) {
        xSemaphoreTakeRecursive(mx, portMAX_DELAY);
    }
    uint32_t i = 0;
    while (i < len) {
        // Room for the worst case of this chunk (one event per byte)?
        uint32_t chunk = len - i > 16 ? 16 : len - i;
        if (TX_N - rfill(&tx_ri) < chunk) {
            break;
        }
        uint8_t evs[16][4];
        uint32_t ne = 0;
        for (uint32_t k = 0; k < chunk; k++) {
            ne += enc_byte(&enc[cable], cable, bytes[i + k], evs[ne]);
        }
        // The room check above is advisory (other cables share the ring):
        // the encoder state has advanced, so push everything, waiting if needed.
        uint32_t pushed = 0, tries = 0;
        while (pushed < ne) {
            pushed += tx_push((const uint8_t (*)[4])evs[pushed], ne - pushed);
            if (pushed < ne) {
                if (++tries > 100) {
                    mstats.tx_dropped += ne - pushed;
                    break;
                }
                vTaskDelay(1);
            }
        }
        i += chunk;
    }
    if (mx) {
        xSemaphoreGiveRecursive(mx);
    }
    return i;
}

//--------------------------------------------------------------------+
// Event helpers
//--------------------------------------------------------------------+
static const uint8_t cin_len[16] = { 0, 0, 2, 3, 3, 1, 2, 3, 3, 3, 3, 3, 2, 2, 3, 1 };

//--------------------------------------------------------------------+
// DIN out (cable 1 -> UART1): byte ring drained by din_tx_task, so long SysEx
// at 31250 baud never blocks the USB-MIDI task.
//--------------------------------------------------------------------+
#define DIN_N 4096u
static uint8_t din_ring[DIN_N];
static ridx_t din_ri;

#if AMYX_HAVE_AMY
int __real_uart_write_bytes(uart_port_t uart_num, const void *src, size_t size);
int __real_uart_read_bytes(uart_port_t uart_num, void *buf, uint32_t length, TickType_t ticks_to_wait);
#define DIN_WRITE __real_uart_write_bytes     // past the amy_to_din filter below
#else
#define DIN_WRITE uart_write_bytes
#endif

static void din_tx_task(void *arg) {
    (void)arg;
    uint8_t chunk[64];
    for (;;) {
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(20));
        uint32_t n;
        while ((n = rfill(&din_ri)) > 0) {
            if (n > sizeof(chunk)) {
                n = sizeof(chunk);
            }
            for (uint32_t i = 0; i < n; i++) {
                chunk[i] = din_ring[din_ri.tail & (DIN_N - 1)];
                __atomic_store_n(&din_ri.tail, din_ri.tail + 1, __ATOMIC_RELEASE);
            }
            DIN_WRITE(DIN_UART, chunk, n);
            mstats.din_tx_bytes += n;
        }
    }
}

static void din_queue(const uint8_t *b, uint32_t n) {
    for (uint32_t i = 0; i < n && rfill(&din_ri) < DIN_N; i++) {
        din_ring[din_ri.head & (DIN_N - 1)] = b[i];
        __atomic_store_n(&din_ri.head, din_ri.head + 1, __ATOMIC_RELEASE);
    }
    if (din_task_handle) {
        xTaskNotifyGive(din_task_handle);
    }
}

// TRS MIDI in bytes -> cable 1. Returns true if they also go to the synth.
bool usb_midi_din_rx(const uint8_t *buf, uint32_t n) {
    mstats.din_rx_bytes += n;
    if (tud_mounted()) {
        usb_midi_send_stream(AMYX_MIDI_CABLE_DIN, buf, n);
    }
    return mcfg.din_to_synth;
}

#if AMYX_HAVE_AMY
// AMY's MIDI task reads the TRS MIDI in through this.
int __wrap_uart_read_bytes(uart_port_t uart_num, void *buf, uint32_t length, TickType_t ticks_to_wait) {
    int n = __real_uart_read_bytes(uart_num, buf, length, ticks_to_wait);
    if (uart_num != DIN_UART || n <= 0) {
        return n;
    }
    return usb_midi_din_rx((const uint8_t *)buf, (uint32_t)n) ? n : 0;
}

// AMY's MIDI out also writes UART1; optionally keep it off the TRS out.
int __wrap_uart_write_bytes(uart_port_t uart_num, const void *src, size_t size) {
    if (uart_num == DIN_UART && !mcfg.amy_to_din) {
        return (int)size;
    }
    return __real_uart_write_bytes(uart_num, src, size);
}

//--------------------------------------------------------------------+
// AMY's view of USB-MIDI: cable 0 only (wrapped TinyUSB MIDI API)
//--------------------------------------------------------------------+
uint32_t __wrap_tud_midi_n_available(uint8_t itf, uint8_t cable_num) {
    (void)itf;
    (void)cable_num;
    return rfill(&syn_ri) * 4;
}

bool __wrap_tud_midi_n_packet_read(uint8_t itf, uint8_t packet[4]) {
    (void)itf;
    if (rfill(&syn_ri) == 0) {
        return false;
    }
    uint32_t v = rget(syn_ring, SYN_N, &syn_ri);
    memcpy(packet, &v, 4);
    return true;
}

uint32_t __wrap_tud_midi_n_stream_write(uint8_t itf, uint8_t cable_num, uint8_t const *buffer, uint32_t bufsize) {
    (void)itf;
    return usb_midi_send_stream(cable_num, buffer, bufsize);
}

bool __wrap_tud_midi_n_packet_write(uint8_t itf, uint8_t const packet[4]) {
    (void)itf;
    return usb_midi_send_packets((const uint8_t (*)[4])packet, 1) == 1;
}

uint32_t __wrap_tud_midi_n_stream_read(uint8_t itf, uint8_t cable_num, void *buffer, uint32_t bufsize) {
    (void)itf; (void)cable_num; (void)buffer; (void)bufsize;
    return 0;   // nobody may read the class FIFO behind our back
}
#endif // AMYX_HAVE_AMY

// DSP slot host (native firmware, tulip/amyboard/dsp/host_esp). Weak defaults
// for builds without it.
__attribute__((weak)) bool amyx_dsp_midi_in(const uint8_t ev[4]) {
    (void)ev;
    return false;
}

__attribute__((weak)) int amyx_dsp_ctrl(const char *text, char *out, size_t outlen) {
    (void)text;
    snprintf(out, outlen, "error: no DSP slot host in this firmware");
    return -1;
}

__attribute__((weak)) void amyx_dsp_stats_text(char *out, size_t outlen) {
    if (outlen) out[0] = 0;
}

static void syn_put(uint32_t v) {
#if AMYX_HAVE_AMY
    if (rfill(&syn_ri) < SYN_N) {
        rput(syn_ring, SYN_N, &syn_ri, v);
    } else {
        mstats.synth_dropped++;
    }
#else
    uint8_t ev[4];
    memcpy(ev, &v, 4);
    if (!amyx_dsp_midi_in(ev)) {
        mstats.synth_ignored++;   // no synth behind cable 0, and no DSP slot took it
    }
#endif
}

//--------------------------------------------------------------------+
// SysEx control channel on cable 0: F0 00 03 45 'z' 'X' <cmd> [args] F7
// (AMY's own "zB"/"zI" and the editor's wire messages are unaffected).
// Replies: F0 00 03 45 'z' 'X' <cmd> <ascii> F7.
//   'I'           info: firmware version/date, mode, audio config
//   'S'           stats (audio rings + MIDI counters), 'S' 'R' also resets them
//   'B' '0'       reboot into the ROM USB bootloader (as the 1200-bps touch)
//   'B' '1'       reboot into the other OTA slot (the default firmware), if valid
//   'R'           plain reboot
// Commands are only parsed here; long work (reboot) happens after the reply.
//--------------------------------------------------------------------+
#define CTRL_MAX 512
static uint8_t c0_sx[CTRL_MAX];
static uint32_t c0_sx_len;
static bool c0_sx_on;           // inside a cable-0 SysEx
static int c0_sx_mode;          // 0 = undecided (holding), 1 = control (consume), 2 = pass to AMY
static uint32_t c0_hold[4];
static uint32_t c0_hold_n;
static const uint8_t ctrl_prefix[6] = { 0xF0, 0x00, 0x03, 0x45, 'z', 'X' };

// Optional request id (Phase 5): a request may start with '@' id_hi id_lo
// (two 7-bit bytes, 14-bit id) before the command byte; the reply then starts
// with the same three bytes. Requests without '@' get the old reply format.
static uint8_t ctrl_rid[3];
static bool ctrl_rid_on;

static void ctrl_reply(uint8_t cmd, const char *text) {
    static uint8_t msg[8 + 3 + 2100];  // only the usb_midi task replies
    uint32_t n = 0;
    memcpy(msg, ctrl_prefix, 6); n = 6;
    if (ctrl_rid_on) {
        memcpy(msg + n, ctrl_rid, 3);
        n += 3;
    }
    msg[n++] = cmd;
    for (const char *p = text; *p && n < sizeof(msg) - 1; p++) {
        msg[n++] = (uint8_t)(*p & 0x7F);
    }
    msg[n++] = 0xF7;
    usb_midi_send_stream(AMYX_MIDI_CABLE_SYNTH, msg, n);
}

extern void usb_usj_mode(void);   // tulip/esp32s3/usb.c

// "Reboot to ROM bootloader" is done in two steps: the command only leaves a
// flag in RTC no-init memory and restarts; usb_init() calls
// usb_midi_boot_check() at the next boot, before TinyUSB and the USB ISR
// exist, and that enters the ROM's USB download mode (the same sequence as
// MicroPython's machine.bootloader() / the 1200-bps touch). Doing it directly
// from the running system (MIDI task on core 0, live USB ISR on core 1) hung.
#define BOOT_TO_ROM_MAGIC 0xB007D1F0u
static RTC_NOINIT_ATTR uint32_t boot_to_rom_flag;

extern void cv_midi_start(void);

void usb_midi_boot_check(void) {
    if (boot_to_rom_flag != BOOT_TO_ROM_MAGIC) {
        cv_midi_start();   // CV writer + CV-in tasks (cv_midi.c)
        return;
    }
    boot_to_rom_flag = 0;
    usb_usj_mode();
    usb_dc_prepare_persist();
    chip_usb_set_persist_flags(USBDC_BOOT_DFU);
    REG_WRITE(RTC_CNTL_OPTION1_REG, RTC_CNTL_FORCE_DOWNLOAD_BOOT);
    esp_restart();
}

static void reboot_to_rom_bootloader(void) {
    boot_to_rom_flag = BOOT_TO_ROM_MAGIC;
    esp_restart();
}

void usb_midi_reboot_to_rom_bootloader(void) {   // e.g. the native firmware's 1200-bps touch
    reboot_to_rom_bootloader();
}

static void ctrl_handle(const uint8_t *p, uint32_t n) {
    // p: bytes after the 6-byte prefix, up to (excluding) F7
    static char txt[2100];
    ctrl_rid_on = false;
    if (n >= 1 && p[0] == '@') {
        if (n < 4) {
            mstats.ctrl_bad++;
            return;
        }
        memcpy(ctrl_rid, p, 3);
        ctrl_rid_on = true;
        p += 3;
        n -= 3;
    }
    if (n < 1) {
        mstats.ctrl_bad++;
        return;
    }
    mstats.ctrl_cmds++;
    switch (p[0]) {
        case 'I': {
            const esp_app_desc_t *d = esp_app_get_description();
            const esp_partition_t *run = esp_ota_get_running_partition();
            snprintf(txt, sizeof(txt), "fw=%s %s;date=%s %s;mode=expander;part=%s;block=%d;dma=%d;cables=%d;rate=%d;caps=%s",
                AMYX_FW_NAME, d->idf_ver, d->date, d->time, run ? run->label : "?", (int)AMYX_BLOCK_FRAMES,
                (int)AMYX_DMA_BLOCKS, AMYX_MIDI_CABLES, (int)AMYX_SAMPLE_RATE,
#if AMYX_HAVE_AMY
                "rid,midi_route,cv_in_cal"
#else
                "rid,cv_in_cal,dsp;synth=none"
#endif
                );
            ctrl_reply('I', txt);
            break;
        }
        case 'S': {
            usb_audio_stats_t a;
            usb_audio_get_stats(&a);
            usb_midi_stats_t m = mstats;
            snprintf(txt, sizeof(txt),
                "alt=%u/%u;out_ring=%lu-%lu;out_under=%lu;out_over=%lu;in_ring=%lu-%lu;in_under=%lu;in_over=%lu;"
                "corr=%ld;rx=%lu/%lu/%lu;tx=%lu/%lu/%lu;din_rx=%lu;din_tx=%lu;drop=%lu/%lu;c0_ignored=%lu;"
                "missed=%lu/%lu;incomplete=%lu/%lu;late=%lu/%lu;corr_range=%ld/%ld;in_avg=%lu;i2s_late=%lu;i2s_period_max=%lu;i2s_lost=%lu",
                a.alt_out, a.alt_in, (unsigned long)a.out_ring_min, (unsigned long)a.out_ring_max,
                (unsigned long)a.out_underruns, (unsigned long)a.out_overruns,
                (unsigned long)a.in_ring_min, (unsigned long)a.in_ring_max,
                (unsigned long)a.in_underruns, (unsigned long)a.in_overruns, (long)a.in_corr_ppm,
                (unsigned long)m.rx_packets[0], (unsigned long)m.rx_packets[1], (unsigned long)m.rx_packets[2],
                (unsigned long)m.tx_packets[0], (unsigned long)m.tx_packets[1], (unsigned long)m.tx_packets[2],
                (unsigned long)m.din_rx_bytes, (unsigned long)m.din_tx_bytes,
                (unsigned long)m.synth_dropped, (unsigned long)m.tx_dropped, (unsigned long)m.synth_ignored,
                (unsigned long)a.out_usb_frames_missed, (unsigned long)a.in_usb_frames_missed,
                (unsigned long)a.out_incomplete, (unsigned long)a.in_incomplete,
                (unsigned long)a.out_rearm_late, (unsigned long)a.in_rearm_late,
                (long)a.in_corr_min, (long)a.in_corr_max, (unsigned long)a.in_ring_avg,
                (unsigned long)a.i2s_late_blocks, (unsigned long)a.i2s_period_max_us,
                (unsigned long)a.i2s_lost_blocks);
            {
                size_t l = strlen(txt);
                if (l + 2 < sizeof(txt)) {
                    char d[400];
                    amyx_dsp_stats_text(d, sizeof(d));
                    if (d[0]) snprintf(txt + l, sizeof(txt) - l, ";%s", d);
                }
            }
            ctrl_reply('S', txt);
            if (n > 1 && p[1] == 'R') {
                usb_audio_reset_stats();
                usb_midi_reset_stats();
            }
            break;
        }
        case 'B':
            if (n > 1 && p[1] == '1') {
                const esp_partition_t *next = esp_ota_get_next_update_partition(NULL);
                esp_app_desc_t nd;
                if (next && esp_ota_get_partition_description(next, &nd) == ESP_OK &&
                    esp_ota_set_boot_partition(next) == ESP_OK) {
                    snprintf(txt, sizeof(txt), "booting %s (%s %s)", next->label, nd.version, nd.date);
                    ctrl_reply('B', txt);
                    vTaskDelay(pdMS_TO_TICKS(100));
                    esp_restart();
                }
                ctrl_reply('B', "error: no valid app in the other OTA slot");
            } else {
                ctrl_reply('B', "rom bootloader");
                vTaskDelay(pdMS_TO_TICKS(100));
                reboot_to_rom_bootloader();
            }
            break;
        case 'A': {  // audio config (usb_audio.c): 'A' [mix=..;ch34=amy|dry|off;..]
            char t[160];
            uint32_t k = n - 1 < sizeof(t) - 1 ? n - 1 : sizeof(t) - 1;
            memcpy(t, p + 1, k);
            t[k] = 0;
            usb_audio_ctrl(t, txt, sizeof(txt));
            ctrl_reply('A', txt);
            break;
        }
        case 'C':   // CV engine (cv_midi.c): 'C' <sub> [text]
            cv_midi_ctrl(p + 1, n - 1, txt, sizeof(txt));
            ctrl_reply('C', txt);
            break;
        case 'D': {  // DSP slot host: 'D' <sub> [args] (tulip/amyboard/dsp/host_esp)
            char t[CTRL_MAX];
            uint32_t k = n - 1 < sizeof(t) - 1 ? n - 1 : sizeof(t) - 1;
            memcpy(t, p + 1, k);
            t[k] = 0;
            amyx_dsp_ctrl(t, txt, sizeof(txt));
            ctrl_reply('D', txt);
            break;
        }
        case 'M': {  // MIDI routing: 'M' [din_to_synth=0|1;amy_to_din=0|1]
            char t[96];
            uint32_t k = n - 1 < sizeof(t) - 1 ? n - 1 : sizeof(t) - 1;
            memcpy(t, p + 1, k);
            t[k] = 0;
            usb_midi_ctrl(t, txt, sizeof(txt));
            ctrl_reply('M', txt);
            break;
        }
        case 'R':
            ctrl_reply('R', "reboot");
            vTaskDelay(pdMS_TO_TICKS(100));
            esp_restart();
            break;
        default:
            mstats.ctrl_bad++;
            ctrl_reply('?', "unknown command");
            break;
    }
}

// Cable-0 event from the host. Holds the first events of each SysEx until the
// 6-byte prefix decides between "control" (consumed here) and "AMY" (passed on).
static void c0_flush_hold(void) {
    for (uint32_t i = 0; i < c0_hold_n; i++) {
        syn_put(c0_hold[i]);
    }
    c0_hold_n = 0;
}

static void c0_event(uint32_t v) {
    uint8_t b[4];
    memcpy(b, &v, 4);
    uint8_t cin = b[0] & 0x0F;
    bool sx = (cin >= 0x04 && cin <= 0x07);
    if (cin == 0x0F) {                       // single byte (real-time): always through
        syn_put(v);
        return;
    }
    if (!c0_sx_on) {
        if (!(sx && b[1] == 0xF0)) {
            syn_put(v);                      // ordinary message
            return;
        }
        c0_sx_on = true; c0_sx_len = 0; c0_sx_mode = 0; c0_hold_n = 0;
    } else if (!sx) {
        // A non-SysEx message aborts the SysEx.
        if (c0_sx_mode == 0) {
            c0_flush_hold();
        }
        c0_sx_on = false;
        syn_put(v);
        return;
    }
    if (c0_sx_mode == 2) {
        syn_put(v);
    } else {
        uint8_t nb = cin_len[cin];
        for (uint8_t i = 0; i < nb && c0_sx_len < CTRL_MAX; i++) {
            c0_sx[c0_sx_len++] = b[1 + i];
        }
        if (c0_sx_mode == 0) {
            c0_hold[c0_hold_n++] = v;        // at most 2 events before the prefix is known
            uint32_t k = c0_sx_len < 6 ? c0_sx_len : 6;
            if (memcmp(c0_sx, ctrl_prefix, k) != 0) {
                c0_sx_mode = 2;
                c0_flush_hold();
            } else if (c0_sx_len >= 6) {
                c0_sx_mode = 1;
                c0_hold_n = 0;
            }
        }
    }
    if (cin != 0x04) {                       // SysEx end (CIN 5/6/7)
        if (c0_sx_mode == 1 && c0_sx_len >= 7 && c0_sx[c0_sx_len - 1] == 0xF7) {
            ctrl_handle(c0_sx + 6, c0_sx_len - 7);
        } else if (c0_sx_mode == 0) {
            c0_flush_hold();                 // ended before the prefix was complete: not ours
        }
        c0_sx_on = false;
    }
}

__attribute__((weak)) void cv_midi_rx_packet(const uint8_t packet[4]) {
    // Phase 3 replaces this. Until then, loop cable 2 back to the host.
    usb_midi_send_packets((const uint8_t (*)[4])packet, 1);
}

static void usb_midi_task(void *arg) {
    (void)arg;
    for (;;) {
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(5));
        int64_t t0 = esp_timer_get_time();
        while (rfill(&rx_ri)) {
            uint32_t v = rget(rx_ring, RX_N, &rx_ri);
            uint8_t b[4];
            memcpy(b, &v, 4);
            uint8_t cable = b[0] >> 4;
            if (cable >= AMYX_MIDI_CABLES) {
                mstats.rx_bad_cable++;
                continue;
            }
            mstats.rx_packets[cable]++;
            uint8_t nb = cin_len[b[0] & 0x0F];
            switch (cable) {
                case AMYX_MIDI_CABLE_SYNTH:
                    c0_event(v);
                    break;
                case AMYX_MIDI_CABLE_DIN:
                    if (nb) {
                        din_queue(&b[1], nb);
                    }
                    break;
                default:
                    cv_midi_rx_packet(b);
                    break;
            }
        }
        if (rx_held && RX_N - rfill(&rx_ri) >= 16) {
            rx_held = false;
            dcd_edpt_xfer(usb_rhport, AMYX_EP_MIDI_OUT, (uint8_t *)out_buf, sizeof(out_buf));
        }
        uint32_t dt = (uint32_t)(esp_timer_get_time() - t0);
        if (dt > mstats.task_max_us) {
            mstats.task_max_us = dt;
        }
    }
}

void usb_midi_start(void) {
    if (!midi_task_handle) {
        for (int c = 0; c < AMYX_MIDI_CABLES; c++) {
            stream_mutex[c] = xSemaphoreCreateRecursiveMutex();
        }
        if (xTaskCreatePinnedToCore(usb_midi_task, "usb_midi", USB_MIDI_TASK_STACK, NULL, ESP_TASK_PRIO_MAX - 3, &midi_task_handle, 0) != pdPASS)
            esp_rom_printf("usb_midi: task create failed (stack %d)\n", USB_MIDI_TASK_STACK);
        xTaskCreatePinnedToCore(din_tx_task, "din_tx", 2048, NULL, ESP_TASK_PRIO_MAX - 4, &din_task_handle, 0);
    }
}

void usb_midi_get_stats(usb_midi_stats_t *out) {
    *out = mstats;
}

void usb_midi_reset_stats(void) {
    memset(&mstats, 0, sizeof(mstats));
}

void usb_midi_get_config(usb_midi_config_t *c) {
    *c = mcfg;
}

void usb_midi_set_config(const usb_midi_config_t *c) {
    mcfg = *c;
}

// "din_to_synth=0|1;amy_to_din=0|1" (either may be omitted; empty = query).
// Writes the current settings to out; returns -1 (and an "error: ..." text) on a bad key.
int usb_midi_ctrl(const char *text, char *out, size_t outlen) {
#if !AMYX_HAVE_AMY
    // No synth: both routes are fixed off. Queries report that; setting is refused.
    if (text[0]) {
        snprintf(out, outlen, "error: unsupported in the native firmware (no synth: TRS in goes to cable 1 only)");
        return -1;
    }
    snprintf(out, outlen, "din_to_synth=0;amy_to_din=0");
    return 0;
#endif
    usb_midi_config_t c = mcfg;
    char buf[96];
    strncpy(buf, text, sizeof(buf) - 1);
    buf[sizeof(buf) - 1] = 0;
    char *save = NULL;
    for (char *kv = strtok_r(buf, ";,", &save); kv; kv = strtok_r(NULL, ";,", &save)) {
        char *e = strchr(kv, '=');
        bool ok = e && (e[1] == '0' || e[1] == '1') && e[2] == 0;
        if (ok) {
            *e = 0;
            bool v = e[1] == '1';
            if (!strcmp(kv, "din_to_synth")) {
                c.din_to_synth = v;
            } else if (!strcmp(kv, "amy_to_din")) {
                c.amy_to_din = v;
            } else {
                ok = false;
                *e = '=';
            }
        }
        if (!ok) {
            snprintf(out, outlen, "error: bad '%s' (din_to_synth=0|1;amy_to_din=0|1)", kv);
            return -1;
        }
    }
    mcfg = c;
    snprintf(out, outlen, "din_to_synth=%d;amy_to_din=%d", mcfg.din_to_synth, mcfg.amy_to_din);
    return 0;
}

#endif // AMYX_ENABLED
