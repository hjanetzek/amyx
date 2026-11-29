// usb_glue.c -- TinyUSB integration of the native firmware (what MicroPython's
// mp_usbd and tulip/esp32s3/usb.c + tulip/amyboard/mp_usbd_descriptor.c do in
// the dev build): PHY pad mux, TinyUSB init and task, device/config/string
// descriptors (byte-identical to the dev expander build: caf0:4019, CDC +
// UAC2 + 3-cable MIDI), the CDC console (ESP log output + a few commands) and
// the bootloader entries (1200-bps touch, esptool's DTR/RTS sequence).
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_system.h"
#include "esp_task.h"
#include "esp_timer.h"
#include "esp_app_desc.h"
#include "esp_ota_ops.h"
#include "esp_heap_caps.h"
#include "esp_private/usb_phy.h"
#include "esp_private/periph_ctrl.h"
#include "soc/periph_defs.h"
#include "soc/usb_pins.h"
#include "soc/rtc_cntl_struct.h"
#include "soc/usb_wrap_struct.h"
#include "driver/gpio.h"
#include "esp_rom_sys.h"
#include "nvs.h"
#include "tusb.h"
#include "amyx_port.h"
#include "usb_audio.h"
#include "usb_midi.h"
#include "cv_midi.h"
#include "amyx_usb_desc.h"
#include "audio_io.h"
#include "cv_in.h"
#include "usb_glue.h"

static const char *TAG = "usb";

//--------------------------------------------------------------------+
// Descriptors (same bytes as the dev build's expander descriptor)
//--------------------------------------------------------------------+
#define AMYX_VID 0xCAF0
#define AMYX_PID 0x4019   // 0x4000 | CDC | MIDI | AUDIO bits, as MicroPython's USB_TUSB_PID in the dev build

static const tusb_desc_device_t desc_dev = {
    .bLength = sizeof(tusb_desc_device_t),
    .bDescriptorType = TUSB_DESC_DEVICE,
    .bcdUSB = 0x0200,
    .bDeviceClass = TUSB_CLASS_MISC,
    .bDeviceSubClass = MISC_SUBCLASS_COMMON,
    .bDeviceProtocol = MISC_PROTOCOL_IAD,
    .bMaxPacketSize0 = CFG_TUD_ENDPOINT0_SIZE,
    .idVendor = AMYX_VID,
    .idProduct = AMYX_PID,
    .bcdDevice = 0x0100,
    .iManufacturer = USBD_STR_MANUF,
    .iProduct = USBD_STR_PRODUCT,
    .iSerialNumber = USBD_STR_SERIAL,
    .bNumConfigurations = 1,
};

#define CONFIG_TOTAL_LEN (TUD_CONFIG_DESC_LEN + TUD_CDC_DESC_LEN + CFG_TUD_AUDIO_FUNC_1_DESC_LEN + \
    AMYX_MIDI_IAD_LEN + AMYX_MIDI_DESC_LEN)

static const uint8_t desc_cfg[CONFIG_TOTAL_LEN] = {
    TUD_CONFIG_DESCRIPTOR(1, AMYX_ITF_TOTAL, 0, CONFIG_TOTAL_LEN, TUSB_DESC_CONFIG_ATT_REMOTE_WAKEUP, 100),
    TUD_CDC_DESCRIPTOR(AMYX_ITF_CDC, USBD_STR_CDC, 0x81, 8, 0x02, 0x82, 64),
    AMYX_UAC2_DESCRIPTOR,
    AMYX_MIDI_DESCRIPTOR(AMYX_ITF_MIDI, AMYX_EP_MIDI_OUT, 64),
};

const uint8_t *tud_descriptor_device_cb(void) {
    return (const uint8_t *)&desc_dev;
}

const uint8_t *tud_descriptor_configuration_cb(uint8_t index) {
    (void)index;
    return desc_cfg;
}

static char serial_str[16];

const uint16_t *tud_descriptor_string_cb(uint8_t index, uint16_t langid) {
    (void)langid;
    static uint16_t w[41];
    const char *s = NULL;
    if (index == 0) {
        w[0] = (TUSB_DESC_STRING << 8) | 4;
        w[1] = 0x0409;
        return w;
    }
    switch (index) {
        case USBD_STR_MANUF: s = "SPSS"; break;
        case USBD_STR_PRODUCT: s = "AMYboard"; break;
        case USBD_STR_SERIAL: s = serial_str; break;
        case USBD_STR_CDC: s = "AMYboard Console"; break;
        case AMYX_STR_AUDIO: s = "AMYboard Audio"; break;
        case AMYX_STR_AUDIO_OUT: s = "AMYboard Audio Out"; break;
        case AMYX_STR_AUDIO_IN: s = "AMYboard Audio In"; break;
        case AMYX_STR_MIDI_SYNTH: s = "AMYboard Synth"; break;
        case AMYX_STR_MIDI_DIN: s = "AMYboard DIN"; break;
        case AMYX_STR_MIDI_CV: s = "AMYboard CV"; break;
        default: return NULL;
    }
    size_t n = strlen(s);
    if (n > 40) n = 40;
    for (size_t i = 0; i < n; i++) w[1 + i] = (uint8_t)s[i];
    w[0] = (TUSB_DESC_STRING << 8) | (uint16_t)(2 + 2 * n);
    return w;
}

//--------------------------------------------------------------------+
// PHY
//--------------------------------------------------------------------+
static usb_phy_handle_t phy_hdl;

// Switch the PHY back to USB-Serial/JTAG before entering the ROM bootloader
// (called by usb_midi.c's boot check; same as tulip/esp32s3/usb.c).
void usb_usj_mode(void) {
    if (phy_hdl != NULL) {
        usb_del_phy(phy_hdl);
        phy_hdl = NULL;
    }
    usb_phy_config_t phy_conf = { .controller = USB_PHY_CTRL_SERIAL_JTAG };
    usb_new_phy(&phy_conf, &phy_hdl);
}

// TinyUSB issue #2943 workaround, as tulip/esp32s3/usb.c: route DP/DM to the
// OTG PHY by hand, then hold off so the host sees the JTAG device disconnect.
static void phy_init(void) {
    periph_module_reset(PERIPH_USB_MODULE);
    periph_module_enable(PERIPH_USB_MODULE);
    USB_WRAP.otg_conf.pad_enable = 1;
    USB_WRAP.otg_conf.phy_sel = 0;
    RTCCNTL.usb_conf.sw_hw_usb_phy_sel = 1;
    RTCCNTL.usb_conf.sw_usb_phy_sel = 1;
    gpio_set_drive_capability(USBPHY_DM_NUM, GPIO_DRIVE_CAP_3);
    gpio_set_drive_capability(USBPHY_DP_NUM, GPIO_DRIVE_CAP_3);
    esp_rom_delay_us(250 * 1000);
}

//--------------------------------------------------------------------+
// CDC console
//--------------------------------------------------------------------+
static TaskHandle_t console_task_handle;
static char line_buf[96];
static uint32_t line_len;
static char cmd_buf[96];
static volatile bool cmd_pending;
static volatile int boot_request;   // 1 = ROM bootloader (touch / DTR-RTS)
static vprintf_like_t orig_vprintf;

static void cdc_write(const char *s, size_t n) {
    if (!tud_cdc_connected()) {
        return;
    }
    while (n) {
        uint32_t room = tud_cdc_write_available();
        if (room == 0) {
            break;   // host not reading: drop, never block the caller
        }
        uint32_t k = n < room ? (uint32_t)n : room;
        tud_cdc_write(s, k);
        s += k;
        n -= k;
    }
    tud_cdc_write_flush();
}

static void cprintf(const char *fmt, ...) {
    char b[256];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(b, sizeof(b), fmt, ap);
    va_end(ap);
    if (n > (int)sizeof(b) - 1) n = sizeof(b) - 1;
    if (n > 0) cdc_write(b, (size_t)n);
}

// ESP log output goes to UART0 (as always) and to the CDC console.
static int log_vprintf(const char *fmt, va_list ap) {
    char b[256];
    va_list ap2;
    va_copy(ap2, ap);
    int n = vsnprintf(b, sizeof(b), fmt, ap2);
    va_end(ap2);
    if (n > (int)sizeof(b) - 1) n = sizeof(b) - 1;
    if (n > 0 && !xPortInIsrContext()) {
        cdc_write(b, (size_t)n);
    }
    return orig_vprintf ? orig_vprintf(fmt, ap) : n;
}

void tud_cdc_rx_cb(uint8_t itf) {
    (void)itf;
    uint8_t b[64];
    uint32_t n;
    while ((n = tud_cdc_read(b, sizeof(b))) > 0) {
        for (uint32_t i = 0; i < n; i++) {
            char c = (char)b[i];
            if (c == '\r' || c == '\n') {
                if (line_len && !cmd_pending) {
                    line_buf[line_len] = 0;
                    memcpy(cmd_buf, line_buf, line_len + 1);
                    cmd_pending = true;
                    xTaskNotifyGive(console_task_handle);
                }
                line_len = 0;
            } else if (line_len < sizeof(line_buf) - 1) {
                line_buf[line_len++] = c;
            }
        }
    }
}

static bool prev_dtr, prev_rts;

void tud_cdc_line_state_cb(uint8_t itf, bool dtr, bool rts) {
    // esptool's DTR/RTS reset sequence (as MICROPY_HW_USB_CDC_DTR_RTS_BOOTLOADER).
    if (dtr && !rts && prev_rts && !prev_dtr) {
        boot_request = 1;
    }
    // 1200-bps touch (as MICROPY_HW_USB_CDC_1200BPS_TOUCH): port closed at 1200 baud.
    if (!dtr && !rts) {
        cdc_line_coding_t lc;
        tud_cdc_n_get_line_coding(itf, &lc);
        if (lc.bit_rate == 1200) {
            boot_request = 1;
        }
    }
    prev_dtr = dtr;
    prev_rts = rts;
    if (boot_request) {
        xTaskNotifyGive(console_task_handle);
    }
}

static void print_info(void) {
    const esp_app_desc_t *d = esp_app_get_description();
    const esp_partition_t *run = esp_ota_get_running_partition();
    cprintf("%s %s (%s %s), partition %s, serial %s\r\n", AMYX_FW_NAME, d->idf_ver, d->date, d->time,
            run ? run->label : "?", serial_str);
    cprintf("I2S block %d frames x %d DMA, free heap %u (internal %u)\r\n", AMYX_BLOCK_FRAMES, AMYX_DMA_BLOCKS,
            (unsigned)esp_get_free_heap_size(), (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
}

static void print_stats(bool reset) {
    usb_audio_stats_t a;
    usb_audio_get_stats(&a);
    usb_midi_stats_t m;
    usb_midi_get_stats(&m);
    cprintf("audio alt %u/%u out_ring %lu-%lu under %lu over %lu | in_ring %lu-%lu under %lu over %lu corr %ld ppm\r\n",
            a.alt_out, a.alt_in, (unsigned long)a.out_ring_min, (unsigned long)a.out_ring_max,
            (unsigned long)a.out_underruns, (unsigned long)a.out_overruns, (unsigned long)a.in_ring_min,
            (unsigned long)a.in_ring_max, (unsigned long)a.in_underruns, (unsigned long)a.in_overruns,
            (long)a.in_corr_ppm);
    cprintf("usb missed out/in %lu/%lu incomplete %lu/%lu late %lu/%lu | i2s blocks %lu late %lu loop_max %lu us\r\n",
            (unsigned long)a.out_usb_frames_missed, (unsigned long)a.in_usb_frames_missed,
            (unsigned long)a.out_incomplete, (unsigned long)a.in_incomplete, (unsigned long)a.out_rearm_late,
            (unsigned long)a.in_rearm_late, (unsigned long)a.i2s_blocks_in, (unsigned long)a.i2s_late_blocks,
            (unsigned long)audio_io_loop_max_us(reset));
    cprintf("midi rx %lu/%lu/%lu tx %lu/%lu/%lu din rx %lu tx %lu c0_ignored %lu | cv_in errors %lu\r\n",
            (unsigned long)m.rx_packets[0], (unsigned long)m.rx_packets[1], (unsigned long)m.rx_packets[2],
            (unsigned long)m.tx_packets[0], (unsigned long)m.tx_packets[1], (unsigned long)m.tx_packets[2],
            (unsigned long)m.din_rx_bytes, (unsigned long)m.din_tx_bytes, (unsigned long)m.synth_ignored,
            (unsigned long)cv_in_errors());
    if (reset) {
        usb_audio_reset_stats();
        usb_midi_reset_stats();
    }
}

static void console_task(void *arg) {
    (void)arg;
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        if (boot_request) {
            vTaskDelay(pdMS_TO_TICKS(250));   // let the stack finish the control transfer
            usb_midi_reboot_to_rom_bootloader();
        }
        if (!cmd_pending) {
            continue;
        }
        const char *c = cmd_buf;
        if (!strcmp(c, "info")) {
            print_info();
        } else if (!strcmp(c, "stats")) {
            print_stats(false);
        } else if (!strcmp(c, "stats reset")) {
            print_stats(true);
        } else if (!strcmp(c, "reboot")) {
            cprintf("reboot\r\n");
            vTaskDelay(pdMS_TO_TICKS(100));
            esp_restart();
        } else if (!strcmp(c, "bootloader")) {
            cprintf("rom bootloader\r\n");
            vTaskDelay(pdMS_TO_TICKS(100));
            usb_midi_reboot_to_rom_bootloader();
        } else if (!strncmp(c, "nvstest", 7)) {
            // nvstest [n]: n forced CV saves (NVS writes) now, even while streaming --
            // the IRAM ISR test (usb-expander-plan.md 4b part 1, item 7).
            int n = c[7] == ' ' ? atoi(c + 8) : 10;
            int64_t worst = 0, sum = 0;
            int err = 0;
            nvs_handle_t h;
            static uint8_t blob[512];
            if (nvs_open("amyx_tst", NVS_READWRITE, &h) != ESP_OK) {
                cprintf("nvstest: nvs_open failed\r\n");
            } else {
                for (int i = 0; i < n; i++) {
                    for (size_t k = 0; k < sizeof(blob); k++) blob[k] = (uint8_t)(i * 31 + k);   // new data every time
                    int64_t t0 = esp_timer_get_time();
                    if (nvs_set_blob(h, "b", blob, sizeof(blob)) != ESP_OK || nvs_commit(h) != ESP_OK) err++;
                    int64_t dt = esp_timer_get_time() - t0;
                    sum += dt;
                    if (dt > worst) worst = dt;
                    vTaskDelay(pdMS_TO_TICKS(20));
                }
                nvs_erase_key(h, "b");
                nvs_commit(h);
                nvs_close(h);
            }
            cprintf("nvstest: %d writes of %u B, %d errors, mean %lld us, max %lld us (usb irq %s)\r\n", n,
                    (unsigned)sizeof(blob), err, n ? sum / n : 0, worst, AMYX_USB_IRAM ? "IRAM" : "flash");
        } else if (!strcmp(c, "fifo")) {
            // DWC2 FIFO RAM allocation (words of 4 bytes; 256 words on the S3)
            volatile uint32_t *r = (volatile uint32_t *)0x60080000UL;
            uint32_t rx = r[0x024 / 4] & 0xFFFF, np = r[0x028 / 4];
            cprintf("GRXFSIZ %lu | EP0 TX start %lu depth %lu", (unsigned long)rx, (unsigned long)(np & 0xFFFF),
                    (unsigned long)(np >> 16));
            uint32_t used = rx + (np >> 16);
            for (int n = 1; n <= 4; n++) {
                uint32_t t = r[(0x104 + 4 * (n - 1)) / 4];
                cprintf(" | EP%d TX start %lu depth %lu", n, (unsigned long)(t & 0xFFFF), (unsigned long)(t >> 16));
                used += t >> 16;
            }
            cprintf(" | used %lu of 256 words\r\n", (unsigned long)used);
        } else if (!strncmp(c, "log ", 4)) {
            // log <level 0..5>: ESP log level for all tags (0 = none, 3 = info)
            esp_log_level_set("*", (esp_log_level_t)(c[4] - '0'));
            cprintf("log level %c\r\n", c[4]);
        } else if (!strncmp(c, "audio", 5)) {
            char out[200];
            usb_audio_ctrl(c[5] == ' ' ? c + 6 : "", out, sizeof(out));
            cprintf("%s\r\n", out);
        } else {
            cprintf("commands: info | stats [reset] | audio [k=v;...] | fifo | log <0..5> | nvstest [n] | reboot | bootloader\r\n");
        }
        cmd_pending = false;
    }
}

//--------------------------------------------------------------------+
// TinyUSB task
//--------------------------------------------------------------------+
static void usb_task(void *arg) {
    (void)arg;
    tusb_init();   // allocates the USB interrupt on this core (1)
    for (;;) {
        tud_task();   // blocks on TinyUSB's event queue
    }
}

void usb_glue_start(void) {
    uint8_t mac[6];
    esp_efuse_mac_get_default(mac);
    snprintf(serial_str, sizeof(serial_str), "%02x%02x%02x%02x%02x%02x", mac[0], mac[1], mac[2], mac[3], mac[4],
             mac[5]);
    phy_init();
    xTaskCreatePinnedToCore(console_task, "console", 4096, NULL, ESP_TASK_PRIO_MIN + 3, &console_task_handle, 0);
    xTaskCreatePinnedToCore(usb_task, "usb", 4096, NULL, ESP_TASK_PRIO_MAX - 6, NULL, 1);
    orig_vprintf = esp_log_set_vprintf(log_vprintf);
    ESP_LOGI(TAG, "USB started, serial %s", serial_str);
}
