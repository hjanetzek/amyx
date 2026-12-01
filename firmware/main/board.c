// board.c -- amyx firmware: AMYboard bring-up: I2C0, PCM9211, GP8413, TRS MIDI UART.
// Register lists and pins as in tulipcc's dev build (amyboard.py init_pcm9211 /
// init_gp8413, amy_midi.c esp_init_midi, amy_connector.c amyboard_set_midi_out).
#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/i2c.h"
#include "driver/uart.h"
#include "soc/uart_reg.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_task.h"
#include "pins.h"
#include "usb_midi.h"
#include "board.h"
#include "usb_audio.h"   // AMYX_SAMPLE_RATE

static const char *TAG = "board";

#define PCM9211_ADDR 0x40
#define GP8413_ADDR  0x58

esp_err_t board_i2c_init(void) {
    i2c_config_t c = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = I2C_MASTER_SDA,
        .scl_io_num = I2C_MASTER_SCL,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = I2C_CLK_FREQ,
    };
    esp_err_t e = i2c_param_config(I2C_NUM_0, &c);
    if (e == ESP_OK) {
        e = i2c_driver_install(I2C_NUM_0, I2C_MODE_MASTER, 0, 0, 0);
    }
    return e;
}

static esp_err_t reg_write(uint8_t addr, uint8_t reg, uint8_t val) {
    uint8_t b[2] = { reg, val };
    return i2c_master_write_to_device(I2C_NUM_0, addr, b, 2, pdMS_TO_TICKS(20));
}

static esp_err_t reg_read(uint8_t addr, uint8_t reg, uint8_t *val) {
    return i2c_master_write_read_device(I2C_NUM_0, addr, &reg, 1, val, 1, pdMS_TO_TICKS(20));
}

int board_pcm9211_init(void) {
    static const uint8_t regs[][2] = {
        { 0x40, 0x33 },  // power down ADC, DIR, DIT, OSC
        { 0x40, 0xC0 },  // normal operation for all
        { 0x34, 0x00 },  // DIR: both biphase amps on, input RXIN0
        { 0x26, 0x01 },  // main out is DIR/ADC if no DIR sync
        { 0x6B, 0x22 },  // main output = ADC/XTI (crystal): the board's I2S clock never follows S/PDIF in
        { 0x30, 0x04 },  // PLL sends 512fs as SCK
        { 0x31, 0x0A },  // XTI SCK as 512fs too
        { 0x60, 0x44 },  // DIT sends S/PDIF from AUXIN1 through MPO0
        { 0x61, 0x20 },  // DIT SCK ratio = 512fs
        { 0x78, 0x3D },  // MPO0 = TXOUT, MPO1 = VOUT
        { 0x6F, 0x40 },  // MPIO_A = CLKST / MPIO_B = AUXIN2 / MPIO_C = AUXIN1 (inputs)
#if AMYX_SAMPLE_RATE != 44100
        // 48 kHz, ESP32-S3 as the I2S master (Phase 4e; PCM9211 datasheet SBAS495D):
        { 0x6D, 0x0E },  // main port SCKOHZ/BCKHZ/LRCKHZ = Hi-Z: the ESP drives BCLK/LRCK/MCLK; DOUT stays driven
        { 0x42, 0x04 },  // ADCLK = AUXIN1: the ADC runs from the ESP's MCLK/BCK/LRCK (MPIO_C0..2), synchronous
        { 0x61, 0x10 },  // DIT system clock 256 fs (the ESP's MCLK on ASCKI1); source stays AUXIN1 (60h = 0x44)
#endif
    };
    int bad = 0;
    for (size_t i = 0; i < sizeof(regs) / sizeof(regs[0]); i++) {
        uint8_t r = 0xFF;
        esp_err_t e = reg_write(PCM9211_ADDR, regs[i][0], regs[i][1]);
        if (e == ESP_OK) {
            e = reg_read(PCM9211_ADDR, regs[i][0], &r);
        }
        if (e != ESP_OK || r != regs[i][1]) {
            ESP_LOGW(TAG, "PCM9211 reg 0x%02x: wrote 0x%02x, read 0x%02x (%s)", regs[i][0], regs[i][1], r,
                     esp_err_to_name(e));
            bad++;
        }
    }
    ESP_LOGI(TAG, "PCM9211 init: %d mismatches", bad);
    return bad;
}

esp_err_t board_gp8413_init(void) {
    esp_err_t e = reg_write(GP8413_ADDR, 0x01, 0x11);
    ESP_LOGI(TAG, "GP8413 range 0x11: %s", esp_err_to_name(e));
    return e;
}

#define DIN_UART UART_NUM_1

static void din_rx_task(void *arg) {
    (void)arg;
    uint8_t buf[128];
    for (;;) {
        // Block for the first byte, then take whatever else is buffered: each
        // byte is forwarded as soon as it arrives (uart_read_bytes with a
        // length waits for all of it or the timeout).
        int n = uart_read_bytes(DIN_UART, buf, 1, portMAX_DELAY);
        if (n <= 0) {
            continue;
        }
        size_t more = 0;
        uart_get_buffered_data_len(DIN_UART, &more);
        if (more > sizeof(buf) - 1) more = sizeof(buf) - 1;
        if (more) {
            int k = uart_read_bytes(DIN_UART, buf + 1, more, 0);
            if (k > 0) n += k;
        }
        usb_midi_din_rx(buf, (uint32_t)n);
    }
}

void board_midi_init(char type) {
    int tx = type == 'B' ? MIDI_OUT_PIN_B : MIDI_OUT_PIN_A;
    int other = tx == MIDI_OUT_PIN_A ? MIDI_OUT_PIN_B : MIDI_OUT_PIN_A;
    uart_config_t c = {
        .baud_rate = 31250,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_param_config(DIN_UART, &c));
    ESP_ERROR_CHECK(uart_set_pin(DIN_UART, tx, MIDI_IN_PIN, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    ESP_ERROR_CHECK(uart_driver_install(DIN_UART, 1024, 0, 0, NULL, 0));
    // Low latency: interrupt per received byte (as AMY's esp_init_midi).
    uart_intr_config_t ic = {
        .intr_enable_mask = UART_RXFIFO_FULL_INT_ENA_M | UART_RXFIFO_TOUT_INT_ENA_M | UART_FRM_ERR_INT_ENA_M |
                            UART_RXFIFO_OVF_INT_ENA_M | UART_BRK_DET_INT_ENA_M | UART_PARITY_ERR_INT_ENA_M,
        .rxfifo_full_thresh = 1,
        .rx_timeout_thresh = 0,
        .txfifo_empty_intr_thresh = 10,
    };
    uart_intr_config(DIN_UART, &ic);
    // The unused TRS leg is held high (MIDI idle / current source).
    gpio_reset_pin(other);
    gpio_set_direction(other, GPIO_MODE_OUTPUT);
    gpio_set_level(other, 1);
    xTaskCreatePinnedToCore(din_rx_task, "din_rx", 3072, NULL, ESP_TASK_PRIO_MAX - 3, NULL, 0);
}
