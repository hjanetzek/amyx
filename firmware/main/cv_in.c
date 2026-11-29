// cv_in.c -- CV in 1/2 (ADS1015 on I2C0) for the native firmware: the
// expander part of amyboard_support.c's cv_read_task (pair read, 2 ms period,
// double-buffered snapshot, per-input calibration via cv_midi_in_correct(),
// CV in -> MIDI wakeup via cv_midi_pair_published()). The ADS1015 sequence is
// the same as amyboard_support.c's (see the comments there).
#include <stdint.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/i2c.h"
#include "esp_rom_sys.h"
#include "esp_task.h"
#include "cv_midi.h"
#include "cv_in.h"

#define ADS1015_ADDR 0x48
#define REG_CONVERT 0x00
#define REG_CONFIG  0x01
#define CFG_BASE (0x0003 /*CQUE off*/ | 0x00E0 /*3300 SPS*/ | 0x0100 /*single*/ | 0x8000 /*OS*/ | 0x0400 /*PGA 2.048*/)
#define MUX_SINGLE_0 0x4000
#define OS_READY 0x8000
#define CONVERSION_US 320
#define PERIOD_MS 2

extern void cv_midi_pair_published(void);

static esp_err_t wr(uint8_t reg, uint16_t v) {
    uint8_t b[3] = { reg, (uint8_t)(v >> 8), (uint8_t)v };
    return i2c_master_write_to_device(I2C_NUM_0, ADS1015_ADDR, b, 3, pdMS_TO_TICKS(10));
}

static esp_err_t rd(uint8_t reg, uint16_t *v) {
    uint8_t b[2];
    esp_err_t e = i2c_master_write_read_device(I2C_NUM_0, ADS1015_ADDR, &reg, 1, b, 2, pdMS_TO_TICKS(10));
    if (e == ESP_OK) {
        *v = ((uint16_t)b[0] << 8) | b[1];
    }
    return e;
}

static esp_err_t check_idle(void) {
    uint16_t c;
    esp_err_t e = rd(REG_CONFIG, &c);
    if (e != ESP_OK) return e;
    return (c & OS_READY) ? ESP_OK : ESP_ERR_INVALID_STATE;
}

static esp_err_t start(uint8_t ch) {
    return wr(REG_CONFIG, CFG_BASE | (MUX_SINGLE_0 + (ch << 12)));
}

static esp_err_t wait_ready_yielding(void) {
    vTaskDelay(1);
    for (int i = 0; i < 5; i++) {
        esp_err_t e = check_idle();
        if (e != ESP_ERR_INVALID_STATE) return e;
        esp_rom_delay_us(CONVERSION_US / 4);
    }
    return ESP_ERR_TIMEOUT;
}

static esp_err_t read_pair(uint16_t raw[2]) {
    esp_err_t e = check_idle();
    if (e == ESP_OK) e = start(0);
    if (e != ESP_OK) return e;
    esp_rom_delay_us(CONVERSION_US);
    if ((e = rd(REG_CONVERT, &raw[0])) != ESP_OK) return e;
    if ((e = start(1)) != ESP_OK) return e;
    if ((e = wait_ready_yielding()) != ESP_OK) return e;
    return rd(REG_CONVERT, &raw[1]);
}

static float pair[2][2];
static volatile uint8_t pair_idx;
static volatile uint32_t errors;

float cv_input_hook(uint16_t channel) {
    return channel < 2 ? pair[pair_idx][channel] : 0;
}

uint32_t cv_in_errors(void) { return errors; }

static void cv_read_task(void *arg) {
    (void)arg;
    // Bench calibration of the nominal mapping (amyboard_support.c): raw = 20080 + 2003*V.
    const int32_t min = 10064, max = 30096;   // -5 V / +5 V
    TickType_t last = xTaskGetTickCount();
    for (;;) {
        uint16_t raw[2];
        if (read_pair(raw) == ESP_OK) {
            uint8_t back = 1 - pair_idx;
            for (uint8_t ch = 0; ch < 2; ch++) {
                float v = ((float)((int32_t)raw[ch] - min) / (float)(max - min)) * 10.0f - 5.0f;
                pair[back][ch] = cv_midi_in_correct(ch, v);
            }
            pair_idx = back;
            cv_midi_pair_published();
        } else {
            errors++;
            vTaskDelay(pdMS_TO_TICKS(100));
            last = xTaskGetTickCount();
        }
        xTaskDelayUntil(&last, pdMS_TO_TICKS(PERIOD_MS));
    }
}

void cv_in_start(void) {
    xTaskCreatePinnedToCore(cv_read_task, "cv_read", 3072, NULL, ESP_TASK_PRIO_MIN + 2, NULL, 0);
}
