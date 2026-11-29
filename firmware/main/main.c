// main.c -- AMYboard native USB expander firmware (no MicroPython, no AMY).
// usb-expander-plan.md §3.6 / Phase 4b part 1. Boot order:
//   NVS -> boot check (ROM bootloader request from SysEx B0 / the 1200-bps
//   touch, else start the CV writer + CV-in tasks, cv_midi.c) -> I2C0 ->
//   PCM9211 (crystal clock) -> GP8413 -> TRS MIDI UART -> I2S block loop ->
//   CV read task -> USB.
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_ota_ops.h"
#include "nvs_flash.h"
#include "board.h"
#include "audio_io.h"
#include "cv_in.h"
#include "usb_glue.h"
#include "amyx_dsp_host.h"

extern void usb_midi_boot_check(void);

void app_main(void) {
    esp_err_t e = nvs_flash_init();
    if (e == ESP_ERR_NVS_NO_FREE_PAGES || e == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        // Don't erase: the partition is shared with the stock firmware in the
        // other OTA slot. Run without NVS (CV config/calibration not loaded).
        ESP_LOGE("main", "NVS init failed: %s", esp_err_to_name(e));
    }
    esp_ota_mark_app_valid_cancel_rollback();
    ESP_ERROR_CHECK(board_i2c_init());   // before the CV writer starts
    usb_midi_boot_check();          // may not return (ROM bootloader)
    board_pcm9211_init();
    board_gp8413_init();
    board_midi_init('A');
    amyx_dsp_host_init();         // DSP slot host: arenas + core-0 worker
    audio_io_start();
    cv_in_start();
    usb_glue_start();
}
