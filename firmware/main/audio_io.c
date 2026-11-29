// audio_io.c -- native I2S block loop (no AMY). Same I2S setup as AMY's
// AMYBOARD path (amy/src/i2s.c esp32_setup_i2s): ESP32-S3 as I2S slave to the
// PCM9211 (MCLK/BCLK/LRCK inputs, 512 fs external clock, BCLK inverted),
// 32-bit stereo slots, one block = AMYX_BLOCK_FRAMES frames, AMYX_DMA_BLOCKS
// DMA descriptors. The loop: read a block (paced by the PCM9211 clock), hand
// it to usb_audio_block_in(), write usb_audio_block_out(NULL).
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/i2s_std.h"
#include "esp_timer.h"
#include "esp_task.h"
#include "esp_log.h"
#include "pins.h"
#include "amyx_port.h"
#include "usb_audio.h"
#include "audio_io.h"
#include "amyx_dsp_host.h"

#define BLOCK_BYTES (AMYX_BLOCK_FRAMES * AMYX_N_CHANNELS * sizeof(int32_t))

static i2s_chan_handle_t tx_handle, rx_handle;
static int32_t rx_block[AMYX_BLOCK_FRAMES * AMYX_N_CHANNELS];
static volatile uint32_t loop_max_us;

uint32_t audio_io_loop_max_us(bool reset) {
    uint32_t v = loop_max_us;
    if (reset) loop_max_us = 0;
    return v;
}

static void audio_task(void *arg) {
    (void)arg;
    for (;;) {
        size_t n = 0;
        int64_t t0 = esp_timer_get_time();
        i2s_channel_read(rx_handle, rx_block, BLOCK_BYTES, &n, portMAX_DELAY);
        int64_t t1 = esp_timer_get_time();
        // DSP slots loaded: the slot host builds the DAC block and the USB IN block.
        bool dsp = amyx_dsp_host_active();
        usb_audio_set_in_hold(dsp);
        usb_audio_block_in(rx_block, n, t0, t1);
        const int32_t *out = dsp ? amyx_dsp_host_block(rx_block) : usb_audio_block_out(NULL);
        int64_t t2 = esp_timer_get_time();
        size_t w = 0;
        i2s_channel_write(tx_handle, out, BLOCK_BYTES, &w, portMAX_DELAY);
        int64_t t3 = esp_timer_get_time();
        usb_audio_block_written(w, (uint32_t)(t3 - t2));
        uint32_t busy = (uint32_t)(t2 - t1);   // our own processing per block
        if (busy > loop_max_us) loop_max_us = busy;
    }
}

void audio_io_start(void) {
    i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_AUTO, I2S_ROLE_SLAVE);
    chan_cfg.dma_desc_num = AMYX_DMA_BLOCKS;
    chan_cfg.dma_frame_num = AMYX_BLOCK_FRAMES;
    ESP_ERROR_CHECK(i2s_new_channel(&chan_cfg, &tx_handle, &rx_handle));
    i2s_std_config_t std_cfg = {
        .clk_cfg = {
            .sample_rate_hz = AMYX_SAMPLE_RATE,
            .clk_src = I2S_CLK_SRC_EXTERNAL,
            .ext_clk_freq_hz = AMYX_SAMPLE_RATE * 512,
            .mclk_multiple = 512,
        },
        .slot_cfg = {
            .data_bit_width = I2S_DATA_BIT_WIDTH_32BIT,
            .slot_bit_width = I2S_SLOT_BIT_WIDTH_32BIT,
            .slot_mode = I2S_SLOT_MODE_STEREO,
            .slot_mask = I2S_STD_SLOT_BOTH,
            .ws_width = 32,
            .ws_pol = false,
            .bit_shift = false,   // 1 bit delay of DOUT vs LRCK in slave mode (as AMY)
            .left_align = false,
            .big_endian = false,
            .bit_order_lsb = false,
        },
        .gpio_cfg = {
            .mclk = CONFIG_I2S_MCLK,
            .bclk = CONFIG_I2S_BCLK,
            .ws = CONFIG_I2S_LRCLK,
            .dout = CONFIG_I2S_DOUT,
            .din = CONFIG_I2S_DIN,
            .invert_flags = { .mclk_inv = false, .bclk_inv = true, .ws_inv = false },
        },
    };
    ESP_ERROR_CHECK(i2s_channel_init_std_mode(tx_handle, &std_cfg));
    ESP_ERROR_CHECK(i2s_channel_init_std_mode(rx_handle, &std_cfg));
    ESP_ERROR_CHECK(i2s_channel_enable(tx_handle));
    ESP_ERROR_CHECK(i2s_channel_enable(rx_handle));
    ESP_LOGI("audio", "I2S slave, block %d frames x %d DMA", AMYX_BLOCK_FRAMES, AMYX_DMA_BLOCKS);
    // Core 1 with the USB interrupt (as AMY's fill task in the dev build), above everything else.
    xTaskCreatePinnedToCore(audio_task, "audio", 8192, NULL, ESP_TASK_PRIO_MAX - 1, NULL, 1);
}
