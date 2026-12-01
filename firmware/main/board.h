// board.h -- amyx firmware: AMYboard bring-up (what tulipcc's amyboard.py + AMY's setup do there).
#pragma once
#include <stdint.h>
#include "esp_err.h"

esp_err_t board_i2c_init(void);       // I2C0 master (legacy driver), SDA 17 / SCL 18, 400 kHz
int board_pcm9211_init(void);         // amyboard.py init_pcm9211(): returns the number of readback mismatches
esp_err_t board_gp8413_init(void);    // amyboard.py init_gp8413(): 0x01 = 0x11 (5 V full scale)
void board_midi_init(char type);      // UART1 31250 Bd, in GPIO21, out type 'A' (14) / 'B' (15), + DIN rx task
