#pragma once
#include <stdint.h>
#include <stdbool.h>
void audio_io_start(void);
uint32_t audio_io_loop_max_us(bool reset);
