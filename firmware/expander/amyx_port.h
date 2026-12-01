// amyx_port.h -- build settings of the USB expander modules (usb_audio.c, usb_midi.c,
// cv_midi.c) in the amyx firmware (firmware/, a plain ESP-IDF app, -DAMYX_NATIVE=1): no
// MicroPython, no AMY. Its block loop calls the usb_audio_block_*() hooks directly, its own
// UART task feeds usb_midi_din_rx(). (The modules started in tulipcc's MicroPython/AMY
// development build, which isn't part of amyx.)
//
// AMYX_ENABLED   the modules are compiled (always 1 here)
// AMYX_BLOCK_FRAMES / AMYX_DMA_BLOCKS  the I2S block size and DMA depth
#ifndef AMYBOARD_AMYX_PORT_H
#define AMYBOARD_AMYX_PORT_H

#define AMYX_ENABLED 1
#ifndef AMYX_BLOCK_FRAMES
#define AMYX_BLOCK_FRAMES 32
#endif
#ifndef AMYX_DMA_BLOCKS
#define AMYX_DMA_BLOCKS 4
#endif
#define AMYX_FW_NAME "amyboard-native"

#endif // AMYBOARD_AMYX_PORT_H
