// amyx_port.h -- build glue for the USB expander modules (usb_audio.c,
// usb_midi.c, cv_midi.c), shared by two firmwares built from the same sources:
//
//   - the development build: MicroPython + AMY (tulip/amyboard,
//     idf.py -DAMYBOARD_EXPANDER=1). AMY's fill task drives the I2S block loop
//     through link-time wraps of i2s_channel_read/write, AMY reads USB-MIDI
//     cable 0 through wrapped tud_midi_n_* calls and the TRS MIDI UART through
//     a wrapped uart_read_bytes.
//   - the native firmware (tulip/amyboard-native, -DAMYX_NATIVE=1): no
//     MicroPython, no AMY. Its own block loop calls the usb_audio_block_*()
//     hooks directly, its own UART task feeds usb_midi_din_rx().
//
// AMYX_ENABLED   the module is compiled at all
// AMYX_HAVE_AMY  AMY is linked (OUT 3/4 into AMY, cable 0 to the synth, mixing)
// AMYX_BLOCK_FRAMES / AMYX_DMA_BLOCKS  the I2S block size and DMA depth
#ifndef AMYBOARD_AMYX_PORT_H
#define AMYBOARD_AMYX_PORT_H

#ifdef AMYX_NATIVE

#define AMYX_ENABLED  1
#define AMYX_HAVE_AMY 0
#ifndef AMYX_BLOCK_FRAMES
#define AMYX_BLOCK_FRAMES 32
#endif
#ifndef AMYX_DMA_BLOCKS
#define AMYX_DMA_BLOCKS 4
#endif
#define AMYX_FW_NAME "amyboard-native"

#else // MicroPython development build

#include "py/mpconfig.h"
#if MICROPY_HW_ENABLE_USBDEV && defined(AMYBOARD_USB_EXPANDER)
#define AMYX_ENABLED  1
#define AMYX_HAVE_AMY 1
#include "amy.h"
#define AMYX_BLOCK_FRAMES AMY_BLOCK_SIZE
#ifdef AMY_I2S_DMA_BLOCKS
#define AMYX_DMA_BLOCKS AMY_I2S_DMA_BLOCKS
#else
#define AMYX_DMA_BLOCKS 6
#endif
#define AMYX_FW_NAME "amyboard-expander"
#else
#define AMYX_ENABLED  0
#define AMYX_HAVE_AMY 0
#endif

#endif // AMYX_NATIVE

#endif // AMYBOARD_AMYX_PORT_H
