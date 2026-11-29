// tusb_config.h -- TinyUSB 0.17 configuration of the native AMYboard expander
// firmware. Same device as the dev build (tulip/amyboard, -DAMYBOARD_EXPANDER=1):
// CDC (console) + UAC2 (4 OUT / 2 IN, implicit feedback) + 3-cable MIDI. The
// audio values must match the dev build's mpconfigport.h expander section.
#ifndef AMYX_NATIVE_TUSB_CONFIG_H
#define AMYX_NATIVE_TUSB_CONFIG_H

#ifndef CFG_TUSB_MCU
#define CFG_TUSB_MCU                OPT_MCU_ESP32S3
#endif
#define CFG_TUSB_OS                 OPT_OS_FREERTOS
#define CFG_TUSB_OS_INC_PATH        freertos/
#define CFG_TUSB_RHPORT0_MODE       (OPT_MODE_DEVICE)
#define CFG_TUSB_DEBUG              0
#define CFG_TUD_ENDPOINT0_SIZE      64

#define CFG_TUD_CDC                 1
#define CFG_TUD_CDC_RX_BUFSIZE      256
#define CFG_TUD_CDC_TX_BUFSIZE      1024
#define CFG_TUD_MSC                 0
#define CFG_TUD_HID                 0
#define CFG_TUD_VENDOR              0
#define CFG_TUD_MIDI                1
#define CFG_TUD_MIDI_RX_BUFSIZE     512   // as the dev build (mpconfigboard.h); unused: the MIDI EPs are serviced in the ISR
#define CFG_TUD_MIDI_TX_BUFSIZE     64

#define CFG_TUD_AUDIO                                1
#define CFG_TUD_AUDIO_FUNC_1_DESC_LEN  (TUD_AUDIO_DESC_IAD_LEN + TUD_AUDIO_DESC_STD_AC_LEN + \
    TUD_AUDIO_DESC_CS_AC_LEN + TUD_AUDIO_DESC_CLK_SRC_LEN + \
    2 * (TUD_AUDIO_DESC_INPUT_TERM_LEN + TUD_AUDIO_DESC_OUTPUT_TERM_LEN) + \
    2 * (TUD_AUDIO_DESC_STD_AS_INT_LEN + 2 * (TUD_AUDIO_DESC_STD_AS_INT_LEN + TUD_AUDIO_DESC_CS_AS_INT_LEN + \
         TUD_AUDIO_DESC_TYPE_I_FORMAT_LEN + TUD_AUDIO_DESC_STD_AS_ISO_EP_LEN + \
         TUD_AUDIO_DESC_CS_AS_ISO_EP_LEN)))
#define CFG_TUD_AUDIO_FUNC_1_N_AS_INT                2
#define CFG_TUD_AUDIO_FUNC_1_CTRL_BUF_SZ             64
#define CFG_TUD_AUDIO_ENABLE_EP_IN                   1
#define CFG_TUD_AUDIO_ENABLE_EP_OUT                  1
// TUD_AUDIO_EP_SIZE(rate, 2, 2 / 4): 184 / 368 at 44.1 kHz, 196 / 392 at 48 kHz
#ifndef AMYX_SAMPLE_RATE
#define AMYX_SAMPLE_RATE 44100
#endif
#define AMYX_TUSB_FRAMES_MAX                         ((AMYX_SAMPLE_RATE + 999) / 1000 + 1)
#define CFG_TUD_AUDIO_FUNC_1_EP_IN_SZ_MAX            (AMYX_TUSB_FRAMES_MAX * 4)
#define CFG_TUD_AUDIO_FUNC_1_EP_OUT_SZ_MAX           (AMYX_TUSB_FRAMES_MAX * 8)
#define CFG_TUD_AUDIO_FUNC_1_EP_IN_SW_BUF_SZ         (8 * CFG_TUD_AUDIO_FUNC_1_EP_IN_SZ_MAX)
#define CFG_TUD_AUDIO_FUNC_1_EP_OUT_SW_BUF_SZ        (4 * CFG_TUD_AUDIO_FUNC_1_EP_OUT_SZ_MAX)
#define CFG_TUD_AUDIO_ENABLE_FEEDBACK_EP             0
#define CFG_TUD_AUDIO_EP_IN_FLOW_CONTROL             0
#define CFG_TUD_AUDIO_ENABLE_ENCODING                0
#define CFG_TUD_AUDIO_ENABLE_DECODING                0
#define CFG_TUD_AUDIO_ENABLE_INTERRUPT_EP            0

// String indices as in MicroPython's shared/tinyusb/tusb_config.h (dev build)
#define USBD_STR_0        0x00
#define USBD_STR_MANUF    0x01
#define USBD_STR_PRODUCT  0x02
#define USBD_STR_SERIAL   0x03
#define USBD_STR_CDC      0x04

#endif
