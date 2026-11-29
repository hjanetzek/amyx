set(AMYX_SHARED ${CMAKE_CURRENT_LIST_DIR}/../../amyboard)
set(TUSB ${CMAKE_CURRENT_LIST_DIR}/../../../micropython/lib/tinyusb/src)

idf_component_register(
    SRCS
        main.c
        board.c
        audio_io.c
        usb_glue.c
        cv_in.c
        # expander modules, shared with the MicroPython dev build (amyx_port.h)
        ${AMYX_SHARED}/usb_audio.c
        ${AMYX_SHARED}/usb_midi.c
        ${AMYX_SHARED}/cv_midi.c
        ${AMYX_SHARED}/usb_audio_device.c   # patched TinyUSB audio class
        ${AMYX_SHARED}/usb_dcd_dwc2.c       # patched TinyUSB dwc2 dcd
        # TinyUSB 0.17 core, plain sources (one copy: micropython/lib/tinyusb)
        ${TUSB}/tusb.c
        ${TUSB}/common/tusb_fifo.c
        ${TUSB}/device/usbd.c
        ${TUSB}/device/usbd_control.c
        ${TUSB}/class/cdc/cdc_device.c
        ${TUSB}/class/midi/midi_device.c
    INCLUDE_DIRS
        .
        tinyusb_port        # dwc2_esp32.h override (IRAM interrupt), searched before TUSB
        ${AMYX_SHARED}
        ${TUSB}
    REQUIRES driver nvs_flash app_update esp_timer esp_app_format usb esp_hw_support esp_rom efuse log
    LDFRAGMENTS linker.lf
)

target_compile_definitions(${COMPONENT_LIB} PUBLIC
    AMYX_NATIVE=1
    AMYX_BLOCK_FRAMES=${AMYX_BLOCK_FRAMES}
    AMYX_DMA_BLOCKS=${AMYX_DMA_BLOCKS}
    AMYX_USB_IRAM=${AMYX_USB_IRAM}
    CFG_TUSB_MCU=OPT_MCU_ESP32S3
)
target_compile_options(${COMPONENT_LIB} PRIVATE -Wno-unused-variable -Wno-unused-function)
