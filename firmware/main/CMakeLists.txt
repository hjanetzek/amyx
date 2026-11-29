set(AMYX_SHARED ${CMAKE_CURRENT_LIST_DIR}/../../amyboard)
set(TUSB ${CMAKE_CURRENT_LIST_DIR}/../../../micropython/lib/tinyusb/src)
set(DSP ${AMYX_SHARED}/dsp)

# DSP slot plugins (Phase 4c): tulip/amyboard/dsp/plugins.list, one directory
# per line; dir name == <name> of amyx_dsp_plugin_<name>; all *.c/*.cpp/*.cc in
# the dir are compiled with the dir on the include path. Generates the static
# registry and (AMYX_DSP_IRAM=1) a linker fragment placing the slot host's
# real-time code and the plugins in IRAM.
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${DSP}/plugins.list)
file(STRINGS ${DSP}/plugins.list dsp_lines)
set(dsp_srcs)
set(dsp_incs)
set(dsp_names)
foreach(l ${dsp_lines})
    string(REGEX REPLACE "#.*" "" l "${l}")
    string(STRIP "${l}" l)
    if(l)
        file(GLOB s ${DSP}/plugins/${l}/*.c ${DSP}/plugins/${l}/*.cpp ${DSP}/plugins/${l}/*.cc)
        if(NOT s)
            message(FATAL_ERROR "DSP plugin '${l}': no sources in ${DSP}/plugins/${l}")
        endif()
        list(APPEND dsp_srcs ${s})
        list(APPEND dsp_incs ${DSP}/plugins/${l})
        list(APPEND dsp_names ${l})
    endif()
endforeach()
set(reg "// generated from tulip/amyboard/dsp/plugins.list by main/CMakeLists.txt\n#include \"amyx_dsp.h\"\n")
set(arr "")
set(nreg 0)
foreach(n ${dsp_names})
    string(APPEND reg "extern const amyx_dsp_plugin_t amyx_dsp_plugin_${n};\n")
    string(APPEND arr "&amyx_dsp_plugin_${n}, ")
    math(EXPR nreg "${nreg} + 1")
endforeach()
string(APPEND reg "const amyx_dsp_plugin_t *const amyx_dsp_registry[] = { ${arr}0 };\nconst uint32_t amyx_dsp_registry_n = ${nreg};\n")
set(DSP_GEN ${CMAKE_BINARY_DIR}/amyx_dsp_gen)
file(MAKE_DIRECTORY ${DSP_GEN})
file(CONFIGURE OUTPUT ${DSP_GEN}/amyx_dsp_registry.c CONTENT "${reg}")
set(lf "[mapping:amyx_dsp_iram]\narchive: libmain.a\nentries:\n    dsp_host_rt (noflash)\n")
foreach(f ${dsp_srcs})
    get_filename_component(b ${f} NAME_WE)
    string(APPEND lf "    ${b} (noflash)\n")
endforeach()
if(AMYX_DSP_IRAM)
    file(CONFIGURE OUTPUT ${DSP_GEN}/amyx_dsp.lf CONTENT "${lf}")
else()
    file(CONFIGURE OUTPUT ${DSP_GEN}/amyx_dsp.lf CONTENT "# AMYX_DSP_IRAM=0: DSP code runs from flash (XIP)\n")
endif()

idf_component_register(
    SRCS
        main.c
        board.c
        audio_io.c
        usb_glue.c
        cv_in.c
        # DSP slot host (Phase 4c)
        ${DSP}/host_esp/dsp_host_rt.c
        ${DSP}/host_esp/dsp_host_ctl.c
        ${DSP}/host_esp/dsp_kbench.c
        ${DSP}/host_esp/kernels_iram.c       # host agent's calibration kernels (D Q)
        ${DSP}/host_esp/kernels_flash.c
        ${DSP_GEN}/amyx_dsp_registry.c
        ${dsp_srcs}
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
        ${DSP}
        ${DSP}/host_esp
        ${dsp_incs}
        ${AMYX_SHARED}/../../tools/amyboard-usbif/dsp-host/src
        ${TUSB}
    REQUIRES esp_psram driver nvs_flash app_update esp_timer esp_app_format usb esp_hw_support esp_rom efuse log
    LDFRAGMENTS linker.lf ${DSP_GEN}/amyx_dsp.lf
)

target_compile_definitions(${COMPONENT_LIB} PUBLIC
    AMYX_NATIVE=1
    AMYX_BLOCK_FRAMES=${AMYX_BLOCK_FRAMES}
    AMYX_DMA_BLOCKS=${AMYX_DMA_BLOCKS}
    AMYX_USB_IRAM=${AMYX_USB_IRAM}
    AMYX_DSP_IRAM=${AMYX_DSP_IRAM}
    CFG_TUSB_MCU=OPT_MCU_ESP32S3
)
target_compile_options(${COMPONENT_LIB} PRIVATE -Wno-unused-variable -Wno-unused-function)
# Plugins: find double-precision slips (soft-float on the S3). AMYX_DSP_STRICT_FP=1:
# no a*b+c -> madd.s/msub.s contraction in the plugins and the slot host's float
# path, so results match the host harness (built with -ffp-contract=off) bit for bit.
set(dsp_fp_opts -Wdouble-promotion)
if(AMYX_DSP_STRICT_FP)
    list(APPEND dsp_fp_opts -ffp-contract=off)
endif()
if(dsp_srcs)
    set_source_files_properties(${dsp_srcs} PROPERTIES COMPILE_OPTIONS "${dsp_fp_opts}")
endif()
if(AMYX_DSP_STRICT_FP)
    set_source_files_properties(${DSP}/host_esp/dsp_host_rt.c PROPERTIES COMPILE_OPTIONS "-ffp-contract=off")
endif()
