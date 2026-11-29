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
set(reg_head "${reg}")
string(APPEND reg "const amyx_dsp_plugin_t *const amyx_dsp_registry[] = { ${arr}0 };\nconst uint32_t amyx_dsp_registry_n = ${nreg};\n")
set(DSP_GEN ${CMAKE_BINARY_DIR}/amyx_dsp_gen)
file(MAKE_DIRECTORY ${DSP_GEN})
file(CONFIGURE OUTPUT ${DSP_GEN}/amyx_dsp_registry.c CONTENT "${reg}")
# logue SDK v2 units (4d step 1): only when fetched (tulip/amyboard/dsp/logue/fetch.sh)
set(LOGUE ${DSP}/logue)
set(have_logue 0)
if(EXISTS ${LOGUE}/src/logue-sdk AND AMYX_LOGUE)
    set(have_logue 1)
endif()
set(lf "[mapping:amyx_dsp_iram]\narchive: libmain.a\nentries:\n    dsp_host_rt (noflash)\n")
if(have_logue)
    string(APPEND lf "    logue_adapter (noflash)\n")   # amyx_logue_process; the units' own code: logue.cmake IRAM
endif()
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
    AMYX_SAMPLE_RATE=${AMYX_SAMPLE_RATE}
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

# logue units: compiled per instance with prefixed symbols, IRAM-placed, added to
# the registry after the amyx_dsp plugins.
if(have_logue AND NOT CMAKE_BUILD_EARLY_EXPANSION)
    include(${LOGUE}/logue.cmake)
    set(logue_iram)
    if(AMYX_DSP_IRAM)
        set(logue_iram IRAM)
    endif()
    amyx_logue_build(TARGET ${COMPONENT_LIB} ${logue_iram} OUT_DESCRIPTORS logue_descs OUT_OBJECTS logue_objs
                     EXTRA_FLAGS -mlongcalls -fno-jump-tables -fno-tree-switch-conversion -fstrict-volatile-bitfields
                                 -mdisable-hardware-atomics -fno-builtin-memcpy -fno-builtin-memset)
    foreach(d ${logue_descs})
        string(APPEND reg_logue "extern const amyx_dsp_plugin_t ${d};\n")
        string(APPEND arr "&${d}, ")
        math(EXPR nreg "${nreg} + 1")
    endforeach()
    set(reg "${reg_head}${reg_logue}const amyx_dsp_plugin_t *const amyx_dsp_registry[] = { ${arr}0 };\nconst uint32_t amyx_dsp_registry_n = ${nreg};\n")
    file(CONFIGURE OUTPUT ${DSP_GEN}/amyx_dsp_registry.c CONTENT "${reg}")
    message(STATUS "DSP registry: ${nreg} plugins (${dsp_names} + logue ${logue_descs})")
endif()

# MI-based plugins (4f): Plaits macro_osc, Rings modal_res; per-instance prefixed copies,
# only when fetched (tulip/amyboard/dsp/mi/fetch.sh). Not IRAM-placed wholesale (macro_osc
# code is ~86 KB); AMYX_MI_IRAM=1 passes IRAM to mi.cmake.
if(EXISTS ${DSP}/mi/src/eurorack AND AMYX_MI AND NOT CMAKE_BUILD_EARLY_EXPANSION)
    include(${DSP}/mi/mi.cmake)
    set(mi_opts)
    if(AMYX_MI_IRAM)
        list(APPEND mi_opts IRAM)
    elseif(AMYX_MI_IRAM_UNITS)
        list(APPEND mi_opts IRAM_UNITS ${AMYX_MI_IRAM_UNITS})
    endif()
    amyx_mi_build(TARGET ${COMPONENT_LIB} ${mi_opts} OUT_DESCRIPTORS mi_descs OUT_OBJECTS mi_objs
                  EXTRA_FLAGS -mlongcalls -fno-jump-tables -fno-tree-switch-conversion -fstrict-volatile-bitfields
                              -mdisable-hardware-atomics -fno-builtin-memcpy -fno-builtin-memset)
    foreach(d ${mi_descs})
        string(APPEND reg_logue "extern const amyx_dsp_plugin_t ${d};\n")
        string(APPEND arr "&${d}, ")
        math(EXPR nreg "${nreg} + 1")
    endforeach()
    set(reg "${reg_head}${reg_logue}const amyx_dsp_plugin_t *const amyx_dsp_registry[] = { ${arr}0 };\nconst uint32_t amyx_dsp_registry_n = ${nreg};\n")
    file(CONFIGURE OUTPUT ${DSP_GEN}/amyx_dsp_registry.c CONTENT "${reg}")
    message(STATUS "DSP registry: ${nreg} plugins (+ mi ${mi_descs})")
endif()
