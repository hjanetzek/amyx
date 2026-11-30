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
# Per-plugin cost profiles (4g): dsp/profiles/esp32s3_<rate>_<block>x<dma>.txt for this build,
# "<plugin> mean=<cyc> p99=<cyc> max=<cyc> core=<0|1> wdelay=<1|2> [sp99=<cyc>] [heavy] [spike=<cyc> spike]"
# (p99 = typical use, places core/wdelay; sp99 = stress-phase p99, used for admission when present)
# Voice-parallel (4i): [split parts=<n> part=<cyc> part_sp99=<cyc> mix=<cyc> mix_sp99=<cyc>]
# (per-part p99 / stress p99, mix = num_parts + process_mix), used for per-core admission.
# (further [a-z_]+(=<n>)? tokens are ignored), '#' comments.
# Missing file / plugin = no profile.
set(prof_file ${DSP}/profiles/esp32s3_${AMYX_SAMPLE_RATE}_${AMYX_BLOCK_FRAMES}x${AMYX_DMA_BLOCKS}.txt)
if(AMYX_DSP_PROFILE)   # -DAMYX_DSP_PROFILE=<file>: another profile table (tests)
    set(prof_file ${AMYX_DSP_PROFILE})
endif()
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${prof_file})
set(prof "// generated from ${prof_file} by main/CMakeLists.txt\n#include \"dsp_host_priv.h\"\nconst amyx_dsp_profile_t amyx_dsp_profiles[] = {\n")
set(nprof 0)
set(prof_name "")
if(EXISTS ${prof_file})
    get_filename_component(prof_name ${prof_file} NAME)
    file(STRINGS ${prof_file} prof_lines)
    foreach(l ${prof_lines})
        string(REGEX REPLACE "#.*" "" l "${l}")
        string(STRIP "${l}" l)
        if(l STREQUAL "")
            continue()
        endif()
        # sp99=<cyc> may stand anywhere after the name (e.g. next to p99): take it out first
        set(psp99_any "")
        if(l MATCHES "[ \t]sp99=([0-9]+)")
            set(psp99_any ${CMAKE_MATCH_1})
            string(REGEX REPLACE "[ \t]+sp99=[0-9]+" "" l "${l}")
        endif()
        # <plugin> mean= p99= max= core= wdelay= [extra tokens: heavy, spike, spike=<cyc>, unknown ones ignored]
        if(NOT l MATCHES "^([a-z0-9_]+)[ \t]+mean=([0-9]+)[ \t]+p99=([0-9]+)[ \t]+max=([0-9]+)[ \t]+core=([01])[ \t]+wdelay=([12])(.*)$")
            message(FATAL_ERROR "profile ${prof_file}: bad line '${l}'")
        endif()
        set(pn ${CMAKE_MATCH_1})
        set(pmean ${CMAKE_MATCH_2})
        set(pp99 ${CMAKE_MATCH_3})
        set(pmax ${CMAKE_MATCH_4})
        set(pcore ${CMAKE_MATCH_5})
        set(pwd ${CMAKE_MATCH_6})
        string(STRIP "${CMAKE_MATCH_7}" rest)
        set(h 0)
        set(spike 0)
        set(spike_cyc 0)
        set(psp99 0)
        set(psplit 0)
        set(pparts 0)
        set(ppart 0)
        set(ppart_s 0)
        set(pmix 0)
        set(pmix_s 0)
        if(NOT psp99_any STREQUAL "")
            set(psp99 ${psp99_any})
        endif()
        if(NOT rest STREQUAL "")
            string(REGEX REPLACE "[ \t]+" ";" toks "${rest}")
            foreach(tk ${toks})
                if(NOT tk MATCHES "^([a-z][a-z0-9_]*)(=([0-9]+))?$")
                    message(FATAL_ERROR "profile ${prof_file}: bad token '${tk}' in '${l}'")
                endif()
                if(CMAKE_MATCH_1 STREQUAL "heavy")
                    set(h 1)
                elseif(CMAKE_MATCH_1 STREQUAL "split")   # 4i: split parts= part= part_sp99= mix= mix_sp99=
                    set(psplit 1)
                elseif(CMAKE_MATCH_1 STREQUAL "parts" AND CMAKE_MATCH_3)
                    set(pparts ${CMAKE_MATCH_3})
                elseif(CMAKE_MATCH_1 STREQUAL "part" AND CMAKE_MATCH_3)
                    set(ppart ${CMAKE_MATCH_3})
                elseif(CMAKE_MATCH_1 STREQUAL "part_sp99" AND CMAKE_MATCH_3)
                    set(ppart_s ${CMAKE_MATCH_3})
                elseif(CMAKE_MATCH_1 STREQUAL "mix" AND CMAKE_MATCH_3)
                    set(pmix ${CMAKE_MATCH_3})
                elseif(CMAKE_MATCH_1 STREQUAL "mix_sp99" AND CMAKE_MATCH_3)
                    set(pmix_s ${CMAKE_MATCH_3})
                elseif(CMAKE_MATCH_1 STREQUAL "spike")
                    set(spike 1)
                    if(CMAKE_MATCH_3)
                        set(spike_cyc ${CMAKE_MATCH_3})
                    endif()
                endif()
            endforeach()
        endif()
        string(APPEND prof "    { .name = \"${pn}\", .mean = ${pmean}, .p99 = ${pp99}, .sp99 = ${psp99}, .max = ${pmax}, .core = ${pcore}, .wdelay = ${pwd}, .heavy = ${h}, .spike = ${spike}, .spike_cyc = ${spike_cyc}, .split = ${psplit}, .parts = ${pparts}, .part = ${ppart}, .part_sp99 = ${ppart_s}, .mix = ${pmix}, .mix_sp99 = ${pmix_s} },\n")
        math(EXPR nprof "${nprof} + 1")
    endforeach()
endif()
string(APPEND prof "    { .name = 0 }\n};\nconst uint32_t amyx_dsp_profiles_n = ${nprof};\nconst char *const amyx_dsp_profile_file = \"${prof_name}\";\n")
file(MAKE_DIRECTORY ${CMAKE_BINARY_DIR}/amyx_dsp_gen)
file(CONFIGURE OUTPUT ${CMAKE_BINARY_DIR}/amyx_dsp_gen/amyx_dsp_profiles.c CONTENT "${prof}")
message(STATUS "DSP profiles: ${nprof} from ${prof_file}")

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
        ${DSP_GEN}/amyx_dsp_profiles.c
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
# AMYX_DSP_FP_MODE (strict | contract | fast) -> AMYX_DSP_FP_FLAGS, used here and by mi.cmake/logue.cmake
set(fp_mode "${AMYX_DSP_FP_MODE}")
if(fp_mode STREQUAL "")
    if(AMYX_DSP_STRICT_FP)
        set(fp_mode strict)
    else()
        set(fp_mode contract)
    endif()
endif()
if(fp_mode STREQUAL "strict")
    set(AMYX_DSP_FP_FLAGS -ffp-contract=off -fno-fast-math -fno-unsafe-math-optimizations)
elseif(fp_mode STREQUAL "contract")
    set(AMYX_DSP_FP_FLAGS -ffp-contract=fast)
elseif(fp_mode STREQUAL "fast")
    set(AMYX_DSP_FP_FLAGS -ffast-math -fno-finite-math-only)   # cv_out uses NaN ("not set")
else()
    message(FATAL_ERROR "AMYX_DSP_FP_MODE=${fp_mode}: strict | contract | fast")
endif()
message(STATUS "DSP FP mode: ${fp_mode} (${AMYX_DSP_FP_FLAGS})")
set(dsp_fp_opts -Wdouble-promotion ${AMYX_DSP_FP_FLAGS})
if(dsp_srcs)
    set_source_files_properties(${dsp_srcs} PROPERTIES COMPILE_OPTIONS "${dsp_fp_opts}")
endif()
set_source_files_properties(${DSP}/host_esp/dsp_host_rt.c ${DSP}/host_esp/kernels_iram.c ${DSP}/host_esp/kernels_flash.c
                            PROPERTIES COMPILE_OPTIONS "${AMYX_DSP_FP_FLAGS}")
target_compile_definitions(${COMPONENT_LIB} PRIVATE AMYX_DSP_FP_MODE_STR="${fp_mode}")

# logue units: compiled per instance with prefixed symbols, IRAM-placed, added to
# the registry after the amyx_dsp plugins.
if(have_logue AND NOT CMAKE_BUILD_EARLY_EXPANSION)
    include(${LOGUE}/logue.cmake)
    set(logue_iram)
    if(AMYX_DSP_IRAM)
        set(logue_iram IRAM)
    endif()
    set(logue_state_psram)
    if(AMYX_LOGUE_STATE_PSRAM)
        set(logue_state_psram STATE_PSRAM_UNITS ${AMYX_LOGUE_STATE_PSRAM})
    endif()
    amyx_logue_build(TARGET ${COMPONENT_LIB} ${logue_iram} ${logue_state_psram} OUT_DESCRIPTORS logue_descs OUT_OBJECTS logue_objs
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
