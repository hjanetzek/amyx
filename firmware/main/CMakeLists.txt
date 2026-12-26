set(AMYX_SHARED ${CMAKE_CURRENT_LIST_DIR}/../expander)   # the USB audio/MIDI/CV expander modules
# TinyUSB 0.17.0 (hathach/tinyusb 5217cee5), fetched by firmware/fetch.sh (TINYUSB_SRC overrides)
if(DEFINED ENV{TINYUSB_SRC})
    set(TUSB $ENV{TINYUSB_SRC})
else()
    set(TUSB ${CMAKE_CURRENT_LIST_DIR}/../tinyusb/src)
endif()
if(NOT EXISTS ${TUSB}/tusb.c)
    message(FATAL_ERROR "TinyUSB not found in ${TUSB}: run firmware/fetch.sh")
endif()
set(DSP ${CMAKE_CURRENT_LIST_DIR}/../../dsp)

# DSP slot plugins (Phase 4c): dsp/plugins.list, one directory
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
# Out-of-tree plugins (README "Out-of-tree plugins", dsp/extra_plugins.cmake):
# idf.py -DAMYX_EXTRA_PLUGIN_DIRS="dir1;dir2" build. Each plugin's sources get its own include
# dirs, definitions and options as source properties; they join the registry after the built-in,
# logue and MI plugins, their fp_modes.txt fragments are merged into the FP table and their
# profiles/esp32s3_<cfg>.txt fragments into the profile table.
set(x_names)
set(x_srcs)
set(AMYX_EXTRA_FP_TABLE "${AMYX_DSP_FP_TABLE}")
if(NOT CMAKE_BUILD_EARLY_EXPANSION)
    include(${DSP}/extra_plugins.cmake)
    amyx_extra_plugins(TARGET esp32s3 GEN_DIR ${CMAKE_BINARY_DIR}/amyx_dsp_gen/extra)
    set(x_names ${AMYX_EXTRA_PLUGINS})
    foreach(n ${x_names})
        list(APPEND x_srcs ${AMYX_EXTRA_${n}_SOURCES})
    endforeach()
endif()
# (x_srcs are not in dsp_srcs: their IRAM placement differs, see the linker fragment below)
set(reg "// generated from dsp/plugins.list by main/CMakeLists.txt\n#include \"amyx_dsp.h\"\n")
set(arr "")
set(nreg 0)
foreach(n ${dsp_names})
    string(APPEND reg "extern const amyx_dsp_plugin_t amyx_dsp_plugin_${n};\n")
    string(APPEND arr "&amyx_dsp_plugin_${n}, ")
    math(EXPR nreg "${nreg} + 1")
endforeach()
set(reg_head "${reg}")
set(reg_x "")   # the out-of-tree plugins: always last (after logue and MI too)
set(arr_x "")
foreach(n ${x_names})
    string(APPEND reg_x "extern const amyx_dsp_plugin_t amyx_dsp_plugin_${n};\n")
    string(APPEND arr_x "&amyx_dsp_plugin_${n}, ")
    math(EXPR nreg "${nreg} + 1")
endforeach()
string(APPEND reg "${reg_x}const amyx_dsp_plugin_t *const amyx_dsp_registry[] = { ${arr}${arr_x}0 };\nconst uint32_t amyx_dsp_registry_n = ${nreg};\n")
set(DSP_GEN ${CMAKE_BINARY_DIR}/amyx_dsp_gen)
file(MAKE_DIRECTORY ${DSP_GEN})
file(CONFIGURE OUTPUT ${DSP_GEN}/amyx_dsp_registry.c CONTENT "${reg}")
# logue SDK v2 units (4d step 1): only when fetched (dsp/logue/fetch.sh)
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
# + the out-of-tree dirs' profiles/<same name> fragments (only their own plugins)
set(prof_x)
if(NOT CMAKE_BUILD_EARLY_EXPANSION)
    amyx_extra_profile_fragments(esp32s3_${AMYX_SAMPLE_RATE}_${AMYX_BLOCK_FRAMES}x${AMYX_DMA_BLOCKS}.txt prof_x)
endif()
set(prof "// generated from ${prof_file} ${prof_x} by main/CMakeLists.txt\n#include \"dsp_host_priv.h\"\nconst amyx_dsp_profile_t amyx_dsp_profiles[] = {\n")
set(nprof 0)
set(prof_name "")
if(EXISTS ${prof_file})
    get_filename_component(prof_name ${prof_file} NAME)
endif()
set(prof_lines)
foreach(pf ${prof_file} ${prof_x})
    if(EXISTS ${pf})
        file(STRINGS ${pf} pl)
        foreach(l ${pl})   # comments off here: they may hold ';' (a list separator)
            string(REGEX REPLACE "#.*" "" l "${l}")
            string(STRIP "${l}" l)
            if(NOT l STREQUAL "")
                list(APPEND prof_lines "${l}")
            endif()
        endforeach()
    endif()
endforeach()
if(prof_lines)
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
        set(pc0_s 0)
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
                elseif(CMAKE_MATCH_1 STREQUAL "c0" AND CMAKE_MATCH_3)   # typical core-0 share (admission uses c0_sp99)
                elseif(CMAKE_MATCH_1 STREQUAL "c0_sp99" AND CMAKE_MATCH_3)   # core-0 part share (D H c0=)
                    set(pc0_s ${CMAKE_MATCH_3})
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
        string(APPEND prof "    { .name = \"${pn}\", .mean = ${pmean}, .p99 = ${pp99}, .sp99 = ${psp99}, .max = ${pmax}, .core = ${pcore}, .wdelay = ${pwd}, .heavy = ${h}, .spike = ${spike}, .spike_cyc = ${spike_cyc}, .split = ${psplit}, .parts = ${pparts}, .part = ${ppart}, .part_sp99 = ${ppart_s}, .mix = ${pmix}, .mix_sp99 = ${pmix_s}, .c0_sp99 = ${pc0_s} },\n")
        math(EXPR nprof "${nprof} + 1")
    endforeach()
endif()
string(APPEND prof "    { .name = 0 }\n};\nconst uint32_t amyx_dsp_profiles_n = ${nprof};\nconst char *const amyx_dsp_profile_file = \"${prof_name}\";\n")
file(MAKE_DIRECTORY ${CMAKE_BINARY_DIR}/amyx_dsp_gen)
file(CONFIGURE OUTPUT ${CMAKE_BINARY_DIR}/amyx_dsp_gen/amyx_dsp_profiles.c CONTENT "${prof}")
message(STATUS "DSP profiles: ${nprof} from ${prof_file} ${prof_x}")

set(lf "[mapping:amyx_dsp_iram]\narchive: libmain.a\nentries:\n    dsp_host_rt (noflash)\n")
if(have_logue)
    string(APPEND lf "    logue_adapter (noflash)\n")   # amyx_logue_process; the units' own code: logue.cmake IRAM
endif()
foreach(f ${dsp_srcs})
    get_filename_component(b ${f} NAME_WE)
    string(APPEND lf "    ${b} (noflash)\n")
endforeach()
# out-of-tree plugins: code to IRAM, read-only data stays in flash (noflash_text): a plugin's
# wavetables must not eat the internal heap the fast_mem arenas come from. AMYX_PLUGIN_IRAM_SOURCES:
# code and rodata in internal RAM (noflash); AMYX_PLUGIN_FLASH_SOURCES: not mapped (flash).
foreach(n ${x_names})
    foreach(f ${AMYX_EXTRA_${n}_SOURCES})
        if(f IN_LIST AMYX_EXTRA_${n}_FLASH_SOURCES)
            continue()
        endif()
        get_filename_component(b ${f} NAME_WE)
        if(f IN_LIST AMYX_EXTRA_${n}_IRAM_SOURCES)
            string(APPEND lf "    ${b} (noflash)\n")
        else()
            string(APPEND lf "    ${b} (noflash_text)\n")
        endif()
    endforeach()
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
        ${DSP}/host_esp/dsp_host_svc.c       # API v10 host services (no files; shared blocks in PSRAM)
        ${DSP}/host_esp/dsp_kbench.c
        ${DSP}/host_esp/kernels_iram.c       # host agent's calibration kernels (D Q)
        ${DSP}/host_esp/kernels_flash.c
        ${DSP}/mpe/amyx_mpe.c                # API v9: MIDI/MPE -> per-note events (slot forwarding)
        ${DSP_GEN}/amyx_dsp_registry.c
        ${DSP_GEN}/amyx_dsp_profiles.c
        ${dsp_srcs}
        ${x_srcs}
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
        ${DSP}/mpe
        ${dsp_incs}
        ${DSP}/kernels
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
# FP flags of all DSP code from dsp/fp_modes.txt (fp_modes.cmake, shared with the
# host harness): AMYX_DSP_FP_MODE=table (default) = per plugin from the table; strict|contract|fast
# = one forced mode (strict: the bit-exact parity build). The plugins get their unit's flags, the
# slot host and the kernels the "shared" flags (never finite-math-only: cv_out "not set" is NaN).
# -Wdouble-promotion: find double-precision slips (soft-float on the S3).
set(AMYX_DSP_FP_FLAGS)   # not the legacy one-mode path of fp_modes.cmake
unset(AMYX_DSP_FP_FLAGS)
include(${DSP}/fp_modes.cmake)
set(fp_global "${AMYX_DSP_FP_MODE}")
if(fp_global STREQUAL "")
    set(fp_global table)
    if(NOT AMYX_DSP_STRICT_FP)   # legacy knob, only when it was turned off explicitly
        set(fp_global contract)
    endif()
endif()
set(AMYX_DSP_FP_MODE ${fp_global})
set(AMYX_DSP_FP_TABLE ${AMYX_EXTRA_FP_TABLE})   # dsp/fp_modes.txt (or AMYX_DSP_FP_TABLE) + the extra dirs' fragments
foreach(n ${dsp_names})
    amyx_fp_unit_flags(${n} f)
    file(GLOB s ${DSP}/plugins/${n}/*.c ${DSP}/plugins/${n}/*.cpp ${DSP}/plugins/${n}/*.cc)
    set_source_files_properties(${s} PROPERTIES COMPILE_OPTIONS "-Wdouble-promotion;${f}")
endforeach()
foreach(n ${x_names})   # out-of-tree: FP flags, then the plugin's own options; its include dirs and definitions
    amyx_fp_unit_flags(${n} f)
    set_source_files_properties(${AMYX_EXTRA_${n}_SOURCES} PROPERTIES
        COMPILE_OPTIONS "-Wdouble-promotion;${f};${AMYX_EXTRA_${n}_COMPILE_OPTIONS}"
        COMPILE_DEFINITIONS "${AMYX_EXTRA_${n}_DEFINITIONS}"
        INCLUDE_DIRECTORIES "${AMYX_EXTRA_${n}_INCLUDE_DIRS}")
endforeach()
amyx_fp_unit_flags(shared fp_shared_flags)
set_source_files_properties(${DSP}/host_esp/dsp_host_rt.c ${DSP}/host_esp/kernels_iram.c ${DSP}/host_esp/kernels_flash.c
                            PROPERTIES COMPILE_OPTIONS "${fp_shared_flags};-fno-finite-math-only")
# per-unit modes for D L (fp=): every name in the table + default + shared
amyx_fp_mode(shared fp_m_shared)
amyx_fp_mode(__amyx_default_unit__ fp_m_default)
set(fp_tab_c "// generated by main/CMakeLists.txt from fp_modes.txt (AMYX_DSP_FP_MODE=${fp_global})\n#include <stddef.h>\n")
string(APPEND fp_tab_c "const char *const amyx_dsp_fp_global = \"${fp_global}\";\nconst char *const amyx_dsp_fp_default = \"${fp_m_default}\";\nconst char *const amyx_dsp_fp_shared = \"${fp_m_shared}\";\nconst char *const amyx_dsp_fp_units[][2] = {\n")
set(fp_tab_file "${AMYX_DSP_FP_TABLE}")
if(fp_tab_file STREQUAL "")
    set(fp_tab_file ${DSP}/fp_modes.txt)
endif()
file(STRINGS ${fp_tab_file} fp_lines)
foreach(l ${fp_lines})
    string(REGEX REPLACE "#.*" "" l "${l}")
    string(STRIP "${l}" l)
    if(l STREQUAL "")
        continue()
    endif()
    string(REGEX REPLACE "[ \t]+.*" "" n "${l}")
    if(n STREQUAL "default" OR n STREQUAL "shared")
        continue()
    endif()
    amyx_fp_mode(${n} m)
    string(APPEND fp_tab_c "    { \"${n}\", \"${m}\" },\n")
endforeach()
foreach(n ${dsp_names} ${x_names})   # plugins without their own line: the default
    amyx_fp_mode(${n} m)
    string(APPEND fp_tab_c "    { \"${n}\", \"${m}\" },\n")
endforeach()
string(APPEND fp_tab_c "    { NULL, NULL }\n};\n")
file(CONFIGURE OUTPUT ${CMAKE_BINARY_DIR}/amyx_dsp_gen/amyx_dsp_fp.c CONTENT "${fp_tab_c}")
message(STATUS "DSP FP mode: ${fp_global} (default ${fp_m_default}, shared ${fp_m_shared})")
if(NOT CMAKE_BUILD_EARLY_EXPANSION)
    target_sources(${COMPONENT_LIB} PRIVATE ${CMAKE_BINARY_DIR}/amyx_dsp_gen/amyx_dsp_fp.c)
endif()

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
    set(reg "${reg_head}${reg_logue}${reg_x}const amyx_dsp_plugin_t *const amyx_dsp_registry[] = { ${arr}${arr_x}0 };\nconst uint32_t amyx_dsp_registry_n = ${nreg};\n")
    file(CONFIGURE OUTPUT ${DSP_GEN}/amyx_dsp_registry.c CONTENT "${reg}")
    message(STATUS "DSP registry: ${nreg} plugins (${dsp_names} + logue ${logue_descs} + extra ${x_names})")
endif()

# MI-based plugins (4f): Plaits macro_osc, Rings modal_res; per-instance prefixed copies,
# only when fetched (dsp/mi/fetch.sh). Not IRAM-placed wholesale (macro_osc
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
    set(reg "${reg_head}${reg_logue}${reg_x}const amyx_dsp_plugin_t *const amyx_dsp_registry[] = { ${arr}${arr_x}0 };\nconst uint32_t amyx_dsp_registry_n = ${nreg};\n")
    file(CONFIGURE OUTPUT ${DSP_GEN}/amyx_dsp_registry.c CONTENT "${reg}")
    message(STATUS "DSP registry: ${nreg} plugins (+ mi ${mi_descs})")
endif()
