# amyx-dsp: host harness for AMYboard DSP slot plugins (tulip/amyboard/dsp/amyx_dsp.h).
# Included from ../CMakeLists.txt (add_subdirectory), or standalone: cmake -S dsp-host -B build-dsp
#   -DAMYX_DSP_SANITIZE=ON   ASan + UBSan for plugins, harness and tests
#   -DAMYX_DSP_REALTIME=OFF  no RtAudio/RtMidi/libamyx (offline, bench, tests only)
#   -DAMYX_LV2_ONLY=ON       only the LV2 bundles (amyx-lv2gen + the wrapper modules) against the
#                            core DSP library: no RtAudio/RtMidi/ALSA/libamyx, no tests; needs lv2.
#                            `cmake --install` puts the bundles in <prefix>/lib/lv2 (AMYX_LV2_INSTALL_DIR)
cmake_minimum_required(VERSION 3.16)
if(NOT DEFINED PROJECT_NAME)
  project(amyx_dsp C CXX)
  set(CMAKE_CXX_STANDARD 17)
  set(AMYX_DSP_STANDALONE ON)
  enable_testing()
endif()
option(AMYX_DSP_SANITIZE "Build plugins, harness and tests with ASan/UBSan" OFF)
option(AMYX_DSP_REALTIME "Real-time mode (RtAudio/RtMidi, libamyx)" ON)
option(AMYX_LV2_ONLY "Only the LV2 bundles, no RtAudio/RtMidi/ALSA/libamyx, no tests" OFF)
if(AMYX_LV2_ONLY)
  set(AMYX_DSP_REALTIME OFF CACHE BOOL "" FORCE)
endif()
include(GNUInstallDirs)

# position-independent everywhere (host only): the plugins also link into LV2 modules (4h)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
set(DSP_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../../../tulip/amyboard/dsp)
get_filename_component(DSP_DIR ${DSP_DIR} ABSOLUTE)
# FP flags: per plugin from tulip/amyboard/dsp/fp_modes.txt (fp_modes.cmake, shared with the
# firmware), the harness/slot host/adapter/kernels in the table's "shared" mode.
# AMYX_DSP_FP_MODE: table (default) | strict | contract | fast. strict forces everything strict
# (-ffp-contract=off -fno-fast-math): bit-exact with a strict board build (compare, D T,
# trender); a table build matches a table firmware only within the metric (amyx-dsp diff).
# Packagers' CFLAGS (e.g. -O3 -ffast-math) must not reach the DSP code: every DSP target gets its
# complete FP flag set as target/source options, which come after CMAKE_<LANG>_FLAGS, so they win.
# AMYX_DSP_FP_HOST_FMA (x86 only): -mfma with contract/fast, else contraction has nothing to fuse
# into on x86. ON for the dev harness (closer to the ESP's madd.s); OFF with AMYX_LV2_ONLY, so
# packaged x86_64 LV2 bundles run on the x86_64 baseline (contraction is then a no-op there;
# aarch64 and armv7 VFPv4 contract into their own FMA instructions without a flag).
set(AMYX_DSP_FP_MODE table CACHE STRING "FP flags of the DSP code: table (fp_modes.txt) | strict | contract | fast")
set_property(CACHE AMYX_DSP_FP_MODE PROPERTY STRINGS table strict contract fast)
if(AMYX_LV2_ONLY)
  set(_fma_default OFF)
else()
  set(_fma_default ON)
endif()
option(AMYX_DSP_FP_HOST_FMA "contract/fast on x86: -mfma (hardware FMA, as the ESP's madd.s)" ${_fma_default})
unset(AMYX_DSP_FP_FLAGS)   # (legacy single-mode variable of fp_modes.cmake: not used here)
include(${DSP_DIR}/fp_modes.cmake)
amyx_fp_unit_flags(shared AMYX_DSP_FP_SHARED)
amyx_fp_mode(shared _m)
message(STATUS "amyx-dsp: FP mode ${AMYX_DSP_FP_MODE}; shared code: ${_m} (${AMYX_DSP_FP_SHARED})")
if(NOT AMYX_DSP_FP_MODE STREQUAL "strict")
  message(STATUS "amyx-dsp: not bit-exact with a strict board build (-DAMYX_DSP_FP_MODE=strict for parity tests)")
endif()
set(AMYX_FP_STRICT ${AMYX_DSP_FP_SHARED})   # (historical name: the shared code's flags)
add_compile_options(${AMYX_FP_STRICT})   # every target below; plugin targets add their own set after it
set(PLUGIN_WARN -std=c99 -Wall -Wextra -Wdouble-promotion -Wfloat-conversion -Werror)
set(PLUGIN_FLAGS ${PLUGIN_WARN} ${AMYX_FP_STRICT})   # (the kernels: shared mode)
if(AMYX_DSP_SANITIZE)
  set(SAN -fsanitize=address,undefined -fno-omit-frame-pointer -fno-sanitize-recover=undefined)
endif()

# --- static registry from plugins.list (one directory per line; dir name == plugin name;
#     all *.c/*.cpp/*.cc in it are compiled with the directory on the include path)
file(STRINGS ${DSP_DIR}/plugins.list _lines)
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${DSP_DIR}/plugins.list)
set(AMYX_DSP_PLUGINS "")
foreach(l ${_lines})
  string(REGEX REPLACE "#.*" "" l "${l}")
  string(STRIP "${l}" l)
  if(l STREQUAL "" OR l IN_LIST AMYX_DSP_PLUGINS)
    continue()
  endif()
  if(NOT IS_DIRECTORY ${DSP_DIR}/plugins/${l})
    message(WARNING "plugins.list: ${l}: no directory plugins/${l}, skipped")
    continue()
  endif()
  list(APPEND AMYX_DSP_PLUGINS ${l})
endforeach()
message(STATUS "amyx-dsp plugins: ${AMYX_DSP_PLUGINS}")

set(_decl "")
set(_tab "")
foreach(p ${AMYX_DSP_PLUGINS})
  file(GLOB _src CONFIGURE_DEPENDS ${DSP_DIR}/plugins/${p}/*.c ${DSP_DIR}/plugins/${p}/*.cpp ${DSP_DIR}/plugins/${p}/*.cc)
  add_library(amyx_dsp_p_${p} OBJECT ${_src})
  target_include_directories(amyx_dsp_p_${p} PRIVATE ${DSP_DIR} ${DSP_DIR}/plugins/${p})
  amyx_fp_unit_flags(${p} _fp)
  message(STATUS "amyx-dsp plugin ${p}: FP ${_fp}")
  target_compile_options(amyx_dsp_p_${p} PRIVATE $<$<COMPILE_LANGUAGE:C>:${PLUGIN_WARN}> ${_fp} -fPIC ${SAN})
  list(APPEND _plugin_objs $<TARGET_OBJECTS:amyx_dsp_p_${p}>)
  string(APPEND _decl "extern const amyx_dsp_plugin_t amyx_dsp_plugin_${p};\n")
  string(APPEND _tab "    &amyx_dsp_plugin_${p},\n")
  # the same plugin as a dlopen()-able .so exporting `amyx_dsp_plugin`
  set(_shim ${CMAKE_CURRENT_BINARY_DIR}/so_${p}.c)
  file(WRITE ${_shim}.in "/* ${p}: exported as amyx_dsp_plugin via --defsym */\n")
  configure_file(${_shim}.in ${_shim} COPYONLY)
  add_library(amyx_dsp_${p} MODULE ${_shim} $<TARGET_OBJECTS:amyx_dsp_p_${p}>)
  target_include_directories(amyx_dsp_${p} PRIVATE ${DSP_DIR})
  target_link_options(amyx_dsp_${p} PRIVATE "-Wl,--defsym=amyx_dsp_plugin=amyx_dsp_plugin_${p}" ${SAN})
  target_link_libraries(amyx_dsp_${p} PRIVATE m)
  set_target_properties(amyx_dsp_${p} PROPERTIES PREFIX "")
  # counted build for `amyx-dsp check` (libm calls per block): amyx_dsp_cnt_<name>.so, the
  # counters resolve against the harness executable (--dynamic-list src/count_exports.list)
  add_library(amyx_dsp_cnt_${p} MODULE ${_shim} ${_src})
  target_include_directories(amyx_dsp_cnt_${p} PRIVATE ${DSP_DIR} ${DSP_DIR}/plugins/${p})
  target_compile_options(amyx_dsp_cnt_${p} PRIVATE -include ${CMAKE_CURRENT_SOURCE_DIR}/src/count_shim.h ${_fp})
  target_link_options(amyx_dsp_cnt_${p} PRIVATE "-Wl,--defsym=amyx_dsp_plugin=amyx_dsp_plugin_${p}")
  target_link_libraries(amyx_dsp_cnt_${p} PRIVATE m)
  set_target_properties(amyx_dsp_cnt_${p} PROPERTIES PREFIX "")
endforeach()
add_library(amyx_dsp_host STATIC
  src/slot_host.cpp src/schedule.cpp src/wav.cpp src/checks.cpp src/count_rt.c src/kernels.c
  ${CMAKE_CURRENT_BINARY_DIR}/registry.c ${_plugin_objs})
target_include_directories(amyx_dsp_host PUBLIC ${DSP_DIR} src)
target_compile_options(amyx_dsp_host PRIVATE ${SAN})
if(AMYX_DSP_SANITIZE)
  target_compile_definitions(amyx_dsp_host PRIVATE AMYX_DSP_SANITIZED=1)
endif()
target_link_options(amyx_dsp_host PUBLIC ${SAN})
target_link_libraries(amyx_dsp_host PUBLIC m ${CMAKE_DL_LIBS})
set_source_files_properties(src/kernels.c PROPERTIES COMPILE_OPTIONS "${PLUGIN_FLAGS}")

# --- logue units compiled in (tulip/amyboard/dsp/logue: logue.list, fetch.sh): the same
#     pipeline as the native firmware -- portable adapter, per-instance symbol prefix, one
#     amyx_dsp_plugin_<unit>_<k> per instance in the static registry. ON when fetched.
set(AMYX_DSP_LOGUE_SRC ${DSP_DIR}/logue/src CACHE PATH "logue fetch dir (tulip/amyboard/dsp/logue/fetch.sh)")
if(EXISTS ${AMYX_DSP_LOGUE_SRC}/logue-sdk/platform/nts-1_mkii/common/runtime.h)
  set(_logue_default ON)
else()
  set(_logue_default OFF)
endif()
option(AMYX_DSP_LOGUE_STATIC "Compile the logue.list units into the static registry" ${_logue_default})
set(AMYX_DSP_LOGUE_STATIC_PLUGINS "")
if(AMYX_DSP_LOGUE_STATIC)
  include(${DSP_DIR}/logue/logue.cmake)
  set(AMYX_DSP_LOGUE_LIST ${DSP_DIR}/logue/logue.list CACHE FILEPATH "logue unit list (default: logue/logue.list)")
  amyx_logue_build(TARGET amyx_dsp_host SRC ${AMYX_DSP_LOGUE_SRC} LIST ${AMYX_DSP_LOGUE_LIST} OUT_DESCRIPTORS _logue_descs)
  foreach(d ${_logue_descs})
    string(APPEND _decl "extern const amyx_dsp_plugin_t ${d};\n")
    string(APPEND _tab "    &${d},\n")
    string(REPLACE "amyx_dsp_plugin_" "" _n ${d})
    list(APPEND AMYX_DSP_LOGUE_STATIC_PLUGINS ${_n})
  endforeach()
  message(STATUS "amyx-dsp logue plugins: ${AMYX_DSP_LOGUE_STATIC_PLUGINS}")
endif()
# --- MI-based plugins (tulip/amyboard/dsp/mi: mi.list, fetch.sh): per-instance prefixed copies,
#     amyx_dsp_plugin_<name>_<k> in the static registry. ON when fetched.
set(AMYX_DSP_MI_SRC ${DSP_DIR}/mi/src CACHE PATH "MI fetch dir (tulip/amyboard/dsp/mi/fetch.sh)")
if(EXISTS ${AMYX_DSP_MI_SRC}/eurorack/plaits/dsp/voice.h)
  set(_mi_default ON)
else()
  set(_mi_default OFF)
endif()
option(AMYX_DSP_MI "Compile the mi.list plugins into the static registry" ${_mi_default})
set(AMYX_DSP_MI_PLUGINS "")
if(AMYX_DSP_MI)
  include(${DSP_DIR}/mi/mi.cmake)
  set(AMYX_DSP_MI_LIST ${DSP_DIR}/mi/mi.list CACHE FILEPATH "MI plugin list (default: mi/mi.list)")
  amyx_mi_build(TARGET amyx_dsp_host SRC ${AMYX_DSP_MI_SRC} LIST ${AMYX_DSP_MI_LIST} OUT_DESCRIPTORS _mi_descs)
  foreach(d ${_mi_descs})
    string(APPEND _decl "extern const amyx_dsp_plugin_t ${d};\n")
    string(APPEND _tab "    &${d},\n")
    string(REPLACE "amyx_dsp_plugin_" "" _n ${d})
    list(APPEND AMYX_DSP_MI_PLUGINS ${_n})
  endforeach()
  message(STATUS "amyx-dsp MI plugins: ${AMYX_DSP_MI_PLUGINS}")
endif()
file(WRITE ${CMAKE_CURRENT_BINARY_DIR}/registry.c.in
  "/* generated from plugins.list and logue/logue.list */\n#include \"amyx_dsp.h\"\n#include <stddef.h>\n${_decl}const amyx_dsp_plugin_t *const amyx_dsp_registry[] = {\n${_tab}    NULL\n};\n")
configure_file(${CMAKE_CURRENT_BINARY_DIR}/registry.c.in ${CMAKE_CURRENT_BINARY_DIR}/registry.c COPYONLY)

# --- logue SDK v2 units as run-time loaded host .so (`logue:PATH`, logue/logue_unit.cpp: a
#     dlopen() front end over the same portable adapter, tulip/amyboard/dsp/logue/logue_adapter.c).
#     For prototyping a unit without adding it to logue.list. AMYX_DSP_LOGUE_SDK: a logue-sdk
#     checkout (e.g. tulip/amyboard/dsp/logue/src/logue-sdk after fetch.sh); AMYX_DSP_LOGUE_UNITS:
#     unit source dirs (with unit.cc and header.c); each becomes logue_<dir>.so (dir "user" takes
#     its parent's name), staged and patched by logue/tools/logue_prepare.py like the static build.
set(AMYX_DSP_LOGUE_SDK "" CACHE PATH "logue-sdk checkout (enables logue:PATH loading)")
set(AMYX_DSP_LOGUE_UNITS "" CACHE STRING "logue SDK v2 unit source dirs to build as host .so")
if(AMYX_DSP_LOGUE_SDK)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  set(_ld ${DSP_DIR}/logue)
  set(_lb ${CMAKE_CURRENT_BINARY_DIR}/logue_so)
  set(_linc ${_ld}/shim ${_ld} ${DSP_DIR} ${AMYX_DSP_LOGUE_SDK}/platform/nts-1_mkii/common ${_lb}/runtime)
  target_sources(amyx_dsp_host PRIVATE logue/logue_unit.cpp)
  if(NOT AMYX_DSP_LOGUE_STATIC)   # else logue.cmake already added the adapter
    target_sources(amyx_dsp_host PRIVATE ${_ld}/logue_adapter.c)
  endif()
  set_source_files_properties(logue/logue_unit.cpp PROPERTIES INCLUDE_DIRECTORIES "${_linc}")
  if(NOT AMYX_DSP_LOGUE_STATIC)
    set_source_files_properties(${_ld}/logue_adapter.c PROPERTIES INCLUDE_DIRECTORIES "${_linc}")
  endif()
  # the front end probes units at load time (amyx_logue_probe, host only)
  set_property(SOURCE logue/logue_unit.cpp ${_ld}/logue_adapter.c APPEND PROPERTY COMPILE_DEFINITIONS AMYX_LOGUE_PROBE=1)
  target_include_directories(amyx_dsp_host PUBLIC logue)
  target_compile_definitions(amyx_dsp_host PUBLIC AMYX_DSP_WITH_LOGUE=1)
  execute_process(COMMAND ${Python3_EXECUTABLE} ${_ld}/tools/logue_prepare.py runtime --sdk ${AMYX_DSP_LOGUE_SDK} --out ${_lb}/runtime
                  OUTPUT_VARIABLE _rt RESULT_VARIABLE _rc)
  if(_rc)
    message(FATAL_ERROR "logue: runtime staging failed")
  endif()
  string(REGEX REPLACE "(shared|instance) " "" _rt "${_rt}")
  string(STRIP "${_rt}" _rt)
  string(REPLACE "\n" ";" _websim "${_rt}")
  foreach(ud ${AMYX_DSP_LOGUE_UNITS})
    get_filename_component(un ${ud} NAME)
    if(un STREQUAL "user")
      get_filename_component(un ${ud} DIRECTORY)
      get_filename_component(un ${un} NAME)
    endif()
    string(MAKE_C_IDENTIFIER ${un} un)
    execute_process(COMMAND ${Python3_EXECUTABLE} ${_ld}/tools/logue_prepare.py unit --dir ${ud} --out ${_lb}/${un}
                    OUTPUT_VARIABLE _us RESULT_VARIABLE _rc)
    if(_rc)
      message(FATAL_ERROR "logue: ${ud}: staging failed")
    endif()
    string(STRIP "${_us}" _us)
    string(REPLACE "\n" ";" _us "${_us}")
    # websim first: its static objects (osc_api noise source) must be constructed before the
    # unit's static instance, whose constructor may already call osc_white()
    add_library(logue_${un} MODULE ${_websim} ${_us})
    set_target_properties(logue_${un} PROPERTIES PREFIX "" CXX_STANDARD 17)
    target_include_directories(logue_${un} PRIVATE ${_ld}/shim ${ud} ${ud}/lib ${AMYX_DSP_LOGUE_SDK}/platform/nts-1_mkii/common ${_lb}/runtime)
    # -include stddef.h: SDK utils (buffer_ops.h) use size_t without including it; arm-none-eabi
    # headers happen to provide it
    # unit flags as logue.cmake (the static/firmware build): see there
    amyx_fp_unit_flags(${un} _fp)   # (not in the table: its default)
    target_compile_options(logue_${un} PRIVATE -O2 -fPIC -w -fsingle-precision-constant -include stddef.h
                           $<$<COMPILE_LANGUAGE:CXX>:-fno-exceptions -fno-rtti -fno-use-cxa-atexit> ${_fp} ${SAN})
    target_link_options(logue_${un} PRIVATE -Wl,--no-undefined -Wl,--no-warn-rwx-segments ${SAN})
    target_link_libraries(logue_${un} PRIVATE m)
    list(APPEND AMYX_DSP_LOGUE_TARGETS logue_${un})
  endforeach()
endif()

if(AMYX_DSP_REALTIME)
  if(NOT TARGET amyx)
    message(FATAL_ERROR "amyx-dsp real-time mode needs libamyx: build from tools/amyboard-usbif (or -DAMYX_DSP_REALTIME=OFF)")
  endif()
  add_executable(amyx-dsp src/main.cpp src/profile.cpp src/lv2gen.cpp src/metric.cpp src/trender.cpp)
  target_include_directories(amyx-dsp PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../lv2)
  # profiles/ and the stimulus scripts (4g); overridable with --dsp-dir
  target_compile_definitions(amyx-dsp PRIVATE AMYX_DSP_DIR="${DSP_DIR}")
  target_link_libraries(amyx-dsp PRIVATE amyx_dsp_host amyx PkgConfig::RTAUDIO PkgConfig::RTMIDI Threads::Threads)
  target_compile_options(amyx-dsp PRIVATE ${SAN})
  target_link_options(amyx-dsp PRIVATE -Wl,--dynamic-list=${CMAKE_CURRENT_SOURCE_DIR}/src/count_exports.list)
  install(TARGETS amyx-dsp RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
endif()

if(NOT AMYX_LV2_ONLY)
add_executable(amyx-dsp-test tests/dsp_tests.cpp tests/whitebox_biquad_eq.c tests/whitebox_am_reverb.c)
set_source_files_properties(tests/whitebox_biquad_eq.c tests/whitebox_am_reverb.c PROPERTIES
  COMPILE_OPTIONS "-std=c99;-Wno-unused-function" INCLUDE_DIRECTORIES "${DSP_DIR}")
target_link_options(amyx-dsp-test PRIVATE -Wl,--dynamic-list=${CMAKE_CURRENT_SOURCE_DIR}/src/count_exports.list)
target_link_libraries(amyx-dsp-test PRIVATE amyx_dsp_host)
target_compile_options(amyx-dsp-test PRIVATE ${SAN})
add_test(NAME dsp_plugins COMMAND amyx-dsp-test)
add_test(NAME dsp_plugins_48k COMMAND amyx-dsp-test --rate 48000)   # Phase 4e: the 48 kHz firmware
foreach(p ${AMYX_DSP_PLUGINS})
  add_test(NAME dsp_so_${p} COMMAND amyx-dsp-test --so $<TARGET_FILE:amyx_dsp_${p}>)
  add_test(NAME dsp_so_${p}_48k COMMAND amyx-dsp-test --rate 48000 --so $<TARGET_FILE:amyx_dsp_${p}>)
endforeach()
# static lints
find_package(Python3 COMPONENTS Interpreter)
if(Python3_FOUND)
  add_test(NAME dsp_lint COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tools/lint_plugins.py ${DSP_DIR}/plugins)
endif()
# ESP32-S3 cross-check (docker, espressif/idf:v5.4.1): `cmake --build <dir> --target esp-lint`
add_custom_target(esp-lint COMMAND ${CMAKE_CURRENT_SOURCE_DIR}/tools/esp_lint.sh USES_TERMINAL
  COMMENT "ESP32-S3 cross-check of the DSP plugins (docker espressif/idf:v5.4.1)")
foreach(t ${AMYX_DSP_LOGUE_TARGETS})
  add_test(NAME dsp_${t} COMMAND amyx-dsp-test --so logue:$<TARGET_FILE:${t}> --third-party)
endforeach()
endif()   # NOT AMYX_LV2_ONLY

# --- LV2 bundles (4h): one module per plugin = tools/amyboard-usbif/lv2/amyx_lv2.c + the plugin
#     (pulled from amyx_dsp_host by its descriptor symbol), in ${CMAKE_BINARY_DIR}/lv2/<name>.lv2/;
#     the TTL comes from amyx-lv2gen (target lv2), which needs only the core DSP library.
find_package(PkgConfig QUIET)
if(PkgConfig_FOUND)
  pkg_check_modules(LV2 QUIET lv2)
endif()
set(AMYX_DSP_LV2_PLUGINS "biquad_eq;am_reverb;macro_osc_0;modal_res_0" CACHE STRING "plugins built as LV2 bundles")
# ports for the board-CV-only params (macro_osc cv1_dest/cv2_dest), after the CV ports: useful in
# hosts that route CV (MOD, Carla, Ardour); OFF for hosts without CV routing (Zynthian), where
# they would only show as dead controls. Every other port index is the same either way.
option(AMYX_LV2_CV_PARAMS "LV2: ports for the CV-only params (AMYX_DSP_PARAM_CV)" ON)
if(AMYX_LV2_CV_PARAMS)
  set(_lv2_cvp 1)
  set(_lv2_cvp_flag --cv-params)
else()
  set(_lv2_cvp 0)
  set(_lv2_cvp_flag --no-cv-params)
endif()
if(AMYX_LV2_ONLY AND NOT LV2_FOUND)
  message(FATAL_ERROR "AMYX_LV2_ONLY: the lv2 headers (pkg-config lv2) are required")
endif()
if(LV2_FOUND)
  set(_lv2_out ${CMAKE_BINARY_DIR}/lv2)
  add_executable(amyx-lv2gen src/lv2gen_main.cpp src/lv2gen.cpp)
  target_include_directories(amyx-lv2gen PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../lv2)
  find_package(Threads REQUIRED)
  target_link_libraries(amyx-lv2gen PRIVATE amyx_dsp_host Threads::Threads)
  set(_lv2_mods "")
  foreach(p ${AMYX_DSP_LV2_PLUGINS})
    # instance plugins (<name>_<k>) come from the MI/logue builds: fail loudly if their sources are missing
    if(p MATCHES "_[0-9]+$" AND NOT p IN_LIST AMYX_DSP_MI_PLUGINS AND NOT p IN_LIST AMYX_DSP_LOGUE_STATIC_PLUGINS)
      message(FATAL_ERROR "LV2 plugin '${p}' is not in the registry: MI sources missing (set AMYX_DSP_MI_SRC, "
                          "see tulip/amyboard/dsp/mi/fetch.sh) or logue units not fetched; or drop it from AMYX_DSP_LV2_PLUGINS")
    endif()
    string(REGEX REPLACE "_[0-9]+$" "" n ${p})
    add_library(lv2_${n} MODULE ${CMAKE_CURRENT_SOURCE_DIR}/../lv2/amyx_lv2.c)
    target_include_directories(lv2_${n} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../lv2 ${DSP_DIR} ${LV2_INCLUDE_DIRS})
    target_compile_definitions(lv2_${n} PRIVATE AMYX_LV2_DESC=amyx_dsp_plugin_${p} AMYX_LV2_CV_PARAMS=${_lv2_cvp}
                               "AMYX_LV2_URI=\"https://github.com/hjanetzek/amyboard/dsp/${n}\"")
    target_compile_options(lv2_${n} PRIVATE -std=c11 -O2 ${AMYX_FP_STRICT} -Wall -Wextra)
    target_link_libraries(lv2_${n} PRIVATE amyx_dsp_host m)
    target_link_options(lv2_${n} PRIVATE -Wl,--exclude-libs,ALL -Wl,--no-undefined)
    set_target_properties(lv2_${n} PROPERTIES PREFIX "" OUTPUT_NAME ${n} LINKER_LANGUAGE CXX
                          LIBRARY_OUTPUT_DIRECTORY ${_lv2_out}/${n}.lv2)
    list(APPEND _lv2_mods lv2_${n})
  endforeach()
  pkg_check_modules(LILV QUIET lilv-0)
  pkg_check_modules(SNDFILE QUIET sndfile)
  if(LILV_FOUND AND SNDFILE_FOUND)
    add_executable(lv2_offline ${CMAKE_CURRENT_SOURCE_DIR}/../lv2/lv2_offline.cpp)
    target_include_directories(lv2_offline PRIVATE ${LILV_INCLUDE_DIRS} ${SNDFILE_INCLUDE_DIRS} ${LV2_INCLUDE_DIRS})
    target_link_libraries(lv2_offline PRIVATE ${LILV_LIBRARIES} ${SNDFILE_LIBRARIES})
    if(TARGET amyx-dsp AND (BUILD_TESTING OR NOT DEFINED BUILD_TESTING))
      add_test(NAME lv2_bitexact COMMAND ${CMAKE_CURRENT_SOURCE_DIR}/../lv2/test_bitexact.sh $<TARGET_FILE:amyx-dsp>
               $<TARGET_FILE:lv2_offline> ${_lv2_out} ${CMAKE_CURRENT_BINARY_DIR}/lv2_bitexact)
    endif()
  endif()
  add_custom_target(lv2 ALL COMMAND amyx-lv2gen --out ${_lv2_out} ${_lv2_cvp_flag} ${AMYX_DSP_LV2_PLUGINS}
                    DEPENDS amyx-lv2gen ${_lv2_mods} COMMENT "LV2 bundles in ${_lv2_out}" VERBATIM)
  set(AMYX_LV2_INSTALL_DIR ${CMAKE_INSTALL_LIBDIR}/lv2 CACHE PATH "where cmake --install puts the LV2 bundles")
  install(DIRECTORY ${_lv2_out}/ DESTINATION ${AMYX_LV2_INSTALL_DIR})
endif()
