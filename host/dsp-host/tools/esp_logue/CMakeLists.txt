# esp_logue -- cross-build the logue.list units for the ESP32-S3 outside the firmware, through
# the same tulip/amyboard/dsp/logue/logue.cmake the firmware uses (for esp_lint.py --logue).
# Run by esp_lint.sh --logue inside espressif/idf:v5.4.1:
#   cmake -G Ninja -DCMAKE_TOOLCHAIN_FILE=$IDF_PATH/tools/cmake/toolchain-esp32s3.cmake -S . -B B
cmake_minimum_required(VERSION 3.16)
project(amyx_logue_esp C CXX)
set(CMAKE_CXX_STANDARD 17)
set(DSP_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../../../../../tulip/amyboard/dsp)
get_filename_component(DSP_DIR ${DSP_DIR} ABSOLUTE)
set(AMYX_LOGUE_SRC ${DSP_DIR}/logue/src CACHE PATH "logue fetch dir")
include(${DSP_DIR}/logue/logue.cmake)
add_library(amyx_logue_esp STATIC ${CMAKE_CURRENT_SOURCE_DIR}/empty.c)
target_include_directories(amyx_logue_esp PRIVATE ${DSP_DIR})
# the firmware's flags (tulip/amyboard-native; esp_lint.py FLAGS), strict FP
amyx_logue_build(TARGET amyx_logue_esp SRC ${AMYX_LOGUE_SRC} OUT_DESCRIPTORS descs IRAM
                 EXTRA_FLAGS -mlongcalls -fno-jump-tables -fno-tree-switch-conversion -fstrict-volatile-bitfields
                             -mdisable-hardware-atomics -fno-builtin-memcpy -fno-builtin-memset)
# MI-based plugins (tulip/amyboard/dsp/mi), when fetched: the same flags
set(mi_descs "")
if(EXISTS ${DSP_DIR}/mi/src/eurorack/plaits/dsp/voice.h)
  include(${DSP_DIR}/mi/mi.cmake)
  amyx_mi_build(TARGET amyx_logue_esp OUT_DESCRIPTORS mi_descs
                EXTRA_FLAGS -mlongcalls -fno-jump-tables -fno-tree-switch-conversion -fstrict-volatile-bitfields
                            -mdisable-hardware-atomics -fno-builtin-memcpy -fno-builtin-memset)
endif()
file(WRITE ${CMAKE_BINARY_DIR}/descriptors.txt "${descs}\n")
file(WRITE ${CMAKE_BINARY_DIR}/mi_descriptors.txt "${mi_descs}\n")
