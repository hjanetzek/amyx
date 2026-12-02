# extra_plugins_manifest.cmake -- AMYX_EXTRA_PLUGIN_DIRS resolved like the firmware build does
# (dsp/extra_plugins.cmake, AMYX_TARGET esp32s3), written as a plain-text manifest for tools
# (host/dsp-host/tools/esp_lint.py --extra-dirs). Script mode:
#   cmake -DAMYX_EXTRA_PLUGIN_DIRS="d1;d2" -DOUT=manifest.txt [-DTARGET=esp32s3] -P extra_plugins_manifest.cmake
# Lines ("<key> <value>", one value per line, plugin keys after their "plugin" line):
#   fptable <merged fp_modes table>
#   plugin <name>  /  src <abs path>  /  inc <abs dir>  /  def <definition>  /  opt <compile option>
cmake_minimum_required(VERSION 3.16)
if(NOT OUT)
  message(FATAL_ERROR "extra_plugins_manifest: -DOUT=<file>")
endif()
if(NOT TARGET)
  set(TARGET esp32s3)
endif()
set(CMAKE_SOURCE_DIR ${CMAKE_CURRENT_LIST_DIR}/../firmware)   # relative dirs: as the firmware build
include(${CMAKE_CURRENT_LIST_DIR}/extra_plugins.cmake)
get_filename_component(_gen ${OUT} DIRECTORY)
amyx_extra_plugins(TARGET ${TARGET} GEN_DIR ${_gen}/extra_gen)
set(m "fptable ${AMYX_EXTRA_FP_TABLE}\n")
foreach(n ${AMYX_EXTRA_PLUGINS})
  string(APPEND m "plugin ${n}\n")
  foreach(k src:SOURCES inc:INCLUDE_DIRS def:DEFINITIONS opt:COMPILE_OPTIONS)
    string(REPLACE ":" ";" k "${k}")
    list(GET k 0 key)
    list(GET k 1 var)
    foreach(v ${AMYX_EXTRA_${n}_${var}})
      string(APPEND m "${key} ${v}\n")
    endforeach()
  endforeach()
endforeach()
file(WRITE ${OUT} "${m}")
