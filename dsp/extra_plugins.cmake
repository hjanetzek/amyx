# extra_plugins.cmake -- out-of-tree DSP plugins (AMYX_EXTRA_PLUGIN_DIRS), for the host harness,
# the LV2 build and the native firmware alike. See README.md "Out-of-tree plugins".
#
# AMYX_EXTRA_PLUGIN_DIRS is a list of directories laid out like dsp/plugins/:
#
# (Use absolute paths; relative ones resolve against the top-level project, host/ or firmware/.)
#
#   <dir>/<name>/                 one plugin per subdirectory; <name> = the descriptor symbol
#                                 `const amyx_dsp_plugin_t amyx_dsp_plugin_<name>` ([a-z][a-z0-9_]*,
#                                 not ending in _<digits>, which is the MI/logue instance suffix)
#   <dir>/<name>/*.c *.cpp *.cc   compiled, with <dir>/<name> and dsp/ on the include path
#   <dir>/<name>/<name>.cmake     optional (or plugin.cmake), included with
#                                   AMYX_PLUGIN_NAME, AMYX_PLUGIN_DIR, AMYX_DSP_DIR and
#                                   AMYX_TARGET (host | esp32s3) set; it may set
#                                   AMYX_PLUGIN_SOURCES          more sources (relative: to the plugin dir)
#                                   AMYX_PLUGIN_GLOB             OFF: only AMYX_PLUGIN_SOURCES, no *.c/*.cpp/*.cc glob
#                                   AMYX_PLUGIN_INCLUDE_DIRS     more include dirs (relative: to the plugin dir)
#                                   AMYX_PLUGIN_COMPILE_OPTIONS  e.g. $<$<COMPILE_LANGUAGE:CXX>:-std=gnu++17>
#                                   AMYX_PLUGIN_DEFINITIONS      e.g. MY_TABLE_SIZE=256
#                                   AMYX_PLUGIN_IRAM_SOURCES     firmware (AMYX_DSP_IRAM=1): these sources' code
#                                                                AND read-only data in internal RAM (noflash);
#                                                                the default for every source is code only
#                                                                (noflash_text: tables stay in flash)
#                                   AMYX_PLUGIN_FLASH_SOURCES    firmware: these sources stay in flash entirely
#                                   AMYX_PLUGIN_NO_DESCRIPTOR_CHECK  ON: the descriptor symbol is made by a
#                                                                macro (skips the configure-time grep)
#                                   AMYX_LV2_URI_BASE, AMYX_LV2_MAINTAINER, AMYX_LV2_HOMEPAGE,
#                                   AMYX_LV2_NAME_PREFIX, AMYX_LV2_LICENSE_URI  (this plugin only; see plugins.cmake)
#                                   AMYX_LV2_NAME                the whole LV2 doap:name (no prefix added); default
#                                                                "<prefix> <descriptor display_name>" (API v10),
#                                                                else "<prefix> <Name From The Id>"
#   <dir>/plugins.list            optional: which subdirectories are plugins, in this order (same
#                                 format as dsp/plugins.list). Without it every subdirectory is one,
#                                 except profiles/ and names starting with '.' or '_'.
#   <dir>/plugins.cmake           optional, per directory: AMYX_LV2_URI_BASE (LV2 URI = <base><name>,
#                                 default https://github.com/hjanetzek/amyx/dsp/), AMYX_LV2_MAINTAINER,
#                                 AMYX_LV2_HOMEPAGE (the TTL's doap:maintainer), AMYX_LV2_NAME_PREFIX
#                                 (doap:name "<prefix> <Label>", default "AMYX"), AMYX_LV2_VARIANTS
#                                 (more LV2 plugins from one plugin: list entries
#                                 "<plugin>|<suffix>|<lv2 class>|<name>|in|none|<fixed p=v,...>", see
#                                 host/lv2/README.md "Variants"; in <name>.cmake the plugin field may be
#                                 empty: this plugin), AMYX_LV2_LICENSE_URI
#                                 (doap:license; default: from the descriptor's .license when that is
#                                 MIT or a common SPDX id; needed for LicenseRef-* ids)
#   <dir>/fp_modes.txt            optional: "<name> strict|contract|fast" lines for this dir's plugins,
#                                 merged after dsp/fp_modes.txt (no default/shared lines)
#   <dir>/profiles/esp32s3_<rate>_<block>x<dma>.txt
#                                 optional: cost profile lines for this dir's plugins, appended to the
#                                 firmware's compiled-in table of that configuration
#
# Every malformed entry is a configure error: a missing directory, no sources, no descriptor
# symbol, a name that clashes with a built-in plugin (plugins.list, mi.list, logue.list,
# fp_modes.txt) or with another extra dir, fp/profile lines for foreign plugins.
#
#   amyx_extra_plugins(TARGET host|esp32s3 GEN_DIR <dir>)
#     reads AMYX_EXTRA_PLUGIN_DIRS and sets in the caller's scope:
#       AMYX_EXTRA_PLUGINS                  the names, in order
#       AMYX_EXTRA_<name>_DIR               its directory
#       AMYX_EXTRA_<name>_SOURCES           absolute source paths
#       AMYX_EXTRA_<name>_INCLUDE_DIRS      its directory + AMYX_PLUGIN_INCLUDE_DIRS (absolute)
#       AMYX_EXTRA_<name>_COMPILE_OPTIONS
#       AMYX_EXTRA_<name>_DEFINITIONS
#       AMYX_EXTRA_<name>_CXX               ON if it has C++ sources
#       AMYX_EXTRA_<name>_IRAM_SOURCES / _FLASH_SOURCES   absolute, a subset of _SOURCES
#       AMYX_EXTRA_<name>_LV2_URI_BASE / _LV2_MAINTAINER / _LV2_HOMEPAGE / _LV2_NAME_PREFIX / _LV2_LICENSE_URI /
#       AMYX_EXTRA_<name>_LV2_NAME
#                                           (empty: the amyx defaults)
#       AMYX_EXTRA_FP_TABLE                 the merged fp_modes table (in GEN_DIR) when any dir has an
#                                           fp_modes.txt, else the base table; callers set
#                                           AMYX_DSP_FP_TABLE to it before using fp_modes.cmake
#       AMYX_EXTRA_PROFILE_FRAGMENTS_DIRS   the extra dirs (for amyx_extra_profile_fragments)
#       AMYX_EXTRA_LV2_VARIANTS             the dirs' and plugins' AMYX_LV2_VARIANTS entries
#   amyx_extra_profile_fragments(<basename> <out>)
#     the existing <dir>/profiles/<basename> files of all extra dirs
include_guard(GLOBAL)
set(AMYX_EXTRA_PLUGINS_CMAKE_DIR ${CMAKE_CURRENT_LIST_DIR})

# re-run the configure step when <file> changes (no-op in script mode: esp_lint's manifest)
function(_amyx_extra_dep f)
  if(NOT CMAKE_SCRIPT_MODE_FILE)
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${f})
  endif()
endfunction()

# first column of a list file ('#' comments) -> out
function(_amyx_extra_first_col file out)
  set(r "")
  if(EXISTS ${file})
    file(STRINGS ${file} lines)
    foreach(l ${lines})
      string(REGEX REPLACE "#.*" "" l "${l}")
      string(STRIP "${l}" l)
      if(l STREQUAL "")
        continue()
      endif()
      string(REGEX REPLACE "[ \t].*" "" n "${l}")
      list(APPEND r ${n})
    endforeach()
  endif()
  set(${out} ${r} PARENT_SCOPE)
endfunction()

# one plugin's settings: includes its .cmake in this function's scope (nothing leaks)
function(_amyx_extra_load name pdir target dir_uri dir_maint dir_home dir_prefix dir_lic)
  set(AMYX_PLUGIN_NAME ${name})
  set(AMYX_PLUGIN_DIR ${pdir})
  set(AMYX_TARGET ${target})
  set(AMYX_DSP_DIR ${AMYX_EXTRA_PLUGINS_CMAKE_DIR})
  set(AMYX_PLUGIN_SOURCES "")
  set(AMYX_PLUGIN_GLOB ON)
  set(AMYX_PLUGIN_INCLUDE_DIRS "")
  set(AMYX_PLUGIN_COMPILE_OPTIONS "")
  set(AMYX_PLUGIN_DEFINITIONS "")
  set(AMYX_PLUGIN_NO_DESCRIPTOR_CHECK OFF)
  set(AMYX_PLUGIN_IRAM_SOURCES "")
  set(AMYX_PLUGIN_FLASH_SOURCES "")
  set(AMYX_LV2_URI_BASE "${dir_uri}")
  set(AMYX_LV2_MAINTAINER "${dir_maint}")
  set(AMYX_LV2_HOMEPAGE "${dir_home}")
  set(AMYX_LV2_NAME_PREFIX "${dir_prefix}")
  set(AMYX_LV2_LICENSE_URI "${dir_lic}")
  set(AMYX_LV2_NAME "")
  set(AMYX_LV2_VARIANTS "")
  set(cm "")
  if(EXISTS ${pdir}/${name}.cmake AND EXISTS ${pdir}/plugin.cmake)
    message(FATAL_ERROR "extra plugin ${name}: both ${name}.cmake and plugin.cmake in ${pdir}: keep one")
  elseif(EXISTS ${pdir}/${name}.cmake)
    set(cm ${pdir}/${name}.cmake)
  elseif(EXISTS ${pdir}/plugin.cmake)
    set(cm ${pdir}/plugin.cmake)
  endif()
  if(cm)
    _amyx_extra_dep(${cm})
    include(${cm})
  endif()
  set(src "")
  if(AMYX_PLUGIN_GLOB)
    if(CMAKE_SCRIPT_MODE_FILE)
      file(GLOB src ${pdir}/*.c ${pdir}/*.cpp ${pdir}/*.cc)
    else()
      file(GLOB src CONFIGURE_DEPENDS ${pdir}/*.c ${pdir}/*.cpp ${pdir}/*.cc)
    endif()
    list(SORT src)
  endif()
  foreach(s ${AMYX_PLUGIN_SOURCES})
    get_filename_component(s ${s} ABSOLUTE BASE_DIR ${pdir})
    if(NOT EXISTS ${s})
      message(FATAL_ERROR "extra plugin ${name}: AMYX_PLUGIN_SOURCES: no file ${s}")
    endif()
    list(APPEND src ${s})
  endforeach()
  list(REMOVE_DUPLICATES src)
  if(NOT src)
    message(FATAL_ERROR "extra plugin ${name}: no sources (*.c/*.cpp/*.cc) in ${pdir}")
  endif()
  foreach(kind IRAM FLASH)
    set(pl_${kind} "")
    foreach(s ${AMYX_PLUGIN_${kind}_SOURCES})
      get_filename_component(s ${s} ABSOLUTE BASE_DIR ${pdir})
      if(NOT s IN_LIST src)
        message(FATAL_ERROR "extra plugin ${name}: AMYX_PLUGIN_${kind}_SOURCES: ${s} is not one of its sources")
      endif()
      list(APPEND pl_${kind} ${s})
    endforeach()
  endforeach()
  foreach(s ${pl_IRAM})
    if(s IN_LIST pl_FLASH)
      message(FATAL_ERROR "extra plugin ${name}: ${s} in both AMYX_PLUGIN_IRAM_SOURCES and AMYX_PLUGIN_FLASH_SOURCES")
    endif()
  endforeach()
  set(inc ${pdir})
  foreach(d ${AMYX_PLUGIN_INCLUDE_DIRS})
    get_filename_component(d ${d} ABSOLUTE BASE_DIR ${pdir})
    list(APPEND inc ${d})
  endforeach()
  set(cxx OFF)
  set(found OFF)
  foreach(s ${src})
    if(NOT s MATCHES "\\.c$")
      set(cxx ON)
    endif()
    if(NOT found AND NOT AMYX_PLUGIN_NO_DESCRIPTOR_CHECK)
      file(STRINGS ${s} hit REGEX "amyx_dsp_plugin_${name}([^A-Za-z0-9_]|$)")
      if(hit)
        set(found ON)
      endif()
    endif()
  endforeach()
  if(NOT found AND NOT AMYX_PLUGIN_NO_DESCRIPTOR_CHECK)
    message(FATAL_ERROR "extra plugin ${name} (${pdir}): no source defines `amyx_dsp_plugin_${name}`: the directory "
                        "name must be the descriptor's name (or list the plugin directories in plugins.list, or "
                        "prefix non-plugin directories with '_')")
  endif()
  set(P AMYX_EXTRA_${name})
  set(${P}_DIR ${pdir} PARENT_SCOPE)
  set(${P}_SOURCES ${src} PARENT_SCOPE)
  set(${P}_INCLUDE_DIRS ${inc} PARENT_SCOPE)
  set(${P}_COMPILE_OPTIONS ${AMYX_PLUGIN_COMPILE_OPTIONS} PARENT_SCOPE)
  set(${P}_DEFINITIONS ${AMYX_PLUGIN_DEFINITIONS} PARENT_SCOPE)
  set(${P}_CXX ${cxx} PARENT_SCOPE)
  set(${P}_IRAM_SOURCES "${pl_IRAM}" PARENT_SCOPE)
  set(${P}_FLASH_SOURCES "${pl_FLASH}" PARENT_SCOPE)
  set(${P}_LV2_URI_BASE "${AMYX_LV2_URI_BASE}" PARENT_SCOPE)
  set(${P}_LV2_MAINTAINER "${AMYX_LV2_MAINTAINER}" PARENT_SCOPE)
  set(${P}_LV2_HOMEPAGE "${AMYX_LV2_HOMEPAGE}" PARENT_SCOPE)
  set(${P}_LV2_NAME_PREFIX "${AMYX_LV2_NAME_PREFIX}" PARENT_SCOPE)
  set(${P}_LV2_LICENSE_URI "${AMYX_LV2_LICENSE_URI}" PARENT_SCOPE)
  set(${P}_LV2_NAME "${AMYX_LV2_NAME}" PARENT_SCOPE)
  set(vl "")
  foreach(v ${AMYX_LV2_VARIANTS})   # an empty plugin field: this plugin
    if(v MATCHES "^[|]")
      set(v "${name}${v}")
    endif()
    list(APPEND vl "${v}")
  endforeach()
  set(${P}_LV2_VARIANTS "${vl}" PARENT_SCOPE)
endfunction()

# the dir-wide settings of <dir>/plugins.cmake
function(_amyx_extra_dir_settings dir out_uri out_maint out_home out_prefix out_lic)
  set(AMYX_LV2_NAME_PREFIX "")
  set(AMYX_LV2_LICENSE_URI "")
  set(AMYX_LV2_VARIANTS "")
  set(AMYX_LV2_URI_BASE "")
  set(AMYX_LV2_MAINTAINER "")
  set(AMYX_LV2_HOMEPAGE "")
  if(EXISTS ${dir}/plugins.cmake)
    _amyx_extra_dep(${dir}/plugins.cmake)
    include(${dir}/plugins.cmake)
  endif()
  set(${out_uri} "${AMYX_LV2_URI_BASE}" PARENT_SCOPE)
  set(${out_maint} "${AMYX_LV2_MAINTAINER}" PARENT_SCOPE)
  set(${out_home} "${AMYX_LV2_HOMEPAGE}" PARENT_SCOPE)
  set(${out_prefix} "${AMYX_LV2_NAME_PREFIX}" PARENT_SCOPE)
  set(${out_lic} "${AMYX_LV2_LICENSE_URI}" PARENT_SCOPE)
  set(_AMYX_DIR_LV2_VARIANTS "${AMYX_LV2_VARIANTS}" PARENT_SCOPE)
endfunction()

# names of the "<name> ..." lines of a fragment, checked against the dir's plugin subdirectories
function(_amyx_extra_check_names file dir what)
  _amyx_extra_first_col(${file} names)
  foreach(n ${names})
    if(n STREQUAL "default" OR n STREQUAL "shared")
      message(FATAL_ERROR "${file}: '${n}' is set by dsp/fp_modes.txt only")
    endif()
    if(NOT IS_DIRECTORY ${dir}/${n})
      message(FATAL_ERROR "${file}: ${what} for '${n}', which is not a plugin of ${dir}")
    endif()
  endforeach()
endfunction()

function(amyx_extra_plugins)
  cmake_parse_arguments(A "" "TARGET;GEN_DIR" "" ${ARGN})
  set(D ${AMYX_EXTRA_PLUGINS_CMAKE_DIR})
  set(base_tab "${AMYX_DSP_FP_TABLE}")
  if(base_tab STREQUAL "")
    set(base_tab ${D}/fp_modes.txt)
  endif()
  # reserved: the built-in plugin and unit names
  _amyx_extra_first_col(${D}/plugins.list r1)
  _amyx_extra_first_col(${D}/mi/mi.list r2)
  _amyx_extra_first_col(${D}/logue/logue.list r3)
  _amyx_extra_first_col(${base_tab} r4)
  set(reserved ${r1} ${r2} ${r3} ${r4})
  set(names "")
  set(dirs "")
  set(fp_frags "")
  set(variants "")
  foreach(dir ${AMYX_EXTRA_PLUGIN_DIRS})
    get_filename_component(dir ${dir} ABSOLUTE BASE_DIR ${CMAKE_SOURCE_DIR})   # (relative: to the top-level project)
    if(NOT IS_DIRECTORY ${dir})
      message(FATAL_ERROR "AMYX_EXTRA_PLUGIN_DIRS: ${dir} is not a directory")
    endif()
    if(dir IN_LIST dirs)
      continue()
    endif()
    list(APPEND dirs ${dir})
    _amyx_extra_dir_settings(${dir} d_uri d_maint d_home d_prefix d_lic)
    list(APPEND variants ${_AMYX_DIR_LV2_VARIANTS})
    set(sel "")
    if(EXISTS ${dir}/plugins.list)
      _amyx_extra_dep(${dir}/plugins.list)
      _amyx_extra_first_col(${dir}/plugins.list sel)
      foreach(n ${sel})
        if(NOT IS_DIRECTORY ${dir}/${n})
          message(FATAL_ERROR "${dir}/plugins.list: ${n}: no directory ${dir}/${n}")
        endif()
      endforeach()
    else()
      file(GLOB kids LIST_DIRECTORIES true RELATIVE ${dir} ${dir}/*)
      list(SORT kids)
      foreach(n ${kids})
        if(IS_DIRECTORY ${dir}/${n} AND NOT n STREQUAL "profiles" AND NOT n MATCHES "^[._]")
          list(APPEND sel ${n})
        endif()
      endforeach()
    endif()
    if(NOT sel)
      message(FATAL_ERROR "AMYX_EXTRA_PLUGIN_DIRS: ${dir}: no plugin directories")
    endif()
    foreach(n ${sel})
      if(NOT n MATCHES "^[a-z][a-z0-9_]*$" OR n MATCHES "_[0-9]+$")
        message(FATAL_ERROR "extra plugin '${n}' (${dir}): names are [a-z][a-z0-9_]*, not ending in _<digits> "
                            "(the instance suffix of the MI/logue plugins)")
      endif()
      if(n IN_LIST reserved OR n STREQUAL "default" OR n STREQUAL "shared")
        message(FATAL_ERROR "extra plugin '${n}' (${dir}): the name is taken by a built-in amyx plugin")
      endif()
      if(n IN_LIST names)
        message(FATAL_ERROR "extra plugin '${n}' (${dir}): also in ${AMYX_EXTRA_${n}_DIR}")
      endif()
      _amyx_extra_load(${n} ${dir}/${n} ${A_TARGET} "${d_uri}" "${d_maint}" "${d_home}" "${d_prefix}" "${d_lic}")
      list(APPEND names ${n})
      list(APPEND variants ${AMYX_EXTRA_${n}_LV2_VARIANTS})
      foreach(v DIR SOURCES INCLUDE_DIRS COMPILE_OPTIONS DEFINITIONS CXX IRAM_SOURCES FLASH_SOURCES LV2_URI_BASE LV2_MAINTAINER LV2_HOMEPAGE LV2_NAME_PREFIX LV2_LICENSE_URI LV2_NAME LV2_VARIANTS)
        set(AMYX_EXTRA_${n}_${v} "${AMYX_EXTRA_${n}_${v}}" PARENT_SCOPE)
      endforeach()
    endforeach()
    if(EXISTS ${dir}/fp_modes.txt)
      _amyx_extra_dep(${dir}/fp_modes.txt)
      _amyx_extra_check_names(${dir}/fp_modes.txt ${dir} "an FP mode")
      list(APPEND fp_frags ${dir}/fp_modes.txt)
    endif()
    file(GLOB pf ${dir}/profiles/esp32s3_*.txt)
    foreach(f ${pf})
      _amyx_extra_dep(${f})
      _amyx_extra_check_names(${f} ${dir} "a cost profile")
    endforeach()
  endforeach()
  # the merged FP table: the base table, then each dir's fragment
  set(tab ${base_tab})
  if(fp_frags)
    file(READ ${base_tab} c)
    foreach(f ${fp_frags})
      file(READ ${f} fc)
      string(APPEND c "\n# --- ${f}\n${fc}\n")
    endforeach()
    set(tab ${A_GEN_DIR}/fp_modes.txt)
    file(MAKE_DIRECTORY ${A_GEN_DIR})
    file(WRITE ${tab}.in "${c}")
    configure_file(${tab}.in ${tab} COPYONLY)
  endif()
  set(AMYX_EXTRA_PLUGINS ${names} PARENT_SCOPE)
  set(AMYX_EXTRA_LV2_VARIANTS "${variants}" PARENT_SCOPE)
  set(AMYX_EXTRA_FP_TABLE ${tab} PARENT_SCOPE)
  set(AMYX_EXTRA_PROFILE_FRAGMENTS_DIRS ${dirs} PARENT_SCOPE)
  if(names)
    message(STATUS "amyx extra plugins (${A_TARGET}): ${names}")
  endif()
endfunction()

function(amyx_extra_profile_fragments basename out)
  set(r "")
  foreach(dir ${AMYX_EXTRA_PROFILE_FRAGMENTS_DIRS})
    if(EXISTS ${dir}/profiles/${basename})
      list(APPEND r ${dir}/profiles/${basename})
    endif()
  endforeach()
  set(${out} ${r} PARENT_SCOPE)
endfunction()
