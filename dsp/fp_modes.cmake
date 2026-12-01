# fp_modes.cmake -- per-plugin floating-point flags from fp_modes.txt (format: see there), for
# the host harness and the native firmware alike. mi.cmake and logue.cmake include it.
#
#   amyx_fp_mode(<name> <out>)        the mode of unit <name> (or "shared"): strict|contract|fast
#   amyx_fp_flags(<mode> <out>)       the compile flags of a mode
#   amyx_fp_unit_flags(<name> <out>)  both: the flags for unit <name> (or "shared")
#
# Inputs (read from the caller's scope):
#   AMYX_DSP_FP_MODE      strict|contract|fast: forces every unit to that mode. table (or empty
#                         with AMYX_DSP_FP_FLAGS unset): fp_modes.txt.
#   AMYX_DSP_FP_FLAGS     legacy: set while AMYX_DSP_FP_MODE is empty means one mode for everything,
#                         given as flags (a caller not yet wired to the table); returned as they are.
#   AMYX_DSP_FP_HOST_FMA  x86 only: add -mfma to contract/fast, else x86 has nothing to contract
#                         into (the host harness: ON; packaged LV2: OFF, see dsp-host/README.md).
#   AMYX_DSP_FP_TABLE     another table file (default: fp_modes.txt next to this file).
#
# Each flag set is complete (it sets or clears contraction, fast-math and unsafe-math
# explicitly), so a later set replaces an earlier one, packagers' CFLAGS included. That only
# holds if the set is added after CMAKE_<LANG>_FLAGS (target or source compile options) and
# after any other FP set on the same target.
include_guard(GLOBAL)
set(AMYX_FP_MODES_DIR ${CMAKE_CURRENT_LIST_DIR})

function(amyx_fp_flags mode out)
  if(mode STREQUAL "strict")
    set(f -ffp-contract=off -fno-fast-math -fno-unsafe-math-optimizations)
  elseif(mode STREQUAL "contract")
    set(f -ffp-contract=fast -fno-fast-math -fno-unsafe-math-optimizations)
  elseif(mode STREQUAL "fast")
    # finite math stays off: the hosts use NaN for "cv_out not set" (isnan)
    set(f -ffast-math -fno-finite-math-only -ffp-contract=fast)
  else()
    message(FATAL_ERROR "fp_modes: mode '${mode}': strict | contract | fast")
  endif()
  if(NOT mode STREQUAL "strict" AND AMYX_DSP_FP_HOST_FMA AND CMAKE_SYSTEM_PROCESSOR MATCHES "^(x86_64|AMD64|amd64|i.86)$")
    list(APPEND f -mfma)
  endif()
  set(${out} ${f} PARENT_SCOPE)
endfunction()

function(amyx_fp_mode name out)
  set(g "${AMYX_DSP_FP_MODE}")
  if(g MATCHES "^(strict|contract|fast)$")
    set(${out} ${g} PARENT_SCOPE)
    return()
  endif()
  if(NOT g STREQUAL "" AND NOT g STREQUAL "table")
    message(FATAL_ERROR "AMYX_DSP_FP_MODE=${g}: strict | contract | fast | table")
  endif()
  set(tab "${AMYX_DSP_FP_TABLE}")
  if(tab STREQUAL "")
    set(tab ${AMYX_FP_MODES_DIR}/fp_modes.txt)
  endif()
  set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${tab})
  file(STRINGS ${tab} lines)
  set(def "")
  set(hit "")
  foreach(l ${lines})
    string(REGEX REPLACE "#.*" "" l "${l}")
    string(STRIP "${l}" l)
    if(l STREQUAL "")
      continue()
    endif()
    string(REGEX REPLACE "[ \t]+" ";" f "${l}")
    list(LENGTH f nf)
    if(NOT nf EQUAL 2)
      message(FATAL_ERROR "fp_modes: ${tab}: bad line '${l}' (<name> strict|contract|fast)")
    endif()
    list(GET f 0 n)
    list(GET f 1 m)
    if(NOT m MATCHES "^(strict|contract|fast)$")
      message(FATAL_ERROR "fp_modes: ${tab}: ${n}: mode '${m}': strict | contract | fast")
    endif()
    if(n STREQUAL "default")
      set(def ${m})
    elseif(n STREQUAL name)
      set(hit ${m})
    endif()
  endforeach()
  if(def STREQUAL "")
    message(FATAL_ERROR "fp_modes: ${tab}: no 'default' line")
  endif()
  if(hit STREQUAL "")
    set(hit ${def})   # (also "shared" without its own line)
  endif()
  set(${out} ${hit} PARENT_SCOPE)
endfunction()

function(amyx_fp_unit_flags name out)
  if("${AMYX_DSP_FP_MODE}" STREQUAL "" AND DEFINED AMYX_DSP_FP_FLAGS)   # legacy caller: one mode
    set(${out} ${AMYX_DSP_FP_FLAGS} PARENT_SCOPE)
    return()
  endif()
  amyx_fp_mode(${name} m)
  amyx_fp_flags(${m} f)
  set(${out} ${f} PARENT_SCOPE)
endfunction()
