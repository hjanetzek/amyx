# logue.cmake -- compile Korg logue SDK v2 units into a plugin registry, for the Linux host
# harness and the native ESP32-S3 firmware alike (usb-expander-plan.md 4d step 1).
#
#   include(<repo>/tulip/amyboard/dsp/logue/logue.cmake)
#   amyx_logue_build(TARGET <target>            # gets the instance objects, glue, adapter, runtime
#                    [LIST <logue.list>]        # default: logue.list next to this file
#                    [SRC <fetch dir>]          # default: src/ next to this file (fetch.sh)
#                    [OUT_DESCRIPTORS <var>]    # amyx_dsp_plugin_<name>_<k> symbols, for the registry
#                    [OUT_OBJECTS <var>]        # the instance object files (e.g. for IRAM placement)
#                    [EXTRA_FLAGS <flags...>]   # target compile flags (units, runtime, adapter, glue)
#                    [IRAM]                     # ESP: instance code -> .iram1.* sections
#                    [SNAP_PSRAM]               # ESP: the state snapshots in PSRAM (.ext_ram.bss.*,
#                                               #   CONFIG_SPIRAM_ALLOW_BSS_EXT_MEM_PLACEMENT)
#                    [STATE_PSRAM_UNITS <name...>])   # ESP: these units' zero-initialized state
#                                               #   (e.g. pluck's 16 KiB delay line) in PSRAM too
#
# Pipeline, per unit of the list:
#   configure: tools/logue_prepare.py stages the sources (init fix) and the shared runtime
#     (websim/dsp, patched); a host probe (HOST_CC/HOST_CXX, linking the unit unprefixed with
#     the runtime and logue_adapter.c) reports header, module, sample rate, SDRAM need and
#     callbacks; tools/logue_gen.py writes one glue file + descriptor per instance.
#   build (target toolchain): the unit's sources + the runtime's osc_api/fx_api (they hold the
#     noise state, so it is per instance) -> an OBJECT library -> `ld -r` -> one
#     relocatable object -> tools/logue_prefix.py per instance (objcopy --redefine-syms of every
#     defined symbol to lgu_<name>_<k>_...; the instance's state gathered into one section with a
#     snapshot twin, see logue_prefix.py) -> <name>_<k>.o added to TARGET.
# The const runtime tables (websim LUTs, wavetables) and the adapter are compiled once, unprefixed.
cmake_minimum_required(VERSION 3.16)
set(AMYX_LOGUE_DIR ${CMAKE_CURRENT_LIST_DIR})
include(${CMAKE_CURRENT_LIST_DIR}/../fp_modes.cmake)

function(amyx_logue_build)
  cmake_parse_arguments(L "IRAM;SNAP_PSRAM" "TARGET;LIST;SRC;OUT_DESCRIPTORS;OUT_OBJECTS" "EXTRA_FLAGS;STATE_PSRAM_UNITS" ${ARGN})
  if(NOT L_LIST)
    set(L_LIST ${AMYX_LOGUE_DIR}/logue.list)
  endif()
  if(NOT L_SRC)
    set(L_SRC ${AMYX_LOGUE_DIR}/src)
  endif()
  set(sdk ${L_SRC}/logue-sdk)
  if(NOT EXISTS ${sdk}/platform/nts-1_mkii/common/runtime.h)
    message(FATAL_ERROR "logue: no logue SDK in ${L_SRC} (run tulip/amyboard/dsp/logue/fetch.sh)")
  endif()
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  # host compilers for the probe (in a cross build these are not the target compilers)
  find_program(AMYX_LOGUE_HOST_CC NAMES gcc cc clang NO_CMAKE_FIND_ROOT_PATH)
  find_program(AMYX_LOGUE_HOST_CXX NAMES g++ c++ clang++ NO_CMAKE_FIND_ROOT_PATH)
  if(NOT AMYX_LOGUE_HOST_CC OR NOT AMYX_LOGUE_HOST_CXX)
    message(FATAL_ERROR "logue: host C/C++ compilers needed for the unit probe")
  endif()
  set(dsp ${AMYX_LOGUE_DIR}/..)
  set(bdir ${CMAKE_CURRENT_BINARY_DIR}/amyx_logue)
  set(inc ${AMYX_LOGUE_DIR}/shim ${AMYX_LOGUE_DIR} ${dsp} ${sdk}/platform/nts-1_mkii/common ${bdir}/runtime)
  # -fsingle-precision-constant, -fno-use-cxa-atexit: as the logue SDK's own unit Makefiles
  # (units are written for them: e.g. pluck's 2 * M_PI / x would be soft double otherwise);
  # The FP flags come last, from ../fp_modes.txt (fp_modes.cmake): per unit for the unit sources
  # and its glue, the "shared" mode for the runtime tables and the adapter
  set(unit_flags -O2 -fsingle-precision-constant -ffunction-sections -fdata-sections -w -include stddef.h)
  amyx_fp_unit_flags(shared fp_shared)
  set(cxx_flags -fno-exceptions -fno-rtti -fno-use-cxa-atexit)

  # shared runtime (once)
  # the staging/probe/glue generation run at configure time: re-configure when they change
  set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${AMYX_LOGUE_DIR}/tools/logue_prepare.py
               ${AMYX_LOGUE_DIR}/tools/logue_gen.py ${AMYX_LOGUE_DIR}/tools/logue_probe.c ${AMYX_LOGUE_DIR}/logue_adapter.c
               ${AMYX_LOGUE_DIR}/logue_adapter.h ${sdk}/websim/dsp/osc_api.cpp)
  execute_process(COMMAND ${Python3_EXECUTABLE} ${AMYX_LOGUE_DIR}/tools/logue_prepare.py runtime --sdk ${sdk} --out ${bdir}/runtime
                  OUTPUT_VARIABLE rt_srcs RESULT_VARIABLE rc)
  if(rc)
    message(FATAL_ERROR "logue: runtime staging failed")
  endif()
  string(STRIP "${rt_srcs}" rt_srcs)
  string(REPLACE "\n" ";" rt_lines "${rt_srcs}")
  set(rt_srcs "")
  set(rt_shared "")
  set(rt_inst "")
  foreach(l ${rt_lines})
    string(REPLACE " " ";" l "${l}")
    list(GET l 0 kind)
    list(GET l 1 path)
    list(APPEND rt_srcs ${path})
    if(kind STREQUAL "instance")
      list(APPEND rt_inst ${path})
    else()
      list(APPEND rt_shared ${path})
    endif()
  endforeach()
  set_source_files_properties(${rt_shared} PROPERTIES
    INCLUDE_DIRECTORIES "${inc}" COMPILE_OPTIONS "${unit_flags};${L_EXTRA_FLAGS};${fp_shared}")
  set_source_files_properties(${AMYX_LOGUE_DIR}/logue_adapter.c PROPERTIES INCLUDE_DIRECTORIES "${inc}"
    COMPILE_OPTIONS "-std=c99;-O2;-ffunction-sections;-fdata-sections;-Wall;-Wextra;-Wdouble-promotion;${L_EXTRA_FLAGS};${fp_shared}")
  target_sources(${L_TARGET} PRIVATE ${rt_shared} ${AMYX_LOGUE_DIR}/logue_adapter.c)
  target_include_directories(${L_TARGET} PRIVATE ${AMYX_LOGUE_DIR} ${sdk}/platform/nts-1_mkii/common)

  set(descs "")
  set(objs "")
  set(iram "")
  if(L_IRAM)
    set(iram --iram)
  endif()
  if(L_SNAP_PSRAM)
    list(APPEND iram --snap-section .ext_ram.bss.lgu_snap_)
  endif()
  file(STRINGS ${L_LIST} lines)
  set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${L_LIST})
  foreach(line ${lines})
    string(REGEX REPLACE "#.*" "" line "${line}")
    string(STRIP "${line}" line)
    if(line STREQUAL "")
      continue()
    endif()
    string(REGEX REPLACE "[ \t]+" ";" f "${line}")
    list(GET f 0 name)
    list(GET f 1 rel)
    list(LENGTH f nf)
    set(ninst 1)
    if(nf GREATER 2)
      list(GET f 2 ninst)
    endif()
    set(udir ${L_SRC}/${rel})
    if(NOT EXISTS ${udir})
      message(FATAL_ERROR "logue: ${name}: no ${udir} (fetch.sh)")
    endif()
    set(ub ${bdir}/${name})
    execute_process(COMMAND ${Python3_EXECUTABLE} ${AMYX_LOGUE_DIR}/tools/logue_prepare.py unit --dir ${udir} --out ${ub}/staged
                    OUTPUT_VARIABLE usrcs RESULT_VARIABLE rc)
    if(rc)
      message(FATAL_ERROR "logue: ${name}: staging failed")
    endif()
    string(STRIP "${usrcs}" usrcs)
    string(REPLACE "\n" ";" usrcs "${usrcs}")
    set(uinc ${AMYX_LOGUE_DIR}/shim ${udir} ${udir}/lib ${sdk}/platform/nts-1_mkii/common ${bdir}/runtime)

    # --- host probe (configure time)
    set(pdir ${ub}/probe)
    file(MAKE_DIRECTORY ${pdir})
    set(pobjs "")
    set(pi 0)
    set(pincs "")
    foreach(d ${uinc} ${AMYX_LOGUE_DIR} ${dsp})
      list(APPEND pincs -I${d})
    endforeach()
    foreach(s ${usrcs} ${rt_srcs} ${AMYX_LOGUE_DIR}/logue_adapter.c ${AMYX_LOGUE_DIR}/tools/logue_probe.c)
      math(EXPR pi "${pi}+1")
      if(s MATCHES "\\.c$")
        set(cc ${AMYX_LOGUE_HOST_CC} -std=gnu11)
      else()
        set(cc ${AMYX_LOGUE_HOST_CXX} -std=gnu++17 ${cxx_flags})
      endif()
      set(o ${pdir}/p${pi}.o)
      execute_process(COMMAND ${cc} -O1 -ffp-contract=off -fsingle-precision-constant -w -include stddef.h -DAMYX_LOGUE_PROBE=1 ${pincs} -c ${s} -o ${o}
                      RESULT_VARIABLE rc ERROR_VARIABLE err)
      if(rc)
        message(FATAL_ERROR "logue: ${name}: probe compile of ${s} failed:\n${err}")
      endif()
      list(APPEND pobjs ${o})
    endforeach()
    # runtime objects first: their static objects must be constructed before the unit's
    list(REVERSE pobjs)
    execute_process(COMMAND ${AMYX_LOGUE_HOST_CXX} -o ${pdir}/probe ${pobjs} -lm RESULT_VARIABLE rc ERROR_VARIABLE err)
    if(rc)
      message(FATAL_ERROR "logue: ${name}: probe link failed:\n${err}")
    endif()
    execute_process(COMMAND ${pdir}/probe OUTPUT_FILE ${ub}/probe.json RESULT_VARIABLE rc ERROR_VARIABLE err)
    if(rc)
      message(FATAL_ERROR "logue: ${name}: probe failed: ${err}")
    endif()
    execute_process(COMMAND ${Python3_EXECUTABLE} ${AMYX_LOGUE_DIR}/tools/logue_gen.py --probe ${ub}/probe.json
                            --name ${name} --instances ${ninst} --out ${ub}/glue
                    OUTPUT_VARIABLE d RESULT_VARIABLE rc)
    if(rc)
      message(FATAL_ERROR "logue: ${name}: glue generation failed")
    endif()
    string(STRIP "${d}" d)
    string(REPLACE "\n" ";" d "${d}")
    list(APPEND descs ${d})
    file(GLOB glue ${ub}/glue/logue_${name}_*.c)
    amyx_fp_unit_flags(${name} fp_unit)
    set_source_files_properties(${glue} PROPERTIES INCLUDE_DIRECTORIES "${inc}"
      COMPILE_OPTIONS "-std=c99;-O2;-ffunction-sections;-fdata-sections;${L_EXTRA_FLAGS};${fp_unit}")
    target_sources(${L_TARGET} PRIVATE ${glue})
    file(READ ${ub}/probe.json pj)
    message(STATUS "logue unit ${name} x${ninst} (FP: ${fp_unit}): ${pj}")

    # --- target build: unit sources -> ld -r -> per-instance prefixed objects
    # the runtime's osc_api/fx_api (noise state) go into every instance; first, so their static
    # objects are constructed before the unit's (the unit's constructors may call osc_white())
    add_library(amyx_logue_u_${name} OBJECT ${rt_inst} ${usrcs})
    target_include_directories(amyx_logue_u_${name} PRIVATE ${uinc})
    target_compile_options(amyx_logue_u_${name} PRIVATE ${unit_flags} ${L_EXTRA_FLAGS} $<$<COMPILE_LANGUAGE:CXX>:${cxx_flags}> ${fp_unit})
    set_target_properties(amyx_logue_u_${name} PROPERTIES CXX_STANDARD 17)
    set(all ${ub}/${name}_all.o)
    set(iobjs "")
    set(cmds COMMAND ${CMAKE_LINKER} -r -o ${all} $<TARGET_OBJECTS:amyx_logue_u_${name}>)
    set(ubss "")
    if(name IN_LIST L_STATE_PSRAM_UNITS)
      set(ubss --bss-section .ext_ram.bss.lgu_bss_)
    endif()
    math(EXPR last "${ninst}-1")
    foreach(k RANGE ${last})
      set(io ${ub}/${name}_${k}.o)
      list(APPEND iobjs ${io})
      list(APPEND cmds COMMAND ${Python3_EXECUTABLE} ${AMYX_LOGUE_DIR}/tools/logue_prefix.py --nm ${CMAKE_NM}
                               --objcopy ${CMAKE_OBJCOPY} --objdump ${CMAKE_OBJDUMP} --ld ${CMAKE_LINKER} ${iram} ${ubss} --prefix lgu_${name}_${k}_ ${all} ${io})
    endforeach()
    add_custom_command(OUTPUT ${iobjs} ${cmds}
                       DEPENDS amyx_logue_u_${name} $<TARGET_OBJECTS:amyx_logue_u_${name}> ${AMYX_LOGUE_DIR}/tools/logue_prefix.py
                       COMMAND_EXPAND_LISTS VERBATIM COMMENT "logue ${name}: ${ninst} prefixed instance(s)")
    set_source_files_properties(${iobjs} PROPERTIES EXTERNAL_OBJECT TRUE GENERATED TRUE)
    target_sources(${L_TARGET} PRIVATE ${iobjs})
    list(APPEND objs ${iobjs})
  endforeach()
  if(L_OUT_DESCRIPTORS)
    set(${L_OUT_DESCRIPTORS} ${descs} PARENT_SCOPE)
  endif()
  if(L_OUT_OBJECTS)
    set(${L_OUT_OBJECTS} ${objs} PARENT_SCOPE)
  endif()
endfunction()
