# mi.cmake -- compile the MI-based amyx_dsp plugins (mi.list) into a plugin registry, for the
# Linux host harness and the native ESP32-S3 firmware alike (docs/plan.md 4f).
#
#   include(<repo>/dsp/mi/mi.cmake)
#   amyx_mi_build(TARGET <target> [LIST <mi.list>] [SRC <fetch dir>] [IRAM] [SNAP_PSRAM]
#                 [EXTRA_FLAGS <target flags...>] [OUT_DESCRIPTORS <var>] [OUT_OBJECTS <var>])
#
# Per plugin: tools/mi_prepare.py lists the module's sources (from its test makefile; the code is
# amyx-mi, the eurorack fork with the amyx changes as commits: fetch.sh). The glue (macro_osc.cc, ...) and the code with state are compiled into an
# OBJECT library, partially linked (ld -r), and turned into one object per instance by
# ../logue/tools/logue_prefix.py: every defined symbol prefixed (lgu_<name>_<k>_...: stmlib's
# globals become per instance), the descriptor bound to amyx_dsp_plugin_<name>_<k>, the state
# gathered with a snapshot twin (mi_glue.h restores it at every init). The const tables
# (resources.cc, stmlib units.cc) are compiled once, unprefixed.
cmake_minimum_required(VERSION 3.16)
set(AMYX_MI_DIR ${CMAKE_CURRENT_LIST_DIR})
include(${CMAKE_CURRENT_LIST_DIR}/../fp_modes.cmake)

function(amyx_mi_build)
  # IRAM: all units' code -> .iram1.*; IRAM_UNITS <name...>: only these units (e.g. modal_res,
  # whose 18 KB render path is hot, while macro_osc's 86 KB stays in flash)
  cmake_parse_arguments(M "IRAM;SNAP_PSRAM" "TARGET;LIST;SRC;OUT_DESCRIPTORS;OUT_OBJECTS" "EXTRA_FLAGS;IRAM_UNITS" ${ARGN})
  if(NOT M_LIST)
    set(M_LIST ${AMYX_MI_DIR}/mi.list)
  endif()
  if(NOT M_SRC)
    set(M_SRC ${AMYX_MI_DIR}/src)
  endif()
  if(NOT EXISTS ${M_SRC}/eurorack/plaits/dsp/voice.h OR NOT EXISTS ${M_SRC}/stmlib/stmlib.h)
    message(FATAL_ERROR "mi: no eurorack/stmlib in ${M_SRC} (run dsp/mi/fetch.sh)")
  endif()
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  set(dsp ${AMYX_MI_DIR}/..)
  set(prefix_py ${AMYX_MI_DIR}/../logue/tools/logue_prefix.py)
  set(bdir ${CMAKE_CURRENT_BINARY_DIR}/amyx_mi)
  # as the MI module makefiles (-O2, sections); TEST: the desktop build of the modules (no flash
  # user data); no exceptions/RTTI/static destructors. The FP flags come last, per unit, from
  # ../fp_modes.txt (fp_modes.cmake; the const tables: its "shared" mode)
  set(mi_flags -O2 -ffunction-sections -fdata-sections -fno-exceptions -fno-rtti
               -fno-use-cxa-atexit -fno-threadsafe-statics -DTEST -DAMYX_MI_PREFIXED=1 -include cstdio -w
               ${M_EXTRA_FLAGS})
  amyx_fp_unit_flags(shared fp_shared)
  set(extra "")
  if(M_SNAP_PSRAM)
    list(APPEND extra --snap-section .ext_ram.bss.lgu_snap_)
  endif()
  target_sources(${M_TARGET} PRIVATE ${AMYX_MI_DIR}/mi_common.c)
  set(descs "")
  set(objs "")
  set(shared_done "")
  file(STRINGS ${M_LIST} lines)
  set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${M_LIST})
  foreach(line ${lines})
    string(REGEX REPLACE "#.*" "" line "${line}")
    string(STRIP "${line}" line)
    if(line STREQUAL "")
      continue()
    endif()
    string(REGEX REPLACE "[ \t]+" ";" f "${line}")
    list(GET f 0 name)
    list(GET f 1 family)
    list(GET f 2 glue)
    list(GET f 3 ninst)
    set(ub ${bdir}/${name})
    set(uextra ${extra})
    if(M_IRAM OR name IN_LIST M_IRAM_UNITS)
      list(APPEND uextra --iram)
    endif()
    execute_process(COMMAND ${Python3_EXECUTABLE} ${AMYX_MI_DIR}/tools/mi_prepare.py --src ${M_SRC} --family ${family} --out ${ub}
                    OUTPUT_VARIABLE out RESULT_VARIABLE rc)
    # the staging runs at configure time: re-configure when the script or a patched source changes
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${AMYX_MI_DIR}/tools/mi_prepare.py
                 ${M_SRC}/eurorack/${family}/test/makefile ${M_SRC}/eurorack/plaits/dsp/dsp.h
                 ${M_SRC}/eurorack/plaits/dsp/voice.h ${M_SRC}/eurorack/plaits/dsp/voice.cc
                 ${M_SRC}/eurorack/rings/resources.h ${M_SRC}/eurorack/rings/resources.cc
                 ${M_SRC}/eurorack/rings/dsp/part.h ${M_SRC}/eurorack/rings/dsp/part.cc ${M_SRC}/eurorack/rings/dsp/plucker.h
                 ${M_SRC}/eurorack/rings/dsp/string.h ${M_SRC}/eurorack/rings/dsp/string.cc
                 ${M_SRC}/stmlib/utils/random.h)
    if(rc)
      message(FATAL_ERROR "mi: ${name}: staging failed")
    endif()
    string(STRIP "${out}" out)
    string(REPLACE "\n" ";" out "${out}")
    set(incs ${AMYX_MI_DIR} ${dsp} ${dsp}/mpe)
    set(inst "")
    set(shared "")
    foreach(l ${out})
      string(REPLACE " " ";" l "${l}")
      list(GET l 0 kind)
      list(GET l 1 path)
      if(kind STREQUAL "include")
        list(APPEND incs ${path})
      elseif(kind STREQUAL "instance")
        list(APPEND inst ${path})
      else()
        list(APPEND shared ${path})
      endif()
    endforeach()
    # const tables: once per target (units.cc is shared by both families)
    foreach(s ${shared})
      if(NOT s IN_LIST shared_done)
        list(APPEND shared_done ${s})
        set_source_files_properties(${s} PROPERTIES INCLUDE_DIRECTORIES "${incs}" COMPILE_OPTIONS "${mi_flags};${fp_shared}")
        target_sources(${M_TARGET} PRIVATE ${s})
      endif()
    endforeach()
    add_library(amyx_mi_u_${name} OBJECT ${AMYX_MI_DIR}/${glue} ${inst})
    target_include_directories(amyx_mi_u_${name} PRIVATE ${incs})
    amyx_fp_unit_flags(${name} fp_unit)
    target_compile_options(amyx_mi_u_${name} PRIVATE ${mi_flags} ${fp_unit})
    set_target_properties(amyx_mi_u_${name} PROPERTIES CXX_STANDARD 17)
    set(all ${ub}/${name}_all.o)
    set(cmds COMMAND ${CMAKE_LINKER} -r -o ${all} $<TARGET_OBJECTS:amyx_mi_u_${name}>)
    set(iobjs "")
    math(EXPR last "${ninst}-1")
    foreach(k RANGE ${last})
      set(p lgu_${name}_${k}_)
      set(io ${ub}/${name}_${k}.o)
      list(APPEND iobjs ${io})
      set(nc ${ub}/name_${k}.c)
      file(WRITE ${nc}.in "/* generated by mi.cmake */\nconst char amyx_mi_name_${name}_${k}[] = \"${name}_${k}\";\n")
      configure_file(${nc}.in ${nc} COPYONLY)
      target_sources(${M_TARGET} PRIVATE ${nc})
      list(APPEND cmds COMMAND ${Python3_EXECUTABLE} ${prefix_py} --nm ${CMAKE_NM} --objcopy ${CMAKE_OBJCOPY}
           --objdump ${CMAKE_OBJDUMP} --ld ${CMAKE_LINKER} ${uextra} --prefix ${p}
           --bind amyx_dsp_plugin_${name}=amyx_dsp_plugin_${name}_${k}
           --bind amyx_mi_name=amyx_mi_name_${name}_${k}
           --bind amyx_mi_state_start=${p}state_start --bind amyx_mi_state_end=${p}state_end
           --bind amyx_mi_snap=${p}snap ${all} ${io})
      list(APPEND descs amyx_dsp_plugin_${name}_${k})
    endforeach()
    add_custom_command(OUTPUT ${iobjs} ${cmds}
                       DEPENDS amyx_mi_u_${name} $<TARGET_OBJECTS:amyx_mi_u_${name}> ${prefix_py}
                       COMMAND_EXPAND_LISTS VERBATIM COMMENT "mi ${name}: ${ninst} prefixed instance(s)")
    set_source_files_properties(${iobjs} PROPERTIES EXTERNAL_OBJECT TRUE GENERATED TRUE)
    target_sources(${M_TARGET} PRIVATE ${iobjs})
    list(APPEND objs ${iobjs})
    message(STATUS "mi plugin ${name} (${family}) x${ninst}, FP: ${fp_unit}")
  endforeach()
  if(M_OUT_DESCRIPTORS)
    set(${M_OUT_DESCRIPTORS} ${descs} PARENT_SCOPE)
  endif()
  if(M_OUT_OBJECTS)
    set(${M_OUT_OBJECTS} ${objs} PARENT_SCOPE)
  endif()
endfunction()
