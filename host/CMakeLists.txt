# libamyx + amyx-test + examples: the amyx host side (the AMYboard with the amyx firmware)
# (docs/plan.md §4; docs/usb_interface.md).
#
#   cmake -B build [-DAMYX_WITH_SDL=OFF] [-DBUILD_SHARED_LIBS=OFF] && cmake --build build
#   cmake --install build --prefix /usr
#
# Exports: CMake package "amyx" (target amyx::amyx) and pkg-config "amyx".
cmake_minimum_required(VERSION 3.16)
project(amyx VERSION 0.5.0 LANGUAGES C CXX)

include(GNUInstallDirs)
# -DAMYX_LV2_ONLY=ON: only the LV2 bundles of the DSP plugins (dsp-host/), none of libamyx's
# dependencies (RtAudio, RtMidi, ALSA) -- for packaging the plugins alone
option(AMYX_LV2_ONLY "Only the LV2 bundles (no RtAudio/RtMidi/ALSA/libamyx)" OFF)
if(AMYX_LV2_ONLY)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
  set(CMAKE_C_STANDARD 11)
  set(CMAKE_C_EXTENSIONS ON)
  if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE RelWithDebInfo)
  endif()
  add_subdirectory(dsp-host)
  return()
endif()
find_package(PkgConfig REQUIRED)
pkg_check_modules(ALSA REQUIRED IMPORTED_TARGET alsa)
pkg_check_modules(RTAUDIO REQUIRED IMPORTED_TARGET rtaudio>=6.0.1)
pkg_check_modules(RTMIDI REQUIRED IMPORTED_TARGET rtmidi>=6.0)
find_package(Threads REQUIRED)

option(BUILD_SHARED_LIBS "Build libamyx as a shared library" ON)
option(AMYX_WITH_SDL "amyx-test: SDL3 comparison backend" ON)
option(AMYX_BUILD_EXAMPLES "Build the examples" ON)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_EXTENSIONS ON)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE RelWithDebInfo)
endif()
add_compile_options(-Wall -Wextra)

# --- libamyx -------------------------------------------------------------------------------
# C++ API in include/amyx/*.hpp; the older C APIs (amyx_card.h, amyx_midi.h, amyx_rtaudio.h,
# amyx_rtmidi.h) are part of the library too and installed under include/amyx/c/.
add_library(amyx
  src/discovery.cpp src/audio.cpp src/midi.cpp src/control.cpp src/capi.cpp
  amyx_card.c amyx_midi.c amyx_rtaudio.cpp amyx_rtmidi.cpp)
add_library(amyx::amyx ALIAS amyx)
target_include_directories(amyx
  PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
  PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(amyx PRIVATE PkgConfig::ALSA PkgConfig::RTAUDIO PkgConfig::RTMIDI Threads::Threads)
set_target_properties(amyx PROPERTIES VERSION ${PROJECT_VERSION} SOVERSION 0 EXPORT_NAME amyx)

# --- amyx-test -----------------------------------------------------------------------------
add_executable(amyx-test amyx_test.cpp)
target_include_directories(amyx-test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(amyx-test PRIVATE amyx PkgConfig::ALSA Threads::Threads m)
if(AMYX_WITH_SDL)
  pkg_check_modules(SDL3 IMPORTED_TARGET sdl3)
  if(SDL3_FOUND)
    target_sources(amyx-test PRIVATE amyx_audio.c)
    target_compile_definitions(amyx-test PRIVATE AMYX_WITH_SDL=1)
    target_link_libraries(amyx-test PRIVATE PkgConfig::SDL3)
  else()
    message(STATUS "sdl3 not found: amyx-test without the SDL comparison backend")
  endif()
endif()

if(AMYX_BUILD_EXAMPLES)
  add_executable(amyx_play examples/amyx_play.cpp)
  target_link_libraries(amyx_play PRIVATE amyx)
endif()

# --- install / export ----------------------------------------------------------------------
install(TARGETS amyx EXPORT amyxTargets
  LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR} ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR})
install(DIRECTORY include/amyx DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
install(FILES amyx_card.h amyx_midi.h amyx_rtaudio.h amyx_rtmidi.h DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/amyx/c)
install(TARGETS amyx-test RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
install(FILES examples/amyx_play.cpp examples/CMakeLists.txt
  DESTINATION ${CMAKE_INSTALL_DATADIR}/doc/amyx/examples)
install(EXPORT amyxTargets NAMESPACE amyx:: DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/amyx)
include(CMakePackageConfigHelpers)
configure_package_config_file(cmake/amyxConfig.cmake.in ${CMAKE_CURRENT_BINARY_DIR}/amyxConfig.cmake
  INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/amyx)
write_basic_package_version_file(${CMAKE_CURRENT_BINARY_DIR}/amyxConfigVersion.cmake COMPATIBILITY SameMinorVersion)
install(FILES ${CMAKE_CURRENT_BINARY_DIR}/amyxConfig.cmake ${CMAKE_CURRENT_BINARY_DIR}/amyxConfigVersion.cmake
  DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/amyx)
configure_file(cmake/amyx.pc.in ${CMAKE_CURRENT_BINARY_DIR}/amyx.pc @ONLY)
install(FILES ${CMAKE_CURRENT_BINARY_DIR}/amyx.pc DESTINATION ${CMAKE_INSTALL_LIBDIR}/pkgconfig)

enable_testing()
add_test(NAME selftest COMMAND amyx-test selftest)
# the widget runner (ui/, Python): protocol, board backend on a fake board, the app shell offscreen
find_package(Python3 COMPONENTS Interpreter)
if(Python3_FOUND)
  # needs pytest, PySide6 and a uniwidgets checkout (UNIWIDGETS_PATH, or next to this repository as
  # uniwidgets/ or zynwidgets/)
  execute_process(COMMAND ${Python3_EXECUTABLE} -c "import sys; sys.path.insert(0, sys.argv[1]); import pytest, PySide6, amyx_ui.model"
                          ${CMAKE_CURRENT_SOURCE_DIR}/ui
                  RESULT_VARIABLE _ui_deps OUTPUT_QUIET ERROR_QUIET)
  if(NOT _ui_deps EQUAL 0)
    message(STATUS "ui tests off (they need pytest, PySide6 and uniwidgets: UNIWIDGETS_PATH)")
  else()
    add_test(NAME ui COMMAND ${Python3_EXECUTABLE} -m pytest -q -p no:cacheprovider ${CMAKE_CURRENT_SOURCE_DIR}/ui/tests)
    set_tests_properties(ui PROPERTIES ENVIRONMENT "AMYX_LIB=$<TARGET_FILE:amyx>;QT_QPA_PLATFORM=offscreen")
  endif()
endif()

# --- amyx-dsp: DSP slot plugin harness (dsp-host/, plugins in dsp) ------
option(AMYX_BUILD_DSP "Build the DSP slot harness amyx-dsp and its plugin tests" ON)
if(AMYX_BUILD_DSP)
  add_subdirectory(dsp-host)
endif()
