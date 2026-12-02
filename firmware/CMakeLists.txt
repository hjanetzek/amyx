# amyx firmware for the AMYboard (docs/plan.md §3.6, Phase 4b part 1):
# a plain ESP-IDF (v5.4.1) app. The expander modules are in expander/ (usb_audio.c,
# usb_midi.c, cv_midi.c, our patched TinyUSB dcd and audio class), the DSP slot host and
# plugins in ../dsp, TinyUSB 0.17.0 in tinyusb/ (run ./fetch.sh first).
#
#   ./fetch.sh                                     # TinyUSB (and ../dsp/mi, ../dsp/logue if wanted)
#   idf.py -B build build                          # default block 32 x 4 DMA
#   idf.py -B build-64x3 -DAMYX_BLOCK_FRAMES=64 -DAMYX_DMA_BLOCKS=3 build
#   idf.py -B build-x -DAMYX_EXTRA_PLUGIN_DIRS=$PWD/../host/dsp-host/tests/extra_plugin build
#
# Flash the app to ota_0 only (the stock firmware stays in ota_1, SysEx B1).
cmake_minimum_required(VERSION 3.16)

set(AMYX_BLOCK_FRAMES 32 CACHE STRING "I2S block size in frames")
# 44100: PCM9211 is the I2S master (22.5792 MHz crystal); 48000: the ESP32-S3 is the
# I2S master (PLL), PCM9211 main-port clocks Hi-Z (Phase 4e)
# Default 48000 (user decision 2026-11-29): ESP32-S3 is I2S master (PLL), PCM9211 ADC as
# slave from AUXIN1; measured quality equal to the 44.1 kHz crystal mode. 44100 = PCM9211
# master from the 22.5792 MHz XTI oscillator (the original mode).
set(AMYX_SAMPLE_RATE 48000 CACHE STRING "audio sample rate: 48000 (ESP I2S master) or 44100 (PCM9211 crystal master)")
set(AMYX_DMA_BLOCKS 4 CACHE STRING "I2S DMA descriptors (blocks)")
set(AMYX_USB_IRAM 1 CACHE STRING "USB ISR path in IRAM (ESP_INTR_FLAG_IRAM)")
set(AMYX_DSP_IRAM 1 CACHE STRING "DSP slot host real-time path and plugins in IRAM")
# Default on (user decision 2026-11-29): bit-exact host/board plugin parity; costs
# ~10-20% CPU per float-heavy plugin (biquad_eq +21%, am_reverb +10%). 0 = allow FMA.
set(AMYX_LOGUE 1 CACHE STRING "compile the logue units of dsp/logue/logue.list (if fetched)")
set(AMYX_MI 1 CACHE STRING "compile the MI plugins of dsp/mi/mi.list (if fetched)")
set(AMYX_MI_IRAM 0 CACHE STRING "all MI plugin code in IRAM (macro_osc is ~86 KB)")
set(AMYX_MI_IRAM_UNITS "" CACHE STRING "MI units whose code goes to IRAM, e.g. modal_res")
set(AMYX_LOGUE_STATE_PSRAM "" CACHE STRING "logue units whose zero-initialized state goes to PSRAM (.ext_ram.bss; needs sdkconfig.extbss), e.g. pluck")
set(AMYX_DSP_STRICT_FP 1 CACHE STRING "legacy: 1 = AMYX_DSP_FP_MODE strict, 0 = contract (used when AMYX_DSP_FP_MODE is empty)")
# out-of-tree plugin dirs, laid out like dsp/plugins/ (README "Out-of-tree plugins",
# dsp/extra_plugins.cmake): idf.py -DAMYX_EXTRA_PLUGIN_DIRS="/abs/dir1;/abs/dir2" build
set(AMYX_EXTRA_PLUGIN_DIRS "" CACHE STRING "out-of-tree DSP plugin directories (absolute; relative: to firmware/)")
set(AMYX_DSP_FP_MODE "" CACHE STRING "FP flags of all DSP code (plugins, MI, logue, adapter, kernels, slot host): strict (-ffp-contract=off, bit-exact with the host) | contract (-ffp-contract=fast: madd.s/msub.s) | fast (-ffast-math -fno-finite-math-only)")

# Larger CPU caches are the default (user decision 2026-11-29, "until we run out of heap"):
# sdkconfig.cache = 32 KB I-cache + 64 KB D-cache. Needed for the MI plugins while USB audio
# streams (default caches: macro_osc spikes to 119-125 % of the block); costs internal SRAM
# (runtime heap ~104 -> ~52 KB free). Override with -DSDKCONFIG_DEFAULTS="sdkconfig.defaults".
# One sdkconfig per build dir (not the shared project-level ./sdkconfig), so build variants
# don't leak settings into each other and a fresh build dir always starts from the defaults.
if(NOT DEFINED SDKCONFIG)
    set(SDKCONFIG "${CMAKE_BINARY_DIR}/sdkconfig")
endif()
if(NOT DEFINED SDKCONFIG_DEFAULTS)
    set(SDKCONFIG_DEFAULTS "sdkconfig.defaults;sdkconfig.cache")
endif()

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(amyx)
