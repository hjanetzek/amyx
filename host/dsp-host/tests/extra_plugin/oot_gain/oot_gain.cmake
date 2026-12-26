# oot_gain.cmake -- per-plugin settings (dsp/extra_plugins.cmake), included with AMYX_PLUGIN_NAME,
# AMYX_PLUGIN_DIR, AMYX_DSP_DIR and AMYX_TARGET (host | esp32s3) set. Exercises every knob.
list(APPEND AMYX_PLUGIN_INCLUDE_DIRS include)
list(APPEND AMYX_PLUGIN_DEFINITIONS OOT_GAIN_SMOOTH_MS=5)
if(AMYX_TARGET STREQUAL "host")
  list(APPEND AMYX_PLUGIN_DEFINITIONS OOT_GAIN_TARGET_HOST=1)
endif()
list(APPEND AMYX_PLUGIN_COMPILE_OPTIONS $<$<COMPILE_LANGUAGE:CXX>:-fno-exceptions>)
# an LV2 variant (host/lv2/README.md "Variants"): the same binary, its own URI (<URI>_fixed), the gain
# fixed at -6 dB (no port); the plugin field is empty: this plugin
list(APPEND AMYX_LV2_VARIANTS "|fixed|lv2:AmplifierPlugin|AMYX Test Gain -6 dB|in|gain=-6")
# the whole LV2 doap:name (no prefix added; oot_rom shows the other route: the descriptor's
# API v10 display_name after the dir's AMYX_LV2_NAME_PREFIX)
set(AMYX_LV2_NAME "AMYX Test Gain")
