# oot_gain.cmake -- per-plugin settings (dsp/extra_plugins.cmake), included with AMYX_PLUGIN_NAME,
# AMYX_PLUGIN_DIR, AMYX_DSP_DIR and AMYX_TARGET (host | esp32s3) set. Exercises every knob.
list(APPEND AMYX_PLUGIN_INCLUDE_DIRS include)
list(APPEND AMYX_PLUGIN_DEFINITIONS OOT_GAIN_SMOOTH_MS=5)
if(AMYX_TARGET STREQUAL "host")
  list(APPEND AMYX_PLUGIN_DEFINITIONS OOT_GAIN_TARGET_HOST=1)
endif()
list(APPEND AMYX_PLUGIN_COMPILE_OPTIONS $<$<COMPILE_LANGUAGE:CXX>:-fno-exceptions>)
