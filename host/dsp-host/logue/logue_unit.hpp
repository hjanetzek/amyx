// logue_unit.hpp -- host adapter for Korg logue SDK v2 units (see logue_unit.cpp)
#pragma once
#include "amyx_dsp.h"
#include <string>

namespace amyx_dsp {
// dlopen()s a private copy of the unit .so and returns a plugin descriptor for it (owned by the
// adapter, valid for the process lifetime). nullptr + *err on failure.
const amyx_dsp_plugin_t *logue_load(const std::string &so_path, std::string *err);
bool logue_forced_48k(const amyx_dsp_plugin_t *p);
} // namespace amyx_dsp
