// lv2gen.hpp -- `amyx-dsp lv2`: LV2 bundle TTL generator (4h), see lv2gen.cpp
#pragma once
#include <string>
#include <vector>

namespace amyx_dsp {
extern const char *const kLv2UriBase;
std::string lv2_name(const std::string &plugin_name);   // macro_osc_0 -> macro_osc
int cmd_lv2(const std::vector<std::string> &names, const std::string &out_dir);
} // namespace amyx_dsp
