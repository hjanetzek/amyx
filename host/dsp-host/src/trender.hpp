// trender.hpp -- the host twin of the board's D T test renders (see trender.cpp)
#pragma once
#include <string>
#include <vector>

namespace amyx_dsp {

// args: PLUGIN [BLOCKS] [split=1] [notes=P] [PARAM=V...] | fp [N]; out: float32 WAV (DAC L/R) or ""
int cmd_trender(const std::vector<std::string> &args, const std::string &out);

} // namespace amyx_dsp
