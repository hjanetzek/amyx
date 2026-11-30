// profile.hpp -- Phase 4g: per-plugin cost profiles (see profile.cpp)
#pragma once
#include <cstdint>
#include <string>
#include <vector>

namespace amyx_dsp {

struct ProfileOpts {
    std::vector<std::string> plugins;
    bool all = false, write = false, check = false, verbose = false;
    double seconds = 0;      // 0 = the stimulus script's length
    std::string out;         // profile file (default: profiles/esp32s3_<rate>_<block>x<dma>.txt)
    std::string dsp_dir;     // tulip/amyboard/dsp
    std::string script;      // --script: a stimulus script instead of the category's
    std::string rule = "p99";   // max|p99 (AMYX_PROFILE_RULE): the statistic the placement thresholds use
    std::vector<int> configs;
    std::vector<std::string> notes;   // extra "# finding:" header lines (AMYX_PROFILE_NOTE, ';'-separated)   // --configs: 1 inline, 2 worker/1, 3 worker/2 (default all)
    uint32_t n = 32;
};

const char *stim_kind(uint32_t category);                      // "fx" | "osc" | "util"
std::string stim_script(const std::string &dsp_dir, uint32_t category);
float stim_audio(uint32_t category, uint64_t frame, int bus, unsigned sample_rate);
std::string profile_path(const std::string &dsp_dir, unsigned rate, unsigned block, unsigned dma);

int cmd_profile(const ProfileOpts &o);                       // the board runner
int bench_stimulus(const ProfileOpts &o, const std::string &calib);   // the same stimulus on the host
int render_stimulus(const ProfileOpts &o, const std::string &out);    // ... rendered to WAV(s)

} // namespace amyx_dsp
