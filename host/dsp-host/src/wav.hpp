// wav.hpp -- minimal RIFF/WAVE reader/writer (PCM 16/24/32, IEEE float 32), deinterleaved float
#pragma once
#include <string>
#include <vector>

namespace amyx_dsp {

struct Wav {
    unsigned rate = 44100;
    std::vector<std::vector<float>> ch;   // [channel][frame]
    size_t frames() const { return ch.empty() ? 0 : ch[0].size(); }
};

Wav wav_read(const std::string &path);                       // throws std::runtime_error
void wav_write(const std::string &path, const Wav &w, bool float32);   // float32 or PCM16 (dithered: no)

} // namespace amyx_dsp
