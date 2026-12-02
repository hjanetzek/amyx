// oot_gain_dsp.cpp -- the C++ half of the out-of-tree test plugin (C and C++ sources in one
// plugin): a templated smoother, exported with C linkage.
#include "oot_gain_dsp.h"

namespace {
template <typename T> struct OnePole {
    T cur, target, k;
    T step() { return cur += k * (target - cur); }
};
} // namespace

extern "C" float oot_gain_run(float cur, float target, float k, float *const *buf, uint32_t nbuf, uint32_t n)
{
    OnePole<float> s{cur, target, k};
    for (uint32_t i = 0; i < n; i++) {
        const float g = s.step();
        for (uint32_t b = 0; b < nbuf; b++)
            buf[b][i] *= g;
    }
    float d = s.cur - target;
    if (d < 0.0f)
        d = -d;
    return d < 1e-7f ? target : s.cur;   // settle (and no denormal tail)
}
