// checks.hpp -- the generic plugin checks behind `amyx-dsp check` and amyx-dsp-test
//
//   descriptor   api version, parameter table, param_str
//   stability    impulse response finite / no subnormals / decays; extreme params on noise
//   blocksize    n = 1..64 bit-identical to n = 32
//   denormal     30 s silence tail without subnormal outputs
//   settle       (a) cost-over-time profile after a parameter change: steady cost must be
//                reached within settle_s; (b) exact settle: covered by plugin-specific whitebox
//                tests (amyx-dsp-test) -- generically only observable through (a) and (c)
//   calls        (c) with a counted build (amyx_dsp_cnt_<name>.so): libm calls per block at
//                steady state and right after a change; per-sample calls at steady state warn
//   worst        (d) worst block over automation sweeps, preset changes and note bursts
//   esp          estimated ESP32-S3 cost (from the kernel calibration), marked as an estimate
#pragma once

#include "slot_host.hpp"

#include <string>
#include <vector>

namespace amyx_dsp {

// the sample rate of every harness run (offline, bench, check, compare, tests): 44100 by
// default, --rate, or the board's rate for compare/compare-osc/realtime. Durations are in
// seconds and scale with it; the ESP budget is n / g_sr seconds per block.
extern unsigned g_sr;

struct CheckReport {
    int pass = 0, warn = 0, fail = 0;
    bool verbose = true;
    void ok(const char *plugin, const std::string &what, const std::string &detail = "");
    void warning(const char *plugin, const std::string &what, const std::string &detail = "");
    void failure(const char *plugin, const std::string &what, const std::string &detail = "");
    void check(bool good, const char *plugin, const std::string &what, const std::string &detail = "");
    void info(const char *plugin, const std::string &what, const std::string &detail = "");
};

struct CheckOpts {
    bool third_party = false;          // logue units etc.: block-size dependence and subnormals warn
    const amyx_dsp_plugin_t *counted = nullptr;   // the same plugin, built with call counters
    std::vector<double> esp_ratios;    // ESP ns / host ns per reference kernel (sorted), empty = none
    double settle_s = 2.0;             // steady cost must be reached within this time
    bool quick = false;                // shorter runs
    bool strict_timing = true;         // false (amyx-dsp-test/ctest): the control-event spike check warns
                                       // instead of failing (host load, e.g. VMs, makes it flaky)
};

// ESP/host speed ratios from a "<kernel> <cycles per block at n=32>" file (240 MHz), sorted
std::vector<double> esp_ratios_from_file(const std::string &path, bool print);

void run_checks(const amyx_dsp_plugin_t *p, CheckReport &r, const CheckOpts &o);

// test helpers, shared with the plugin-specific tests
struct Run {
    std::vector<std::vector<float>> out;   // [bus][frame]
    uint64_t nonfinite = 0, subnormals = 0;
    double peak = 0;
};
Run run_plugin(const amyx_dsp_plugin_t *p, uint32_t n, size_t frames, float (*fn)(size_t, int),
               const std::vector<std::pair<uint32_t, float>> &params = {}, bool note = true);
float sig_impulse(size_t i, int bus);
float sig_noise(size_t i, int bus);
float sig_music(size_t i, int bus);

// call counters (count_shim.h / count_rt.c)
extern "C" {
enum { AMYX_CNT_POWF, AMYX_CNT_EXPF, AMYX_CNT_EXP2F, AMYX_CNT_LOGF, AMYX_CNT_LOG2F, AMYX_CNT_LOG10F, AMYX_CNT_SINF,
       AMYX_CNT_COSF, AMYX_CNT_TANF, AMYX_CNT_TANHF, AMYX_CNT_ATAN2F, AMYX_CNT_FMODF, AMYX_CNT_SQRTF, AMYX_CNT_N };
extern unsigned long long amyx_cnt[AMYX_CNT_N];
extern const char *const amyx_cnt_names[AMYX_CNT_N];
}

} // namespace amyx_dsp
