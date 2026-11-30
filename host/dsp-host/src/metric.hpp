// metric.hpp -- `amyx-dsp diff`: how far a test render deviates from a reference (FP modes,
// host vs board), for sample-exact (linear) and chaotic (feedback, free-running) plugins alike.
#pragma once
#include <string>
#include <vector>

#include "wav.hpp"

namespace amyx_dsp {

struct DiffResult {
    bool bitexact = false;
    // null test: residual = test - ref
    double res_peak_db = -300, res_rms_db = -300, res_to_sig_db = -300;
    // long-term magnitude spectrum, 1/3-octave bands above the reference's floor
    int bands = 0;
    double band_max_db = 0, band_mean_db = 0;
    // loudness: BS.1770 K-weighted, ungated (LUFS-ish), and plain RMS
    double loud_ref = -300, loud_test = -300, rms_diff_db = 0;
    // spectral centroid
    double centroid_ref = 0, centroid_test = 0;
    // sanity (test)
    long nonfinite = 0, subnormal = 0;
    double dc_db = -300;          // max |mean| of a channel, dBFS
    bool blowup = false;          // peak far above the reference, or energy growing at the end
    double peak_ref_db = -300, peak_test_db = -300;
    std::string verdict;          // bitexact | inaudible (null) | inaudible (spectral) | borderline | audible?
};

DiffResult diff_wavs(const Wav &ref, const Wav &test);
void print_diff(const DiffResult &r);   // the report block of `diff`
// diff REF TEST (files: a report; directories: one table row per common .wav)
int cmd_diff(const std::vector<std::string> &args, bool verbose);

} // namespace amyx_dsp
