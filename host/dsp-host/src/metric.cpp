// metric.cpp -- `amyx-dsp diff REF TEST`: deviation of a test render from a reference.
//
// Sample-exact null tests only mean something for plugins without chaotic state: resonators,
// reverbs with LFOs, FM and the Plaits engines diverge sample by sample under any change of
// rounding (FP contraction, fast-math) while sounding the same. So next to the null test this
// reports long-term spectral and loudness measures that are stable under such divergence.
//
//   null residual      peak / RMS (dBFS) of test - ref, and its RMS relative to the signal
//   bands              Welch average (Hann, 8192 points, 50 % overlap, L and R averaged) summed
//                      into 1/3-octave bands 25 Hz..20 kHz; |delta dB| max and mean over the bands
//                      within 80 dB of the reference's loudest band (and above -140 dB)
//   loudness           BS.1770 K-weighting, ungated (LUFS-ish), delta in LU; plus plain RMS delta
//   centroid           of the long-term spectrum, 20 Hz..20 kHz
//   sanity             NaN/inf, subnormal samples, DC offset, blow-up (peak +6 dB over the
//                      reference, or the last tenth 4x louder than the reference's last tenth)
//
// Verdict (thresholds, see the README):
//   bitexact              residual 0
//   inaudible (null)      residual RMS < -90 dBFS or < -90 dB below the signal (the 16-bit noise
//                         floor, absolute or relative: stress stimuli can be far above 0 dBFS),
//                         and band max < 0.1 dB
//   inaudible (spectral)  band max < 0.5 dB, band mean < 0.2 dB, |loudness| < 0.1 LU, centroid < 1 %
//   borderline            band max < 1 dB and |loudness| < 0.3 LU
//   audible?              anything else, or a sanity failure
// SPDX-License-Identifier: MIT
#include "metric.hpp"

#include <algorithm>
#include <cfloat>
#include <cmath>
#include <complex>
#include <cstdio>
#include <cstring>
#include <dirent.h>
#include <stdexcept>
#include <sys/stat.h>

namespace amyx_dsp {

static double db10(double p) { return std::max(-300.0, 10.0 * std::log10(p + 1e-300)); }
static double db20(double a) { return std::max(-300.0, 20.0 * std::log10(a + 1e-300)); }

static void fft(std::vector<std::complex<double>> &a)
{
    const size_t n = a.size();
    for (size_t i = 1, j = 0; i < n; i++) {
        size_t bit = n >> 1;
        for (; j & bit; bit >>= 1)
            j ^= bit;
        j ^= bit;
        if (i < j)
            std::swap(a[i], a[j]);
    }
    for (size_t len = 2; len <= n; len <<= 1) {
        double ang = -2.0 * M_PI / (double)len;
        std::complex<double> wl(std::cos(ang), std::sin(ang));
        for (size_t i = 0; i < n; i += len) {
            std::complex<double> w(1.0);
            for (size_t k = 0; k < len / 2; k++) {
                std::complex<double> u = a[i + k], v = a[i + k + len / 2] * w;
                a[i + k] = u + v;
                a[i + k + len / 2] = u - v;
                w *= wl;
            }
        }
    }
}

// long-term power spectrum (Welch), the channels averaged; bins 0..N/2
static std::vector<double> ltas(const Wav &w, size_t frames, size_t N = 8192)
{
    std::vector<double> P(N / 2 + 1, 0.0), win(N);
    double wsum = 0;
    for (size_t i = 0; i < N; i++) {
        win[i] = 0.5 - 0.5 * std::cos(2.0 * M_PI * (double)i / (double)N);
        wsum += win[i] * win[i];
    }
    size_t segs = 0;
    std::vector<std::complex<double>> buf(N);
    for (size_t c = 0; c < w.ch.size() && c < 2; c++)
        for (size_t s = 0; s + N <= frames; s += N / 2) {
            for (size_t i = 0; i < N; i++)
                buf[i] = std::complex<double>(w.ch[c][s + i] * win[i], 0.0);
            fft(buf);
            for (size_t k = 0; k <= N / 2; k++)
                P[k] += std::norm(buf[k]);
            segs++;
        }
    for (auto &x : P)
        x = segs ? x / ((double)segs * wsum) : 0.0;
    return P;
}

// BS.1770 K-weighting at any rate (the pyloudnorm coefficients), ungated loudness
static double loudness(const Wav &w, size_t frames)
{
    const double fs = w.rate;
    double G = 3.99984385397, Q1 = 0.7071752369554193, fc1 = 1681.9744509555319;
    double K = std::tan(M_PI * fc1 / fs), Vh = std::pow(10.0, G / 20.0), Vb = std::pow(Vh, 0.4996667741545416);
    double a0 = 1.0 + K / Q1 + K * K;
    double b[3] = {(Vh + Vb * K / Q1 + K * K) / a0, 2.0 * (K * K - Vh) / a0, (Vh - Vb * K / Q1 + K * K) / a0};
    double a[3] = {1.0, 2.0 * (K * K - 1.0) / a0, (1.0 - K / Q1 + K * K) / a0};
    double Q2 = 0.5003270373253953, fc2 = 38.13547087613982;
    double K2 = std::tan(M_PI * fc2 / fs), a02 = 1.0 + K2 / Q2 + K2 * K2;
    double b2[3] = {1.0, -2.0, 1.0}, a2[3] = {1.0, 2.0 * (K2 * K2 - 1.0) / a02, (1.0 - K2 / Q2 + K2 * K2) / a02};
    double sum = 0;
    for (size_t c = 0; c < w.ch.size() && c < 2; c++) {
        double x1 = 0, x2 = 0, y1 = 0, y2 = 0, u1 = 0, u2 = 0, v1 = 0, v2 = 0, ms = 0;
        for (size_t i = 0; i < frames; i++) {
            double x = w.ch[c][i];
            double y = b[0] * x + b[1] * x1 + b[2] * x2 - a[1] * y1 - a[2] * y2;
            x2 = x1;
            x1 = x;
            y2 = y1;
            y1 = y;
            double v = b2[0] * y + b2[1] * u1 + b2[2] * u2 - a2[1] * v1 - a2[2] * v2;
            u2 = u1;
            u1 = y;
            v2 = v1;
            v1 = v;
            ms += v * v;
        }
        sum += frames ? ms / (double)frames : 0.0;
    }
    return -0.691 + db10(sum);
}

DiffResult diff_wavs(const Wav &ref, const Wav &test)
{
    DiffResult r;
    if (ref.ch.empty() || test.ch.empty())
        throw std::runtime_error("diff: empty WAV");
    if (ref.rate != test.rate)
        throw std::runtime_error("diff: sample rates differ");
    const size_t nch = std::min<size_t>(std::min(ref.ch.size(), test.ch.size()), 2);
    const size_t frames = std::min(ref.ch[0].size(), test.ch[0].size());
    // null test, sanity
    double res_peak = 0, res_ss = 0, ref_ss = 0, test_ss = 0, pr = 0, pt = 0;
    double tail_ref = 0, tail_test = 0;
    bool exact = true;
    for (size_t c = 0; c < nch; c++) {
        double mean = 0;
        for (size_t i = 0; i < frames; i++) {
            float x = ref.ch[c][i], y = test.ch[c][i];
            if (!std::isfinite(y)) {
                r.nonfinite++;
                continue;
            }
            if (y != 0.0f && std::fabs(y) < FLT_MIN)
                r.subnormal++;
            if (std::memcmp(&x, &y, 4))
                exact = false;
            double d = (double)y - (double)x;
            res_peak = std::max(res_peak, std::fabs(d));
            res_ss += d * d;
            ref_ss += (double)x * x;
            test_ss += (double)y * y;
            pr = std::max(pr, (double)std::fabs(x));
            pt = std::max(pt, (double)std::fabs(y));
            if (i >= frames - frames / 10) {
                tail_ref += (double)x * x;
                tail_test += (double)y * y;
            }
            mean += y;
        }
        mean /= (double)std::max<size_t>(frames, 1);
        r.dc_db = std::max(r.dc_db, db20(std::fabs(mean)));
    }
    const double n = (double)std::max<size_t>(frames * nch, 1);
    r.bitexact = exact && r.nonfinite == 0;
    r.res_peak_db = db20(res_peak);
    r.res_rms_db = db10(res_ss / n);
    r.res_to_sig_db = db10(res_ss / (ref_ss + 1e-300));
    r.rms_diff_db = db10(test_ss / (ref_ss + 1e-300));
    r.peak_ref_db = db20(pr);
    r.peak_test_db = db20(pt);
    r.blowup = pt > 2.0 * pr + 1e-6 || tail_test > 4.0 * tail_ref + 1e-9;
    // long-term spectra -> 1/3-octave bands, centroid
    const size_t N = 8192;
    std::vector<double> Pr = ltas(ref, frames, N), Pt = ltas(test, frames, N);
    const double df = (double)ref.rate / (double)N;
    std::vector<double> br, bt;
    for (int k = -16; k <= 13; k++) {
        double fc = 1000.0 * std::pow(2.0, k / 3.0), lo = fc * std::pow(2.0, -1.0 / 6.0), hi = fc * std::pow(2.0, 1.0 / 6.0);
        if (hi > ref.rate / 2.0)
            break;
        double sr = 0, st = 0;
        int bins = 0;
        for (size_t i = 1; i < Pr.size(); i++) {
            double f = (double)i * df;
            if (f >= lo && f < hi) {
                sr += Pr[i];
                st += Pt[i];
                bins++;
            }
        }
        if (bins) {
            br.push_back(sr);
            bt.push_back(st);
        }
    }
    double maxb = -300;
    for (double x : br)
        maxb = std::max(maxb, db10(x));
    double sum = 0;
    for (size_t i = 0; i < br.size(); i++) {
        double lr = db10(br[i]);
        if (lr < maxb - 80.0 || lr < -140.0)
            continue;
        double d = std::fabs(db10(bt[i]) - lr);
        r.band_max_db = std::max(r.band_max_db, d);
        sum += d;
        r.bands++;
    }
    r.band_mean_db = r.bands ? sum / r.bands : 0.0;
    double cr = 0, wr = 0, ct = 0, wt = 0;
    for (size_t i = 1; i < Pr.size(); i++) {
        double f = (double)i * df;
        if (f < 20.0 || f > 20000.0)
            continue;
        cr += f * Pr[i];
        wr += Pr[i];
        ct += f * Pt[i];
        wt += Pt[i];
    }
    r.centroid_ref = wr > 0 ? cr / wr : 0;
    r.centroid_test = wt > 0 ? ct / wt : 0;
    r.loud_ref = loudness(ref, frames);
    r.loud_test = loudness(test, frames);
    // verdict
    double dl = std::fabs(r.loud_test - r.loud_ref);
    double dc = r.centroid_ref > 0 ? std::fabs(r.centroid_test - r.centroid_ref) / r.centroid_ref * 100.0 : 0.0;
    bool sane = r.nonfinite == 0 && !r.blowup;
    if (r.bitexact)
        r.verdict = "bitexact";
    else if (!sane)
        r.verdict = "audible? (sanity)";
    else if ((r.res_rms_db < -90.0 || r.res_to_sig_db < -90.0) && r.band_max_db < 0.1)
        r.verdict = "inaudible (null)";
    else if (r.band_max_db < 0.5 && r.band_mean_db < 0.2 && dl < 0.1 && dc < 1.0)
        r.verdict = "inaudible (spectral)";
    else if (r.band_max_db < 1.0 && dl < 0.3)
        r.verdict = "borderline";
    else
        r.verdict = "audible?";
    return r;
}

void print_diff(const DiffResult &r)
{
    double dc = r.centroid_ref > 0 ? (r.centroid_test - r.centroid_ref) / r.centroid_ref * 100.0 : 0.0;
    printf("  null residual   peak %7.1f dBFS, RMS %7.1f dBFS, residual/signal %7.1f dB%s\n", r.res_peak_db, r.res_rms_db,
           r.res_to_sig_db, r.bitexact ? " (bit-exact)" : "");
    printf("  1/3-oct bands   max |dB| %.3f, mean |dB| %.3f (%d bands above the floor)\n", r.band_max_db, r.band_mean_db,
           r.bands);
    printf("  loudness        %.2f -> %.2f LUFS (ungated, %+.3f LU); RMS %+.3f dB\n", r.loud_ref, r.loud_test,
           r.loud_test - r.loud_ref, r.rms_diff_db);
    printf("  centroid        %.1f -> %.1f Hz (%+.2f %%)\n", r.centroid_ref, r.centroid_test, dc);
    printf("  sanity          non-finite %ld, subnormal %ld, DC %.1f dBFS, peak %.1f -> %.1f dBFS%s\n", r.nonfinite,
           r.subnormal, r.dc_db, r.peak_ref_db, r.peak_test_db, r.blowup ? ", BLOW-UP" : "");
    printf("  verdict         %s\n", r.verdict.c_str());
}

static bool is_dir(const std::string &p)
{
    struct stat st;
    return stat(p.c_str(), &st) == 0 && S_ISDIR(st.st_mode);
}

int cmd_diff(const std::vector<std::string> &args, bool verbose)
{
    if (args.size() != 2)
        throw std::runtime_error("diff REF TEST (two WAVs, or two directories of WAVs)");
    if (!is_dir(args[0])) {
        DiffResult r = diff_wavs(wav_read(args[0]), wav_read(args[1]));
        printf("%s vs %s\n", args[1].c_str(), args[0].c_str());
        print_diff(r);
        return r.verdict.rfind("audible", 0) == 0 ? 3 : 0;
    }
    std::vector<std::string> names;
    if (DIR *d = opendir(args[0].c_str())) {
        while (dirent *e = readdir(d)) {
            std::string n = e->d_name;
            if (n.size() > 4 && n.substr(n.size() - 4) == ".wav")
                names.push_back(n);
        }
        closedir(d);
    }
    std::sort(names.begin(), names.end());
    printf("%-18s %9s %9s %8s %8s %8s %8s %8s  %s\n", "plugin", "res RMS", "res/sig", "band max", "band mean", "loud LU",
           "centr %", "sanity", "verdict");
    int bad = 0;
    for (auto &n : names) {
        std::string t = args[1] + "/" + n;
        struct stat st;
        if (stat(t.c_str(), &st))
            continue;
        DiffResult r = diff_wavs(wav_read(args[0] + "/" + n), wav_read(t));
        double dc = r.centroid_ref > 0 ? (r.centroid_test - r.centroid_ref) / r.centroid_ref * 100.0 : 0.0;
        char san[32];
        snprintf(san, sizeof san, "%s", r.nonfinite ? "NaN/inf" : r.blowup ? "blow-up" : r.subnormal ? "subnorm" : "ok");
        printf("%-18s %9.1f %9.1f %8.3f %9.3f %+8.3f %+8.2f %8s  %s\n", n.substr(0, n.size() - 4).c_str(), r.res_rms_db,
               r.res_to_sig_db, r.band_max_db, r.band_mean_db, r.loud_test - r.loud_ref, dc, san, r.verdict.c_str());
        if (verbose)
            print_diff(r);
        bad += r.verdict.rfind("audible", 0) == 0;
    }
    return bad ? 3 : 0;
}

} // namespace amyx_dsp
