// rate_tests.cpp -- dsp/rate/amyx_resample.h: the native-rate FIFO + Hermite interpolator and the
// fixed-block adapter. Tone accuracy (against the ideal tone at the host rate), timing (no added
// latency: a native impulse lands at its host-rate position), the exact fraction carry, and
// bit-identical output for any host block size, with events and rate changes.
#include "rate/amyx_resample.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>
#include <vector>

static int g_fail = 0;
#define CHECK(c, ...)                                                                                                  \
    do {                                                                                                               \
        printf((c) ? "  ok    " : "  FAIL  ");                                                                         \
        if (!(c))                                                                                                      \
            g_fail++;                                                                                                  \
        printf(__VA_ARGS__);                                                                                           \
        printf("\n");                                                                                                  \
    } while (0)

// a test engine: a sine (float phase, as engines do), its frequency changed by "events"; chunk
// renders counted. ch 1 = -ch 0.
struct Eng {
    double phase = 0;   // (double in the test engine only: the reference precision)
    double freq = 1000, rate = 32000;
    long chunks = 0;
    int64_t frame = 0;
    int64_t impulse_at = -1;   // >= 0: render an impulse at this native frame instead of the sine
};
static void eng_render(void *ctx, float *const *out, uint32_t n)
{
    Eng *e = static_cast<Eng *>(ctx);
    for (uint32_t i = 0; i < n; i++) {
        float y;
        if (e->impulse_at >= 0)
            y = e->frame == e->impulse_at ? 1.0f : 0.0f;
        else
            y = (float)sin(e->phase);
        out[0][i] = y;
        out[1][i] = -y;
        e->phase += 2 * M_PI * e->freq / e->rate;
        e->frame++;
    }
    e->chunks++;
}

struct Rs {
    std::vector<unsigned char> mem;
    amyx_rs_t r;
    Rs(uint32_t chunk, uint32_t native, uint32_t host) : mem(amyx_rs_mem_size(2, chunk) + 16)
    {
        void *m = (void *)(((uintptr_t)mem.data() + 15) & ~(uintptr_t)15);
        if (amyx_rs_init(&r, m, 2, chunk, native, host))
            abort();
    }
};

static void run(amyx_rs_t *r, Eng *e, float *l, float *rr, uint32_t n)
{
    float *o[2] = {l, rr};
    amyx_rs_process(r, o, n, eng_render, e);
}

// tone accuracy: the output vs the ideal sine at the host rate (same phase: no latency)
static void tone(uint32_t native, uint32_t host, double f, double min_snr_db)
{
    Rs s(64, native, host);
    Eng e;
    e.freq = f;
    e.rate = native;
    const uint32_t N = host;   // 1 s
    std::vector<float> l(N), r(N);
    for (uint32_t k = 0; k < N; k += 128)
        run(&s.r, &e, l.data() + k, r.data() + k, std::min(128u, N - k));
    double err = 0, sig = 0;
    bool neg = true;
    for (uint32_t j = 16; j < N; j++) {   // (j < 2: the silence before frame 0)
        double ref = sin(2 * M_PI * f * j / host);
        err += (l[j] - ref) * (l[j] - ref);
        sig += ref * ref;
        neg &= r[j] == -l[j];
    }
    double snr = 10 * log10(sig / (err + 1e-30));
    CHECK(snr >= min_snr_db && neg, "tone %5.0f Hz, %u -> %u Hz: error %.1f dB below the tone (>= %.0f), channels independent",
          f, native, host, snr, min_snr_db);
}

static void impulse(uint32_t native, uint32_t host)
{
    Rs s(64, native, host);
    Eng e;
    e.rate = native;
    e.impulse_at = 1000;
    std::vector<float> l(4096), r(4096);
    run(&s.r, &e, l.data(), r.data(), 4096);
    // the interpolated impulse is symmetric around its host-rate position 1000 * host / native
    double pos = 1000.0 * host / native, num = 0, den = 0;
    for (int j = 0; j < 4096; j++) {
        num += (double)j * l[j] * l[j];
        den += (double)l[j] * l[j];
    }
    double c = num / den;
    CHECK(fabs(c - pos) < 0.5 && amyx_rs_latency(&s.r) == 0,
          "impulse at native 1000 (%u -> %u Hz): centered at host %.2f, expected %.2f (no added latency)", native, host, c, pos);
}

static void fraction(uint32_t native, uint32_t host)
{
    Rs s(64, native, host);
    Eng e;
    e.rate = native;
    std::vector<float> l(128), r(128);
    bool ok = true;
    for (int b = 1; b <= 3000; b++) {
        run(&s.r, &e, l.data(), r.data(), 128);
        int64_t want = (int64_t)b * 128 * native / host;   // floor: the read position's integer part
        ok &= s.r.pos == want && s.r.acc == (uint32_t)(((int64_t)b * 128 * native) % host);
    }
    CHECK(ok, "fraction carry %u -> %u Hz: position exact after 3000 blocks of 128 (%.4f native frames per block)", native,
          host, 128.0 * native / host);
}

// the same events at the same frames, any block sizes: identical output
static std::vector<float> render_blocks(uint32_t native, uint32_t host, const std::vector<uint32_t> &blocks, bool fixed)
{
    Rs s(64, fixed ? 1 : native, fixed ? 1 : host);
    Eng e;
    e.rate = fixed ? host : native;
    std::vector<float> out;
    uint64_t f = 0;
    for (uint32_t n : blocks) {
        // events at frames that are block starts in every tested split (multiples of 480)
        if (f == 4800)
            e.freq = 1733;
        if (f == 9600 && !fixed)
            amyx_rs_set_rates(&s.r, native == 32000 ? 31250 : 32000, host), e.rate = native == 32000 ? 31250 : 32000;
        if (f == 14400)
            e.freq = 211;
        std::vector<float> l(n), r(n);
        run(&s.r, &e, l.data(), r.data(), n);
        out.insert(out.end(), l.begin(), l.end());
        out.insert(out.end(), r.begin(), r.end());   // (per block: compared block-wise below)
        f += n;
    }
    // de-interleave per block into L then R streams
    std::vector<float> L, R;
    size_t k = 0;
    for (uint32_t n : blocks) {
        L.insert(L.end(), out.begin() + k, out.begin() + k + n);
        R.insert(R.end(), out.begin() + k + n, out.begin() + k + 2 * n);
        k += 2 * n;
    }
    L.insert(L.end(), R.begin(), R.end());
    return L;
}

static std::vector<uint32_t> split(uint32_t total, uint32_t n) { return std::vector<uint32_t>(total / n, n); }
static std::vector<uint32_t> random_split(uint32_t total, unsigned seed)
{
    std::mt19937 g(seed);
    std::vector<uint32_t> v;
    uint32_t f = 0;
    while (f < total) {
        uint32_t next = (f / 480 + 1) * 480;   // keep 480-frame boundaries (the event frames)
        uint32_t n = 1 + g() % 200;
        if (f + n > next)
            n = next - f;
        v.push_back(n);
        f += n;
    }
    return v;
}

static void stable(uint32_t native, uint32_t host, bool fixed)
{
    const uint32_t T = 480 * 40;
    std::vector<float> ref = render_blocks(native, host, split(T, 32), fixed);
    bool ok = true;
    for (uint32_t n : {1u, 60u, 96u, 160u, 480u})
        ok &= render_blocks(native, host, split(T, n), fixed) == ref;
    for (unsigned seed = 1; seed <= 5; seed++)
        ok &= render_blocks(native, host, random_split(T, seed), fixed) == ref;
    double e = 0;
    for (float x : ref)
        e += x * x;
    CHECK(ok && e > 0, "%s %u -> %u Hz: bit-identical for n = 1, 32, 60, 96, 160, 480 and 5 random splits (events, %s)",
          fixed ? "fixed-block" : "resampler", fixed ? host : native, host, fixed ? "frequency changes" : "a rate change");
}

static void fixblock()
{
    // the adapter alone = the engine's stream, copied
    std::vector<unsigned char> mem(amyx_fixblock_mem_size(2, 64) + 16);
    amyx_fixblock_t f;
    amyx_fixblock_init(&f, (void *)(((uintptr_t)mem.data() + 15) & ~(uintptr_t)15), 2, 64);
    Eng e, ref;
    e.rate = ref.rate = 48000;
    std::vector<float> l(1000), r(1000), a(1024), b(1024);
    float *o[2] = {l.data(), r.data()};
    uint32_t done = 0;
    for (uint32_t n : {5u, 100u, 64u, 1u, 300u, 530u}) {
        float *oo[2] = {o[0] + done, o[1] + done};
        amyx_fixblock_process(&f, oo, n, eng_render, &e);
        done += n;
    }
    float *ro[2] = {a.data(), b.data()};
    for (int k = 0; k < 16; k++) {
        float *rk[2] = {ro[0] + 64 * k, ro[1] + 64 * k};
        eng_render(&ref, rk, 64);
    }
    CHECK(done == 1000 && !memcmp(l.data(), a.data(), 1000 * sizeof(float)) && e.chunks == 16,
          "fixed-block adapter: the engine's 64-frame chunks unchanged, rendered on demand (%ld chunks for 1000 frames)",
          e.chunks);
}

int main()
{
    printf("tone accuracy\n");
    tone(32000, 48000, 1000, 80);
    tone(32000, 44100, 1000, 80);
    tone(31250, 48000, 1000, 80);
    tone(20000, 48000, 1000, 65);
    tone(32000, 48000, 5000, 33);
    tone(32000, 48000, 10000, 12);
    tone(48000, 48000, 1000, 120);
    printf("timing\n");
    impulse(32000, 48000);
    impulse(31250, 44100);
    impulse(20000, 48000);
    fraction(32000, 48000);
    fraction(31250, 44100);
    fraction(20000, 48000);
    printf("block sizes\n");
    stable(32000, 48000, false);
    stable(31250, 44100, false);
    stable(32000, 48000, true);
    fixblock();
    printf("%s (%d failed)\n", g_fail ? "FAIL" : "PASS", g_fail);
    return g_fail ? 1 : 0;
}
