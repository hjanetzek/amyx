/* amyx-test - Phase 0 host test tool for the AMYboard USB expander.
 *
 *   amyx-test list      [--no-sdl] [--skip-card ID] [--rtaudio] [--rtmidi]
 *   amyx-test meter     [--backend sdl|rtaudio-alsa|rtaudio-jack] [--seconds N] [--frames N]
 *                       [--periods N] [--split] [--jack-match STR] [--device-id ID]
 *                       [--route auto|enum|hint|sysdefault] [--tone|--silence]
 *                       [--tone-freq HZ] [--level DBFS] [--no-playback] [--no-capture]
 *                       [--disc-thresh PCT] [--dump FILE.wav] [--rt PRIO] [-v] [--test-rate HZ]
 *   amyx-test midi-mon  [--midi rawmidi|rtmidi] [--device-id ID] [--dev D] [--sub N]
 *                       [--port-match STR] [--seconds N]
 *   amyx-test midi-send [--midi rawmidi|rtmidi] ... HEX...
 *   amyx-test selftest
 *
 * See README.md. */
#include <dirent.h>
#include <errno.h>
#include <limits.h>
#include <pthread.h>
#include <sched.h>
#include <math.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include <SDL3/SDL.h>
#include <alsa/asoundlib.h>

#include "amyx_audio.h"
#include "amyx_card.h"
#include "amyx_midi.h"
#include "amyx_rtaudio.h"
#include "amyx_rtmidi.h"

static volatile sig_atomic_t g_stop;
static int g_rate = AMYX_RATE;
static int g_rt_prio; /* --rt N: SCHED_FIFO priority for SDL's audio device threads, 0 = leave alone */

/* Called at the top of each audio callback: on the first call, move the
 * calling SDL device thread to SCHED_FIFO. SDL 3.4.20 on Linux leaves its
 * audio threads at SCHED_OTHER (it only renices them), and
 * SDL_HINT_THREAD_FORCE_REALTIME_TIME_CRITICAL did not change that here. */
static void maybe_rt(bool *done)
{
    if (*done || g_rt_prio <= 0)
        return;
    *done = true;
    struct sched_param sp = {.sched_priority = g_rt_prio};
    int e = pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);
    if (e)
        fprintf(stderr, "warning: SCHED_FIFO %d for audio thread: %s (needs rtprio rlimit, e.g. @audio)\n", g_rt_prio,
                strerror(e));
}

static double g_disc_frac = 0.01; /* discontinuity threshold, fraction of window peak */
static void on_sigint(int s)
{
    (void)s;
    g_stop = 1;
}

static void install_sigint(void)
{
    struct sigaction sa;
    memset(&sa, 0, sizeof sa);
    sa.sa_handler = on_sigint;
    sigaction(SIGINT, &sa, NULL);
    sigaction(SIGTERM, &sa, NULL);
}

static double now_s(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec + ts.tv_nsec * 1e-9;
}

/* ------------------------------------------------------------------ list */

static void list_alsa_card(const amyx_card *c)
{
    char hw[16];
    snprintf(hw, sizeof hw, "hw:%d", c->index);
    snd_ctl_t *ctl;
    int err = snd_ctl_open(&ctl, hw, SND_CTL_NONBLOCK);
    if (err < 0) {
        printf("    (cannot open control %s: %s)\n", hw, snd_strerror(err));
        return;
    }
    snd_ctl_card_info_t *ci;
    snd_ctl_card_info_alloca(&ci);
    if (snd_ctl_card_info(ctl, ci) >= 0)
        printf("    name \"%s\", long name \"%s\", driver %s\n", snd_ctl_card_info_get_name(ci),
               snd_ctl_card_info_get_longname(ci), snd_ctl_card_info_get_driver(ci));

    snd_pcm_info_t *pi;
    snd_pcm_info_alloca(&pi);
    int dev = -1;
    while (snd_ctl_pcm_next_device(ctl, &dev) >= 0 && dev >= 0) {
        char dirs[64] = "";
        char name[96] = "";
        unsigned subs[2] = {0, 0};
        for (int s = 0; s < 2; s++) {
            snd_pcm_info_set_device(pi, (unsigned)dev);
            snd_pcm_info_set_subdevice(pi, 0);
            snd_pcm_info_set_stream(pi, s == 0 ? SND_PCM_STREAM_PLAYBACK : SND_PCM_STREAM_CAPTURE);
            if (snd_ctl_pcm_info(ctl, pi) < 0)
                continue;
            subs[s] = snd_pcm_info_get_subdevices_count(pi);
            if (!name[0])
                snprintf(name, sizeof name, "%s", snd_pcm_info_get_name(pi));
            strcat(dirs, s == 0 ? " playback" : " capture");
        }
        printf("    pcm  hw:CARD=%s,DEV=%d \"%s\":%s (subdevices play %u / cap %u)\n", c->id, dev, name, dirs,
               subs[0], subs[1]);
    }

    snd_rawmidi_info_t *ri;
    snd_rawmidi_info_alloca(&ri);
    dev = -1;
    while (snd_ctl_rawmidi_next_device(ctl, &dev) >= 0 && dev >= 0) {
        unsigned nsub[2] = {0, 0};
        for (int s = 0; s < 2; s++) {
            snd_rawmidi_info_set_device(ri, (unsigned)dev);
            snd_rawmidi_info_set_subdevice(ri, 0);
            snd_rawmidi_info_set_stream(ri, s == 0 ? SND_RAWMIDI_STREAM_OUTPUT : SND_RAWMIDI_STREAM_INPUT);
            if (snd_ctl_rawmidi_info(ctl, ri) >= 0)
                nsub[s] = snd_rawmidi_info_get_subdevices_count(ri);
        }
        printf("    midi hw:%d,%d \"%s\": %u out / %u in subdevices\n", c->index, dev,
               nsub[0] || nsub[1] ? snd_rawmidi_info_get_name(ri) : "?", nsub[0], nsub[1]);
        unsigned max = nsub[0] > nsub[1] ? nsub[0] : nsub[1];
        for (unsigned sub = 0; sub < max; sub++) {
            const char *dn[2] = {"", ""};
            char names[2][64] = {"", ""};
            for (int s = 0; s < 2; s++) {
                if (sub >= nsub[s])
                    continue;
                snd_rawmidi_info_set_device(ri, (unsigned)dev);
                snd_rawmidi_info_set_subdevice(ri, (int)sub);
                snd_rawmidi_info_set_stream(ri, s == 0 ? SND_RAWMIDI_STREAM_OUTPUT : SND_RAWMIDI_STREAM_INPUT);
                if (snd_ctl_rawmidi_info(ctl, ri) >= 0) {
                    snprintf(names[s], sizeof names[s], "%s", snd_rawmidi_info_get_subdevice_name(ri));
                    dn[s] = s == 0 ? "out" : "in";
                }
            }
            printf("      sub %u  hw:%d,%d,%u  \"%s\"%s%s%s%s\n", sub, c->index, dev, sub,
                   names[0][0] ? names[0] : names[1], *dn[0] ? " " : "", dn[0], *dn[1] ? " " : "", dn[1]);
        }
    }
    snd_ctl_close(ctl);
}

static void list_sdl(const amyx_card *cards, int ncards)
{
    char err[256];
    printf("\nSDL %d.%d.%d audio (requested driver: alsa; SDL_AUDIO_DRIVER env overrides)\n",
           SDL_VERSIONNUM_MAJOR(SDL_GetVersion()), SDL_VERSIONNUM_MINOR(SDL_GetVersion()),
           SDL_VERSIONNUM_MICRO(SDL_GetVersion()));
    if (!amyx_audio_init(err, sizeof err)) {
        printf("  %s\n", err);
        return;
    }
    printf("  current driver: %s\n", SDL_GetCurrentAudioDriver());
    int nmatch[32][2] = {{0}};
    for (int dir = 0; dir < 2; dir++) {
        int count = 0;
        SDL_AudioDeviceID *ids = dir == 0 ? SDL_GetAudioPlaybackDevices(&count) : SDL_GetAudioRecordingDevices(&count);
        printf("  %s devices (%d):\n", dir == 0 ? "playback" : "recording", count);
        for (int i = 0; ids && i < count; i++) {
            SDL_AudioSpec sp;
            int frames = 0;
            char fmt[64] = "?";
            if (SDL_GetAudioDeviceFormat(ids[i], &sp, &frames))
                snprintf(fmt, sizeof fmt, "%s/%dch/%d Hz, %d frames", SDL_GetAudioFormatName(sp.format), sp.channels,
                         sp.freq, frames);
            const char *name = SDL_GetAudioDeviceName(ids[i]);
            char match[96] = "";
            for (int c = 0; c < ncards; c++)
                if (amyx_audio_name_matches(name, &cards[c])) {
                    snprintf(match, sizeof match, "  <- card %d (%s)%s", cards[c].index, cards[c].id,
                             cards[c].is_amyboard ? " AMYboard" : "");
                    nmatch[c][dir]++;
                }
            printf("    id %-4u \"%s\" [%s]%s\n", ids[i], name ? name : "(null)", fmt, match);
        }
        SDL_free(ids);
    }
    printf("  route enum needs exactly one SDL device named \"<card name>:...\" per direction:\n");
    for (int c = 0; c < ncards; c++) {
        if (!nmatch[c][0] && !nmatch[c][1] && !cards[c].is_amyboard)
            continue;
        bool ok = nmatch[c][0] == 1 && nmatch[c][1] == 1;
        printf("    card %d %-12s \"%s\": %d playback / %d recording match -> route enum %s%s\n", cards[c].index,
               cards[c].id, cards[c].name, nmatch[c][0], nmatch[c][1], ok ? "usable" : "NOT usable",
               cards[c].is_amyboard ? " (AMYboard)" : "");
        if (cards[c].is_amyboard)
            printf("      route hint would set ALSA default to hw:CARD=%s,DEV=0\n", cards[c].id);
    }
    amyx_audio_quit();
}

static int cmd_list(int argc, char **argv)
{
    bool sdl = true, rta = false, rtm = false;
    const char *skip[8];
    int nskip = 0;
    for (int i = 0; i < argc; i++) {
        if (!strcmp(argv[i], "--no-sdl"))
            sdl = false;
        else if (!strcmp(argv[i], "--rtaudio"))
            rta = true;
        else if (!strcmp(argv[i], "--rtmidi"))
            rtm = true;
        else if (!strcmp(argv[i], "--skip-card") && i + 1 < argc && nskip < 8)
            skip[nskip++] = argv[++i];
        else {
            fprintf(stderr, "list: unknown option %s\n", argv[i]);
            return 1;
        }
    }
    amyx_card cards[32];
    int n = amyx_card_list(cards, 32);
    int namy = 0;
    printf("ALSA cards (%d):\n", n);
    for (int i = 0; i < n; i++) {
        const amyx_card *c = &cards[i];
        namy += c->is_amyboard;
        printf("  card %d: id %s%s", c->index, c->id, c->is_amyboard ? "  ** AMYboard **" : "");
        if (c->usb_vid)
            printf("  usb %04x:%04x bcd %04x \"%s\" / \"%s\"%s%s", c->usb_vid, c->usb_pid, c->usb_bcd,
                   c->usb_manufacturer, c->usb_product, c->usb_serial[0] ? " serial " : "", c->usb_serial);
        printf("\n");
        bool skipped = false;
        for (int k = 0; k < nskip; k++)
            skipped |= !strcmp(skip[k], c->id);
        if (skipped)
            printf("    (skipped: --skip-card)\n");
        else
            list_alsa_card(c);
    }
    printf("%d AMYboard card(s) found\n", namy);
    if (sdl)
        list_sdl(cards, n);
    if (rta) {
        printf("\nRtAudio %s devices, API alsa (RtAudio opens each device to probe it; busy ones are skipped):\n",
               amyx_rt_version());
        amyx_rt_list(AMYX_RT_ALSA);
        printf("RtAudio devices, API jack:\n");
        amyx_rt_list(AMYX_RT_JACK);
    }
    if (rtm) {
        printf("\nRtMidi ports (ALSA sequencer):\n");
        amyx_rtmidi_list();
    }
    return namy ? 0 : 3;
}

/* ----------------------------------------------------------------- meter */

typedef struct {
    /* running state (audio thread) */
    double t0;                 /* time of first capture callback */
    uint64_t total_frames;
    int16_t x1[2], x2[2];      /* previous two samples per channel */
    bool have_prev;
    bool armed[2];
    double last_up[2];         /* fractional frame index of last zero up-crossing candidate */
    int holdoff[2];
    double coef[2];            /* 2*cos(w) predictor coefficient, from last window */
    double thresh[2];          /* discontinuity threshold, from last window */
    double hyst[2];
    bool detect[2];
    /* per-window stats */
    int peak[2];
    double sumsq[2];
    uint64_t wframes;
    int crossings[2];
    double first_cross[2], last_cross[2];
    uint64_t disc[2], disc_total[2];
} cap_state;

typedef struct {
    uint64_t total_frames;
    double phase;
    double inc;
    double amp;
    int queued_max;            /* per window, bytes */
    int last_queued;
} play_state;

typedef struct {
    SDL_Mutex *lock;
    cap_state cap;
    play_state play;
    /* Separate buffers: the playback and recording callbacks run concurrently
     * on two SDL device threads. (Sharing one buffer here let the playback
     * callback overwrite capture data with silence mid-analysis.) */
    bool play_rt, rec_rt;
    double last_block, gap_max;        /* capture block arrival times (s); gap_max per window */
    unsigned long in_overflow, out_underflow; /* RtAudio status flags (callbacks) */
    int16_t pbuf[8192];
    int16_t cbuf[8192];
    /* --dump: raw capture, preallocated, written to a wav after the run */
    int16_t *dump;
    uint64_t dump_cap, dump_len; /* frames */
} meter_ctx;

static void gen_play(meter_ctx *m, int16_t *out, int n)
{
    for (int i = 0; i < n; i++) {
        int16_t v = (int16_t)lrint(m->play.amp * sin(m->play.phase));
        m->play.phase += m->play.inc;
        if (m->play.phase > 2 * M_PI)
            m->play.phase -= 2 * M_PI;
        out[2 * i] = out[2 * i + 1] = v;
    }
    SDL_LockMutex(m->lock);
    m->play.total_frames += (uint64_t)n;
    SDL_UnlockMutex(m->lock);
}

static void SDLCALL play_cb(void *ud, SDL_AudioStream *s, int additional, int total)
{
    (void)total;
    meter_ctx *m = ud;
    maybe_rt(&m->play_rt);
    int frames = additional / (int)(sizeof(int16_t) * AMYX_CHANNELS);
    while (frames > 0) {
        int n = frames > 4096 ? 4096 : frames;
        gen_play(m, m->pbuf, n);
        SDL_PutAudioStreamData(s, m->pbuf, n * (int)sizeof(int16_t) * AMYX_CHANNELS);
        frames -= n;
    }
    int q = SDL_GetAudioStreamQueued(s);
    SDL_LockMutex(m->lock);
    m->play.last_queued = q;
    if (q > m->play.queued_max)
        m->play.queued_max = q;
    SDL_UnlockMutex(m->lock);
}

/* Per-sample analysis. Frequency: zero up-crossings with hysteresis, timed by
 * linear interpolation; f = (crossings-1) / (t_last - t_first). Discontinuity:
 * a sine obeys x[n] = 2cos(w) x[n-1] - x[n-2]; residual above `thresh` (1% of
 * last window's peak by default, --disc-thresh; min 8 LSB) counts as one event, then 8 samples hold-off. */
static void analyze(cap_state *c, const int16_t *x, int frames)
{
    for (int i = 0; i < frames; i++) {
        double idx = (double)(c->total_frames + (uint64_t)i);
        for (int ch = 0; ch < AMYX_CHANNELS; ch++) {
            int v = x[i * AMYX_CHANNELS + ch];
            int a = v < 0 ? -v : v;
            if (a > c->peak[ch])
                c->peak[ch] = a;
            c->sumsq[ch] += (double)v * v;
            if (c->have_prev || i > 0) {
                int p = c->x1[ch];
                if (p <= 0 && v > 0)
                    c->last_up[ch] = idx - 1 + (double)(-p) / (double)(v - p);
                if (v < -c->hyst[ch])
                    c->armed[ch] = true;
                else if (c->armed[ch] && v > c->hyst[ch]) {
                    c->armed[ch] = false;
                    if (c->crossings[ch] == 0)
                        c->first_cross[ch] = c->last_up[ch];
                    c->last_cross[ch] = c->last_up[ch];
                    c->crossings[ch]++;
                }
                if (c->detect[ch] && (c->have_prev || i > 1)) {
                    double r = (double)v - c->coef[ch] * c->x1[ch] + c->x2[ch];
                    if (c->holdoff[ch] > 0)
                        c->holdoff[ch]--;
                    else if (fabs(r) > c->thresh[ch]) {
                        c->disc[ch]++;
                        c->disc_total[ch]++;
                        c->holdoff[ch] = 8;
                    }
                }
            }
            c->x2[ch] = c->x1[ch];
            c->x1[ch] = (int16_t)v;
        }
    }
    if (frames >= 2)
        c->have_prev = true;
    c->total_frames += (uint64_t)frames;
    c->wframes += (uint64_t)frames;
}

static double dbfs(double lin)
{
    return lin > 0 ? 20.0 * log10(lin / 32768.0) : -120.0;
}

/* Frequency of the current window from interpolated zero up-crossings. */
static double win_freq(const cap_state *c, int ch)
{
    if (c->crossings[ch] < 3 || c->last_cross[ch] <= c->first_cross[ch])
        return 0;
    return (c->crossings[ch] - 1) * (double)g_rate / (c->last_cross[ch] - c->first_cross[ch]);
}

/* End a window: derive the next window's detector settings from this one
 * (detector only armed for a > -40 dBFS signal at 20 Hz..15 kHz) and reset. */
static void cap_window_end(cap_state *c)
{
    for (int ch = 0; ch < 2; ch++) {
        double f = win_freq(c, ch);
        bool valid = f > 20 && f < 15000 && c->peak[ch] > 328;
        c->detect[ch] = valid;
        if (valid) {
            c->coef[ch] = 2.0 * cos(2 * M_PI * f / g_rate);
            c->thresh[ch] = fmax(8.0, g_disc_frac * c->peak[ch]);
            c->hyst[ch] = fmax(16.0, c->peak[ch] / 8.0);
        }
        c->peak[ch] = 0;
        c->sumsq[ch] = 0;
        c->crossings[ch] = 0;
        c->disc[ch] = 0;
    }
    c->wframes = 0;
}

static void cap_init(cap_state *c)
{
    memset(c, 0, sizeof *c);
    for (int ch = 0; ch < 2; ch++) {
        c->hyst[ch] = 16;
        c->coef[ch] = 2.0 * cos(2 * M_PI * 440.0 / g_rate);
    }
}

/* Offline check of the analyzer: 3 s of 440 Hz at -6 dBFS (R at -20 dBFS),
 * fed in 256-frame blocks, with 64 frames dropped at t=2.5 s. Expect ~440 Hz
 * in every window, no discontinuity in windows 1-2 and exactly one on each
 * channel in window 3. */
static int cmd_selftest(void)
{
    static cap_state c;
    cap_init(&c);
    static int16_t blk[256 * 2];
    double ph = 0, inc = 2 * M_PI * 440.0 / g_rate;
    int fails = 0;
    long n = 0;
    for (int w = 0; w < 3; w++) {
        while (n < (long)(w + 1) * g_rate) {
            int k = 0;
            for (; k < 256 && n < (long)(w + 1) * g_rate; k++, n++) {
                if (n == (long)(2.5 * g_rate))
                    ph += 64 * inc; /* dropout */
                blk[2 * k] = (int16_t)lrint(16422 * sin(ph));
                blk[2 * k + 1] = (int16_t)lrint(3277 * sin(ph));
                ph += inc;
            }
            analyze(&c, blk, k);
        }
        for (int ch = 0; ch < 2; ch++) {
            double f = win_freq(&c, ch);
            unsigned long long want = w == 2 ? 1 : 0;
            bool ok = fabs(f - 440.0) < 0.5 && c.disc[ch] == want;
            printf("window %d %c: f %.2f Hz pk %.1f dBFS disc %llu (want 1 in window 3 only) %s\n", w + 1, ch ? 'R' : 'L', f,
                   dbfs(c.peak[ch]), (unsigned long long)c.disc[ch], ok ? "ok" : "FAIL");
            fails += !ok;
        }
        cap_window_end(&c);
    }
    printf("selftest %s\n", fails ? "FAILED" : "passed");
    return fails ? 1 : 0;
}

static void take_capture(meter_ctx *m, const int16_t *x, int frames)
{
    if (m->dump) {
        uint64_t k = (uint64_t)frames;
        if (k > m->dump_cap - m->dump_len)
            k = m->dump_cap - m->dump_len;
        memcpy(m->dump + m->dump_len * AMYX_CHANNELS, x, (size_t)k * AMYX_CHANNELS * sizeof(int16_t));
        m->dump_len += k;
    }
    double t = now_s();
    SDL_LockMutex(m->lock);
    if (m->cap.t0 == 0)
        m->cap.t0 = t;
    else if (t - m->last_block > m->gap_max)
        m->gap_max = t - m->last_block;
    m->last_block = t;
    analyze(&m->cap, x, frames);
    SDL_UnlockMutex(m->lock);
}

static void SDLCALL rec_cb(void *ud, SDL_AudioStream *s, int additional, int total)
{
    (void)additional;
    (void)total;
    meter_ctx *m = ud;
    maybe_rt(&m->rec_rt);
    for (;;) {
        int got = SDL_GetAudioStreamData(s, m->cbuf, (int)sizeof m->cbuf);
        if (got <= 0)
            break;
        take_capture(m, m->cbuf, got / (int)(sizeof(int16_t) * AMYX_CHANNELS));
    }
}

/* RtAudio duplex callback: one thread, capture and playback of one period. */
static void rt_duplex_cb(void *ud, int16_t *out, const int16_t *in, unsigned frames, unsigned status)
{
    meter_ctx *m = ud;
    if (status & AMYX_RT_INPUT_OVERFLOW)
        m->in_overflow++;
    if (status & AMYX_RT_OUTPUT_UNDERFLOW)
        m->out_underflow++;
    if (in)
        take_capture(m, in, (int)frames);
    if (out)
        gen_play(m, out, (int)frames);
}

static void put_le(FILE *f, uint32_t v, int bytes)
{
    for (int i = 0; i < bytes; i++)
        fputc((int)((v >> (8 * i)) & 0xff), f);
}

static bool write_wav(const char *path, const int16_t *x, uint64_t frames, int rate)
{
    FILE *f = fopen(path, "wb");
    if (!f)
        return false;
    uint32_t data = (uint32_t)(frames * AMYX_CHANNELS * 2);
    fwrite("RIFF", 1, 4, f);
    put_le(f, 36 + data, 4);
    fwrite("WAVEfmt ", 1, 8, f);
    put_le(f, 16, 4);
    put_le(f, 1, 2);
    put_le(f, AMYX_CHANNELS, 2);
    put_le(f, (uint32_t)rate, 4);
    put_le(f, (uint32_t)rate * AMYX_CHANNELS * 2, 4);
    put_le(f, AMYX_CHANNELS * 2, 2);
    put_le(f, 16, 2);
    fwrite("data", 1, 4, f);
    put_le(f, data, 4);
    fwrite(x, 2, (size_t)frames * AMYX_CHANNELS, f); /* host is little-endian */
    return fclose(f) == 0;
}

/* Print scheduling policy/priority of this process's threads (to see what
 * SDL's audio device threads actually run at). Reads /proc/self/task. */
static void print_threads(void)
{
    DIR *d = opendir("/proc/self/task");
    if (!d)
        return;
    struct dirent *e;
    printf("  threads:");
    while ((e = readdir(d))) {
        if (e->d_name[0] == '.')
            continue;
        char path[300], comm[64] = "?", stat[1024];
        snprintf(path, sizeof path, "/proc/self/task/%s/comm", e->d_name);
        FILE *f = fopen(path, "r");
        if (f) {
            if (fgets(comm, sizeof comm, f))
                comm[strcspn(comm, "\n")] = 0;
            fclose(f);
        }
        snprintf(path, sizeof path, "/proc/self/task/%s/stat", e->d_name);
        f = fopen(path, "r");
        if (!f)
            continue;
        size_t n = fread(stat, 1, sizeof stat - 1, f);
        fclose(f);
        stat[n] = 0;
        /* fields after ") ": 3=state ... 19=nice(field 19) 40=rt_priority 41=policy */
        char *p = strrchr(stat, ')');
        long fld[45] = {0};
        int k = 3;
        for (char *t = p ? strtok(p + 2, " ") : NULL; t && k < 45; t = strtok(NULL, " "), k++)
            fld[k] = strtol(t, NULL, 10);
        static const char *pol[] = {"OTHER", "FIFO", "RR", "BATCH", "ISO", "IDLE", "DEADLINE"};
        long po = fld[41];
        printf(" %s[%s %s%ld nice %ld]", comm, e->d_name, po >= 0 && po < 7 ? pol[po] : "?",
               po == 1 || po == 2 ? fld[40] : 0, fld[19]);
    }
    closedir(d);
    printf("\n");
}

typedef enum { BK_SDL, BK_RT_ALSA, BK_RT_JACK } backend_t;

static void print_proc_pcm(int card, bool play, bool cap)
{
    static const char *files[] = {"hw_params", "sw_params", "status"};
    char buf[1024];
    for (int dir = 0; dir < 2; dir++) {
        if (dir == 0 ? !play : !cap)
            continue;
        for (int f = 0; f < 3; f++)
            if (amyx_pcm_proc_compact(card, dir == 0, files[f], buf, sizeof buf))
                printf("  /proc/asound/card%d/pcm0%c/sub0/%-9s %s\n", card, dir == 0 ? 'p' : 'c', files[f], buf);
    }
}

static int cmd_meter(int argc, char **argv)
{
    const char *dump_path = NULL, *jack_match = NULL;
    int seconds = 10, frames = 256, periods = 2;
    double tone_freq = 1000.0, level = -30.0;
    bool tone = false, verbose = false;
    backend_t bk = BK_SDL;
    bool rt_split = false;
    int out_channels = 2;  /* --out-channels: RtAudio playback channels (4 = UAC2 alt 2) */
    amyx_audio_config cfg = {.route = AMYX_ROUTE_AUTO, .playback = true, .capture = true};
    for (int i = 0; i < argc; i++) {
        const char *a = argv[i];
        bool has = i + 1 < argc;
        if (!strcmp(a, "--seconds") && has)
            seconds = atoi(argv[++i]);
        else if (!strcmp(a, "--frames") && has)
            frames = atoi(argv[++i]);
        else if (!strcmp(a, "--periods") && has)
            periods = atoi(argv[++i]);
        else if (!strcmp(a, "--backend") && has) {
            const char *b = argv[++i];
            if (!strcmp(b, "sdl"))
                bk = BK_SDL;
            else if (!strcmp(b, "rtaudio-alsa"))
                bk = BK_RT_ALSA;
            else if (!strcmp(b, "rtaudio-jack"))
                bk = BK_RT_JACK;
            else {
                fprintf(stderr, "meter: bad --backend %s\n", b);
                return 1;
            }
        } else if (!strcmp(a, "--split"))
            rt_split = true;
        else if (!strcmp(a, "--out-channels") && has)
            out_channels = atoi(argv[++i]);
        else if (!strcmp(a, "--jack-match") && has)
            jack_match = argv[++i];
        else if (!strcmp(a, "--device-id") && has)
            cfg.card_sel = argv[++i];
        else if (!strcmp(a, "--route") && has) {
            if (!amyx_route_parse(argv[++i], &cfg.route)) {
                fprintf(stderr, "meter: bad --route %s\n", argv[i]);
                return 1;
            }
        } else if (!strcmp(a, "--tone"))
            tone = true;
        else if (!strcmp(a, "--silence"))
            tone = false;
        else if (!strcmp(a, "--tone-freq") && has)
            tone_freq = atof(argv[++i]);
        else if (!strcmp(a, "--level") && has)
            level = atof(argv[++i]);
        else if (!strcmp(a, "--no-playback"))
            cfg.playback = false;
        else if (!strcmp(a, "--no-capture"))
            cfg.capture = false;
        else if (!strcmp(a, "--rt") && has)
            g_rt_prio = atoi(argv[++i]);
        else if (!strcmp(a, "--dump") && has)
            dump_path = argv[++i];
        else if (!strcmp(a, "--disc-thresh") && has)
            g_disc_frac = atof(argv[++i]) / 100.0;
        else if (!strcmp(a, "--test-rate") && has)
            g_rate = cfg.rate = atoi(argv[++i]);
        else if (!strcmp(a, "-v") || !strcmp(a, "--verbose"))
            verbose = true;
        else {
            fprintf(stderr, "meter: unknown option %s\n", a);
            return 1;
        }
    }
    if (bk == BK_SDL && frames < 384)
        fprintf(stderr, "meter: note: SDL 3.4's ALSA backend xruns below ~384 frames (see README)\n");
    if (level > -12.0) {
        fprintf(stderr, "meter: clamping --level %.1f to -12 dBFS (volume safety)\n", level);
        level = -12.0;
    }
    if (!cfg.playback && !cfg.capture) {
        fprintf(stderr, "meter: nothing to do\n");
        return 1;
    }

    static meter_ctx m;
    memset(&m, 0, sizeof m);
    m.play.inc = 2 * M_PI * tone_freq / g_rate;
    m.play.amp = tone ? 32767.0 * pow(10.0, level / 20.0) : 0.0;
    cap_init(&m.cap);
    if (dump_path) {
        m.dump_cap = (uint64_t)(seconds + 2) * (uint64_t)g_rate;
        m.dump = calloc((size_t)m.dump_cap * AMYX_CHANNELS, sizeof(int16_t));
        if (!m.dump) {
            fprintf(stderr, "meter: out of memory for --dump\n");
            return 1;
        }
    }
    m.lock = SDL_CreateMutex();

    char err[768];
    amyx_audio au;
    memset(&au, 0, sizeof au);
    amyx_rt *rt = NULL;
    amyx_card card;
    bool have_card = false;
    int buffer_frames = frames * periods; /* for the end-of-run rate tolerance */

    if (bk == BK_SDL) {
        cfg.sample_frames = frames;
        cfg.play_cb = play_cb;
        cfg.rec_cb = rec_cb;
        cfg.userdata = &m;
        cfg.verbose = verbose;
        if (!amyx_audio_init(err, sizeof err)) {
            fprintf(stderr, "error: %s\n", err);
            return 2;
        }
        printf("backend sdl: SDL %d.%d.%d, audio driver %s\n", SDL_VERSIONNUM_MAJOR(SDL_GetVersion()),
               SDL_VERSIONNUM_MINOR(SDL_GetVersion()), SDL_VERSIONNUM_MICRO(SDL_GetVersion()),
               SDL_GetCurrentAudioDriver());
        if (!amyx_audio_open(&au, &cfg, err, sizeof err)) {
            fprintf(stderr, "error: %s\n", err);
            amyx_audio_quit();
            return 2;
        }
        have_card = au.have_card;
        card = au.card;
        buffer_frames = 2 * (au.rec_frames > au.play_frames ? au.rec_frames : au.play_frames);
        if (au.have_card)
            printf("card %d (%s), route %s\n", au.card.index, au.card.id, amyx_route_name(au.route_used));
        else
            printf("route %s (TEST ONLY: system default device, no AMYboard checks)\n", amyx_route_name(au.route_used));
        if (au.rec)
            printf("  recording: \"%s\" %s/%dch/%d Hz, device buffer %d frames (requested %d)\n", au.rec_name,
                   SDL_GetAudioFormatName(au.spec.format), au.spec.channels, au.spec.freq, au.rec_frames, frames);
        if (au.play)
            printf("  playback : \"%s\" %s/%dch/%d Hz, device buffer %d frames (requested %d)\n", au.play_name,
                   SDL_GetAudioFormatName(au.spec.format), au.spec.channels, au.spec.freq, au.play_frames, frames);
        if (!amyx_audio_start(&au, err, sizeof err)) {
            fprintf(stderr, "error: %s\n", err);
            amyx_audio_close(&au);
            amyx_audio_quit();
            return 2;
        }
    } else {
        if (cfg.rate && cfg.rate != AMYX_RATE)
            fprintf(stderr, "meter: --test-rate with rtaudio: expecting %d Hz\n", cfg.rate);
        have_card = amyx_card_find(cfg.card_sel, &card);
        if (bk == BK_RT_ALSA && !have_card) {
            fprintf(stderr, "error: no AMYboard found (no ALSA card with id AMYboard* or USB VID %04x); "
                            "use --device-id\n", AMYX_USB_VID);
            return 2;
        }
        amyx_card jcard;
        if (bk == BK_RT_JACK) {
            memset(&jcard, 0, sizeof jcard);
            snprintf(jcard.name, sizeof jcard.name, "%s", jack_match ? jack_match : have_card ? card.name : "");
        }
        amyx_rt_config rc = {
            .api = bk == BK_RT_JACK ? AMYX_RT_JACK : AMYX_RT_ALSA,
            .card = bk == BK_RT_JACK ? (jcard.name[0] ? &jcard : NULL) : &card,
            .rate = (unsigned)g_rate,
            .frames = (unsigned)frames,
            .nbuffers = (unsigned)periods,
            .rt_prio = g_rt_prio,
            .playback = cfg.playback,
            .capture = cfg.capture,
            .split = rt_split,
            .out_channels = (unsigned)out_channels,
            .cb = rt_duplex_cb,
            .userdata = &m,
        };
        amyx_rt_info ri;
        rt = amyx_rt_open(&rc, &ri, err, sizeof err);
        if (!rt) {
            fprintf(stderr, "error: %s\n", err);
            return 2;
        }
        printf("backend rtaudio %s, API %s: \"%s\" S16/2ch/%u Hz, %u frames x %d periods requested, "
               "stream latency %ld frames%s%s\n", amyx_rt_version(), ri.api_name, ri.device_name, ri.rate, ri.frames,
               periods, ri.latency, g_rt_prio > 0 ? ", RTAUDIO_SCHEDULE_REALTIME" : "",
               rt_split ? ", split (2 streams)" : ", duplex (1 stream)");
        if (ri.frames != (unsigned)frames)
            printf("  note: RtAudio adjusted the buffer to %u frames\n", ri.frames);
        buffer_frames = (int)ri.frames * periods;
        if (!amyx_rt_start(rt, err, sizeof err)) {
            fprintf(stderr, "error: %s\n", err);
            amyx_rt_close(rt);
            return 2;
        }
        if (bk == BK_RT_ALSA &&
            ((cfg.playback && !amyx_pcm_check_owner(card.index, true, 500, err, sizeof err)) ||
             (cfg.capture && !amyx_pcm_check_owner(card.index, false, 500, err, sizeof err)))) {
            fprintf(stderr, "error: %s\n", err);
            amyx_rt_close(rt);
            return 2;
        }
        if (bk == BK_RT_JACK)
            have_card = false; /* the card belongs to the sound server; no /proc checks */
    }
    if (tone)
        printf("  playback: tone %.1f Hz at %.1f dBFS\n", tone_freq, level);
    else
        printf("  playback: silence\n");
    SDL_Delay(200); /* let the callbacks run (state RUNNING, --rt applied) */
    if (have_card)
        print_proc_pcm(card.index, cfg.playback, cfg.capture);
    if (verbose)
        print_threads();
    fflush(stdout);

    /* Kernel-side xrun detector: RtAudio sets stop_threshold = boundary, so
     * ALSA never enters XRUN and RtAudio's status flags stay 0. Sample
     * /proc/.../status every 10 ms instead: avail_max (reset by each read)
     * above buffer_size means the playback ran dry / the capture overflowed. */
    bool watch = have_card && bk != BK_RT_JACK;
    long pbuf_sz = watch && cfg.playback ? amyx_pcm_buffer_size(card.index, true) : 0;
    long cbuf_sz = watch && cfg.capture ? amyx_pcm_buffer_size(card.index, false) : 0;
    unsigned long p_xr_total = 0, c_xr_total = 0;
    install_sigint();
    double start = now_s();
    uint64_t prev_play = 0;
    int sec = 0;
    while (!g_stop && sec < seconds) {
        double target = start + sec + 1;
        long p_amax = 0, c_amax = 0, p_dmin = LONG_MAX;
        unsigned long p_xr = 0, c_xr = 0;
        while (!g_stop && now_s() < target) {
            SDL_Delay(10);
            amyx_pcm_status ps;
            if (pbuf_sz && amyx_pcm_status_read(card.index, true, &ps)) {
                if (ps.avail_max > p_amax)
                    p_amax = ps.avail_max;
                if (ps.delay < p_dmin)
                    p_dmin = ps.delay;
                p_xr += ps.avail_max > pbuf_sz || ps.delay < 0;
            }
            if (cbuf_sz && amyx_pcm_status_read(card.index, false, &ps)) {
                if (ps.avail_max > c_amax)
                    c_amax = ps.avail_max;
                c_xr += ps.avail_max > cbuf_sz;
            }
        }
        p_xr_total += p_xr;
        c_xr_total += c_xr;
        sec++;
        SDL_LockMutex(m.lock);
        cap_state c = m.cap;
        play_state p = m.play;
        double gap = m.gap_max;
        unsigned long ov = m.in_overflow, un = m.out_underflow;
        cap_window_end(&m.cap);
        m.play.queued_max = 0;
        m.gap_max = 0;
        SDL_UnlockMutex(m.lock);

        printf("t=%3ds", sec);
        if (cfg.capture) {
            for (int ch = 0; ch < 2; ch++) {
                double rms = c.wframes ? sqrt(c.sumsq[ch] / (double)c.wframes) : 0;
                double f = win_freq(&c, ch);
                printf(" | %c pk %6.1f rms %6.1f dBFS f %7.1f Hz disc %llu", ch ? 'R' : 'L', dbfs(c.peak[ch]),
                       dbfs(rms), f, (unsigned long long)c.disc[ch]);
            }
            double el = c.t0 ? now_s() - c.t0 : 0;
            double exp = el * g_rate;
            double d = (double)c.total_frames - exp;
            printf(" | cap %llu fr (win %llu) exp %.0f d %+.0f (%+.0f ppm) gap %.1f ms",
                   (unsigned long long)c.total_frames, (unsigned long long)c.wframes, exp, d,
                   exp > 0 ? d / exp * 1e6 : 0.0, gap * 1e3);
        }
        if (cfg.playback) {
            printf(" | play %llu fr (win %llu)", (unsigned long long)p.total_frames,
                   (unsigned long long)(p.total_frames - prev_play));
            if (bk == BK_SDL)
                printf(" q %d B max %d B", au.play ? SDL_GetAudioStreamQueued(au.play) : 0, p.queued_max);
            prev_play = p.total_frames;
        }
        if (bk != BK_SDL)
            printf(" | rt-status in-ovf %lu out-unf %lu", ov, un);
        if (pbuf_sz)
            printf(" | kp avail_max %ld/%ld delay_min %ld xr %lu", p_amax, pbuf_sz, p_dmin == LONG_MAX ? 0 : p_dmin, p_xr);
        if (cbuf_sz)
            printf(" | kc avail_max %ld/%ld xr %lu", c_amax, cbuf_sz, c_xr);
        printf("\n");
        fflush(stdout);
    }

    SDL_LockMutex(m.lock);
    cap_state c = m.cap;
    double cap_el = c.t0 ? now_s() - c.t0 : 0;
    SDL_UnlockMutex(m.lock);
    if (have_card) {
        char st[512];
        for (int dir = 0; dir < 2; dir++)
            if ((dir == 0 ? cfg.playback : cfg.capture) &&
                amyx_pcm_proc_compact(card.index, dir == 0, "status", st, sizeof st))
                printf("  end pcm0%c status: %s\n", dir == 0 ? 'p' : 'c', st);
    }
    if (bk == BK_SDL) {
        amyx_audio_close(&au);
        amyx_audio_quit();
    } else
        amyx_rt_close(rt);
    SDL_DestroyMutex(m.lock);

    if (m.dump) {
        if (write_wav(dump_path, m.dump, m.dump_len, g_rate))
            printf("wrote %llu captured frames to %s\n", (unsigned long long)m.dump_len, dump_path);
        else
            fprintf(stderr, "meter: cannot write %s\n", dump_path);
        free(m.dump);
    }
    unsigned long long disc = c.disc_total[0] + c.disc_total[1];
    double exp_frames = cap_el * g_rate;
    printf("summary: captured %llu frames in %.1f s (%+.0f ppm), discontinuities L %llu R %llu",
           (unsigned long long)c.total_frames, cap_el,
           exp_frames > 0 ? ((double)c.total_frames - exp_frames) / exp_frames * 1e6 : 0.0,
           (unsigned long long)c.disc_total[0], (unsigned long long)c.disc_total[1]);
    if (bk != BK_SDL)
        printf(", rt-status in-ovf %lu out-unf %lu", m.in_overflow, m.out_underflow);
    if (watch)
        printf(", kernel xrun samples playback %lu capture %lu", p_xr_total, c_xr_total);
    printf("\n");
    if (cfg.capture && c.total_frames == 0) {
        fprintf(stderr, "error: no capture data received\n");
        return 3;
    }
    if (disc)
        return 4;
    if (p_xr_total || c_xr_total)
        return 6;
    /* Crystal drift between host and device is tens of ppm; beyond 1000 ppm
     * (plus start-up slack of one buffer) means lost or duplicated capture blocks. */
    if (cfg.capture && cap_el >= 2.0 &&
        fabs((double)c.total_frames - exp_frames) > 1e-3 * exp_frames + buffer_frames) {
        fprintf(stderr, "error: captured %llu frames in %.2f s, expected %.0f - overruns or wrong clock\n",
                (unsigned long long)c.total_frames, cap_el, exp_frames);
        return 5;
    }
    return 0;
}

/* ------------------------------------------------------------------ midi */

typedef struct {
    int card, dev, sub, seconds;
    const char *card_sel;
    bool rtmidi;              /* --midi rtmidi: ALSA sequencer via RtMidi */
    const char *port_match;   /* rtmidi port name substring (default: card name) */
    char card_name[96];
} midi_opts;

static int parse_midi_opts(int argc, char **argv, midi_opts *o, int *first_pos)
{
    memset(o, 0, sizeof *o);
    o->seconds = 10;
    *first_pos = argc;
    for (int i = 0; i < argc; i++) {
        bool has = i + 1 < argc;
        if (!strcmp(argv[i], "--device-id") && has)
            o->card_sel = argv[++i];
        else if (!strcmp(argv[i], "--dev") && has)
            o->dev = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--sub") && has)
            o->sub = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--seconds") && has)
            o->seconds = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--midi") && has) {
            const char *m = argv[++i];
            if (!strcmp(m, "rtmidi"))
                o->rtmidi = true;
            else if (strcmp(m, "rawmidi")) {
                fprintf(stderr, "bad --midi %s (rawmidi|rtmidi)\n", m);
                return -1;
            }
        } else if (!strcmp(argv[i], "--port-match") && has)
            o->port_match = argv[++i];
        else if (argv[i][0] == '-' && argv[i][1] == '-') {
            fprintf(stderr, "unknown option %s\n", argv[i]);
            return -1;
        } else {
            *first_pos = i;
            break;
        }
    }
    if (o->rtmidi && o->port_match)
        return 0; /* no ALSA card lookup needed */
    amyx_card c;
    if (!amyx_card_find(o->card_sel, &c)) {
        if (o->card_sel)
            fprintf(stderr, "error: no ALSA card with id/index '%s'\n", o->card_sel);
        else
            fprintf(stderr, "error: no AMYboard found (no ALSA card with id AMYboard* or USB VID %04x)\n", AMYX_USB_VID);
        return -2;
    }
    o->card = c.index;
    snprintf(o->card_name, sizeof o->card_name, "%s", c.name);
    return 0;
}

/* One MIDI port, rawmidi or RtMidi (same calls for midi-mon/midi-send). */
typedef struct {
    amyx_midi raw;
    amyx_rtmidi *rt;
    char desc[200];
} midi_port;

static int port_open(midi_port *p, const midi_opts *o, int dirs)
{
    memset(p, 0, sizeof *p);
    if (o->rtmidi) {
        char err[256];
        char def[104];
        snprintf(def, sizeof def, "%s:", o->card_name); /* sequencer client = card name */
        const char *match = o->port_match ? o->port_match : def;
        p->rt = amyx_rtmidi_open(match, o->sub, dirs, err, sizeof err);
        if (!p->rt) {
            fprintf(stderr, "error: %s\n", err);
            return -1;
        }
        snprintf(p->desc, sizeof p->desc, "rtmidi \"%s\"", amyx_rtmidi_port_name(p->rt));
        return 0;
    }
    int err = amyx_midi_open(&p->raw, o->card, o->dev, o->sub, dirs);
    if (err < 0) {
        fprintf(stderr, "error: open hw:%d,%d,%d: %s\n", o->card, o->dev, o->sub, snd_strerror(err));
        return -1;
    }
    snprintf(p->desc, sizeof p->desc, "rawmidi %s \"%s\"", p->raw.alsa_name, p->raw.sub_name);
    return 0;
}

static long port_poll(midi_port *p, int ms, void (*cb)(void *, const uint8_t *, size_t), void *u)
{
    return p->rt ? amyx_rtmidi_poll(p->rt, ms, cb, u) : amyx_midi_poll(&p->raw, ms, cb, u);
}

static long port_send(midi_port *p, const uint8_t *d, size_t n)
{
    return p->rt ? amyx_rtmidi_send(p->rt, d, n) : amyx_midi_send(&p->raw, d, n, 2000);
}

static void port_close(midi_port *p)
{
    if (p->rt)
        amyx_rtmidi_close(p->rt);
    else
        amyx_midi_close(&p->raw);
}

static void print_rx(void *user, const uint8_t *d, size_t n)
{
    double t0 = *(double *)user;
    printf("%9.3f  ", now_s() - t0);
    for (size_t i = 0; i < n; i++)
        printf("%02x ", d[i]);
    printf("\n");
    fflush(stdout);
}

static int cmd_midi_mon(int argc, char **argv)
{
    midi_opts o;
    int pos;
    int r = parse_midi_opts(argc, argv, &o, &pos);
    if (r < 0)
        return r == -1 ? 1 : 2;
    midi_port m;
    if (port_open(&m, &o, AMYX_MIDI_IN) < 0)
        return 2;
    printf("monitoring %s for %d s (Ctrl-C stops)\n", m.desc, o.seconds);
    fflush(stdout);
    install_sigint();
    double t0 = now_s();
    long total = 0;
    while (!g_stop && now_s() - t0 < o.seconds) {
        long n = port_poll(&m, 100, print_rx, &t0);
        if (n < 0) {
            fprintf(stderr, "error: read failed (%ld)\n", n);
            port_close(&m);
            return 2;
        }
        total += n;
    }
    port_close(&m);
    printf("%ld bytes received\n", total);
    return 0;
}

static int hexval(int c)
{
    if (c >= '0' && c <= '9')
        return c - '0';
    if (c >= 'a' && c <= 'f')
        return c - 'a' + 10;
    if (c >= 'A' && c <= 'F')
        return c - 'A' + 10;
    return -1;
}

static int cmd_midi_send(int argc, char **argv)
{
    midi_opts o;
    int pos;
    int r = parse_midi_opts(argc, argv, &o, &pos);
    if (r < 0)
        return r == -1 ? 1 : 2;
    uint8_t buf[4096];
    size_t n = 0;
    for (int i = pos; i < argc; i++) {
        const char *s = argv[i];
        if (s[0] == '0' && (s[1] == 'x' || s[1] == 'X'))
            s += 2;
        int hi = -1;
        for (; *s; s++) {
            if (*s == ' ' || *s == ',' || *s == ':')
                continue;
            int v = hexval(*s);
            if (v < 0 || n >= sizeof buf) {
                fprintf(stderr, "error: bad hex argument '%s'\n", argv[i]);
                return 1;
            }
            if (hi < 0)
                hi = v;
            else {
                buf[n++] = (uint8_t)(hi << 4 | v);
                hi = -1;
            }
        }
        if (hi >= 0) {
            fprintf(stderr, "error: odd number of hex digits in '%s'\n", argv[i]);
            return 1;
        }
    }
    if (!n) {
        fprintf(stderr, "midi-send: no bytes given\n");
        return 1;
    }
    midi_port m;
    if (port_open(&m, &o, AMYX_MIDI_OUT) < 0)
        return 2;
    long w = port_send(&m, buf, n);
    if (w < 0) {
        fprintf(stderr, "error: write %s failed (%ld)\n", m.desc, w);
        port_close(&m);
        return 2;
    }
    printf("sent %ld bytes to %s\n", w, m.desc);
    port_close(&m);
    return 0;
}

/* ------------------------------------------------------------------ main */

static void usage(void)
{
    fprintf(stderr,
            "usage:\n"
            "  amyx-test list      [--no-sdl] [--skip-card ID] [--rtaudio] [--rtmidi]\n"
            "  amyx-test meter     [--backend sdl|rtaudio-alsa|rtaudio-jack] [--seconds N] [--frames N]\n"
            "                      [--periods N] [--split] [--out-channels 2|4] [--jack-match STR] [--device-id ID]\n"
            "                      [--route auto|enum|hint|sysdefault] [--tone|--silence]\n"
            "                      [--tone-freq HZ] [--level DBFS] [--no-playback] [--no-capture]\n"
            "                      [--disc-thresh PCT] [--dump FILE.wav] [--rt PRIO] [-v]\n"
            "                      [--test-rate HZ]   (testing on non-AMYboard cards only)\n"
            "  amyx-test midi-mon  [--midi rawmidi|rtmidi] [--device-id ID] [--dev D] [--sub N]\n"
            "                      [--port-match STR] [--seconds N]\n"
            "  amyx-test midi-send [--midi rawmidi|rtmidi] [--device-id ID] [--dev D] [--sub N]\n"
            "                      [--port-match STR] HEX...\n"
            "  amyx-test selftest  (offline check of the meter's analyzer)\n");
}

int main(int argc, char **argv)
{
    if (argc < 2) {
        usage();
        return 1;
    }
    const char *cmd = argv[1];
    if (!strcmp(cmd, "list"))
        return cmd_list(argc - 2, argv + 2);
    if (!strcmp(cmd, "meter"))
        return cmd_meter(argc - 2, argv + 2);
    if (!strcmp(cmd, "midi-mon"))
        return cmd_midi_mon(argc - 2, argv + 2);
    if (!strcmp(cmd, "selftest"))
        return cmd_selftest();
    if (!strcmp(cmd, "midi-send"))
        return cmd_midi_send(argc - 2, argv + 2);
    usage();
    return 1;
}
