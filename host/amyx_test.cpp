// amyx-test -- test and control tool for amyx (the AMYboard with the amyx firmware), a thin client of libamyx
// (docs/plan.md §4.2, docs/usb_interface.md). Run without arguments for usage.
#include <amyx/amyx.hpp>

#include "amyx_card.h"
#include "amyx_rtaudio.h"
#ifdef AMYX_WITH_SDL
#include "amyx_audio.h"
#endif

#include <alsa/asoundlib.h>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <csignal>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <dirent.h>
#include <iostream>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <time.h>
#include <vector>
#include <unistd.h>

using namespace std::chrono_literals;

// ------------------------------------------------------------------------------------- util

static volatile sig_atomic_t g_stop;
static void on_sig(int) { g_stop = 1; }
static void install_sigint()
{
    struct sigaction sa;
    memset(&sa, 0, sizeof sa);
    sa.sa_handler = on_sig;
    sigaction(SIGINT, &sa, nullptr);
    sigaction(SIGTERM, &sa, nullptr);
}

static double now_s()
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec + ts.tv_nsec * 1e-9;
}

static double dbfs(double lin) { return lin > 0 ? 20.0 * log10(lin / 32768.0) : -120.0; }

// Options: "--key value" / "--flag"; everything else is positional.
struct Args {
    std::vector<std::string> pos;
    std::vector<std::pair<std::string, std::string>> opt;   // value "" for flags
    std::vector<std::string> used;
    Args(int argc, char **argv, const std::vector<std::string> &flags)
    {
        for (int i = 0; i < argc; i++) {
            std::string a = argv[i];
            if (a.size() > 2 && a.compare(0, 2, "--") == 0) {
                std::string k = a.substr(2);
                size_t eq = k.find('=');
                if (eq != std::string::npos)
                    opt.emplace_back(k.substr(0, eq), k.substr(eq + 1));
                else if (std::find(flags.begin(), flags.end(), k) != flags.end() || i + 1 >= argc)
                    opt.emplace_back(k, "");
                else
                    opt.emplace_back(k, argv[++i]);
            } else if (a == "-v") {
                opt.emplace_back("verbose", "");
            } else {
                pos.push_back(a);
            }
        }
    }
    bool has(const std::string &k)
    {
        for (auto &e : opt)
            if (e.first == k) {
                used.push_back(k);
                return true;
            }
        return false;
    }
    std::string get(const std::string &k, const std::string &def = "")
    {
        for (auto &e : opt)
            if (e.first == k) {
                used.push_back(k);
                return e.second;
            }
        return def;
    }
    int geti(const std::string &k, int def) { std::string v = get(k); return v.empty() ? def : atoi(v.c_str()); }
    double getd(const std::string &k, double def) { std::string v = get(k); return v.empty() ? def : atof(v.c_str()); }
    // unknown options are an error (call after all get/has)
    bool check(const char *cmd)
    {
        for (auto &e : opt)
            if (std::find(used.begin(), used.end(), e.first) == used.end()) {
                fprintf(stderr, "%s: unknown option --%s\n", cmd, e.first.c_str());
                return false;
            }
        return true;
    }
};

// Common: --board SEL, --midi auto|seq|rawmidi, --timeout MS
// the board's sample rate (44100, or 48000 with the 48 kHz firmware): set when a board is
// selected (Board::rate from stream0), refined from the opened stream (AudioInfo::rate)
static unsigned g_rate = amyx::kSampleRate;

struct Common {
    std::string board;
    amyx::MidiApi midi = amyx::MidiApi::Auto;
    int timeout_ms = 1000;
    bool ok = true;
    explicit Common(Args &a)
    {
        board = a.get("board", a.get("device-id"));
        std::string m = a.get("midi", "auto");
        if (m == "auto") midi = amyx::MidiApi::Auto;
        else if (m == "seq" || m == "rtmidi") midi = amyx::MidiApi::Seq;
        else if (m == "rawmidi") midi = amyx::MidiApi::RawMidi;
        else {
            fprintf(stderr, "--midi auto|seq|rawmidi\n");
            ok = false;
        }
        timeout_ms = a.geti("timeout", 1000);
    }
    amyx::Board find() const
    {
        auto b = amyx::find_board(board);
        if (!b)
            throw amyx::Error(board.empty() ? "no AMYboard found (USB caf0, ALSA card AMYboard*)"
                                            : "no AMYboard matching '" + board + "'");
        if (b->rate)
            g_rate = b->rate;
        return *b;
    }
};

// A board with its Synth port open and a Control client on it.
struct Session {
    amyx::Board board;
    amyx::MidiPort synth;
    std::unique_ptr<amyx::Control> ctl;
    explicit Session(const Common &c)
    {
        board = c.find();
        synth.open(board, amyx::Role::Synth, c.midi);
        ctl = std::make_unique<amyx::Control>(synth);
        ctl->timeout = std::chrono::milliseconds(c.timeout_ms);
    }
};

static void print_kv(const amyx::KeyValues &kv, const char *indent = "  ")
{
    for (auto &e : kv)
        printf("%s%-14s %s\n", indent, e.first.c_str(), e.second.c_str());
}

// ------------------------------------------------------------------------------------- list

static void list_alsa_card(int index, const char *id)
{
    char hw[16];
    snprintf(hw, sizeof hw, "hw:%d", index);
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
        std::string dirs;
        for (int s = 0; s < 2; s++) {
            snd_pcm_info_set_device(pi, (unsigned)dev);
            snd_pcm_info_set_subdevice(pi, 0);
            snd_pcm_info_set_stream(pi, s == 0 ? SND_PCM_STREAM_PLAYBACK : SND_PCM_STREAM_CAPTURE);
            if (snd_ctl_pcm_info(ctl, pi) >= 0)
                dirs += s == 0 ? " playback" : " capture";
        }
        printf("    pcm  hw:CARD=%s,DEV=%d:%s\n", id, dev, dirs.c_str());
    }
    dev = -1;
    while (snd_ctl_rawmidi_next_device(ctl, &dev) >= 0 && dev >= 0)
        printf("    midi hw:%d,%d\n", index, dev);
    snd_ctl_close(ctl);
}

static int cmd_list(Args &a)
{
    Common c(a);
    // --no-sdl (Phase 0 option, used by phone/bringup-check.sh): read-only listing, so no query
    bool no_sdl = a.has("no-sdl");
    bool all = a.has("all"), query = !a.has("no-query") && !no_sdl, rta = a.has("rtaudio");
    if (!a.check("list") || !c.ok)
        return 1;
    if (all) {
        amyx_card cards[32];
        int n = amyx_card_list(cards, 32);
        printf("ALSA cards (%d):\n", n);
        for (int i = 0; i < n; i++) {
            printf("  card %d: id %s%s\n", cards[i].index, cards[i].id, cards[i].is_amyboard ? "  ** AMYboard **" : "");
            list_alsa_card(cards[i].index, cards[i].id);
        }
        printf("\n");
    }
    std::vector<amyx::Board> boards = amyx::discover();
    printf("%zu AMYboard(s)\n", boards.size());
    for (auto &b : boards) {
        printf("card %d  id %s  serial %s  usb %04x:%04x bcd %04x at %s  \"%s\" / \"%s\"%s\n", b.card, b.id.c_str(),
               b.serial.c_str(), b.vid, b.pid, b.bcd, b.usb_path.c_str(), b.usb_manufacturer.c_str(),
               b.usb_product.c_str(), b.expander ? "  [expander]" : "  [default firmware]");
        printf("  pcm  %s  playback %s (max %u ch)  capture %s (max %u ch)  rate %s\n", b.pcm_name().c_str(),
               b.pcm_playback ? "yes" : "no", b.max_out_channels, b.pcm_capture ? "yes" : "no", b.max_in_channels,
               b.rate ? (std::to_string(b.rate) + " Hz").c_str() : "?");
        for (auto &p : b.midi) {
            char seq[32] = "no sequencer";
            if (p.seq_client >= 0)
                snprintf(seq, sizeof seq, "seq %d:%d", p.seq_client, p.seq_port);
            printf("  midi %-5s %-9s %-12s \"%s\"\n", amyx::role_name(p.role), p.rawmidi_name().c_str(), seq,
                   p.name.c_str());
        }
        if (query && b.expander && !b.midi.empty()) {
            try {
                amyx::MidiPort synth;
                synth.open(b, amyx::Role::Synth, c.midi);
                amyx::Control ctl(synth);
                ctl.timeout = 500ms;
                amyx::BoardInfo i = ctl.info();
                amyx::AudioSettings s = ctl.audio();
                printf("  firmware %s (%s), %s, partition %s, AMY block %d x %d DMA, %d cables%s\n", i.firmware.c_str(),
                       i.date.c_str(), i.mode.c_str(), i.partition.c_str(), i.block, i.dma_blocks, i.cables,
                       i.rate ? (", " + std::to_string(i.rate) + " Hz").c_str() : "");
                printf("  audio mix=%s ch34=%s source=%s prefill=%u in_target=%u alt %u/%u   (control via %s)\n",
                       s.mix.c_str(), s.ch34.c_str(), s.source.c_str(), s.prefill, s.in_target, s.alt_out, s.alt_in,
                       synth.description().c_str());
            } catch (const amyx::Error &e) {
                printf("  control: %s\n", e.what());
            }
        }
    }
    if (rta) {
        printf("\nRtAudio %s devices, API alsa (busy ones are not listed):\n", amyx_rt_version());
        amyx_rt_list(AMYX_RT_ALSA);
        printf("RtAudio devices, API jack:\n");
        amyx_rt_list(AMYX_RT_JACK);
    }
    return boards.empty() ? 3 : 0;
}

// ------------------------------------------------------------------- info/stats/audio/cv/reboot

static int cmd_info(Args &a)
{
    Common c(a);
    if (!a.check("info") || !c.ok)
        return 1;
    Session s(c);
    amyx::BoardInfo i = s.ctl->info();
    printf("board card %d id %s serial %s (%s)\n", s.board.card, s.board.id.c_str(), s.board.serial.c_str(),
           s.synth.description().c_str());
    print_kv(i.raw);
    return 0;
}

static void print_stats(const amyx::BoardStats &st)
{
    printf("  alt out/in      %u/%u\n", st.alt_out, st.alt_in);
    printf("  out ring        %lu-%lu frames  under %lu  over %lu\n", st.out_ring_min, st.out_ring_max, st.out_under,
           st.out_over);
    printf("  in ring         %lu-%lu frames  under %lu  over %lu  corr %+ld ppm\n", st.in_ring_min, st.in_ring_max,
           st.in_under, st.in_over, st.corr_ppm);
    printf("  midi rx         synth %lu  din %lu  cv %lu (USB packets)\n", st.rx[0], st.rx[1], st.rx[2]);
    printf("  midi tx         synth %lu  din %lu  cv %lu\n", st.tx[0], st.tx[1], st.tx[2]);
    printf("  din bytes       rx %lu  tx %lu    dropped synth %lu  tx %lu\n", st.din_rx, st.din_tx, st.drop_synth,
           st.drop_tx);
}

static int cmd_stats(Args &a)
{
    Common c(a);
    bool reset = a.has("reset"), raw = a.has("raw"), cv = a.has("cv");
    if (!a.check("stats") || !c.ok)
        return 1;
    Session s(c);
    amyx::BoardStats st = s.ctl->stats(reset);
    if (raw)
        print_kv(st.raw);
    else
        print_stats(st);
    if (cv) {
        printf("  cv engine:\n");
        print_kv(s.ctl->cv_stats().raw, "    ");
    }
    if (reset)
        printf("  (counters reset)\n");
    return 0;
}

static void print_audio(const amyx::AudioSettings &x)
{
    printf("  mix=%s ch34=%s source=%s prefill=%u in_target=%u (alt %u/%u)\n", x.mix.c_str(), x.ch34.c_str(),
           x.source.c_str(), x.prefill, x.in_target, x.alt_out, x.alt_in);
}

static int cmd_audio(Args &a)
{
    Common c(a);
    if (!a.check("audio") || !c.ok)
        return 1;
    std::string sub = a.pos.size() > 1 ? a.pos[1] : "get";
    Session s(c);
    if (sub == "get") {
        print_audio(s.ctl->audio());
        return 0;
    }
    if (sub == "set" && a.pos.size() > 2) {
        std::string kv;
        for (size_t i = 2; i < a.pos.size(); i++)
            kv += (kv.empty() ? "" : ";") + a.pos[i];
        print_audio(s.ctl->audio_set(kv));
        return 0;
    }
    fprintf(stderr, "audio get | audio set k=v... (mix=usb+amy|usb_only|amy_only ch34=amy|dry|off "
                    "source=adc|loopback|sine prefill=N in_target=N)\n");
    return 1;
}

// CV-in readings from the CV port's MIDI (as the CV-in mapping sends them), decoded to volts.
struct CvInDecoder {
    amyx::CvConfig cfg;
    std::mutex mtx;
    double volts[2] = {NAN, NAN};
    std::string last[2];
    int msb[2] = {-1, -1};
    unsigned long count[2] = {0, 0};

    static double num(const amyx::KeyValues &kv, const char *k, double d)
    {
        auto it = kv.find(k);
        return it == kv.end() ? d : atof(it->second.c_str());
    }
    void on(const uint8_t *m, size_t n)
    {
        if (n < 2 || m[0] >= 0xF0)
            return;
        int st = m[0] & 0xF0, ch = (m[0] & 0x0F) + 1;
        std::lock_guard<std::mutex> l(mtx);
        for (int i = 0; i < 2; i++) {
            const amyx::KeyValues &kv = cfg.in[i];
            std::string mode = cfg.in_mode(i);
            if (mode.empty() || mode == "off" || (int)num(kv, "ch", 1) != ch)
                continue;
            double lo = num(kv, "lo", -5), hi = num(kv, "hi", 5);
            int ccn = (int)num(kv, "cc", 74);
            bool cc14 = num(kv, "cc14", 0) != 0;
            char buf[64] = "";
            if (mode == "cc" && st == 0xB0 && n >= 3) {
                if (cc14 && m[1] == ccn) {
                    msb[i] = m[2];
                    continue;
                }
                if (cc14 && m[1] == ccn + 32 && msb[i] >= 0)
                    volts[i] = lo + (hi - lo) * ((msb[i] << 7) | m[2]) / 16383.0;
                else if (!cc14 && m[1] == ccn)
                    volts[i] = lo + (hi - lo) * m[2] / 127.0;
                else
                    continue;
                snprintf(buf, sizeof buf, "cc%d", ccn);
            } else if (mode == "pitchbend" && st == 0xE0 && n >= 3) {
                int v = (m[2] << 7) | m[1];
                volts[i] = -5.0 + 10.0 * v / 16383.0;   // the firmware maps pitchbend to a fixed -5..+5 V
                snprintf(buf, sizeof buf, "pb %d", v - 8192);
            } else if ((mode == "note" || mode == "gate") && (st == 0x90 || st == 0x80) && n >= 3) {
                bool on = st == 0x90 && m[2] > 0;
                if (mode == "note")
                    volts[i] = (m[1] - num(kv, "ref", 60)) / 12.0;
                snprintf(buf, sizeof buf, "note %s %d", on ? "on" : "off", m[1]);
            } else {
                continue;
            }
            last[i] = buf;
            count[i]++;
        }
    }
};

static int cmd_cv(Args &a)
{
    Common c(a);
    bool save = a.has("save"), raw = a.has("raw");
    int seconds = a.geti("seconds", 3);
    if (!a.check("cv") || !c.ok)
        return 1;
    std::string sub = a.pos.size() > 1 ? a.pos[1] : "show";
    Session s(c);
    auto &ctl = *s.ctl;
    if (sub == "show") {
        amyx::CvConfig cfg = ctl.cv_config();
        for (int i = 0; i < 2; i++) {
            printf("  out%d  %-10s", i + 1, cfg.out_src(i).c_str());
            for (auto &e : cfg.out[i])
                if (e.first != "src")
                    printf(" %s=%s", e.first.c_str(), e.second.c_str());
            printf("\n");
        }
        for (int i = 0; i < 2; i++) {
            printf("  in%d   %-10s", i + 1, cfg.in_mode(i).c_str());
            for (auto &e : cfg.in[i])
                if (e.first != "mode")
                    printf(" %s=%s", e.first.c_str(), e.second.c_str());
            printf("\n");
        }
        if (raw)
            printf("  %s\n", cfg.text.c_str());
        return 0;
    }
    if (sub == "set" && a.pos.size() > 2) {
        std::string t;
        for (size_t i = 2; i < a.pos.size(); i++)
            t += (t.empty() ? "" : ";") + a.pos[i];
        ctl.cv_set(t);
        printf("  ok\n");
        if (save) {
            ctl.cv_save();
            printf("  saved to NVS\n");
        }
        return 0;
    }
    if (sub == "save") {
        ctl.cv_save();
        printf("  saved to NVS\n");
        return 0;
    }
    if (sub == "stats") {
        print_kv(ctl.cv_stats().raw);
        return 0;
    }
    if (sub == "ref" && a.pos.size() == 4) {
        ctl.cv_ref(atoi(a.pos[2].c_str()), atof(a.pos[3].c_str()));
        printf("  CV out %d: nominal %s V (uncalibrated)\n", atoi(a.pos[2].c_str()) + 1, a.pos[3].c_str());
        return 0;
    }
    if (sub == "calibrate" && (a.pos.size() == 3 || a.pos.size() == 5)) {
        int ch = atoi(a.pos[2].c_str());
        double lo, hi;
        if (a.pos.size() == 5) {
            lo = atof(a.pos[3].c_str());
            hi = atof(a.pos[4].c_str());
        } else {
            // interactive: the board outputs the nominal references, the user types the meter readings
            auto ask = [&](double nominal) {
                ctl.cv_ref(ch, nominal);
                printf("CV out %d now outputs nominal %+.1f V. Measured volts: ", ch + 1, nominal);
                fflush(stdout);
                std::string line;
                if (!std::getline(std::cin, line) || line.empty())
                    throw amyx::Error("calibration aborted");
                return atof(line.c_str());
            };
            lo = ask(-5.0);
            hi = ask(5.0);
        }
        printf("  %s\n", ctl.cv_calibrate(ch, lo, hi).c_str());
        if (save) {
            ctl.cv_save();
            printf("  saved to NVS\n");
        }
        return 0;
    }
    auto print_cal = [](const amyx::CvCalibration &k) {
        for (int i = 0; i < 4; i++) {
            const amyx::CvCalibration::Entry &e = i < 2 ? k.out[i] : k.in[i - 2];
            printf("  %s %d  gain %.6f  offset %+.6f V  %s\n", i < 2 ? "out" : "in ", i % 2 + 1, e.gain, e.offset,
                   e.valid ? "calibrated" : "nominal");
        }
    };
    if (sub == "cal") {
        print_cal(ctl.cv_calibration());
        return 0;
    }
    if (sub == "cal-clear" && a.pos.size() == 4 && (a.pos[2] == "out" || a.pos[2] == "in")) {
        print_cal(ctl.cv_calibration_clear(a.pos[2] == "out", atoi(a.pos[3].c_str())));
        if (save) {
            ctl.cv_save();
            printf("  saved to NVS\n");
        }
        return 0;
    }
    if (sub == "calibrate-in" && a.pos.size() >= 3) {
        std::string how = a.pos[2];
        if (how == "auto") {
            int mask = a.pos.size() > 3 ? 1 << atoi(a.pos[3].c_str()) : 3;
            printf("  CV out N -> CV in N loop cables: driving -4 V / +5 V ...\n");
            print_cal(ctl.cv_calibrate_in_auto(mask));
        } else if (how == "point" && a.pos.size() == 6) {
            printf("  %s\n", ctl.cv_calibrate_in_point(atoi(a.pos[3].c_str()), atoi(a.pos[4].c_str()),
                                                       atof(a.pos[5].c_str())).c_str());
        } else if (how == "manual" && a.pos.size() == 4) {
            int ch = atoi(a.pos[3].c_str());
            for (int pt = 0; pt < 2; pt++) {
                printf("Apply a %s known voltage (<= +6.3 V) to CV in %d, then type it: ", pt ? "high" : "low", ch + 1);
                fflush(stdout);
                std::string line;
                if (!std::getline(std::cin, line) || line.empty())
                    throw amyx::Error("calibration aborted");
                printf("  %s\n", ctl.cv_calibrate_in_point(ch, pt, atof(line.c_str())).c_str());
            }
        } else {
            fprintf(stderr, "cv calibrate-in auto [<ch>] | manual <ch> | point <ch> <0|1> <volts>  [--save]\n");
            return 1;
        }
        if (save) {
            ctl.cv_save();
            printf("  saved to NVS\n");
        }
        return 0;
    }
    if (sub == "read") {
        // CV in values as the CV-in mapping sends them on the CV port
        CvInDecoder dec;
        dec.cfg = ctl.cv_config();
        amyx::MidiPort cv;
        cv.open(s.board, amyx::Role::Cv, c.midi, true, false);
        cv.add_listener([&dec](const uint8_t *m, size_t n) { dec.on(m, n); });
        install_sigint();
        for (int t = 0; t < seconds * 4 && !g_stop; t++) {
            std::this_thread::sleep_for(250ms);
            std::lock_guard<std::mutex> l(dec.mtx);
            printf("  in1 (%s) %+8.4f V %-14s n=%lu | in2 (%s) %+8.4f V %-14s n=%lu\n", dec.cfg.in_mode(0).c_str(),
                   dec.volts[0], dec.last[0].c_str(), dec.count[0], dec.cfg.in_mode(1).c_str(), dec.volts[1],
                   dec.last[1].c_str(), dec.count[1]);
        }
        return 0;
    }
    fprintf(stderr, "cv show | cv set \"<text>\" [--save] | cv save | cv stats | cv ref <ch> <volts> |\n"
                    "cv calibrate <ch> [<m_lo> <m_hi>] [--save] | cv cal | cv cal-clear out|in <ch> [--save] |\n"
                    "cv calibrate-in auto [<ch>] | manual <ch> | point <ch> <0|1> <volts> [--save] |\n"
                    "cv read [--seconds N]   (ch: 0 = CV 1, 1 = CV 2)\n");
    return 1;
}

// DSP slot host (native firmware): SysEx 'D'
static void print_dsp_status(const amyx::DspStatus &st)
{
    for (auto &s : st.slots) {
        if (!s.loaded) {
            printf("  slot %d  -\n", s.index);
            continue;
        }
        printf("  slot %d  %-12s %-8s core %d %s %-8s%s%s%s  est %5.2f%%  mean %5.2f%%  max %5.2f%%  over %lu  miss %lu  auto %lu\n",
               s.index, s.plugin.c_str(), s.category.c_str(), s.core, s.mode.c_str(), s.state.c_str(),
               s.bypass ? " bypass" : "", s.auto_bypassed ? " AUTO-BYPASSED" : "", s.forward ? (s.mpe == 1 ? " fwd mpe" : " fwd") : "", s.est,
               s.mean, s.max, s.overruns, s.misses, s.auto_count);
        auto f = [&](const char *k) { auto it = s.raw.find(k); return it == s.raw.end() ? std::string() : it->second; };
        if (!f("swap_blocks").empty() && f("swap_blocks") != "0")   // API v4 background preparation
            printf("          background %s  swap_blocks %s  calls %s  mean %s  max %s cycles  swaps %s  late %s\n",
                   f("bg").c_str(), f("swap_blocks").c_str(), f("bg_calls").c_str(), f("bg_mean").c_str(), f("bg_max").c_str(),
                   f("swaps").c_str(), f("late").c_str());
        if (!s.split.empty())   // voice-parallel split (4i): est = core 1's share
            printf("          split %s  est0 %.2f%%  core-0 parts %.2f%%  wait %.2f%%  part_late %lu  steals %lu  split_off %lu\n",
                   s.split.c_str(), s.est0, s.c0, s.wait, s.part_late, s.steals, s.split_off);
    }
    printf("  inline %.2f%% (max %.2f%%)  worker %.2f%% (max %.2f%%)  worker misses %lu  overrun blocks %lu  cap=%s  bend=%g\n",
           st.total, st.total_max, st.worker, st.worker_max, st.worker_misses, st.overrun_blocks, st.capture.c_str(),
           st.bend_range);
}

static int cmd_dsp(Args &a)
{
    Common c(a);
    int core = a.geti("core", -1);   // -1: the plugin's profile
    bool par = a.has("parallel"), fwd = a.has("fwd"), reset = a.has("reset"), meas = a.has("measure"), mpe = a.has("mpe");
    std::string out_opt = a.get("out", "capture.wav");   // dsp capture
    int timeout_s = a.geti("timeout", 0);               // dsp raw / capture
    if (!a.check("dsp") || !c.ok)
        return 1;
    std::string sub = a.pos.size() > 1 ? a.pos[1] : "status";
    auto arg = [&](size_t i) { return a.pos.size() > i ? a.pos[i] : std::string(); };
    auto onoff = [](const std::string &v) { return v == "on" || v == "1" || v == "true"; };
    Session s(c);
    auto &ctl = *s.ctl;
    if (sub == "list") {
        amyx::KeyValues sum = ctl.dsp_summary();
        printf("  %s slots, block %s frames, budget %s cycles/block; arenas: mem %s B (%s, largest free %s), "
               "fast_mem %s B (largest free %s)\n",
               sum["slots"].c_str(), sum["block"].c_str(), sum["budget"].c_str(), sum["mem"].c_str(),
               sum["psram"] == "1" ? "PSRAM" : "internal", sum["mem_free"].c_str(), sum["fast"].c_str(),
               sum["fast_free"].c_str());
        for (auto &n : ctl.dsp_plugins()) {
            amyx::DspPluginInfo p = ctl.dsp_plugin(n);
            printf("  %-14s %-9s %-8s %-6s %s\n", p.name.c_str(), p.category.c_str(), p.version.c_str(),
                   p.license.c_str(), p.description.c_str());
        }
        return 0;
    }
    if (sub == "info" && a.pos.size() == 3) {
        amyx::DspPluginInfo p = ctl.dsp_plugin(arg(2));
        printf("  %s %s (%s, %s, API %u): %s\n  events: %s\n", p.name.c_str(), p.version.c_str(), p.category.c_str(),
               p.license.c_str(), p.api, p.description.c_str(), p.events.empty() ? "-" : p.events.c_str());
        for (size_t i = 0; i < p.params.size(); i++) {
            auto &q = p.params[i];
            char cur[40] = "";
            if (q.has_value) snprintf(cur, sizeof cur, " = %g", q.value);
            printf("  p%-2zu %-16s %-6s %g .. %g (default %g)%s%s%s%s%s%s%s\n", i, q.name.c_str(), q.unit.c_str(), q.min, q.max,
                   q.def, q.flags & 1 ? " log" : "", q.flags & 2 ? " stepped" : "", q.output ? " out" : "",
                   q.group.empty() ? "" : " [", q.group.c_str(), q.group.empty() ? "" : "]", cur);
            if (!q.label.empty() || !q.points.empty()) {   // API v8 param_info
                printf("       \"%s\"%s%s%s", q.label.c_str(), q.short_label.empty() ? "" : " (short \"",
                       q.short_label.c_str(), q.short_label.empty() ? "" : "\")");
                for (auto &pt : q.points)
                    printf(" %g=%s", pt.first, pt.second.c_str());
                printf("\n");
            }
        }
        for (size_t i = 0; i < p.presets.size(); i++)
            printf("  preset %zu: %s\n", i, p.presets[i].c_str());
        return 0;
    }
    if (sub == "status") {
        print_dsp_status(ctl.dsp_status());
        return 0;
    }
    if (sub == "capture" && a.pos.size() >= 4) {   // dsp capture <plugin> <blocks> [tokens] --out f.wav: D T cap=1 + reads
        std::string t = "T " + arg(2) + " " + arg(3) + " cap=1";
        for (size_t i = 4; i < a.pos.size(); i++)
            t += " " + a.pos[i];
        std::string outf = out_opt;
        auto t0 = std::chrono::steady_clock::now();
        std::string r = ctl.request('D', t, std::chrono::milliseconds((timeout_s ? timeout_s : 300) * 1000));
        if (r.rfind("error", 0) == 0) {
            fprintf(stderr, "%s\n", r.c_str());
            return 1;
        }
        amyx::KeyValues kv = amyx::parse_kv(r);
        unsigned long total = strtoul(kv["cap"].c_str(), nullptr, 10);
        std::vector<float> d;
        d.reserve(2 * total);
        for (unsigned long f = 0; f < total;) {
            amyx::KeyValues rk = amyx::parse_kv(ctl.request('D', "T read " + std::to_string(f) + " 120", std::chrono::milliseconds(5000)));
            unsigned long n = strtoul(rk["n"].c_str(), nullptr, 10);
            const std::string &hx = rk["d"];
            if (!n || hx.size() < n * 16)
                throw std::runtime_error("capture: bad read at frame " + std::to_string(f));
            for (unsigned long i = 0; i < 2 * n; i++) {
                uint32_t u = 0;
                for (int b = 0; b < 4; b++)
                    u |= (uint32_t)strtoul(hx.substr(i * 8 + b * 2, 2).c_str(), nullptr, 16) << (8 * b);
                float x;
                memcpy(&x, &u, 4);
                d.push_back(x);
            }
            f += n;
        }
        FILE *fo = fopen(outf.c_str(), "wb");   // WAV, IEEE float, 2 ch, 48 kHz
        uint32_t datab = (uint32_t)(d.size() * 4), rate = 48000;
        auto w32 = [&](uint32_t v) { fwrite(&v, 4, 1, fo); };
        auto w16 = [&](uint16_t v) { fwrite(&v, 2, 1, fo); };
        fwrite("RIFF", 1, 4, fo); w32(36 + datab); fwrite("WAVEfmt ", 1, 8, fo); w32(16); w16(3); w16(2); w32(rate);
        w32(rate * 8); w16(8); w16(32); fwrite("data", 1, 4, fo); w32(datab);
        fwrite(d.data(), 4, d.size(), fo);
        fclose(fo);
        printf("  %s: %lu frames -> %s (%s, %.1f s)\n", arg(2).c_str(), total, outf.c_str(), kv["hash"].c_str(),
               std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
        ctl.request('D', "T free");
        return 0;
    }
    if (sub == "rtt") {   // dsp rtt [N]: SysEx control round trips (host -> usb_midi task -> reply), us
        int n = a.pos.size() > 2 ? atoi(arg(2).c_str()) : 200;
        std::vector<double> v;
        for (int i = 0; i < n; i++) {
            auto t0 = std::chrono::steady_clock::now();
            ctl.request('D', "O");
            v.push_back(std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count());
        }
        std::sort(v.begin(), v.end());
        auto q = [&](double f) { return v[std::min(v.size() - 1, (size_t)(f * v.size()))]; };
        printf("  %d round trips: min %.0f  median %.0f  p90 %.0f  p99 %.0f  max %.0f us\n", n, v.front(), q(0.5), q(0.9),
               q(0.99), v.back());
        return 0;
    }
    if (sub == "raw" && a.pos.size() >= 3) {   // dsp raw <D sub-command text>: the board's reply as is
        std::string t;
        for (size_t i = 2; i < a.pos.size(); i++)
            t += (t.empty() ? "" : " ") + a.pos[i];
        printf("%s\n", ctl.request('D', t, std::chrono::milliseconds((timeout_s ? timeout_s : 120) * 1000)).c_str());
        return 0;
    }
    if (sub == "load" && a.pos.size() >= 4) {
        std::string init;   // further positionals: <param>=<value>
        for (size_t i = 4; i < a.pos.size(); i++)
            init += (init.empty() ? "" : " ") + a.pos[i];
        printf("  %s\n", ctl.dsp_load(atoi(arg(2).c_str()), arg(3), core, par, fwd, init, meas, mpe).c_str());
        return 0;
    }
    if (sub == "unload" && a.pos.size() == 3) {
        ctl.dsp_unload(atoi(arg(2).c_str()));
        printf("  ok\n");
        return 0;
    }
    if ((sub == "set" && a.pos.size() == 5) || (sub == "get" && a.pos.size() == 3)) {
        int slot = atoi(arg(2).c_str());
        amyx::KeyValues kv = sub == "set" ? ctl.dsp_set(slot, arg(3), atof(arg(4).c_str())) : ctl.dsp_params(slot);
        print_kv(kv);
        return 0;
    }
    if ((sub == "bypass" || sub == "forward" || sub == "preset") && (a.pos.size() == 4 || (sub == "forward" && a.pos.size() == 5))) {
        int slot = atoi(arg(2).c_str());
        if (sub == "bypass") ctl.dsp_bypass(slot, onoff(arg(3)));
        else if (sub == "forward") ctl.dsp_forward(slot, onoff(arg(3)), a.pos.size() == 5 ? atoi(arg(4).c_str()) : 0, mpe ? 1 : -1);
        else ctl.dsp_preset(slot, atoi(arg(3).c_str()));
        print_dsp_status(ctl.dsp_status());
        return 0;
    }
    if (sub == "reset" && a.pos.size() == 3) {
        ctl.dsp_reset(atoi(arg(2).c_str()));
        printf("  ok\n");
        return 0;
    }
    if (sub == "map" && a.pos.size() == 3) {
        printf("  map %d\n", ctl.dsp_map(arg(2)));
        return 0;
    }
    if (sub == "maps") {
        printf("  %s\n", ctl.dsp_maps().c_str());
        return 0;
    }
    if (sub == "unmap" && a.pos.size() == 3) {
        ctl.dsp_unmap(arg(2) == "all" ? -1 : atoi(arg(2).c_str()));
        printf("  ok\n");
        return 0;
    }
    if (sub == "opt") {
        std::string kv;
        for (size_t i = 2; i < a.pos.size(); i++)
            kv += (kv.empty() ? "" : " ") + a.pos[i];
        print_kv(ctl.dsp_options(kv));
        return 0;
    }
    if (sub == "cycles") {   // dsp cycles [slot] [--reset]: per-slot mean/p99/max since the last reset
        int slot = a.pos.size() > 2 ? atoi(arg(2).c_str()) : -1;
        amyx::DspCycles c = ctl.dsp_cycles(slot);
        for (auto &e : c.slots)
            printf("  slot %d  %-14s core %d  blocks %-8lu mean %7lu (%5.1f%%)  p99 %7lu (%5.1f%%)  max %7lu (%5.1f%%)  misses %lu"
                   "  swaps %lu late %lu\n",
                   e.slot, e.plugin.c_str(), e.core, e.blocks, e.mean, c.budget ? 100.0 * e.mean / c.budget : 0, e.p99,
                   c.budget ? 100.0 * e.p99 / c.budget : 0, e.max, c.budget ? 100.0 * e.max / c.budget : 0, e.misses,
                   e.swaps, e.late_swaps);
        for (auto &e : c.slots) {
            if (e.split.empty())
                continue;
            auto P = [&](unsigned long v) { return c.budget ? 100.0 * v / c.budget : 0; };
            printf("  slot %d  split %s: core-1 path above; core 0 mean %lu p99 %lu (%.1f%%) max %lu; part p99 %lu (%.1f%%)"
                   " max %lu; mix p99 %lu (%.1f%%); wait p99 %lu max %lu; part_late %lu steals %lu split_off %lu\n",
                   e.slot, e.split.c_str(), e.c0_mean, e.c0_p99, P(e.c0_p99), e.c0_max, e.part_p99, P(e.part_p99),
                   e.part_max, e.mix_p99, P(e.mix_p99), e.wait_p99, e.wait_max, e.part_late, e.steals, e.split_off);
        }
        printf("  budget %lu cycles/block (%u Hz, %u frames), worker wdelay %u\n", c.budget, c.rate, c.block, c.wdelay);
        if (reset)
            ctl.dsp_cycles_reset(slot);
        return 0;
    }
    if (sub == "stats-reset") {
        ctl.dsp_reset_stats();
        printf("  ok\n");
        return 0;
    }
    fprintf(stderr, "dsp list | info <plugin> | status | load <slot> <plugin> [<param>=<v>...] [--core 0|1] [--parallel] [--fwd] [--measure] |\n"
                    "    unload <slot> | set <slot> <param> <value> | get <slot> | bypass <slot> on|off | forward <slot> on|off [ch] [--mpe] |\n"
                    "    preset <slot> <n> | reset <slot> | map \"src=cc,ch=1,num=7,slot=0,param=gain[,lo=,hi=,curve=]\" |\n"
                    "    maps | unmap <i|all> | opt [cap=src|dac] [bend=<st>] [tempo=<bpm>] [wdelay=1|2|auto] [split=on|off] | stats-reset |\n"
                    "    cycles [slot] [--reset]\n");
    return 1;
}

static int cmd_midi_route(Args &a)
{
    Common c(a);
    if (!a.check("midi-route") || !c.ok)
        return 1;
    Session s(c);
    std::string kv;
    for (size_t i = 1; i < a.pos.size(); i++)
        kv += (kv.empty() ? "" : ";") + a.pos[i];
    amyx::MidiRouting r = s.ctl->midi_routing_set(kv);
    printf("  din_to_synth=%d (TRS in -> AMY)  amy_to_din=%d (AMY out -> TRS out)\n", r.din_to_synth, r.amy_to_din);
    return 0;
}

// Several Control clients on one board at once, each on its own sequencer connection and
// thread, all issuing mixed requests; every reply must answer that client's own request.
static int cmd_ctl_stress(Args &a)
{
    Common c(a);
    int clients = a.geti("clients", 2), seconds = a.geti("seconds", 5);
    if (!a.check("ctl-stress") || !c.ok)
        return 1;
    if (c.midi == amyx::MidiApi::RawMidi) {
        fprintf(stderr, "ctl-stress needs the sequencer (rawmidi opens a subdevice exclusively)\n");
        return 1;
    }
    amyx::Board b = c.find();
    struct Client {
        amyx::MidiPort port;
        std::unique_ptr<amyx::Control> ctl;
        unsigned long ok = 0, bad = 0, timeouts = 0;
        std::string first_bad;
    };
    std::vector<std::unique_ptr<Client>> cl;
    for (int i = 0; i < clients; i++) {
        auto x = std::make_unique<Client>();
        x->port.open(b, amyx::Role::Synth, amyx::MidiApi::Seq);
        x->ctl = std::make_unique<amyx::Control>(x->port);
        x->ctl->timeout = std::chrono::milliseconds(c.timeout_ms);
        cl.push_back(std::move(x));
    }
    // request, and a key its (and only its) reply contains
    struct Req {
        char cmd;
        const char *args, *key;
    };
    static const Req reqs[] = {{'I', "", "fw="}, {'A', "", "mix="}, {'S', "", "out_ring="}, {'C', "G", "o0="},
                               {'C', "T", "dac="}, {'C', "L", "in0="}, {'M', "", "din_to_synth="}};
    const int nreq = sizeof reqs / sizeof reqs[0];
    auto end = std::chrono::steady_clock::now() + std::chrono::seconds(seconds);
    std::vector<std::thread> th;
    for (int i = 0; i < clients; i++)
        th.emplace_back([&, i] {
            Client &x = *cl[i];
            for (int k = i; std::chrono::steady_clock::now() < end; k++) {
                // each client walks the list at its own offset, so different commands overlap
                const Req &r = reqs[(k * (i + 1)) % nreq];
                try {
                    std::string t = x.ctl->request(r.cmd, r.args);
                    if (t.find(r.key) != std::string::npos) {
                        x.ok++;
                    } else {
                        if (!x.bad)
                            x.first_bad = std::string(1, r.cmd) + r.args + " -> " + t.substr(0, 60);
                        x.bad++;
                    }
                } catch (const amyx::Timeout &) {
                    x.timeouts++;
                }
            }
        });
    for (auto &t : th)
        t.join();
    int rc = 0;
    for (int i = 0; i < clients; i++) {
        Client &x = *cl[i];
        printf("  client %d  ok %lu  wrong %lu  timeouts %lu  ids %s  foreign replies ignored %lu%s%s\n", i, x.ok, x.bad,
               x.timeouts, x.ctl->uses_request_ids() ? "yes" : "no (legacy firmware)", x.ctl->foreign_replies(),
               x.bad ? "  first wrong: " : "", x.first_bad.c_str());
        if (x.bad || x.timeouts || !x.ok)
            rc = 4;
    }
    printf("%s\n", rc ? "FAIL" : "PASS");
    return rc;
}

static int cmd_reboot(Args &a)
{
    Common c(a);
    bool wait = a.has("wait");
    int wait_s = a.geti("wait-seconds", 20);
    if (!a.check("reboot") || !c.ok)
        return 1;
    std::string kind = a.pos.size() > 1 ? a.pos[1] : "plain";
    amyx::Reboot k;
    if (kind == "plain") k = amyx::Reboot::Plain;
    else if (kind == "bootloader") k = amyx::Reboot::Bootloader;
    else if (kind == "other") k = amyx::Reboot::OtherSlot;
    else {
        fprintf(stderr, "reboot [plain|bootloader|other] [--wait]\n");
        return 1;
    }
    std::string serial;
    {
        Session s(c);
        serial = s.board.serial;
        printf("  board: %s\n", s.ctl->reboot(k).c_str());
    }
    if (!wait || k != amyx::Reboot::Plain)
        return 0;
    double t0 = now_s();
    std::this_thread::sleep_for(1500ms);   // let the old card disappear
    amyx::Board b = amyx::wait_for_board(serial, std::chrono::seconds(wait_s));
    printf("  re-enumerated after %.1f s: card %d, %s\n", now_s() - t0, b.card,
           b.midi.empty() ? "" : (b.midi[0].seq_client >= 0 ? "seq client " + std::to_string(b.midi[0].seq_client) : std::string("rawmidi")).c_str());
    // the firmware needs a moment after enumeration before its MIDI task answers
    for (int i = 0;; i++) {
        try {
            amyx::MidiPort synth;
            synth.open(b, amyx::Role::Synth, c.midi);
            amyx::Control ctl(synth);
            ctl.timeout = 500ms;
            amyx::BoardInfo info = ctl.info();
            printf("  reconnected after %.1f s: %s (%s)\n", now_s() - t0, info.firmware.c_str(), info.date.c_str());
            return 0;
        } catch (const amyx::Error &e) {
            if (i >= 20)
                throw;
            std::this_thread::sleep_for(250ms);
            b = amyx::wait_for_board(serial, std::chrono::seconds(wait_s));
        }
    }
}

// ------------------------------------------------------------------------------------- MIDI

static int parse_hex(const std::vector<std::string> &words, size_t from, std::vector<uint8_t> &out)
{
    auto hv = [](char ch) { return ch >= '0' && ch <= '9' ? ch - '0' : ch >= 'a' && ch <= 'f' ? ch - 'a' + 10 : ch >= 'A' && ch <= 'F' ? ch - 'A' + 10 : -1; };
    for (size_t i = from; i < words.size(); i++) {
        const char *s = words[i].c_str();
        if (s[0] == '0' && (s[1] == 'x' || s[1] == 'X'))
            s += 2;
        int hi = -1;
        for (; *s; s++) {
            if (*s == ' ' || *s == ',' || *s == ':')
                continue;
            int v = hv(*s);
            if (v < 0)
                return -1;
            if (hi < 0)
                hi = v;
            else {
                out.push_back((uint8_t)(hi << 4 | v));
                hi = -1;
            }
        }
        if (hi >= 0)
            return -1;
    }
    return 0;
}

static std::vector<amyx::Role> roles_from(Args &a, const char *def)
{
    std::string r = a.get("role", a.get("sub", def));
    std::vector<amyx::Role> out;
    if (r == "all")
        return {amyx::Role::Synth, amyx::Role::Din, amyx::Role::Cv};
    auto x = amyx::role_from_name(r);
    if (!x)
        throw amyx::Error("--role synth|din|cv" + std::string(def[0] == 'a' ? "|all" : ""));
    return {*x};
}

static int cmd_midi_mon(Args &a)
{
    Common c(a);
    int seconds = a.geti("seconds", 10);
    auto roles = roles_from(a, "synth");
    if (!a.check("midi-mon") || !c.ok)
        return 1;
    amyx::Board b = c.find();
    std::vector<std::unique_ptr<amyx::MidiPort>> ports;
    std::mutex out_mtx;
    double t0 = now_s();
    std::atomic<long> total{0};
    for (auto r : roles) {
        auto p = std::make_unique<amyx::MidiPort>();
        p->open(b, r, c.midi, true, false);
        printf("monitoring %s: %s\n", amyx::role_name(r), p->description().c_str());
        const char *rn = amyx::role_name(r);
        p->add_listener([&, rn](const uint8_t *m, size_t n) {
            std::lock_guard<std::mutex> l(out_mtx);
            printf("%9.3f %-5s", now_s() - t0, rn);
            for (size_t i = 0; i < n; i++)
                printf(" %02x", m[i]);
            printf("\n");
            fflush(stdout);
            total += (long)n;
        });
        ports.push_back(std::move(p));
    }
    printf("for %d s (Ctrl-C stops)\n", seconds);
    fflush(stdout);
    install_sigint();
    while (!g_stop && now_s() - t0 < seconds)
        std::this_thread::sleep_for(50ms);
    ports.clear();
    printf("%ld bytes received\n", total.load());
    return 0;
}

static int cmd_midi_send(Args &a)
{
    Common c(a);
    auto roles = roles_from(a, "synth");
    if (!a.check("midi-send") || !c.ok)
        return 1;
    std::vector<uint8_t> bytes;
    if (parse_hex(a.pos, 1, bytes) < 0 || bytes.empty()) {
        fprintf(stderr, "midi-send [--role synth|din|cv] HEX...   (e.g. 90 3c 64)\n");
        return 1;
    }
    amyx::Board b = c.find();
    amyx::MidiPort p;
    p.open(b, roles[0], c.midi, false, true);
    p.send(bytes);
    printf("sent %zu bytes to %s\n", bytes.size(), p.description().c_str());
    return 0;
}

// ------------------------------------------------------------------------- meter analysis

// Per-channel capture analysis (2 ch). Frequency: zero up-crossings with hysteresis, timed by
// linear interpolation; f = (crossings-1)/(t_last-t_first). Discontinuities: a sine obeys
// x[n] = 2cos(w) x[n-1] - x[n-2]; a residual above the threshold (1% of the last window's peak,
// --disc-thresh, min 8 LSB) counts as one event, then 8 samples hold-off. Only armed for a pure
// sine above -40 dBFS (the board's source=sine, or one tone through a loop).
// Goertzel: level of two given frequencies per channel and window (tone detection, e.g. which of
// the ch 1/2 and ch 3/4 tones reached the capture through an analog loop).
static double g_disc_frac = 0.01;

struct Analyzer {
    double t0 = 0;
    uint64_t total_frames = 0;
    int16_t x1[2] = {0, 0}, x2[2] = {0, 0};
    bool have_prev = false, armed[2] = {false, false}, detect[2] = {false, false};
    double last_up[2] = {0, 0}, coef[2], thresh[2] = {8, 8}, hyst[2] = {16, 16};
    int holdoff[2] = {0, 0};
    int peak[2] = {0, 0};
    double sumsq[2] = {0, 0};
    uint64_t wframes = 0;
    int crossings[2] = {0, 0};
    double first_cross[2] = {0, 0}, last_cross[2] = {0, 0};
    uint64_t disc[2] = {0, 0}, disc_total[2] = {0, 0};
    // Goertzel for up to 2 frequencies
    double gf[2] = {0, 0}, gk[2] = {0, 0}, gs1[2][2] = {{0, 0}, {0, 0}}, gs2[2][2] = {{0, 0}, {0, 0}};

    Analyzer()
    {
        coef[0] = coef[1] = 2.0 * cos(2 * M_PI * 440.0 / g_rate);
    }
    void set_goertzel(int i, double f)
    {
        gf[i] = f;
        gk[i] = 2.0 * cos(2 * M_PI * f / g_rate);
    }
    void feed(const int16_t *x, int frames)
    {
        for (int i = 0; i < frames; i++) {
            double idx = (double)(total_frames + (uint64_t)i);
            for (int ch = 0; ch < 2; ch++) {
                int v = x[i * 2 + ch];
                int av = v < 0 ? -v : v;
                if (av > peak[ch]) peak[ch] = av;
                sumsq[ch] += (double)v * v;
                for (int g = 0; g < 2; g++)
                    if (gf[g] > 0) {
                        double s0 = v + gk[g] * gs1[g][ch] - gs2[g][ch];
                        gs2[g][ch] = gs1[g][ch];
                        gs1[g][ch] = s0;
                    }
                if (have_prev || i > 0) {
                    int p = x1[ch];
                    if (p <= 0 && v > 0)
                        last_up[ch] = idx - 1 + (double)(-p) / (double)(v - p);
                    if (v < -hyst[ch])
                        armed[ch] = true;
                    else if (armed[ch] && v > hyst[ch]) {
                        armed[ch] = false;
                        if (crossings[ch] == 0)
                            first_cross[ch] = last_up[ch];
                        last_cross[ch] = last_up[ch];
                        crossings[ch]++;
                    }
                    if (detect[ch] && (have_prev || i > 1)) {
                        double r = (double)v - coef[ch] * x1[ch] + x2[ch];
                        if (holdoff[ch] > 0)
                            holdoff[ch]--;
                        else if (fabs(r) > thresh[ch]) {
                            disc[ch]++;
                            disc_total[ch]++;
                            holdoff[ch] = 8;
                        }
                    }
                }
                x2[ch] = x1[ch];
                x1[ch] = (int16_t)v;
            }
        }
        if (frames >= 2)
            have_prev = true;
        total_frames += (uint64_t)frames;
        wframes += (uint64_t)frames;
    }
    double freq(int ch) const
    {
        if (crossings[ch] < 3 || last_cross[ch] <= first_cross[ch])
            return 0;
        return (crossings[ch] - 1) * (double)g_rate / (last_cross[ch] - first_cross[ch]);
    }
    double rms(int ch) const { return wframes ? sqrt(sumsq[ch] / (double)wframes) : 0; }
    // amplitude (peak, LSB) of frequency g on channel ch over the window
    double tone(int g, int ch) const
    {
        if (gf[g] <= 0 || !wframes)
            return 0;
        double p = gs1[g][ch] * gs1[g][ch] + gs2[g][ch] * gs2[g][ch] - gk[g] * gs1[g][ch] * gs2[g][ch];
        return 2.0 * sqrt(p > 0 ? p : 0) / (double)wframes;
    }
    void window_end()
    {
        for (int ch = 0; ch < 2; ch++) {
            double f = freq(ch);
            bool valid = f > 20 && f < 15000 && peak[ch] > 328;
            // two tones (ch 1/2 and ch 3/4 through a loop): the single-sine predictor doesn't apply
            if (gf[1] > 0 && tone(1, ch) > 328 && tone(0, ch) > 328)
                valid = false;
            detect[ch] = valid;
            if (valid) {
                coef[ch] = 2.0 * cos(2 * M_PI * f / g_rate);
                thresh[ch] = fmax(8.0, g_disc_frac * peak[ch]);
                hyst[ch] = fmax(16.0, peak[ch] / 8.0);
            }
            peak[ch] = 0;
            sumsq[ch] = 0;
            crossings[ch] = 0;
            disc[ch] = 0;
            for (int g = 0; g < 2; g++)
                gs1[g][ch] = gs2[g][ch] = 0;
        }
        wframes = 0;
    }
};

// Offline check of the analyzer: 3 s of 440 Hz at -6 dBFS (R at -20 dBFS) in 256-frame blocks
// with 64 frames dropped at t=2.5 s: ~440 Hz in every window, no discontinuity in windows 1-2,
// exactly one per channel in window 3; the Goertzel level of 440 Hz matches the amplitude.
static int cmd_selftest()
{
    Analyzer c;
    c.set_goertzel(0, 440);
    c.set_goertzel(1, 1000);
    int16_t blk[256 * 2];
    double ph = 0, inc = 2 * M_PI * 440.0 / g_rate;
    int fails = 0;
    long n = 0;
    const long R = g_rate;
    for (int w = 0; w < 3; w++) {
        while (n < (long)(w + 1) * R) {
            int k = 0;
            for (; k < 256 && n < (long)(w + 1) * R; k++, n++) {
                if (n == (long)(2.5 * R))
                    ph += 64 * inc;
                blk[2 * k] = (int16_t)lrint(16422 * sin(ph));
                blk[2 * k + 1] = (int16_t)lrint(3277 * sin(ph));
                ph += inc;
            }
            c.feed(blk, k);
        }
        for (int ch = 0; ch < 2; ch++) {
            double f = c.freq(ch);
            unsigned long long want = w == 2 ? 1 : 0;
            double g = dbfs(c.tone(0, ch)), g2 = dbfs(c.tone(1, ch));
            double expect = ch ? -20.0 : -6.0;
            // (window 3 has the phase jump: its Goertzel level is not a clean amplitude)
            bool ok = fabs(f - 440.0) < 0.5 && c.disc[ch] == want && (w == 2 || (fabs(g - expect) < 0.5 && g2 < expect - 30));
            printf("window %d %c: f %.2f Hz pk %.1f dBFS disc %llu (want 1 in window 3 only), 440 Hz %.1f dBFS, "
                   "1 kHz %.1f dBFS %s\n",
                   w + 1, ch ? 'R' : 'L', f, dbfs(c.peak[ch]), (unsigned long long)c.disc[ch], g, g2, ok ? "ok" : "FAIL");
            fails += !ok;
        }
        c.window_end();
    }
    // MIDI parser: running status, interleaved realtime, SysEx
    {
        amyx::MidiParser p;
        std::vector<std::vector<uint8_t>> got;
        const uint8_t in[] = {0x90, 0x3c, 0x64, 0x3e, 0xf8, 0x64, 0xf0, 0x7d, 0xf8, 0x01, 0xf7, 0xc0, 0x05};
        p.feed(in, sizeof in, [&](const uint8_t *m, size_t k) { got.emplace_back(m, m + k); });
        std::vector<std::vector<uint8_t>> want = {
            {0x90, 0x3c, 0x64}, {0xf8}, {0x90, 0x3e, 0x64}, {0xf8}, {0xf0, 0x7d, 0x01, 0xf7}, {0xc0, 0x05}};
        bool ok = got == want;
        printf("midi parser: %zu messages %s\n", got.size(), ok ? "ok" : "FAIL");
        fails += !ok;
    }
    {
        amyx::KeyValues kv = amyx::parse_kv("mix=usb+amy;ch34=dry;x;prefill=224");
        bool ok = kv.size() == 3 && kv["ch34"] == "dry" && kv["prefill"] == "224";
        printf("kv parser: %s\n", ok ? "ok" : "FAIL");
        fails += !ok;
    }
    printf("selftest %s\n", fails ? "FAILED" : "passed");
    return fails ? 1 : 0;
}

static void put_le(FILE *f, uint32_t v, int bytes)
{
    for (int i = 0; i < bytes; i++)
        fputc((int)((v >> (8 * i)) & 0xff), f);
}

static bool write_wav(const char *path, const int16_t *x, uint64_t frames)
{
    FILE *f = fopen(path, "wb");
    if (!f)
        return false;
    uint32_t data = (uint32_t)(frames * 4);
    fwrite("RIFF", 1, 4, f);
    put_le(f, 36 + data, 4);
    fwrite("WAVEfmt ", 1, 8, f);
    put_le(f, 16, 4);
    put_le(f, 1, 2);
    put_le(f, 2, 2);
    put_le(f, g_rate, 4);
    put_le(f, g_rate * 4, 4);
    put_le(f, 4, 2);
    put_le(f, 16, 2);
    fwrite("data", 1, 4, f);
    put_le(f, data, 4);
    fwrite(x, 2, (size_t)frames * 2, f);
    return fclose(f) == 0;
}

static void print_threads()
{
    DIR *d = opendir("/proc/self/task");
    if (!d)
        return;
    printf("  threads:");
    while (struct dirent *e = readdir(d)) {
        if (e->d_name[0] == '.')
            continue;
        char path[300], comm[64] = "?", st[1024];
        snprintf(path, sizeof path, "/proc/self/task/%s/comm", e->d_name);
        if (FILE *f = fopen(path, "r")) {
            if (fgets(comm, sizeof comm, f))
                comm[strcspn(comm, "\n")] = 0;
            fclose(f);
        }
        snprintf(path, sizeof path, "/proc/self/task/%s/stat", e->d_name);
        FILE *f = fopen(path, "r");
        if (!f)
            continue;
        size_t n = fread(st, 1, sizeof st - 1, f);
        fclose(f);
        st[n] = 0;
        char *p = strrchr(st, ')');
        long fld[45] = {0};
        int k = 3;
        for (char *t = p ? strtok(p + 2, " ") : nullptr; t && k < 45; t = strtok(nullptr, " "), k++)
            fld[k] = strtol(t, nullptr, 10);
        static const char *pol[] = {"OTHER", "FIFO", "RR", "BATCH", "ISO", "IDLE", "DEADLINE"};
        long po = fld[41];
        printf(" %s[%s %s%ld]", comm, e->d_name, po >= 0 && po < 7 ? pol[po] : "?", po == 1 || po == 2 ? fld[40] : 0);
    }
    closedir(d);
    printf("\n");
}

// ------------------------------------------------------------------------------------- meter

struct ToneGen {
    double phase = 0, inc = 0, amp = 0;
    void set(double f, double level_db, bool on)
    {
        inc = 2 * M_PI * f / g_rate;
        amp = on ? 32767.0 * pow(10.0, level_db / 20.0) : 0;
    }
    int16_t next()
    {
        int16_t v = (int16_t)lrint(amp * sin(phase));
        phase += inc;
        if (phase > 2 * M_PI)
            phase -= 2 * M_PI;
        return v;
    }
};

struct Meter {
    std::mutex mtx;
    Analyzer cap;
    ToneGen t12, t34;
    unsigned out_ch = 2;
    int out_peak[4] = {0, 0, 0, 0};       // per window, what we sent
    uint64_t played = 0;
    double last_block = 0, gap_max = 0;
    std::vector<int16_t> dump;
    uint64_t dump_len = 0;

    void gen(int16_t *out, unsigned frames, unsigned ch)
    {
        int pk[4] = {0, 0, 0, 0};
        for (unsigned i = 0; i < frames; i++) {
            int16_t a = t12.next();
            out[i * ch] = out[i * ch + 1] = a;
            if (ch >= 4)
                out[i * ch + 2] = out[i * ch + 3] = t34.next();
            for (unsigned c = 0; c < ch && c < 4; c++)
                pk[c] = std::max(pk[c], std::abs((int)out[i * ch + c]));
        }
        std::lock_guard<std::mutex> l(mtx);
        played += frames;
        for (int c = 0; c < 4; c++)
            out_peak[c] = std::max(out_peak[c], pk[c]);
    }
    void take(const int16_t *x, unsigned frames)
    {
        if (!dump.empty()) {
            uint64_t k = std::min<uint64_t>(frames, dump.size() / 2 - dump_len);
            memcpy(&dump[dump_len * 2], x, k * 4);
            dump_len += k;
        }
        double t = now_s();
        std::lock_guard<std::mutex> l(mtx);
        if (cap.t0 == 0)
            cap.t0 = t;
        else if (t - last_block > gap_max)
            gap_max = t - last_block;
        last_block = t;
        cap.feed(x, (int)frames);
    }
};

#ifdef AMYX_WITH_SDL
static void SDLCALL sdl_play_cb(void *ud, SDL_AudioStream *s, int additional, int)
{
    Meter *m = static_cast<Meter *>(ud);
    static thread_local std::vector<int16_t> buf;
    int frames = additional / 4;
    if (frames <= 0)
        return;
    buf.resize((size_t)frames * 2);
    m->gen(buf.data(), (unsigned)frames, 2);
    SDL_PutAudioStreamData(s, buf.data(), frames * 4);
}
static void SDLCALL sdl_rec_cb(void *ud, SDL_AudioStream *s, int, int)
{
    Meter *m = static_cast<Meter *>(ud);
    static thread_local std::vector<int16_t> buf(16384);
    for (;;) {
        int got = SDL_GetAudioStreamData(s, buf.data(), (int)(buf.size() * 2));
        if (got <= 0)
            break;
        m->take(buf.data(), (unsigned)(got / 4));
    }
}
#endif

static int cmd_meter(Args &a)
{
    Common c(a);
    std::string backend = a.get("backend", "rtaudio-alsa");
    int seconds = a.geti("seconds", 10);
    unsigned frames = (unsigned)a.geti("frames", 128), periods = (unsigned)a.geti("periods", 2);
    unsigned out_ch = (unsigned)a.geti("out-channels", 2);
    bool tone = a.has("tone"), silence34 = a.has("silence34");
    double f12 = a.getd("tone-freq", 1000), f34 = a.getd("tone34", 1500), level = a.getd("level", -30),
           level34 = a.getd("level34", level);
    int rt = a.geti("rt", 70);
    bool no_capture = a.has("no-capture"), no_playback = a.has("no-playback"), verbose = a.has("verbose");
    bool use_ctl = !a.has("no-control");
    std::string dump_path = a.get("dump"), jack_match = a.get("jack-match");
    g_disc_frac = a.getd("disc-thresh", 1.0) / 100.0;
    bool split = !a.has("duplex");   // legacy: --split is the default now
    a.has("split");
    if (!a.check("meter") || !c.ok)
        return 1;
    if (level > -12 || level34 > -12) {
        fprintf(stderr, "meter: clamping the tone level to -12 dBFS (volume safety)\n");
        level = std::min(level, -12.0);
        level34 = std::min(level34, -12.0);
    }
    amyx::Board board = c.find();
    Meter m;
    m.out_ch = out_ch;
    m.t12.set(f12, level, tone);
    m.t34.set(f34, level34, tone && !silence34);
    if (tone) {
        m.cap.set_goertzel(0, f12);
        if (out_ch == 4)
            m.cap.set_goertzel(1, f34);
    }
    if (!dump_path.empty())
        m.dump.assign((size_t)(seconds + 2) * g_rate * 2, 0);

    // control client (board-side stats); optional
    amyx::MidiPort synth;
    std::unique_ptr<amyx::Control> ctl;
    if (use_ctl && board.expander) {
        try {
            synth.open(board, amyx::Role::Synth, c.midi);
            ctl = std::make_unique<amyx::Control>(synth);
            ctl->timeout = 500ms;
            amyx::AudioSettings as = ctl->audio();
            printf("board %s: mix=%s ch34=%s source=%s prefill=%u in_target=%u\n", board.id.c_str(), as.mix.c_str(),
                   as.ch34.c_str(), as.source.c_str(), as.prefill, as.in_target);
        } catch (const amyx::Error &e) {
            fprintf(stderr, "meter: no control channel (%s); board stats off\n", e.what());
            ctl.reset();
        }
    }

    amyx::Audio audio;
    amyx_rt *legacy = nullptr;
#ifdef AMYX_WITH_SDL
    amyx_audio sdl{};
    bool sdl_open = false;
#endif
    auto out_fn = [&m](int16_t *o, unsigned n, unsigned ch) { m.gen(o, n, ch); };
    auto in_fn = [&m](const int16_t *i, unsigned n, unsigned) { m.take(i, n); };
    if (backend == "rtaudio-alsa" || backend == "rtaudio-jack") {
        if (!split) {
            // legacy linked-duplex stream through the old C API (demonstrates the hidden playback xruns)
            amyx_card card;
            if (!amyx_card_find(board.id.c_str(), &card))
                throw amyx::Error("card vanished");
            amyx_rt_config rc{};
            rc.api = backend == "rtaudio-jack" ? AMYX_RT_JACK : AMYX_RT_ALSA;
            rc.card = &card;
            rc.rate = g_rate;
            rc.frames = frames;
            rc.nbuffers = periods;
            rc.rt_prio = rt;
            rc.playback = !no_playback;
            rc.capture = !no_capture;
            rc.out_channels = 2;
            rc.cb = [](void *ud, int16_t *o, const int16_t *i, unsigned n, unsigned) {
                Meter *mm = static_cast<Meter *>(ud);
                if (i) mm->take(i, n);
                if (o) mm->gen(o, n, 2);
            };
            rc.userdata = &m;
            amyx_rt_info ri;
            char err[512];
            legacy = amyx_rt_open(&rc, &ri, err, sizeof err);
            if (!legacy || !amyx_rt_start(legacy, err, sizeof err)) {
                fprintf(stderr, "error: %s\n", err);
                return 2;
            }
            printf("backend rtaudio %s linked duplex (legacy, playback xruns are hidden): %s %u frames x %u\n",
                   ri.api_name, ri.device_name, ri.frames, periods);
        } else {
            amyx::AudioOptions opt;
            opt.frames = frames;
            opt.periods = periods;
            opt.out_channels = out_ch;
            opt.playback = !no_playback;
            opt.capture = !no_capture;
            opt.rt_priority = rt;
            opt.api = backend == "rtaudio-jack" ? amyx::AudioApi::Jack : amyx::AudioApi::Alsa;
            opt.jack_match = jack_match;
            audio.open(board, opt, out_fn, in_fn);
            audio.start();
            amyx::AudioInfo ai = audio.info();
            g_rate = ai.rate;
            printf("backend rtaudio-%s (split streams): \"%s\" S16 %u Hz, out %u ch, in %u ch, %u frames x %u periods "
                   "(%.1f ms host buffer), RT out %s / in %s\n",
                   ai.api.c_str(), ai.device.c_str(), ai.rate, ai.out_channels, ai.in_channels, ai.frames, ai.periods,
                   ai.host_latency_ms, ai.rt_output ? "SCHED_RR" : "no", ai.rt_input ? "SCHED_RR" : "no");
            if (!ai.hw_params_out.empty())
                printf("  playback hw_params: %s\n", ai.hw_params_out.c_str());
            if (!ai.hw_params_in.empty())
                printf("  capture  hw_params: %s\n", ai.hw_params_in.c_str());
        }
    } else if (backend == "sdl") {
#ifdef AMYX_WITH_SDL
        if (out_ch != 2)
            throw amyx::Error("the SDL backend is stereo only");
        amyx_audio_config cfg{};
        cfg.card_sel = board.id.c_str();
        cfg.sample_frames = (int)frames;
        cfg.rate = (int)g_rate;
        cfg.route = AMYX_ROUTE_AUTO;
        cfg.playback = !no_playback;
        cfg.capture = !no_capture;
        cfg.play_cb = sdl_play_cb;
        cfg.rec_cb = sdl_rec_cb;
        cfg.userdata = &m;
        char err[768];
        if (!amyx_audio_init(err, sizeof err) || !amyx_audio_open(&sdl, &cfg, err, sizeof err) ||
            !amyx_audio_start(&sdl, err, sizeof err)) {
            fprintf(stderr, "error: %s\n", err);
            return 2;
        }
        sdl_open = true;
        printf("backend sdl (comparison only; needs >= 384 frames): route %s, device buffer %d frames\n",
               amyx_route_name(sdl.route_used), sdl.play_frames);
        if (frames < 384)
            fprintf(stderr, "meter: note: SDL 3.4's ALSA backend xruns below ~384 frames\n");
#else
        throw amyx::Error("built without SDL3 (AMYX_WITH_SDL)");
#endif
    } else {
        fprintf(stderr, "meter: --backend rtaudio-alsa|rtaudio-jack|sdl\n");
        return 1;
    }
    if (tone)
        printf("  playback: ch1/2 %.0f Hz at %.1f dBFS%s\n", f12, level,
               out_ch == 4 ? (silence34 ? ", ch3/4 silent" : (", ch3/4 " + std::to_string((int)f34) + " Hz at " +
                                                              std::to_string((int)level34) + " dBFS").c_str())
                           : "");
    else
        printf("  playback: silence\n");
    if (verbose)
        print_threads();

    // legacy duplex / SDL: the same /proc xrun monitor amyx::Audio runs internally
    std::atomic<bool> mon_stop{false};
    std::atomic<unsigned long> mon_p{0}, mon_c{0};
    std::thread mon;
    if (!audio.is_running()) {
        int card = board.card;
        bool pl = !no_playback, ca = !no_capture;
        mon = std::thread([&, card, pl, ca] {
            long bo = amyx_pcm_buffer_size(card, true), bi = amyx_pcm_buffer_size(card, false);
            while (!mon_stop) {
                std::this_thread::sleep_for(10ms);
                amyx_pcm_status st;
                if (pl && bo && amyx_pcm_status_read(card, true, &st) && st.running && (st.avail_max > bo || st.delay < 0))
                    mon_p++;
                if (ca && bi && amyx_pcm_status_read(card, false, &st) && st.running && st.avail_max > bi)
                    mon_c++;
            }
        });
    }
    unsigned long mp_prev = 0, mc_prev = 0;
    // board stats baseline after 1 s (start-up under/overruns are expected)
    amyx::BoardStats base{};
    bool have_base = false;
    install_sigint();
    double start = now_s();
    uint64_t prev_played = 0;
    amyx::XrunStats px{};
    unsigned long xr_p = 0, xr_c = 0;
    int sec = 0;
    while (!g_stop && sec < seconds) {
        while (!g_stop && now_s() < start + sec + 1)
            std::this_thread::sleep_for(10ms);
        sec++;
        Analyzer w;
        int op[4];
        uint64_t played;
        double gap;
        {
            std::lock_guard<std::mutex> l(m.mtx);
            w = m.cap;
            memcpy(op, m.out_peak, sizeof op);
            memset(m.out_peak, 0, sizeof m.out_peak);
            played = m.played;
            gap = m.gap_max;
            m.gap_max = 0;
            m.cap.window_end();
        }
        printf("t=%3ds", sec);
        if (!no_capture) {
            for (int ch = 0; ch < 2; ch++) {
                printf(" | %c %6.1f/%6.1f dBFS %7.1f Hz d%llu", ch ? 'R' : 'L', dbfs(w.peak[ch]), dbfs(w.rms(ch)),
                       w.freq(ch), (unsigned long long)w.disc[ch]);
                if (tone)
                    printf(" t12 %5.1f%s", dbfs(w.tone(0, ch)),
                           out_ch == 4 ? (" t34 " + std::to_string((int)lrint(dbfs(w.tone(1, ch))))).c_str() : "");
            }
            double el = w.t0 ? now_s() - w.t0 : 0, exp = el * g_rate,
                   d = (double)w.total_frames - exp;
            printf(" | cap %+.0f ppm gap %.1f ms", exp > 0 ? d / exp * 1e6 : 0.0, gap * 1e3);
        }
        if (!no_playback) {
            printf(" | out");
            for (unsigned ch = 0; ch < out_ch; ch++)
                printf(" %.0f", dbfs(op[ch]));
            printf(" (%llu fr)", (unsigned long long)(played - prev_played));
            prev_played = played;
        }
        if (audio.is_running()) {
            amyx::XrunStats x = audio.xruns();
            printf(" | xrun p%llu c%llu", (unsigned long long)(x.playback - px.playback),
                   (unsigned long long)(x.capture - px.capture));
            xr_p = x.playback;
            xr_c = x.capture;
            px = x;
        } else if (mon.joinable()) {
            unsigned long p = mon_p, cc = mon_c;
            printf(" | xrun p%lu c%lu", p - mp_prev, cc - mc_prev);
            mp_prev = p;
            mc_prev = cc;
            xr_p = p;
            xr_c = cc;
        }
        if (ctl) {
            try {
                // after the first second: reset the board counters (stream start-up under/overruns
                // and ring extremes are expected), so the min-max and u/o columns cover the run
                bool first = !have_base;
                amyx::BoardStats st = ctl->stats(first);
                if (first) {
                    have_base = true;
                    base = amyx::BoardStats{};
                    st = ctl->stats();
                }
                printf(" | board ring %lu-%lu/%lu-%lu u%lu o%lu", st.out_ring_min, st.out_ring_max, st.in_ring_min,
                       st.in_ring_max, st.out_under - base.out_under + st.in_under - base.in_under,
                       st.out_over - base.out_over + st.in_over - base.in_over);
            } catch (const amyx::Error &e) {
                printf(" | board: %s", e.what());
            }
        }
        printf("\n");
        fflush(stdout);
    }
    // summary
    Analyzer fin;
    {
        std::lock_guard<std::mutex> l(m.mtx);
        fin = m.cap;
    }
    double cap_el = fin.t0 ? now_s() - fin.t0 : 0;
    amyx::BoardStats endst{};
    bool have_end = false;
    if (ctl && have_base) {
        try {
            endst = ctl->stats();
            have_end = true;
        } catch (const amyx::Error &) {
        }
    }
    if (mon.joinable()) {
        mon_stop = true;
        mon.join();
    }
    audio.close();
    if (legacy)
        amyx_rt_close(legacy);
#ifdef AMYX_WITH_SDL
    if (sdl_open) {
        amyx_audio_close(&sdl);
        amyx_audio_quit();
    }
#endif
    if (!dump_path.empty()) {
        if (write_wav(dump_path.c_str(), m.dump.data(), m.dump_len))
            printf("wrote %llu captured frames to %s\n", (unsigned long long)m.dump_len, dump_path.c_str());
        else
            fprintf(stderr, "meter: cannot write %s\n", dump_path.c_str());
    }
    double exp_frames = cap_el * g_rate;
    double ppm = exp_frames > 0 ? ((double)fin.total_frames - exp_frames) / exp_frames * 1e6 : 0;
    unsigned long bu = 0, bo = 0;
    if (have_end) {
        bu = endst.out_under - base.out_under + endst.in_under - base.in_under;
        bo = endst.out_over - base.out_over + endst.in_over - base.in_over;
    }
    printf("summary: %d s, captured %llu frames (%+.0f ppm), discontinuities L %llu R %llu, host xruns playback %lu "
           "capture %lu",
           sec, (unsigned long long)fin.total_frames, ppm, (unsigned long long)fin.disc_total[0],
           (unsigned long long)fin.disc_total[1], xr_p, xr_c);
    if (have_end)
        printf(", board under %lu over %lu (after the first second)", bu, bo);
    printf("\n");
    if (!no_capture && fin.total_frames == 0) {
        fprintf(stderr, "error: no capture data\n");
        return 3;
    }
    if (fin.disc_total[0] + fin.disc_total[1])
        return 4;
    if (!no_capture && cap_el >= 2.0 &&
        fabs((double)fin.total_frames - exp_frames) > 1e-3 * exp_frames + frames * periods)
        return 5;
    if (xr_p || xr_c)
        return 6;
    if (bu || bo)
        return 7;
    return 0;
}

// ---------------------------------------------------------------------------------- loopback

// Round trip through the board: a 32-sample pulse on ch 1/2 every --interval ms, detected on
// capture L. Latency = the time the capture callback delivers the pulse minus the time the
// output callback produced it (both sample-adjusted within their blocks): what an app doing live
// processing sees. source=adc measures through the analog loop (line out patched to line in);
// --digital uses source=loopback (OUT 1/2 -> IN in the board, no codecs). The board's audio
// settings are set for the test (mix=usb_only, ch34=off) and restored afterwards.
static int cmd_loopback(Args &a)
{
    Common c(a);
    int seconds = a.geti("seconds", 10), interval = a.geti("interval", 250);
    unsigned frames = (unsigned)a.geti("frames", a.geti("samples", 128)), periods = (unsigned)a.geti("periods", 2);
    double level = a.getd("level", -12), thr_db = a.getd("threshold", -40);
    bool digital = a.has("digital"), keep = a.has("keep-config");
    int rt = a.geti("rt", 70);
    if (!a.check("loopback") || !c.ok)
        return 1;
    if (level > -6)
        level = -6;
    Session s(c);
    amyx::AudioSettings saved = s.ctl->audio();
    s.ctl->audio_set(std::string("mix=usb_only;ch34=off;source=") + (digital ? "loopback" : "adc"));
    printf("board: mix=usb_only ch34=off source=%s (was mix=%s ch34=%s source=%s)\n", digital ? "loopback" : "adc",
           saved.mix.c_str(), saved.ch34.c_str(), saved.source.c_str());

    const double R = g_rate;
    const int16_t amp = (int16_t)lrint(32767 * pow(10.0, level / 20.0));
    const int thr = (int)lrint(32768 * pow(10.0, thr_db / 20.0));
    std::mutex mtx;
    std::deque<std::pair<uint64_t, double>> emitted;   // (pulse no, emit time)
    std::vector<double> lat;
    uint64_t out_pos = 0, pulse_no = 0, next_pulse = (uint64_t)(0.5 * R);
    const uint64_t every = (uint64_t)(interval * R / 1000);
    double last_det = 0;
    unsigned long spurious = 0;
    int noise_peak = 0;
    uint64_t in_pos = 0;
    amyx::Audio audio;
    amyx::AudioOptions opt;
    opt.frames = frames;
    opt.periods = periods;
    opt.rt_priority = rt;
    audio.open(
        s.board, opt,
        [&](int16_t *o, unsigned n, unsigned ch) {
            double t = now_s();
            memset(o, 0, (size_t)n * ch * 2);
            for (unsigned i = 0; i < n; i++, out_pos++) {
                if (out_pos >= next_pulse && out_pos < next_pulse + 32) {
                    o[i * ch] = o[i * ch + 1] = amp;
                    if (out_pos == next_pulse) {
                        std::lock_guard<std::mutex> l(mtx);
                        emitted.emplace_back(pulse_no++, t + i / R);
                    }
                }
                if (out_pos == next_pulse + 32)
                    next_pulse += every;
            }
        },
        [&](const int16_t *x, unsigned n, unsigned) {
            double t = now_s();
            for (unsigned i = 0; i < n; i++, in_pos++) {
                int v = std::abs((int)x[i * 2]);
                double ts = t - (n - 1 - i) / R;   // when this sample was delivered, sample-adjusted
                if (v > thr && ts - last_det > interval / 2000.0) {
                    last_det = ts;
                    std::lock_guard<std::mutex> l(mtx);
                    // match the oldest emitted pulse that is not older than 1 s
                    while (!emitted.empty() && ts - emitted.front().second > 1.0)
                        emitted.pop_front();
                    if (!emitted.empty() && ts > emitted.front().second) {
                        lat.push_back(ts - emitted.front().second);
                        emitted.pop_front();
                    } else {
                        spurious++;
                    }
                } else if (v > noise_peak && ts - last_det > 0.05 && in_pos > R / 4) {
                    std::lock_guard<std::mutex> l(mtx);
                    noise_peak = v;
                }
            }
        });
    audio.start();
    amyx::AudioInfo ai = audio.info();
    printf("audio %u frames x %u periods (%.1f ms host buffer), pulse %.0f dBFS every %d ms, threshold %.0f dBFS\n",
           ai.frames, ai.periods, ai.host_latency_ms, level, interval, thr_db);
    install_sigint();
    double t0 = now_s();
    while (!g_stop && now_s() - t0 < seconds)
        std::this_thread::sleep_for(50ms);
    audio.close();
    if (!keep) {
        s.ctl->audio_set("mix=" + saved.mix + ";ch34=" + saved.ch34 + ";source=" + saved.source);
        printf("board settings restored\n");
    }
    std::lock_guard<std::mutex> l(mtx);
    uint64_t sent = pulse_no;
    if (lat.empty()) {
        printf("no pulse came back (%llu sent): is line out patched to line in? (or try --digital)\n",
               (unsigned long long)sent);
        return 4;
    }
    std::vector<double> sl = lat;
    std::sort(sl.begin(), sl.end());
    double sum = 0;
    for (double v : lat)
        sum += v;
    double mean = sum / lat.size(), var = 0;
    for (double v : lat)
        var += (v - mean) * (v - mean);
    printf("round trip (%s): %zu/%llu pulses back, mean %.2f ms, min %.2f, median %.2f, max %.2f, sd %.2f ms; "
           "%lu spurious, noise peak %.1f dBFS\n",
           digital ? "digital, board loopback" : "analog loop", lat.size(), (unsigned long long)sent, mean * 1e3,
           sl.front() * 1e3, sl[sl.size() / 2] * 1e3, sl.back() * 1e3, sqrt(var / lat.size()) * 1e3, spurious,
           dbfs(noise_peak));
    amyx::XrunStats x = audio.xruns();
    printf("host xruns playback %llu capture %llu\n", (unsigned long long)x.playback, (unsigned long long)x.capture);
    return lat.size() + 2 >= sent ? 0 : 5;
}

// ----------------------------------------------------------------------------------- monitor

static int cmd_monitor(Args &a)
{
    Common c(a);
    int seconds = a.geti("seconds", 0), interval = a.geti("interval", 1000);
    bool plain = a.has("plain");
    if (!a.check("monitor") || !c.ok)
        return 1;
    Session s(c);
    CvInDecoder dec;
    dec.cfg = s.ctl->cv_config();
    amyx::MidiPort cv;
    std::string cv_note;
    try {
        cv.open(s.board, amyx::Role::Cv, c.midi, true, false);
        cv.add_listener([&dec](const uint8_t *m, size_t n) { dec.on(m, n); });
    } catch (const amyx::Error &e) {
        cv_note = std::string("(CV port: ") + e.what() + ")";
    }
    install_sigint();
    double t0 = now_s();
    amyx::BoardStats prev = s.ctl->stats();
    double tprev = now_s();
    while (!g_stop && (seconds == 0 || now_s() - t0 < seconds)) {
        std::this_thread::sleep_for(std::chrono::milliseconds(interval));
        amyx::BoardStats st;
        amyx::AudioSettings au;
        amyx::CvStats cs;
        try {
            st = s.ctl->stats();
            au = s.ctl->audio();
            cs = s.ctl->cv_stats();
        } catch (const amyx::Error &e) {
            printf("board: %s\n", e.what());
            continue;
        }
        double tn = now_s(), dt = tn - tprev;
        tprev = tn;
        if (!plain)
            printf("\033[H\033[2J");
        printf("AMYboard %s  serial %s  card %d  (%s)   t=%.0f s\n", s.board.id.c_str(), s.board.serial.c_str(),
               s.board.card, s.synth.description().c_str(), tn - t0);
        printf("audio   mix=%s ch34=%s source=%s  alt out/in %u/%u (%s)\n", au.mix.c_str(), au.ch34.c_str(),
               au.source.c_str(), st.alt_out, st.alt_in,
               st.alt_out == 2 ? "4 ch" : st.alt_out == 1 ? "2 ch" : "not streaming");
        printf("rings   out %4lu-%4lu (prefill %u)  in %4lu-%4lu (target %u)  corr %+ld ppm\n", st.out_ring_min,
               st.out_ring_max, au.prefill, st.in_ring_min, st.in_ring_max, au.in_target, st.corr_ppm);
        printf("errors  out under %lu (+%lu) over %lu (+%lu)  in under %lu (+%lu) over %lu (+%lu)\n", st.out_under,
               st.out_under - prev.out_under, st.out_over, st.out_over - prev.out_over, st.in_under,
               st.in_under - prev.in_under, st.in_over, st.in_over - prev.in_over);
        printf("midi    rx/s synth %.0f din %.0f cv %.0f   tx/s synth %.0f din %.0f cv %.0f   din bytes %lu/%lu  drop %lu/%lu\n",
               (st.rx[0] - prev.rx[0]) / dt, (st.rx[1] - prev.rx[1]) / dt, (st.rx[2] - prev.rx[2]) / dt,
               (st.tx[0] - prev.tx[0]) / dt, (st.tx[1] - prev.tx[1]) / dt, (st.tx[2] - prev.tx[2]) / dt, st.din_rx,
               st.din_tx, st.drop_synth, st.drop_tx);
        printf("cv out  1: %s  2: %s   dac writes %lu (err %lu, coalesced %lu, render %lu, conflicts %lu) writer max %lu us\n",
               dec.cfg.out_src(0).c_str(), dec.cfg.out_src(1).c_str(), cs.dac, cs.dac_err, cs.coalesced, cs.render,
               cs.conflicts, cs.writer_max_us);
        {
            std::lock_guard<std::mutex> l(dec.mtx);
            for (int i = 0; i < 2; i++) {
                std::string mode = dec.cfg.in_mode(i);
                if (mode == "off" || mode.empty())
                    printf("cv in %d off (map it to see values: cv set \"i%d=pitchbend\")\n", i + 1, i);
                else
                    printf("cv in %d %-9s %+8.4f V  last %-14s msgs %lu\n", i + 1, mode.c_str(), dec.volts[i],
                           dec.last[i].c_str(), dec.count[i]);
            }
        }
        if (!cv_note.empty())
            printf("%s\n", cv_note.c_str());
        fflush(stdout);
        prev = st;
    }
    return 0;
}

// -------------------------------------------------------------------------------------- main

static void usage()
{
    fprintf(stderr,
        "amyx-test (libamyx %s): amyx test and control tool (AMYboard)\n"
        "common options: --board SERIAL|ID|INDEX  --midi auto|seq|rawmidi  --timeout MS\n"
        "  list      [--all] [--no-query] [--rtaudio]        boards, PCM, MIDI ports, firmware\n"
        "  info                                              firmware info (SysEx I)\n"
        "  stats     [--reset] [--cv] [--raw]                board counters (SysEx S)\n"
        "  audio     get | set k=v...                        mix= ch34= source= prefill= in_target=\n"
        "  cv        show | set \"<text>\" [--save] | save | stats | ref <ch> <volts> |\n"
        "            calibrate <ch> [<m_lo> <m_hi>] [--save] | cal | cal-clear out|in <ch> [--save] |\n"
        "            calibrate-in auto [<ch>] | manual <ch> | point <ch> <0|1> <volts> [--save] | read [--seconds N]\n"
        "  midi-route [din_to_synth=0|1] [amy_to_din=0|1]   TRS MIDI routing (SysEx M; not stored)\n"
        "  dsp       profile <plugin>|--all [--write|--check] [--seconds N]   (runs amyx-dsp profile: 4g)\n"
        "  dsp       list | info <plugin> | status | load <slot> <plugin> [--core 0|1] [--parallel] [--fwd] [--measure] [--mpe] |\n"
        "            unload | set <slot> <param> <v> | get | bypass|forward <slot> on|off | preset | reset |\n"
        "            map \"<kv>\" | maps | unmap <i|all> | opt [cap=src|dac bend= tempo=] | stats-reset   (native firmware)\n"
        "  ctl-stress [--clients N] [--seconds N]            concurrent control clients (request ids)\n"
        "  reboot    [plain|bootloader|other] [--wait]       other = the stock firmware in the other OTA slot\n"
        "  meter     [--backend rtaudio-alsa|rtaudio-jack|sdl] [--seconds N] [--frames N] [--periods N]\n"
        "            [--out-channels 2|4] [--tone] [--tone-freq HZ] [--tone34 HZ] [--silence34] [--level DB]\n"
        "            [--level34 DB] [--rt PRIO] [--no-playback] [--no-capture] [--no-control] [--dump F.wav]\n"
        "            [--disc-thresh PCT] [--duplex] [--jack-match STR] [-v]\n"
        "  loopback  [--seconds N] [--frames N] [--periods N] [--digital] [--interval MS] [--keep-config]\n"
        "  monitor   [--interval MS] [--seconds N] [--plain]  live board view (stats, rings, CV in)\n"
        "  midi-mon  [--role synth|din|cv|all] [--seconds N]\n"
        "  midi-send [--role synth|din|cv] HEX...\n"
        "  selftest                                          analyzer + parsers, no device\n",
        amyx::version());
}

// `amyx-test dsp profile ...` (Phase 4g) is amyx-dsp's runner (it needs the stimulus scripts and
// the plugin descriptors): exec amyx-dsp from next to this binary (build tree: dsp-host/), else PATH
static int forward_dsp_profile(int argc, char **argv)
{
    std::vector<std::string> cand;
    char exe[4096];
    ssize_t n = readlink("/proc/self/exe", exe, sizeof exe - 1);
    if (n > 0) {
        exe[n] = 0;
        std::string dir(exe);
        dir = dir.substr(0, dir.rfind('/'));
        cand.push_back(dir + "/dsp-host/amyx-dsp");
        cand.push_back(dir + "/amyx-dsp");
    }
    cand.push_back("amyx-dsp");
    std::vector<char *> av;
    av.push_back(const_cast<char *>("amyx-dsp"));
    for (int i = 2; i < argc; i++)   // "profile" and its arguments
        av.push_back(argv[i]);
    av.push_back(nullptr);
    for (auto &c : cand)
        if (c.find('/') == std::string::npos ? true : access(c.c_str(), X_OK) == 0)
            execvp(c.c_str(), av.data());
    fprintf(stderr, "amyx-test dsp profile: amyx-dsp not found (build host/ with dsp-host)\n");
    return 2;
}

int main(int argc, char **argv)
{
    if (argc >= 3 && !strcmp(argv[1], "dsp") && !strcmp(argv[2], "profile"))
        return forward_dsp_profile(argc, argv);
    if (argc < 2) {
        usage();
        return 1;
    }
    std::string cmd = argv[1];
    Args a(argc - 1, argv + 1,
           {"all", "no-query", "no-sdl", "rtaudio", "rtmidi", "reset", "raw", "cv", "save", "wait", "tone", "silence34",
            "no-capture", "no-playback", "no-control", "duplex", "split", "digital", "keep-config", "plain", "verbose",
            "parallel", "fwd", "measure", "mpe",
            "help"});
    try {
        if (cmd == "list") return cmd_list(a);
        if (cmd == "info") return cmd_info(a);
        if (cmd == "stats") return cmd_stats(a);
        if (cmd == "audio") return cmd_audio(a);
        if (cmd == "cv") return cmd_cv(a);
        if (cmd == "reboot") return cmd_reboot(a);
        if (cmd == "midi-route") return cmd_midi_route(a);
        if (cmd == "ctl-stress") return cmd_ctl_stress(a);
        if (cmd == "dsp") return cmd_dsp(a);
        if (cmd == "meter") return cmd_meter(a);
        if (cmd == "loopback") return cmd_loopback(a);
        if (cmd == "monitor") return cmd_monitor(a);
        if (cmd == "midi-mon") return cmd_midi_mon(a);
        if (cmd == "midi-send") return cmd_midi_send(a);
        if (cmd == "selftest") return cmd_selftest();
    } catch (const amyx::Timeout &e) {
        fprintf(stderr, "timeout: %s\n", e.what());
        return 2;
    } catch (const amyx::Error &e) {
        fprintf(stderr, "error: %s\n", e.what());
        return 2;
    }
    usage();
    return 1;
}
