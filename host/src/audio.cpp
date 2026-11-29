// libamyx: audio (RtAudio split streams on the board's hw: PCM, xrun monitor from /proc)
#include "amyx/amyx.hpp"

#include "amyx_card.h"

#include <algorithm>
#include <RtAudio.h>

#include <atomic>
#include <cstring>
#include <mutex>
#include <sched.h>
#include <thread>

namespace amyx {

struct Audio::Impl {
    std::unique_ptr<RtAudio> out, in;
    OutputFn out_fn;
    InputFn in_fn;
    AudioOptions opt;
    Board board;
    AudioInfo info;
    std::string last_error;
    std::atomic<uint64_t> played{0}, captured{0};
    std::atomic<int> rt_out{-1}, rt_in{-1};   // -1 = callback not run yet, 0/1
    std::atomic<bool> running{false};
    // xrun monitor
    std::thread mon;
    std::atomic<bool> mon_stop{false};
    mutable std::mutex xs_mtx;
    XrunStats xs;

    static int is_rt() { int p = sched_getscheduler(0); return p == SCHED_RR || p == SCHED_FIFO; }

    static int out_cb(void *o, void *, unsigned n, double, RtAudioStreamStatus, void *ud)
    {
        Impl *d = static_cast<Impl *>(ud);
        if (d->rt_out.load(std::memory_order_relaxed) < 0)
            d->rt_out = is_rt();
        if (d->out_fn)
            d->out_fn(static_cast<int16_t *>(o), n, d->opt.out_channels);
        else
            memset(o, 0, (size_t)n * d->opt.out_channels * sizeof(int16_t));
        d->played.fetch_add(n, std::memory_order_relaxed);
        return 0;
    }
    static int in_cb(void *, void *i, unsigned n, double, RtAudioStreamStatus, void *ud)
    {
        Impl *d = static_cast<Impl *>(ud);
        if (d->rt_in.load(std::memory_order_relaxed) < 0)
            d->rt_in = is_rt();
        if (d->in_fn)
            d->in_fn(static_cast<const int16_t *>(i), n, 2);
        d->captured.fetch_add(n, std::memory_order_relaxed);
        return 0;
    }

    std::unique_ptr<RtAudio> make()
    {
        RtAudio::Api api = opt.api == AudioApi::Jack ? RtAudio::UNIX_JACK : RtAudio::LINUX_ALSA;
        auto a = std::make_unique<RtAudio>(api, [this](RtAudioErrorType, const std::string &m) { last_error = m; });
        if (a->getCurrentApi() != api)
            throw Error(std::string("RtAudio was built without the ") + (api == RtAudio::UNIX_JACK ? "JACK" : "ALSA") +
                        " API");
        return a;
    }

    unsigned pick(RtAudio &a)
    {
        std::vector<unsigned> ids = a.getDeviceIds();
        if (opt.api == AudioApi::Jack) {
            std::string m = opt.jack_match.empty() ? board.name : opt.jack_match;
            for (unsigned id : ids)
                if (a.getDeviceInfo(id).name.find(m) != std::string::npos)
                    return id;
            throw Error("rtaudio-jack: no JACK device whose name contains \"" + m + "\"");
        }
        // RtAudio ALSA names: "<card name> (<pcm id>)", in card order, first entry per card = PCM 0.
        // Boards with the same card name: take the n-th entry, n = rank of our card index.
        int rank = 0;
        for (auto &b : discover())
            if (b.card < board.card && b.name == board.name)
                rank++;
        std::string prefix = board.name + " (";
        int seen = 0;
        for (unsigned id : ids) {
            if (a.getDeviceInfo(id).name.compare(0, prefix.size(), prefix) != 0)
                continue;
            if (seen++ == rank)
                return id;
        }
        throw Error("no RtAudio device \"" + prefix + "...)\" (RtAudio skips devices that are busy: is another "
                    "program or a sound server using " + board.pcm_name() + "?)");
    }

    void monitor()
    {
        long bout = amyx_pcm_buffer_size(board.card, true), bin = amyx_pcm_buffer_size(board.card, false);
        {
            std::lock_guard<std::mutex> l(xs_mtx);
            xs.buffer_out = bout;
            xs.buffer_in = bin;
        }
        while (!mon_stop.load()) {
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
            amyx_pcm_status ps, cs;
            bool hp = opt.playback && bout && amyx_pcm_status_read(board.card, true, &ps) && ps.running;
            bool hc = opt.capture && bin && amyx_pcm_status_read(board.card, false, &cs) && cs.running;
            std::lock_guard<std::mutex> l(xs_mtx);
            xs.samples++;
            if (hp) {
                if (ps.avail_max > xs.playback_avail_max) xs.playback_avail_max = ps.avail_max;
                if (ps.avail_max > bout || ps.delay < 0) xs.playback++;
            }
            if (hc) {
                if (cs.avail_max > xs.capture_avail_max) xs.capture_avail_max = cs.avail_max;
                if (cs.avail_max > bin) xs.capture++;
            }
        }
    }
};

Audio::Audio() : d_(new Impl) {}
Audio::~Audio() { close(); }

void Audio::open(const Board &board, const AudioOptions &opt, OutputFn out, InputFn in)
{
    close();
    Impl &d = *d_;
    d.opt = opt;
    d.board = board;
    d.out_fn = std::move(out);
    d.in_fn = std::move(in);
    d.played = d.captured = 0;
    d.rt_out = d.rt_in = -1;
    d.xs = XrunStats{};
    if (!opt.playback && !opt.capture)
        throw Error("Audio::open: neither playback nor capture");
    if (opt.out_channels != 2 && opt.out_channels != 4)
        throw Error("Audio::open: out_channels must be 2 or 4");
    if (opt.api == AudioApi::Alsa) {
        if (!board.pcm_playback || !board.pcm_capture)
            throw Error("board " + board.id + " has no PCM (not in expander mode?)");
        if (opt.playback && opt.out_channels > board.max_out_channels)
            throw Error("board " + board.id + " offers " + std::to_string(board.max_out_channels) +
                        " playback channels, " + std::to_string(opt.out_channels) + " requested (firmware without the 4-ch alt?)");
    }
    // Both instances enumerate before either opens: RtAudio probes (opens) every PCM and skips busy ones.
    unsigned id_out = 0, id_in = 0;
    if (opt.playback) {
        d.out = d.make();
        id_out = d.pick(*d.out);
    }
    if (opt.capture) {
        d.in = d.make();
        id_in = d.pick(*d.in);
    }
    RtAudio::StreamOptions so;
    so.numberOfBuffers = opt.periods;
    so.streamName = "libamyx";
    if (opt.rt_priority > 0) {
        so.flags |= RTAUDIO_SCHEDULE_REALTIME;
        so.priority = opt.rt_priority;
    }
    // the rate: the board's native one (stream0 "Rates:"), or the requested one, which must match
    unsigned rate = opt.rate ? opt.rate : board.rate ? board.rate : kSampleRate;
    if (opt.rate && opt.api == AudioApi::Alsa && !board.rates.empty() &&
        std::find(board.rates.begin(), board.rates.end(), opt.rate) == board.rates.end())
        throw Error("board " + board.id + " runs at " + (board.rate ? std::to_string(board.rate) : std::string("?")) +
                    " Hz, " + std::to_string(opt.rate) + " Hz requested (no resampling; refusing)");
    auto open_one = [&](RtAudio &a, unsigned id, bool play) {
        RtAudio::StreamParameters p;
        p.deviceId = id;
        p.nChannels = play ? opt.out_channels : 2;
        unsigned frames = opt.frames;
        RtAudio::StreamOptions o = so;
        if (a.openStream(play ? &p : nullptr, play ? nullptr : &p, RTAUDIO_SINT16, rate, &frames,
                         play ? &Impl::out_cb : &Impl::in_cb, &d, &o) != RTAUDIO_NO_ERROR)
            throw Error(std::string(play ? "playback" : "capture") + " open failed: " + a.getErrorText());
        if (a.getStreamSampleRate() != rate)
            throw Error("stream runs at " + std::to_string(a.getStreamSampleRate()) + " Hz, not " +
                        std::to_string(rate) + " (RtAudio would not resample; refusing)");
        return frames;
    };
    try {
        unsigned f = 0;
        if (d.in)
            f = open_one(*d.in, id_in, false);
        if (d.out)
            f = open_one(*d.out, id_out, true);
        RtAudio &any = d.out ? *d.out : *d.in;
        d.info = AudioInfo{};
        d.info.device = any.getDeviceInfo(d.out ? id_out : id_in).name;
        d.info.api = opt.api == AudioApi::Jack ? "jack" : "alsa";
        d.info.rate = any.getStreamSampleRate();
        d.info.frames = f;
        d.info.periods = opt.periods;
        d.info.out_channels = opt.playback ? opt.out_channels : 0;
        d.info.in_channels = opt.capture ? 2 : 0;
        d.info.host_latency_ms = 1000.0 * f * opt.periods / rate;
    } catch (...) {
        close();
        throw;
    }
}

void Audio::start()
{
    Impl &d = *d_;
    if (!d.out && !d.in)
        throw Error("Audio::start: not open");
    // capture first: with implicit feedback the IN stream is playback's clock
    if (d.in && d.in->startStream() != RTAUDIO_NO_ERROR)
        throw Error("capture start: " + d.in->getErrorText());
    if (d.out && d.out->startStream() != RTAUDIO_NO_ERROR)
        throw Error("playback start: " + d.out->getErrorText());
    d.running = true;
    if (d.opt.api == AudioApi::Alsa) {
        char err[300];
        if ((d.out && !amyx_pcm_check_owner(d.board.card, true, 500, err, sizeof err)) ||
            (d.in && !amyx_pcm_check_owner(d.board.card, false, 500, err, sizeof err))) {
            stop();
            throw Error(err);
        }
        char buf[512];
        if (d.out && amyx_pcm_proc_compact(d.board.card, true, "hw_params", buf, sizeof buf))
            d.info.hw_params_out = buf;
        if (d.in && amyx_pcm_proc_compact(d.board.card, false, "hw_params", buf, sizeof buf))
            d.info.hw_params_in = buf;
        if (d.opt.xrun_monitor) {
            d.mon_stop = false;
            d.mon = std::thread([&d] { d.monitor(); });
        }
    }
    // wait for the first callbacks (scheduling policy)
    for (int i = 0; i < 100 && ((d.out && d.rt_out < 0) || (d.in && d.rt_in < 0)); i++)
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    d.info.rt_output = d.rt_out == 1;
    d.info.rt_input = d.rt_in == 1;
    if (d.opt.require_rt && d.opt.rt_priority > 0 && ((d.out && d.rt_out != 1) || (d.in && d.rt_in != 1))) {
        stop();
        throw Error("audio threads did not get SCHED_RR (rtprio limit? add the user to the audio group)");
    }
}

void Audio::stop()
{
    Impl &d = *d_;
    if (d.mon.joinable()) {
        d.mon_stop = true;
        d.mon.join();
    }
    for (RtAudio *a : {d.out.get(), d.in.get()})
        if (a && a->isStreamRunning())
            a->stopStream();
    d.running = false;
}

void Audio::close()
{
    if (!d_)
        return;
    stop();
    for (auto *a : {&d_->out, &d_->in}) {
        if (*a && (*a)->isStreamOpen())
            (*a)->closeStream();
        a->reset();
    }
}

bool Audio::is_open() const { return d_->out || d_->in; }
bool Audio::is_running() const { return d_->running; }
AudioInfo Audio::info() const { return d_->info; }
XrunStats Audio::xruns() const
{
    std::lock_guard<std::mutex> l(d_->xs_mtx);
    return d_->xs;
}
uint64_t Audio::frames_played() const { return d_->played; }
uint64_t Audio::frames_captured() const { return d_->captured; }

} // namespace amyx
