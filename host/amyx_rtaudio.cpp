// amyx_rtaudio.cpp - see amyx_rtaudio.h
#include "amyx_rtaudio.h"

#include <RtAudio.h>

#include <cstdio>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

struct amyx_rt {
    std::unique_ptr<RtAudio> audio;  // duplex, or output-only in split mode
    std::unique_ptr<RtAudio> audio_in; // split mode: input-only
    amyx_rt_config cfg;
    std::vector<int16_t> stereo;     // out_channels > 2: what the callback fills
};

static std::string g_last_error;

static RtAudio::Api to_api(amyx_rt_api a)
{
    return a == AMYX_RT_JACK ? RtAudio::UNIX_JACK : RtAudio::LINUX_ALSA;
}

static int rt_callback(void *out, void *in, unsigned int frames, double, RtAudioStreamStatus status, void *ud)
{
    amyx_rt *r = static_cast<amyx_rt *>(ud);
    unsigned st = 0;
    if (status & RTAUDIO_INPUT_OVERFLOW)
        st |= AMYX_RT_INPUT_OVERFLOW;
    if (status & RTAUDIO_OUTPUT_UNDERFLOW)
        st |= AMYX_RT_OUTPUT_UNDERFLOW;
    unsigned oc = r->cfg.out_channels ? r->cfg.out_channels : 2;
    if (out && oc > 2) {
        // The app writes stereo; ch 3/4 get a copy of ch 1/2 (UAC2 alt 2 transport test).
        if (r->stereo.size() < frames * 2)
            r->stereo.resize(frames * 2);
        r->cfg.cb(r->cfg.userdata, r->stereo.data(), static_cast<const int16_t *>(in), frames, st);
        int16_t *o = static_cast<int16_t *>(out);
        for (unsigned i = 0; i < frames; i++)
            for (unsigned c = 0; c < oc; c++)
                o[i * oc + c] = r->stereo[i * 2 + (c & 1)];
        return 0;
    }
    r->cfg.cb(r->cfg.userdata, static_cast<int16_t *>(out), static_cast<const int16_t *>(in), frames, st);
    return 0;
}

static std::unique_ptr<RtAudio> make(amyx_rt_api api)
{
    return std::make_unique<RtAudio>(to_api(api), [](RtAudioErrorType type, const std::string &msg) {
        g_last_error = msg;
        if (type == RTAUDIO_WARNING)
            fprintf(stderr, "rtaudio warning: %s\n", msg.c_str());
    });
}

/* Find the RtAudio device id for the card. */
static bool pick_device(RtAudio &a, const amyx_rt_config *cfg, unsigned *id, std::string *name, char *err, size_t errlen)
{
    std::vector<unsigned> ids = a.getDeviceIds();
    if (cfg->api == AMYX_RT_JACK) {
        for (unsigned d : ids) {
            RtAudio::DeviceInfo di = a.getDeviceInfo(d);
            if (!cfg->card || di.name.find(cfg->card->name) != std::string::npos) {
                *id = d;
                *name = di.name;
                return true;
            }
        }
        snprintf(err, errlen, "rtaudio-jack: no JACK device whose name contains \"%s\"", cfg->card ? cfg->card->name : "");
        return false;
    }
    // ALSA: entries "<card name> (<pcm id>)", in card/device order. Count
    // earlier cards with the same name to find our entry.
    amyx_card cards[32];
    int n = amyx_card_list(cards, 32), rank = 0;
    for (int i = 0; i < n; i++)
        if (cards[i].index < cfg->card->index && strcmp(cards[i].name, cfg->card->name) == 0)
            rank++;
    std::string prefix = std::string(cfg->card->name) + " (";
    int seen = 0;
    for (unsigned d : ids) {
        RtAudio::DeviceInfo di = a.getDeviceInfo(d);
        if (di.name.compare(0, prefix.size(), prefix) != 0)
            continue;
        // first PCM of each card: device 0. RtAudio lists devices of a card
        // consecutively; we take the first entry per card.
        if (seen++ == rank) {
            *id = d;
            *name = di.name;
            return true;
        }
    }
    snprintf(err, errlen, "rtaudio-alsa: no device named \"%s(...)\" (busy devices are not listed by RtAudio)",
             prefix.c_str());
    return false;
}

static bool prepare(amyx_rt *r, RtAudio &a, unsigned *id, std::string *name, char *err, size_t errlen)
{
    const amyx_rt_config *cfg = &r->cfg;
    if (a.getCurrentApi() != to_api(cfg->api)) {
        snprintf(err, errlen, "RtAudio API %s not available", cfg->api == AMYX_RT_JACK ? "UNIX_JACK" : "LINUX_ALSA");
        return false;
    }
    return pick_device(a, cfg, id, name, err, errlen);
}

static bool open_one(amyx_rt *r, RtAudio &a, unsigned id, bool play, bool cap, unsigned *frames, std::string *name,
                     char *err, size_t errlen)
{
    const amyx_rt_config *cfg = &r->cfg;
    RtAudio::StreamParameters op, ip;
    op.deviceId = ip.deviceId = id;
    op.nChannels = cfg->out_channels ? cfg->out_channels : 2;
    ip.nChannels = 2;
    RtAudio::StreamOptions opt;
    opt.numberOfBuffers = cfg->nbuffers;
    opt.streamName = "amyx-test";
    if (cfg->rt_prio > 0) {
        opt.flags |= RTAUDIO_SCHEDULE_REALTIME;
        opt.priority = cfg->rt_prio;
    }
    RtAudioErrorType e = a.openStream(play ? &op : nullptr, cap ? &ip : nullptr, RTAUDIO_SINT16, cfg->rate, frames,
                                      rt_callback, r, &opt);
    if (e != RTAUDIO_NO_ERROR) {
        snprintf(err, errlen, "openStream(%s): %s", name->c_str(), a.getErrorText().c_str());
        return false;
    }
    if (a.getStreamSampleRate() != cfg->rate) {
        snprintf(err, errlen, "%s runs at %u Hz, need %u (RtAudio does not resample) - refusing", name->c_str(),
                 a.getStreamSampleRate(), cfg->rate);
        a.closeStream();
        return false;
    }
    return true;
}

extern "C" amyx_rt *amyx_rt_open(const amyx_rt_config *cfg, amyx_rt_info *info, char *err, size_t errlen)
{
    auto r = std::make_unique<amyx_rt>();
    r->cfg = *cfg;
    r->audio = make(cfg->api);
    std::string name;
    unsigned frames = cfg->frames;
    bool split = cfg->split && cfg->playback && cfg->capture;
    unsigned id = 0, id_in = 0;
    // RtAudio probes (opens) every device when listing, and skips busy ones,
    // so in split mode both instances must enumerate before either opens.
    if (!prepare(r.get(), *r->audio, &id, &name, err, errlen))
        return nullptr;
    if (split) {
        r->audio_in = make(cfg->api);
        if (!prepare(r.get(), *r->audio_in, &id_in, &name, err, errlen))
            return nullptr;
    }
    if (!open_one(r.get(), *r->audio, id, cfg->playback, split ? false : cfg->capture, &frames, &name, err, errlen))
        return nullptr;
    if (split) {
        unsigned f2 = cfg->frames;
        if (!open_one(r.get(), *r->audio_in, id_in, false, true, &f2, &name, err, errlen))
            return nullptr;
    }
    memset(info, 0, sizeof *info);
    snprintf(info->device_name, sizeof info->device_name, "%s", name.c_str());
    snprintf(info->api_name, sizeof info->api_name, "%s", RtAudio::getApiName(r->audio->getCurrentApi()).c_str());
    info->rate = r->audio->getStreamSampleRate();
    info->frames = frames;
    info->latency = r->audio->getStreamLatency() + (r->audio_in ? r->audio_in->getStreamLatency() : 0);
    return r.release();
}

extern "C" bool amyx_rt_start(amyx_rt *r, char *err, size_t errlen)
{
    // split: start capture first (implicit feedback: playback runs off capture)
    if (r->audio_in && r->audio_in->startStream() != RTAUDIO_NO_ERROR) {
        snprintf(err, errlen, "startStream(in): %s", r->audio_in->getErrorText().c_str());
        return false;
    }
    if (r->audio->startStream() != RTAUDIO_NO_ERROR) {
        snprintf(err, errlen, "startStream: %s", r->audio->getErrorText().c_str());
        return false;
    }
    return true;
}

extern "C" void amyx_rt_close(amyx_rt *r)
{
    if (!r)
        return;
    for (RtAudio *a : {r->audio.get(), r->audio_in.get()}) {
        if (!a)
            continue;
        if (a->isStreamRunning())
            a->stopStream();
        if (a->isStreamOpen())
            a->closeStream();
    }
    delete r;
}

extern "C" void amyx_rt_list(amyx_rt_api api)
{
    auto a = make(api);
    if (a->getCurrentApi() != to_api(api)) {
        printf("  (API not compiled in)\n");
        return;
    }
    for (unsigned d : a->getDeviceIds()) {
        RtAudio::DeviceInfo di = a->getDeviceInfo(d);
        std::string rates;
        for (unsigned sr : di.sampleRates)
            rates += (rates.empty() ? "" : ",") + std::to_string(sr);
        printf("    id %-3u \"%s\" out %u in %u duplex %u rates %s%s%s\n", d, di.name.c_str(), di.outputChannels,
               di.inputChannels, di.duplexChannels, rates.c_str(), di.isDefaultOutput ? " [default out]" : "",
               di.isDefaultInput ? " [default in]" : "");
    }
}

extern "C" const char *amyx_rt_version(void)
{
    static std::string v = RtAudio::getVersion();
    return v.c_str();
}
