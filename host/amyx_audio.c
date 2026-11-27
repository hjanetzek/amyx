/* amyx_audio.c - see amyx_audio.h */
#include "amyx_audio.h"

#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static void seterr(char *err, size_t n, const char *fmt, ...)
{
    if (!err || !n)
        return;
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(err, n, fmt, ap);
    va_end(ap);
}

const char *amyx_route_name(amyx_route r)
{
    switch (r) {
    case AMYX_ROUTE_AUTO: return "auto";
    case AMYX_ROUTE_ENUM: return "enum";
    case AMYX_ROUTE_HINT: return "hint";
    case AMYX_ROUTE_SYSDEFAULT: return "sysdefault";
    }
    return "?";
}

bool amyx_route_parse(const char *s, amyx_route *out)
{
    static const amyx_route all[] = {AMYX_ROUTE_AUTO, AMYX_ROUTE_ENUM, AMYX_ROUTE_HINT, AMYX_ROUTE_SYSDEFAULT};
    for (size_t i = 0; i < sizeof all / sizeof all[0]; i++)
        if (strcmp(s, amyx_route_name(all[i])) == 0) {
            *out = all[i];
            return true;
        }
    return false;
}

bool amyx_audio_init(char *err, size_t errlen)
{
    SDL_SetHint(SDL_HINT_AUDIO_DRIVER, "alsa");
    if (!SDL_Init(SDL_INIT_AUDIO)) {
        seterr(err, errlen, "SDL_Init(SDL_INIT_AUDIO): %s", SDL_GetError());
        return false;
    }
    return true;
}

void amyx_audio_quit(void)
{
    SDL_Quit();
}

static bool driver_is_alsa(void)
{
    const char *d = SDL_GetCurrentAudioDriver();
    return d && strcmp(d, "alsa") == 0;
}

bool amyx_audio_name_matches(const char *name, const amyx_card *card)
{
    if (!name || !card || !card->name[0])
        return false;
    /* SDL 3.4's ALSA backend names each card PCM "<card name>:<pcm name>"
     * (e.g. "Scarlett 18i20 USB:USB Audio"), where <card name> is the ALSA
     * card name, not the id. Two identical boards therefore get identical SDL
     * names; find_enum() treats >1 match as ambiguous. */
    size_t n = strlen(card->name);
    return strncmp(name, card->name, n) == 0 && name[n] == ':';
}

static SDL_AudioDeviceID find_enum(bool playback, const amyx_card *card, bool verbose, char *name, size_t namelen)
{
    int count = 0;
    SDL_AudioDeviceID *ids = playback ? SDL_GetAudioPlaybackDevices(&count) : SDL_GetAudioRecordingDevices(&count);
    SDL_AudioDeviceID found = 0;
    int matches = 0;
    for (int i = 0; ids && i < count; i++) {
        const char *n = SDL_GetAudioDeviceName(ids[i]);
        bool m = amyx_audio_name_matches(n, card);
        if (verbose)
            fprintf(stderr, "  [enum %s] id=%u %s \"%s\"\n", playback ? "play" : "rec ", ids[i], m ? "MATCH" : "     ", n ? n : "(null)");
        if (m) {
            matches++;
            if (!found) {
                found = ids[i];
                snprintf(name, namelen, "%s", n);
            }
        }
    }
    SDL_free(ids);
    if (matches > 1) {
        /* Several PCMs on the card, or several boards with the same card
         * name: the name doesn't identify hw:CARD=<id>,DEV=0 uniquely. */
        if (verbose)
            fprintf(stderr, "  [enum %s] %d devices match \"%s:\" - ambiguous\n", playback ? "play" : "rec ", matches,
                    card->name);
        return 0;
    }
    return found;
}

static bool open_one(amyx_audio *a, bool playback, SDL_AudioDeviceID devid, const amyx_audio_config *cfg, char *err, size_t errlen)
{
    const char *what = playback ? a->play_name : a->rec_name;
    SDL_AudioStream *s = SDL_OpenAudioDeviceStream(devid, &a->spec, playback ? cfg->play_cb : cfg->rec_cb, cfg->userdata);
    if (!s) {
        seterr(err, errlen, "SDL_OpenAudioDeviceStream(%s \"%s\"): %s", playback ? "playback" : "recording", what,
               SDL_GetError());
        return false;
    }
    SDL_AudioDeviceID logical = SDL_GetAudioStreamDevice(s);
    SDL_AudioSpec dev;
    int frames = 0;
    if (!SDL_GetAudioDeviceFormat(logical, &dev, &frames)) {
        seterr(err, errlen, "SDL_GetAudioDeviceFormat(%s): %s", playback ? "playback" : "recording", SDL_GetError());
        SDL_DestroyAudioStream(s);
        return false;
    }
    if (dev.freq != a->spec.freq || dev.channels != AMYX_CHANNELS || dev.format != AMYX_FORMAT) {
        seterr(err, errlen, "%s device format is %s/%dch/%d Hz, need %s/%dch/%d Hz (SDL would convert) - refusing",
               playback ? "playback" : "recording", SDL_GetAudioFormatName(dev.format), dev.channels, dev.freq,
               SDL_GetAudioFormatName(AMYX_FORMAT), AMYX_CHANNELS, a->spec.freq);
        SDL_DestroyAudioStream(s);
        return false;
    }
    /* Make the stream spec identical on both sides (it already is: the app side
     * is a->spec and the device side equals a->spec per the check above). */
    SDL_AudioSpec src, dst;
    if (SDL_GetAudioStreamFormat(s, &src, &dst) &&
        (src.format != dst.format || src.channels != dst.channels || src.freq != dst.freq)) {
        seterr(err, errlen, "%s stream is not a passthrough (%s/%d/%d -> %s/%d/%d)", playback ? "playback" : "recording",
               SDL_GetAudioFormatName(src.format), src.channels, src.freq,
               SDL_GetAudioFormatName(dst.format), dst.channels, dst.freq);
        SDL_DestroyAudioStream(s);
        return false;
    }
    if (playback) {
        a->play = s;
        a->play_dev = logical;
        a->play_frames = frames;
    } else {
        a->rec = s;
        a->rec_dev = logical;
        a->rec_frames = frames;
    }
    return true;
}

static bool try_enum(amyx_audio *a, const amyx_audio_config *cfg, char *err, size_t errlen)
{
    SDL_AudioDeviceID p = 0, r = 0;
    if (cfg->playback && !(p = find_enum(true, &a->card, cfg->verbose, a->play_name, sizeof a->play_name))) {
        seterr(err, errlen, "route enum: no unique SDL playback device named \"%s:...\" (card %s)", a->card.name, a->card.id);
        return false;
    }
    if (cfg->capture && !(r = find_enum(false, &a->card, cfg->verbose, a->rec_name, sizeof a->rec_name))) {
        seterr(err, errlen, "route enum: no unique SDL recording device named \"%s:...\" (card %s)", a->card.name, a->card.id);
        return false;
    }
    if (cfg->capture && !open_one(a, false, r, cfg, err, errlen))
        return false;
    if (cfg->playback && !open_one(a, true, p, cfg, err, errlen))
        return false;
    a->route_used = AMYX_ROUTE_ENUM;
    return true;
}

static bool try_hint(amyx_audio *a, const amyx_audio_config *cfg, char *err, size_t errlen)
{
    if (!driver_is_alsa()) {
        seterr(err, errlen, "route hint: needs SDL's alsa driver, current driver is '%s'",
               SDL_GetCurrentAudioDriver() ? SDL_GetCurrentAudioDriver() : "(none)");
        return false;
    }
    snprintf(a->alsa_name, sizeof a->alsa_name, "hw:CARD=%s,DEV=%d", a->card.id, AMYX_PCM_DEVICE);
    /* Set the generic and the per-direction hints (the per-direction ones take
     * precedence in SDL >= 3.2, so a user-set one can't redirect us). */
    SDL_SetHint(SDL_HINT_AUDIO_ALSA_DEFAULT_DEVICE, a->alsa_name);
    SDL_SetHint(SDL_HINT_AUDIO_ALSA_DEFAULT_PLAYBACK_DEVICE, a->alsa_name);
    SDL_SetHint(SDL_HINT_AUDIO_ALSA_DEFAULT_RECORDING_DEVICE, a->alsa_name);
    snprintf(a->play_name, sizeof a->play_name, "default playback -> %s", a->alsa_name);
    snprintf(a->rec_name, sizeof a->rec_name, "default recording -> %s", a->alsa_name);
    if (cfg->capture && !open_one(a, false, SDL_AUDIO_DEVICE_DEFAULT_RECORDING, cfg, err, errlen))
        return false;
    if (cfg->playback && !open_one(a, true, SDL_AUDIO_DEVICE_DEFAULT_PLAYBACK, cfg, err, errlen))
        return false;
    a->route_used = AMYX_ROUTE_HINT;
    return true;
}

static void close_streams(amyx_audio *a)
{
    if (a->play)
        SDL_DestroyAudioStream(a->play);
    if (a->rec)
        SDL_DestroyAudioStream(a->rec);
    a->play = a->rec = NULL;
    a->play_dev = a->rec_dev = 0;
}

bool amyx_audio_open(amyx_audio *a, const amyx_audio_config *cfg, char *err, size_t errlen)
{
    memset(a, 0, sizeof *a);
    a->spec.format = AMYX_FORMAT;
    a->spec.channels = AMYX_CHANNELS;
    a->spec.freq = cfg->rate > 0 ? cfg->rate : AMYX_RATE;

    if (cfg->sample_frames > 0) {
        char b[16];
        snprintf(b, sizeof b, "%d", cfg->sample_frames);
        SDL_SetHint(SDL_HINT_AUDIO_DEVICE_SAMPLE_FRAMES, b);
    }

    if (cfg->route == AMYX_ROUTE_SYSDEFAULT) {
        /* Explicit test route only (e.g. SDL_AUDIO_DRIVER=dummy smoke tests). */
        snprintf(a->play_name, sizeof a->play_name, "system default playback");
        snprintf(a->rec_name, sizeof a->rec_name, "system default recording");
        if ((cfg->capture && !open_one(a, false, SDL_AUDIO_DEVICE_DEFAULT_RECORDING, cfg, err, errlen)) ||
            (cfg->playback && !open_one(a, true, SDL_AUDIO_DEVICE_DEFAULT_PLAYBACK, cfg, err, errlen))) {
            close_streams(a);
            return false;
        }
        a->route_used = AMYX_ROUTE_SYSDEFAULT;
        return true;
    }

    if (!amyx_card_find(cfg->card_sel, &a->card)) {
        if (cfg->card_sel)
            seterr(err, errlen, "no ALSA card with id/index '%s'", cfg->card_sel);
        else
            seterr(err, errlen, "no AMYboard found (no ALSA card with id AMYboard* or USB VID %04x); "
                   "use --device-id to select a card explicitly", AMYX_USB_VID);
        return false;
    }
    a->have_card = true;

    /* Phase 0 finding (SDL 3.4.20 + alsa-lib 1.2.16): SDL's ALSA backend opens
     * an enumerated "<card>:<pcm>" device as "sysdefault:CARD=<id>,DEV=<n>",
     * which alsa-lib rejects ("Unknown parameter DEV") and which would be a
     * plug/dmix chain rather than hw: anyway. So auto tries the hint route
     * (hw:CARD=<id>,DEV=0, verified by owner check) first and enum second. */
    char e1[512] = "";
    if (cfg->route == AMYX_ROUTE_AUTO || cfg->route == AMYX_ROUTE_HINT) {
        if (try_hint(a, cfg, e1, sizeof e1))
            return true;
        close_streams(a);
        if (cfg->route == AMYX_ROUTE_HINT) {
            seterr(err, errlen, "%s", e1);
            return false;
        }
        if (cfg->verbose)
            fprintf(stderr, "%s; trying route enum\n", e1);
    }
    if (try_enum(a, cfg, err, errlen))
        return true;
    close_streams(a);
    if (*e1) {
        size_t l = strlen(err);
        snprintf(err + l, errlen - l, "; and %s", e1);
    }
    return false;
}

bool amyx_audio_alsa_hw_params(const amyx_audio *a, bool playback, char *out, size_t len)
{
    return a->have_card && amyx_pcm_proc_compact(a->card.index, playback, "hw_params", out, len);
}

bool amyx_audio_start(amyx_audio *a, char *err, size_t errlen)
{
    if (a->rec && !SDL_ResumeAudioStreamDevice(a->rec)) {
        seterr(err, errlen, "resume recording: %s", SDL_GetError());
        return false;
    }
    if (a->play && !SDL_ResumeAudioStreamDevice(a->play)) {
        seterr(err, errlen, "resume playback: %s", SDL_GetError());
        return false;
    }
    if (!a->have_card || !driver_is_alsa())
        return true;
    /* Anti-fallback check: the card's hw substreams must be owned by us. */
    if (a->play && !amyx_pcm_check_owner(a->card.index, true, 500, err, errlen))
        return false;
    if (a->rec && !amyx_pcm_check_owner(a->card.index, false, 500, err, errlen))
        return false;
    return true;
}

void amyx_audio_close(amyx_audio *a)
{
    close_streams(a);
}
