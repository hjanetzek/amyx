/* amyx_audio.h - open the AMYboard's USB audio through SDL3 (ALSA backend).
 *
 * Implements both device-selection routes of usb-expander-plan.md §4.1
 * (route auto = hint first, then enum; see amyx_audio.c for the reason):
 *   enum : pick the SDL-enumerated device whose name matches the card
 *   hint : set SDL_HINT_AUDIO_ALSA_DEFAULT_{PLAYBACK,RECORDING}_DEVICE to
 *          "hw:CARD=<id>,DEV=0" and open SDL_AUDIO_DEVICE_DEFAULT_*
 * It never silently uses the system default device: if neither route works,
 * open fails. After opening, the device format must be exactly AMYX_RATE /
 * AMYX_CHANNELS / AMYX_FORMAT and the stream is created with that same spec on
 * both sides, so SDL does no conversion. With the ALSA driver the owner of
 * /proc/asound/cardN/pcm0{p,c}/sub0 is checked after start, which proves the
 * stream really went to the AMYboard's hw device. */
#ifndef AMYX_AUDIO_H
#define AMYX_AUDIO_H

#include <SDL3/SDL.h>
#include <stdbool.h>
#include <stddef.h>

#include "amyx_card.h"

#ifdef __cplusplus
extern "C" {
#endif

#define AMYX_RATE 44100
#define AMYX_CHANNELS 2
#define AMYX_FORMAT SDL_AUDIO_S16
#define AMYX_PCM_DEVICE 0

typedef enum {
    AMYX_ROUTE_AUTO,       /* hint, then enum (see amyx_audio_open for why) */
    AMYX_ROUTE_ENUM,
    AMYX_ROUTE_HINT,
    AMYX_ROUTE_SYSDEFAULT, /* explicit test-only: system default device, no card checks */
} amyx_route;

typedef struct {
    const char *card_sel;  /* ALSA card id or index; NULL = autodetect AMYboard */
    int sample_frames;     /* SDL_HINT_AUDIO_DEVICE_SAMPLE_FRAMES; 0 = leave unset */
    int rate;              /* 0 = AMYX_RATE. Anything else is for testing on other cards only. */
    amyx_route route;
    bool playback, capture;
    SDL_AudioStreamCallback play_cb; /* get-callback (may be NULL) */
    SDL_AudioStreamCallback rec_cb;  /* put-callback (may be NULL) */
    void *userdata;
    bool verbose;
} amyx_audio_config;

typedef struct {
    bool have_card;
    amyx_card card;
    amyx_route route_used;
    SDL_AudioSpec spec;
    SDL_AudioStream *play, *rec;
    SDL_AudioDeviceID play_dev, rec_dev; /* logical device ids */
    int play_frames, rec_frames;         /* device buffer size reported by SDL */
    char play_name[256], rec_name[256];
    char alsa_name[96];                  /* hint route: ALSA PCM name used */
} amyx_audio;

const char *amyx_route_name(amyx_route r);
bool amyx_route_parse(const char *s, amyx_route *out);

/* Set SDL_HINT_AUDIO_DRIVER=alsa (an SDL_AUDIO_DRIVER env var still wins) and
 * init the audio subsystem only. */
bool amyx_audio_init(char *err, size_t errlen);
void amyx_audio_quit(void);

/* Does an SDL device name look like the given card? */
bool amyx_audio_name_matches(const char *sdl_name, const amyx_card *card);

/* Open (paused). On failure, everything is closed and err explains why. */
bool amyx_audio_open(amyx_audio *a, const amyx_audio_config *cfg, char *err, size_t errlen);

/* Resume capture then playback (implicit feedback: playback runs off capture),
 * then verify (ALSA driver + card known) that this process owns the card's hw
 * PCM substreams. */
bool amyx_audio_start(amyx_audio *a, char *err, size_t errlen);

/* Copy /proc/asound/cardN/pcm0{p,c}/sub0/hw_params (one line, compacted) into buf. */
bool amyx_audio_alsa_hw_params(const amyx_audio *a, bool playback, char *buf, size_t len);

void amyx_audio_close(amyx_audio *a);

#ifdef __cplusplus
}
#endif

#endif
