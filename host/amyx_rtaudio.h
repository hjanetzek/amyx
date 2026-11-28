/* amyx_rtaudio.h - C API over RtAudio (C++) for the AMYboard: duplex
 * S16/2ch/44100 with a single callback, ALSA hw: or JACK.
 *
 * ALSA: RtAudio 6 names devices "<card name> (<pcm id>)" and opens them as
 * "hw:<card id>,<dev>"; we pick the entry for card->name and PCM 0 (if several
 * boards share the name, the n-th entry in card-index order), then verify via
 * /proc that this process owns hw:<card>,0. JACK: picks the first device whose
 * name contains the card name (e.g. a PipeWire node), else fails. */
#ifndef AMYX_RTAUDIO_H
#define AMYX_RTAUDIO_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "amyx_card.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum { AMYX_RT_ALSA, AMYX_RT_JACK } amyx_rt_api;

/* status bits passed to the callback (RtAudio's) */
#define AMYX_RT_INPUT_OVERFLOW 1u
#define AMYX_RT_OUTPUT_UNDERFLOW 2u

/* out: interleaved frames*2 to fill (NULL if no playback);
 * in: interleaved frames*2 captured (NULL if no capture). */
typedef void (*amyx_rt_cb)(void *ud, int16_t *out, const int16_t *in, unsigned frames, unsigned status);

typedef struct {
    amyx_rt_api api;
    const amyx_card *card;     /* required for ALSA; JACK: name filter (NULL = default device) */
    unsigned rate;             /* 44100 */
    unsigned frames;           /* period / buffer frames */
    unsigned nbuffers;         /* ALSA periods (StreamOptions.numberOfBuffers) */
    int rt_prio;               /* >0: RTAUDIO_SCHEDULE_REALTIME with this priority */
    bool playback, capture;
    unsigned out_channels;     /* playback channels: 2 (default) or 4 (UAC2 alt 2; the callback still
                                * fills 2 ch, which are copied to ch 3/4) */
    bool split;                /* two RtAudio streams (output-only + input-only, two threads)
                                * instead of one linked duplex stream; see README */
    amyx_rt_cb cb;
    void *userdata;
} amyx_rt_config;

typedef struct amyx_rt amyx_rt;

typedef struct {
    char device_name[160];     /* RtAudio device name used */
    unsigned rate;             /* getStreamSampleRate() */
    unsigned frames;           /* actual buffer frames */
    long latency;              /* getStreamLatency() (frames) */
    char api_name[32];
} amyx_rt_info;

amyx_rt *amyx_rt_open(const amyx_rt_config *cfg, amyx_rt_info *info, char *err, size_t errlen);
bool amyx_rt_start(amyx_rt *r, char *err, size_t errlen);
void amyx_rt_close(amyx_rt *r);
/* Print RtAudio's device list for an API (for `list`). */
void amyx_rt_list(amyx_rt_api api);
const char *amyx_rt_version(void);

#ifdef __cplusplus
}
#endif
#endif
