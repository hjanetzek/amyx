/* amyx_midi.c - see amyx_midi.h */
#include "amyx_midi.h"

#include <errno.h>
#include <poll.h>
#include <stdio.h>
#include <string.h>
#include <strings.h>
#include <time.h>

static void sub_info_name(int card, int device, int sub, char *out, size_t len)
{
    snd_ctl_t *ctl;
    char hw[32];
    out[0] = 0;
    snprintf(hw, sizeof hw, "hw:%d", card);
    if (snd_ctl_open(&ctl, hw, SND_CTL_NONBLOCK) < 0)
        return;
    snd_rawmidi_info_t *info;
    snd_rawmidi_info_alloca(&info);
    snd_rawmidi_info_set_device(info, device);
    snd_rawmidi_info_set_subdevice(info, sub);
    /* the name is the same for both streams; try output first, then input */
    snd_rawmidi_info_set_stream(info, SND_RAWMIDI_STREAM_OUTPUT);
    if (snd_ctl_rawmidi_info(ctl, info) < 0) {
        snd_rawmidi_info_set_stream(info, SND_RAWMIDI_STREAM_INPUT);
        if (snd_ctl_rawmidi_info(ctl, info) < 0) {
            snd_ctl_close(ctl);
            return;
        }
    }
    snprintf(out, len, "%s", snd_rawmidi_info_get_subdevice_name(info));
    snd_ctl_close(ctl);
}

int amyx_midi_open(amyx_midi *m, int card, int device, int sub, int dirs)
{
    memset(m, 0, sizeof *m);
    m->card = card;
    m->device = device;
    m->sub = sub;
    snprintf(m->alsa_name, sizeof m->alsa_name, "hw:%d,%d,%d", card, device, sub);
    int err = snd_rawmidi_open((dirs & AMYX_MIDI_IN) ? &m->in : NULL, (dirs & AMYX_MIDI_OUT) ? &m->out : NULL,
                               m->alsa_name, SND_RAWMIDI_NONBLOCK);
    if (err < 0) {
        m->in = m->out = NULL;
        return err;
    }
    /* SND_RAWMIDI_NONBLOCK applies to open and I/O; make sure both handles are
     * non-blocking for I/O too. */
    if (m->in)
        snd_rawmidi_nonblock(m->in, 1);
    if (m->out)
        snd_rawmidi_nonblock(m->out, 1);
    sub_info_name(card, device, sub, m->sub_name, sizeof m->sub_name);
    return 0;
}

int amyx_midi_open_by_name(amyx_midi *m, int card, int device, const char *name, int dirs)
{
    for (int sub = 0; sub < 16; sub++) {
        char n[64];
        sub_info_name(card, device, sub, n, sizeof n);
        if (!n[0])
            continue;
        size_t nl = strlen(name);
        for (const char *p = n; *p; p++)
            if (strncasecmp(p, name, nl) == 0)
                return amyx_midi_open(m, card, device, sub, dirs);
    }
    return -ENOENT;
}

static long ms_now(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec * 1000L + ts.tv_nsec / 1000000L;
}

long amyx_midi_send(amyx_midi *m, const uint8_t *data, size_t len, int timeout_ms)
{
    if (!m->out)
        return -EBADF;
    size_t done = 0;
    long deadline = ms_now() + timeout_ms;
    while (done < len) {
        ssize_t w = snd_rawmidi_write(m->out, data + done, len - done);
        if (w > 0) {
            done += (size_t)w;
            continue;
        }
        if (w < 0 && w != -EAGAIN)
            return (long)w;
        long left = deadline - ms_now();
        if (left <= 0)
            return -ETIMEDOUT;
        struct pollfd pfd[4];
        int n = snd_rawmidi_poll_descriptors(m->out, pfd, 4);
        poll(pfd, (nfds_t)n, (int)left);
    }
    int err = snd_rawmidi_drain(m->out);
    return err < 0 ? err : (long)done;
}

long amyx_midi_poll(amyx_midi *m, int timeout_ms, amyx_midi_rx_cb cb, void *user)
{
    if (!m->in)
        return -EBADF;
    struct pollfd pfd[4];
    int n = snd_rawmidi_poll_descriptors(m->in, pfd, 4);
    int r = poll(pfd, (nfds_t)n, timeout_ms);
    if (r < 0)
        return errno == EINTR ? 0 : -errno;
    if (r == 0)
        return 0;
    unsigned short revents = 0;
    snd_rawmidi_poll_descriptors_revents(m->in, pfd, (unsigned)n, &revents);
    if (revents & (POLLERR | POLLHUP | POLLNVAL))
        return -ENODEV; /* device unplugged / re-enumerating */
    long total = 0;
    uint8_t buf[256];
    for (;;) {
        ssize_t got = snd_rawmidi_read(m->in, buf, sizeof buf);
        if (got == -EAGAIN || got == 0)
            break;
        if (got < 0)
            return total ? total : (long)got;
        if (cb)
            cb(user, buf, (size_t)got);
        total += got;
    }
    return total;
}

void amyx_midi_close(amyx_midi *m)
{
    if (m->in)
        snd_rawmidi_close(m->in);
    if (m->out)
        snd_rawmidi_close(m->out);
    m->in = m->out = NULL;
}
