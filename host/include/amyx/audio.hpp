// libamyx audio: RtAudio on the board's hw: PCM, with the settings measured good on Linux
// (usb-expander-plan.md §4.1): one output-only and one input-only stream (never RtAudio's
// linked duplex stream, which silently starves playback), S16_LE at the board's native rate
// exactly (44100, or 48000 with the 48 kHz firmware; anything else is refused: RtAudio would
// pick the nearest rate, and nothing here resamples), 2 or 4 output channels, 2 input channels,
// SCHED_RR realtime threads, and an xrun monitor reading /proc/asound (RtAudio's own status
// flags never report ALSA xruns, because it sets stop_threshold = boundary).
//
// Threads: the output callback runs on RtAudio's output thread, the input callback on the
// input thread (both realtime when allowed), the xrun monitor on its own thread. The two audio
// callbacks run concurrently: give each its own buffers.
#pragma once

#include <atomic>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>

namespace amyx {

struct Board;

enum class AudioApi { Alsa, Jack };

struct AudioOptions {
    unsigned rate = 0;            // 0 = the board's native rate (Board::rate, else 44100);
                                  // explicit: must be what the board runs (else open() throws)
    unsigned frames = 128;        // period size (RtAudio bufferFrames); 64..1024
    unsigned periods = 2;         // ALSA periods (RtAudio numberOfBuffers)
    unsigned out_channels = 2;    // 2 or 4 (4 selects the board's 4-ch alt: OUT 3/4 = FX send)
    bool playback = true;
    bool capture = true;          // with implicit feedback the kernel runs capture anyway
    int rt_priority = 70;         // SCHED_RR priority; 0 = normal scheduling
    bool require_rt = false;      // start() throws if the audio threads didn't get SCHED_RR
    bool xrun_monitor = true;     // ALSA only
    AudioApi api = AudioApi::Alsa;
    std::string jack_match;       // JACK: device name substring (default: the card name)
};

// out: interleaved, frames * channels samples to fill (channels = out_channels).
using OutputFn = std::function<void(int16_t *out, unsigned frames, unsigned channels)>;
// in: interleaved, frames * channels captured samples (channels = 2).
using InputFn = std::function<void(const int16_t *in, unsigned frames, unsigned channels)>;

struct AudioInfo {
    std::string device;           // RtAudio device name, e.g. "AMYboard (USB Audio)"
    std::string api;              // "alsa" / "jack"
    unsigned rate = 0, frames = 0, periods = 0, out_channels = 0, in_channels = 0;
    bool rt_output = false, rt_input = false;  // the callback threads run SCHED_RR/FIFO
    std::string hw_params_out, hw_params_in;   // /proc/asound/.../hw_params, one line each
    double host_latency_ms = 0;   // playback buffer (frames * periods) in ms
};

struct XrunStats {
    uint64_t playback = 0;        // 10 ms samples with playback avail_max > buffer or delay < 0
    uint64_t capture = 0;         // samples with capture avail_max > buffer
    uint64_t samples = 0;         // monitor samples taken
    long playback_avail_max = 0, capture_avail_max = 0; // worst seen since open
    long buffer_out = 0, buffer_in = 0;  // ALSA buffer sizes (frames)
};

class Audio {
  public:
    Audio();
    ~Audio();
    Audio(const Audio &) = delete;
    Audio &operator=(const Audio &) = delete;

    // Opens the streams (paused). Throws amyx::Error with the reason (busy device, wrong rate,
    // missing 4-ch alt, ...).
    void open(const Board &board, const AudioOptions &opt, OutputFn out, InputFn in);
    void start();                 // capture first, then playback; checks ownership via /proc
    void stop();
    void close();
    bool is_open() const;
    bool is_running() const;

    AudioInfo info() const;       // complete after start()
    XrunStats xruns() const;
    uint64_t frames_played() const;
    uint64_t frames_captured() const;

  private:
    struct Impl;
    std::unique_ptr<Impl> d_;
};

} // namespace amyx
