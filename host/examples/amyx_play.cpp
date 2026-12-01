// amyx_play -- template for a C++ program driving the AMYboard (amyx firmware) through libamyx.
//
// Opens the first board (or the one given by serial/card id), plays a 440 Hz sine on OUT 1/2
// and a 660 Hz sine on OUT 3/4 (the 4-channel alt setting; with the board's default ch34=amy
// those reach AMY's AUDIO_EXT0/1 oscillators, with ch34=dry they go straight to the line out),
// plays a note on the Synth port (AMY), sets a pitch + gate on the CV port (CV out 1 = 1 V/oct
// from note 60 = 0 V, CV out 2 = gate, the firmware defaults), and prints the board's stats.
//
//   amyx_play [board] [seconds]
//   build: c++ -std=c++17 -O2 amyx_play.cpp $(pkg-config --cflags --libs amyx)
#include <amyx/amyx.hpp>

#include <atomic>
#include <cmath>
#include <cstdio>
#include <thread>

int main(int argc, char **argv)
{
    std::string sel = argc > 1 ? argv[1] : "";
    int seconds = argc > 2 ? atoi(argv[2]) : 5;
    try {
        // 1. find the board
        auto board = amyx::find_board(sel);
        if (!board) {
            fprintf(stderr, "no AMYboard found\n");
            return 2;
        }
        printf("board %s (card %d, serial %s), %u out / %u in channels\n", board->id.c_str(), board->card,
               board->serial.c_str(), board->max_out_channels, board->max_in_channels);

        // 2. MIDI: Synth (also carries the control channel) and CV, sequencer with rawmidi fallback
        amyx::MidiPort synth, cv;
        synth.open(*board, amyx::Role::Synth);
        cv.open(*board, amyx::Role::Cv, amyx::MidiApi::Auto, false, true);
        amyx::Control ctl(synth);
        amyx::BoardInfo info = ctl.info();
        printf("firmware %s (%s), AMY block %d\n", info.firmware.c_str(), info.date.c_str(), info.block);
        amyx::AudioSettings as = ctl.audio();
        printf("audio: mix=%s ch34=%s source=%s\n", as.mix.c_str(), as.ch34.c_str(), as.source.c_str());

        // 3. audio: 4 out channels, measured-good defaults (128 x 2, split streams, SCHED_RR 70)
        amyx::AudioOptions opt;
        opt.out_channels = board->max_out_channels >= 4 ? 4 : 2;
        double ph12 = 0, ph34 = 0;
        const double amp = 0.1 * 32767;           // -20 dBFS: keep it quiet
        std::atomic<float> in_peak{0};
        amyx::Audio audio;
        audio.open(*board, opt,
                   [&](int16_t *out, unsigned frames, unsigned ch) {   // RtAudio output thread
                       for (unsigned i = 0; i < frames; i++) {
                           int16_t a = (int16_t)lrint(amp * sin(ph12)), b = (int16_t)lrint(amp * sin(ph34));
                           ph12 = fmod(ph12 + 2 * M_PI * 440 / amyx::kSampleRate, 2 * M_PI);
                           ph34 = fmod(ph34 + 2 * M_PI * 660 / amyx::kSampleRate, 2 * M_PI);
                           out[i * ch + 0] = out[i * ch + 1] = a;
                           if (ch == 4)
                               out[i * ch + 2] = out[i * ch + 3] = b;
                       }
                   },
                   [&](const int16_t *in, unsigned frames, unsigned ch) {  // RtAudio input thread
                       float p = 0;
                       for (unsigned i = 0; i < frames * ch; i++)
                           p = std::max(p, (float)std::abs(in[i]) / 32768.0f);
                       if (p > in_peak)
                           in_peak = p;
                   });
        audio.start();
        amyx::AudioInfo ai = audio.info();
        printf("audio: %s, %u ch out, %u x %u frames (%.1f ms host buffer), RT %s/%s\n", ai.device.c_str(),
               ai.out_channels, ai.frames, ai.periods, ai.host_latency_ms, ai.rt_output ? "yes" : "no",
               ai.rt_input ? "yes" : "no");

        // 4. a note on AMY (Synth port, channel 1) and a pitch + gate on CV out 1/2 (CV port)
        synth.note_on(1, 60, 100);
        cv.note_on(1, 72, 100);          // CV out 1 = +1.000 V (one octave above note 60), CV out 2 = gate
        for (int s = 0; s < seconds; s++) {
            std::this_thread::sleep_for(std::chrono::seconds(1));
            amyx::BoardStats st = ctl.stats();
            amyx::XrunStats x = audio.xruns();
            printf("t=%ds in peak %.3f | board alt %u/%u out_ring %lu-%lu under %lu over %lu corr %+ld ppm | host xruns %llu/%llu\n",
                   s + 1, (double)in_peak.exchange(0), st.alt_out, st.alt_in, st.out_ring_min, st.out_ring_max,
                   st.out_under, st.out_over, st.corr_ppm, (unsigned long long)x.playback,
                   (unsigned long long)x.capture);
        }
        synth.note_off(1, 60);
        cv.note_off(1, 72);
        audio.close();
        return 0;
    } catch (const amyx::Error &e) {
        fprintf(stderr, "error: %s\n", e.what());
        return 2;
    }
}
