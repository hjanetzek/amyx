// libamyx control client: the expander firmware's SysEx control channel on cable 0 (Synth).
//
// Wire format (tulip/amyboard/usb_midi.c): request F0 00 03 45 'z' 'X' <cmd> [ascii args] F7,
// reply F0 00 03 45 'z' 'X' <cmd> <ascii text> F7 on the same cable ('?' for an unknown
// command). Replies carry no request id, so Control serializes requests (one in flight per
// Control object; concurrent calls from several threads queue up) and matches the reply by its
// command byte. Several Control objects on one board (e.g. two processes through the shareable
// sequencer) can mismatch each other's replies of the same command: use one per board.
//
// Commands wrapped here:
//   I                    info()            firmware, date, partition, AMY block/DMA, cables
//   S / S R              stats(reset)      audio rings, under/overruns, clock correction, MIDI counters
//   A [k=v;...]          audio() / audio_set()   mix, ch34, source, prefill, in_target
//   C G | C S <text> | C W | C K ch,lo,hi | C R ch,volts | C T    CV engine
//   R / B0 / B1          reboot(): plain / ROM bootloader / other OTA slot (stock firmware)
// After a reboot the board re-enumerates (new card index / sequencer client possible): close the
// MidiPort/Audio objects, then amyx::wait_for_board(serial, ...) and open them again.
#pragma once

#include <chrono>
#include <map>
#include <memory>
#include <string>

namespace amyx {

class MidiPort;

using KeyValues = std::map<std::string, std::string>;
// "a=1;b=x" (also ',' separated) -> map; entries without '=' are skipped.
KeyValues parse_kv(const std::string &text, const char *seps = ";");

struct BoardInfo {
    std::string firmware, date, mode, partition;
    int block = 0, dma_blocks = 0, cables = 0;
    KeyValues raw;
};

struct BoardStats {
    unsigned alt_out = 0, alt_in = 0;            // current UAC2 alt settings (0 = not streaming)
    unsigned long out_ring_min = 0, out_ring_max = 0, in_ring_min = 0, in_ring_max = 0; // frames
    unsigned long out_under = 0, out_over = 0, in_under = 0, in_over = 0;
    long corr_ppm = 0;                            // IN packet-size steering
    unsigned long rx[3] = {0, 0, 0}, tx[3] = {0, 0, 0}; // USB-MIDI packets per cable
    unsigned long din_rx = 0, din_tx = 0;         // TRS MIDI bytes
    unsigned long drop_synth = 0, drop_tx = 0;
    KeyValues raw;
};

struct AudioSettings {
    std::string mix;       // usb+amy | usb_only | amy_only
    std::string ch34;      // amy (OUT 3/4 into AMY's AUDIO_EXT0/1) | dry (to the DAC) | off
    std::string source;    // USB IN: adc | loopback (OUT 1/2 digitally) | sine (440 Hz test)
    unsigned prefill = 0, in_target = 0;
    unsigned alt_out = 0, alt_in = 0;
    KeyValues raw;
};

struct CvStats {
    unsigned long rx = 0, tx = 0, dac = 0, dac_err = 0, coalesced = 0, render = 0, conflicts = 0, limited = 0,
                  writer_max_us = 0;
    KeyValues raw;
};

struct CvConfig {
    std::string text;                  // full config text, as the firmware prints it
    KeyValues out[2], in[2];           // per jack: "src"/"mode" plus the keys
    std::string out_src(int i) const;  // e.g. "pitch"
    std::string in_mode(int i) const;  // e.g. "cc"
};

enum class Reboot { Plain, Bootloader, OtherSlot };

class Control {
  public:
    // port: an open MidiPort on Role::Synth with input and output. Control attaches a listener;
    // the port must outlive the Control object.
    explicit Control(MidiPort &synth_port);
    ~Control();
    Control(const Control &) = delete;
    Control &operator=(const Control &) = delete;

    std::chrono::milliseconds timeout{1000};

    // Raw request: returns the reply text. Throws Timeout, or Error for a '?' reply.
    std::string request(char cmd, const std::string &args = "");
    std::string request(char cmd, const std::string &args, std::chrono::milliseconds t);

    BoardInfo info();
    BoardStats stats(bool reset = false);      // reset: the counters after this reading
    AudioSettings audio();
    AudioSettings audio_set(const std::string &kv);   // "mix=usb_only;ch34=dry"
    AudioSettings audio_set(const KeyValues &kv);

    CvConfig cv_config();
    void cv_set(const std::string &text);       // e.g. "o0=pitch,ch=1;i0=cc,cc=74"; throws on error
    void cv_save();                             // NVS; throws if refused (USB audio streaming)
    std::string cv_calibrate(int ch, double measured_at_minus5, double measured_at_plus5); // "ok gain=.. offset=.."
    void cv_ref(int ch, double nominal_volts);  // uncalibrated output for metering
    CvStats cv_stats();

    // Sends the command and returns the board's acknowledgement text (it restarts ~100 ms
    // later). OtherSlot throws if the other OTA slot holds no valid app.
    std::string reboot(Reboot kind = Reboot::Plain);

  private:
    struct Impl;
    std::unique_ptr<Impl> d_;
};

} // namespace amyx
