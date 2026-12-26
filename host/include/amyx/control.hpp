// libamyx control client: the expander firmware's SysEx control channel on cable 0 (Synth).
//
// Wire format (firmware/expander/usb_midi.c): request F0 00 03 45 'z' 'X' <cmd> [ascii args] F7,
// reply F0 00 03 45 'z' 'X' <cmd> <ascii text> F7 on the same cable ('?' for an unknown
// command). Optional request id: '@' id_hi id_lo (7 bits each) before <cmd>; the reply then
// carries the same three bytes. Control always sends an id (random start per object) and matches
// replies by it, so several threads, Control objects or processes (through the shareable
// sequencer) can use one board concurrently. With older firmware (no "rid" in info caps) the
// first request gets a plain '?' reply: Control then falls back to the legacy mode (requests
// serialized per object, replies matched by command byte; one client per board).
//
// Commands wrapped here:
//   I                    info()            firmware, date, partition, AMY block/DMA, cables
//   S / S R              stats(reset)      audio rings, under/overruns, clock correction, MIDI counters
//   A [k=v;...]          audio() / audio_set()   mix, ch34, source, prefill, in_target
//   M [din_to_synth=0|1;amy_to_din=0|1]   midi_routing() / midi_routing_set()
//   C G | C S <text> | C W | C K ch,lo,hi | C R ch,volts | C T    CV engine
//   C L | C A mask | C P ch,point,volts | C X o<ch>|i<ch>          calibrations, CV-in calibration
//   R / B0 / B1          reboot(): plain / ROM bootloader / other OTA slot (stock firmware)
// After a reboot the board re-enumerates (new card index / sequencer client possible): close the
// MidiPort/Audio objects, then amyx::wait_for_board(serial, ...) and open them again.
#pragma once

#include <chrono>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace amyx {

class MidiPort;

using KeyValues = std::map<std::string, std::string>;
// "a=1;b=x" (also ',' separated) -> map; entries without '=' are skipped.
KeyValues parse_kv(const std::string &text, const char *seps = ";");

struct BoardInfo {
    std::string firmware, date, mode, partition;
    int block = 0, dma_blocks = 0, cables = 0;
    unsigned rate = 0;            // "rate=" (sample rate), 0 if the firmware doesn't report it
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

struct MidiRouting {
    bool din_to_synth = false;   // TRS MIDI in also goes to AMY (it always goes to cable 1)
    bool amy_to_din = false;     // AMY's own MIDI out goes to the TRS out (cable 1 always does)
    KeyValues raw;
};

// actual = gain * nominal + offset, per CV out (DAC) and CV in (ADC). valid = false: nominal.
struct CvCalibration {
    struct Entry {
        double gain = 1, offset = 0;
        bool valid = false;
    };
    Entry out[2], in[2];
    std::string text;
};

// DSP slot host (native firmware, caps "dsp"; SysEx 'D', docs/usb_interface.md §5b).
struct DspParam {
    std::string name, unit;
    double min = 0, max = 0, def = 0;
    unsigned flags = 0;            // AMYX_DSP_PARAM_* (1 = log, 2 = stepped, 4 = output)
    std::string group;             // API v5 display group ("" = none)
    bool output = false;           // API v5 read-only monitor value (never set)
    bool has_value = false;        // a loaded instance exists (DspPluginInfo::slot)
    double value = 0;              // its current value (get_param, else the host-tracked value)
    // API v8 param_info (D I; empty = none): display label (<= 16), short label (<= 10), scale
    // points on a continuous param (value, label)
    std::string label, short_label;
    std::vector<std::pair<double, std::string>> points;
};

struct DspPluginInfo {
    std::string name, category, version, license, description;
    std::string display_name;      // API v10 descriptor display_name ("" = none)
    std::string events;            // supported optional calls: n(ote) b(end) t(empo) m(idi) s(tr) r(eset)
    unsigned api = 0;
    std::vector<std::string> presets;
    std::vector<DspParam> params;
    int slot = -1;                 // the loaded instance the param values come from (-1 = none)
    KeyValues raw;
};

struct DspSlot {
    int index = 0;
    bool loaded = false;
    std::string plugin, category, mode, state;   // mode ser|par; state on|loading|retiring
    int core = 1;                  // 1 = inline (audio task), 0 = core-0 worker (+1 block latency)
    bool bypass = false, auto_bypassed = false, forward = false;
    int mpe = -1;                  // API v9 plugins: 1 MPE zones, 0 plain MIDI; -1 = not a v9 plugin
    double est = 0, mean = 0, max = 0;           // % of the block's cycle budget
    unsigned long overruns = 0, misses = 0, auto_count = 0, queue_drops = 0;
    // voice-parallel split (4i; empty split = not a split slot): est = core 1's admitted share
    std::string split;             // on | serial | admit_serial | off
    double est0 = 0, c0 = 0, wait = 0;   // core 0's admitted share, mean core-0 parts, mean barrier wait (%)
    unsigned long part_late = 0, steals = 0, split_off = 0;
    // frames process() rendered since the load / since the last reset (compare protocol; sampled
    // in the same audio block as DspStatus::usb_out_frames)
    unsigned long long frames_load = 0, frames_reset = 0;
    KeyValues raw;
};

struct DspStatus {
    std::vector<DspSlot> slots;
    double total = 0, total_max = 0, worker = 0, worker_max = 0;   // % of the block budget
    unsigned long worker_misses = 0, overrun_blocks = 0;
    std::string capture;           // src (USB IN = adc/loopback/sine) | dac (device compare)
    unsigned long long usb_out_frames = 0;   // USB OUT frames consumed since the playback stream started
    bool frames_sampled = false;   // the frame counters come from one audio block
    double bend_range = 2;
    KeyValues raw;
};

// Per-slot runtime cycle stats since the slot's last reset (SysEx D H, 4g profiling).
struct DspSlotCycles {
    int slot = 0;
    std::string plugin;
    int core = 1;                  // 1 inline, 0 worker
    unsigned long blocks = 0;      // processed blocks
    unsigned long mean = 0, p99 = 0, max = 0;   // CPU cycles per block (p99: 1/8-octave histogram edge)
    unsigned long misses = 0;      // worker misses (0 inline)
    unsigned long swaps = 0, late_swaps = 0;   // background-prepared swaps (API v4 swap_stats), since the reset
    unsigned long bg_max = 0;      // longest background() call, cycles (since load)
    // voice-parallel split (API v6, 4i; empty split = not a split slot). mean/p99/max above are
    // then the core-1 critical path (own parts + barrier wait + num_parts + mix).
    std::string split;             // on | serial (tripped) | admit_serial | off (D O split=off)
    unsigned long c0_mean = 0, c0_p99 = 0, c0_max = 0;   // core-0 part cycles per block
    unsigned long part_p99 = 0, part_max = 0;            // one part
    unsigned long mix_p99 = 0, mix_max = 0;              // num_parts + process_mix
    unsigned long wait_p99 = 0, wait_max = 0;            // core 1 at the barrier
    unsigned long part_late = 0, steals = 0, split_off = 0;   // since the reset
};
struct DspCycles {
    std::vector<DspSlotCycles> slots;
    unsigned long budget = 0;      // cycles per block (100 %)
    unsigned rate = 0, block = 0, wdelay = 1;
    KeyValues raw;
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

    // CV calibrations (RAM; cv_save() stores them in NVS, refused while USB audio streams).
    CvCalibration cv_calibration();
    // Automatic CV-in calibration: patch CV out N -> CV in N. The (calibrated, if saved) outputs
    // go to -4 V and +5 V and the inputs are fitted. mask: 1 = in 1, 2 = in 2, 3 = both. ~0.3 s.
    CvCalibration cv_calibrate_in_auto(int mask = 3);
    // Manual: a known voltage (meter) at CV in <ch>: point 0 low, then point 1 high (>= 1 V apart,
    // <= +6.3 V, the ADC window). Point 1 computes the calibration.
    std::string cv_calibrate_in_point(int ch, int point, double volts);
    CvCalibration cv_calibration_clear(bool output, int ch);

    // TRS MIDI routing flags (not stored in NVS: defaults off after every boot).
    MidiRouting midi_routing();
    MidiRouting midi_routing_set(const std::string &kv);   // "din_to_synth=1;amy_to_din=0"
    MidiRouting midi_routing_set(std::optional<bool> din_to_synth, std::optional<bool> amy_to_din);

    // ---- DSP slots (native firmware) ----
    KeyValues dsp_summary();                          // L: plugins, slots, block, budget, arenas
    std::vector<std::string> dsp_plugins();           // plugin names
    DspPluginInfo dsp_plugin(const std::string &name);
    DspStatus dsp_status();
    // Loads a plugin into slot 0..3 (replacing what's there). core 0 = worker. Returns "ok ... est=x%".
    // Throws if the plugin is unknown, needs too much memory or the core's cycle budget is exceeded.
    // init: initial parameter values "<param>=<value> ..." (applied before the cost measurement).
    // core: 1 inline, 0 worker, -1 = the plugin's profile (inline without one)
    // measure: profiling load (D A measure=1): admission ignores the profile and uses only the
    // load-time noise estimate; worker limit 100 % of a block. The slot shows profiling=1 in D S.
    // mpe: API v9 plugins only: the forwarded MIDI through MPE zones (D A mpe=1; all channels)
    std::string dsp_load(int slot, const std::string &plugin, int core = -1, bool parallel = false, bool forward = false,
                         const std::string &init = "", bool measure = false, bool mpe = false);
    void dsp_unload(int slot);
    KeyValues dsp_set(int slot, const std::string &param, double value);   // returns all values ("v|text")
    // all values ("v|text"); meters: plus "@in_l", "@in_r", "@out_l", "@out_r" in dBFS (peak, held
    // ~0.5 s, falling ~20 dB/s, floor -90; the board meters only while they are polled)
    KeyValues dsp_params(int slot, bool meters = false);
    // the text of each step of a stepped param (D E): labels[k] belongs to value from + k;
    // truncated: more steps than the board lists (64)
    std::vector<std::string> dsp_enum(const std::string &plugin, const std::string &param, int *from = nullptr,
                                      bool *truncated = nullptr);
    void dsp_bypass(int slot, bool on);               // off also clears an auto-bypass
    // cable-0 notes/bend/clock/MIDI -> slot (channel 0 = all); mpe (API v9 plugins): -1 = unchanged,
    // 0 = plain MIDI (synthesized note ids), 1 = MPE zones (D F ... mpe=1; the channel filter is off)
    void dsp_forward(int slot, bool on, int channel = 0, int mpe = -1);
    void dsp_preset(int slot, int preset);
    void dsp_reset(int slot);                         // clear tails
    // "src=cc|nrpn|pb|cv0|cv1,ch=0..16,num=N,slot=S,param=P[,lo=..,hi=..,curve=lin|log|sq]" -> map index
    int dsp_map(const std::string &kv);
    std::string dsp_maps();                           // "m0=cc/1/7>0.0[-60,0,lin];..." or "none"
    void dsp_unmap(int index);                        // -1 = all
    KeyValues dsp_options(const std::string &kv = "");   // cap=src|dac bend=<st> tempo=<bpm>
    void dsp_reset_stats();
    DspCycles dsp_cycles(int slot = -1);              // D H [slot]
    void dsp_cycles_reset(int slot = -1);             // D H R <slot|*>

    // true once the board answered with request ids (expander firmware with caps "rid").
    bool uses_request_ids() const;
    // Replies with request ids of other clients on the same port (seen and ignored).
    unsigned long foreign_replies() const;

    // Sends the command and returns the board's acknowledgement text (it restarts ~100 ms
    // later). OtherSlot throws if the other OTA slot holds no valid app.
    std::string reboot(Reboot kind = Reboot::Plain);

  private:
    struct Impl;
    std::unique_ptr<Impl> d_;
};

} // namespace amyx
