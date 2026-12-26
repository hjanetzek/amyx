// slot_host.hpp -- the host harness's DSP slot host (amyx_dsp.h, API v2).
//
// Same semantics as the ESP slot host (plan Phase 4c):
//   - float busses, non-interleaved: 6 inputs (ADC L/R, USB OUT 1-4), 4 outputs
//     (DAC L/R, USB IN 1/2); outputs are pre-filled with the dry routing, then
//     the slots run in series, each seeing the same inputs and the outputs the
//     previous slot left;
//   - fixed block size n (default 32) at 44.1 kHz; the last block of a run may be shorter;
//   - single-thread contract: set_param / events / process run on the thread
//     that calls process_block(); other threads only enqueue (lock-free SPSC
//     queue, one producer thread) and the queue is drained between blocks;
//   - mem / fast_mem from the host: 16-byte aligned, zeroed;
//   - MIDI parsed into note_on/off (note_on vel 0 -> note_off), all_notes_off
//     (CC 120/123), pitch_bend (host bend range), tempo (MIDI clock or set_tempo);
//     CC -> param mappings applied by the host; everything else -> midi(). Plugins with the
//     API v9 per-note events get MIDI through the MPE translator instead (dsp/mpe/amyx_mpe.h:
//     note ids, MPE zones -> note_on_ex/note_off_ex/note_expr; SlotHost::mpe, set_mpe()).
#pragma once

#include "amyx_dsp.h"
#include "amyx_mpe.h"
#include "amyx_host_svc.h"

#include <array>
#include <atomic>
#include <cstdint>
#include <memory>
#include <string>
#include <condition_variable>
#include <functional>
#include <mutex>
#include <thread>
#include <vector>

namespace amyx_dsp {

// static registry (generated from dsp/plugins.list)
const std::vector<const amyx_dsp_plugin_t *> &registry();
const amyx_dsp_plugin_t *find_plugin(const std::string &name);
// blocks of n frames until a requested background swap has happened: API v7 swap_frames when set,
// else swap_blocks (counted in blocks of the board's 32 frames, the host's n here)
inline uint32_t swap_wait_blocks(const amyx_dsp_plugin_t *p, uint32_t n)
{
    if (p->swap_frames && n)
        return (p->swap_frames + n - 1) / n;
    return p->swap_blocks;
}
// dlopen() a .so exporting `amyx_dsp_plugin`; the handle stays open for the process lifetime
const amyx_dsp_plugin_t *load_so(const std::string &path, std::string *err);

const char *category_name(uint32_t c);
const char *bus_in_name(int i);    // "adc_l", "usb1", ...
const char *bus_out_name(int i);   // "dac_l", "usb_in1", ...
int bus_in_from(const std::string &s);
int bus_out_from(const std::string &s);

struct Event {
    enum Type : uint8_t { SetParam, Midi, Tempo, Preset, Reset, Cv, CvMap } type;
    // Cv: index = CV in channel (0/1), value = volts (the CV loop: CV out -> CV in)
    // CvMap: index = CV in channel, slot/value = param index in msg[0..1] (le16), lo/hi as floats in msg[2..9]
    int16_t slot;          // -1 = all slots (MIDI, tempo)
    uint16_t index;
    float value;
    uint8_t len;
    uint8_t msg[61];       // MIDI (SysEx up to 61 bytes inline)
};

struct CcMap {
    int cc;                // 0..127, or -1 = pitch bend, -2 = channel pressure
    int ch;                // 1..16, 0 = omni
    int slot;
    uint32_t param;
    float lo, hi;
    bool log;
};

// API v6 part scratch guards: kCanary floats with this bit pattern after every channel
const uint32_t kCanary = 4;
const float kCanaryValue = -1.2345678e-31f;

struct Slot {
    const amyx_dsp_plugin_t *p = nullptr;
    std::string label;
    void *mem = nullptr, *fast = nullptr;
    size_t mem_size = 0, fast_size = 0;
    std::vector<float> values;     // current parameter values (host view)
    int midi_ch = 0;               // 0 = omni
    // checks
    uint64_t subnormals = 0, nonfinite = 0, overs = 0;   // in this slot's outputs after process()
    double peak = 0;
    // API v6 parts: host-owned scratch, max_parts x part_channels channels of `part_frames`
    // floats, each followed by kCanary guard floats (checked after every split block)
    std::vector<float> part_buf;
    uint32_t part_frames = 0, part_stride = 0;
    uint64_t split_blocks = 0, canary_hits = 0, part_out_writes = 0;   // (checks: writes outside scratch)
    double part_ns = 0, mix_ns = 0, part_max_ns = 0;   // split timing (serial mode)
    double last_part_ns = 0, last_mix_ns = 0;          // the last block: its slowest part, num_parts+mix
    uint32_t parts_max = 0;
    // API v9: the MIDI -> per-note event translator (plugins with note_on_ex; null otherwise)
    std::shared_ptr<amyx_mpe_t> mpe;
    // API v10: the host services of this instance (plugins with init_ex; null otherwise). The
    // shared references it holds are dropped with it.
    std::shared_ptr<amyx_hsvc_t> svc;
};

class SlotHost {
  public:
    explicit SlotHost(float sample_rate = 44100.0f, uint32_t block = 32);
    ~SlotHost();
    SlotHost(const SlotHost &) = delete;
    SlotHost &operator=(const SlotHost &) = delete;

    // returns the slot index; throws std::runtime_error (mem_req/init failure, API version)
    int add(const amyx_dsp_plugin_t *p, const std::string &label = "");
    size_t size() const { return slots_.size(); }
    Slot &slot(size_t i) { return slots_[i]; }
    int find_slot(const std::string &label_or_index) const;
    int find_param(int slot, const std::string &name) const;

    // dry routing: out bus <- in bus (-1 = silence). Default dac_l<-usb1, dac_r<-usb2,
    // usb_in1<-adc_l, usb_in2<-adc_r (the board's mix=usb_only / source=adc).
    std::array<int, AMYX_DSP_NUM_OUT> dry;
    float bend_range = 2.0f;       // semitones
    int mpe = 1;                   // v9 plugins added from now on: 1 = MPE zones (default lower zone,
                                   // 15 members), 0 = plain MIDI (synthesized note ids)
    float mpe_bend_range = 48.0f;  // the MPE member channels' bend range (an RPN 0 overrides it)
    static std::string default_data_dir;   // the initial data_dir of every SlotHost (amyx-dsp --data-dir)
    bool quiet_status = false;     // API v10: don't print the plugins' status lines (stderr)
    std::string data_dir;          // API v10: the data root for slots added from now on ("" = the
                                   // default: $AMYX_DATA_DIR, ${XDG_DATA_HOME:-~/.local/share}/amyx)
    void set_mpe(int slot, int on);   // re-initializes that slot's translator
    std::vector<CcMap> cc_maps;
    // CV in -> param maps, as the board's D M src=cv0|cv1 (lin): x = (V + 5) / 10, clamped, applied
    // before a block when x moved by >= 0.002
    struct CvMapEntry {
        int cv, slot;
        uint32_t param;
        float lo, hi, last = -1;
    };
    std::vector<CvMapEntry> cv_maps;
    float cv_in[2] = {0, 0};
    float cv_out[2];               // last values written by the slots (NaN = untouched)

    // immediate (only from the processing thread, or before processing starts)
    void apply(const Event &e);
    void set_param_now(int slot, uint32_t idx, float v);
    // thread-safe from ONE producer thread: queued, applied before the next block
    bool post(const Event &e);
    void post_midi(const uint8_t *m, size_t n, int slot = -1);
    void post_param(int slot, uint32_t idx, float v);

    // one block: in[6] (nullptr = silence), out[4] (may be nullptr = discarded), n <= block
    void process_block(const float *const in[AMYX_DSP_NUM_IN], float *const out[AMYX_DSP_NUM_OUT], uint32_t n);
    // any length: splits into blocks of `block`
    void process(const float *const in[AMYX_DSP_NUM_IN], float *const out[AMYX_DSP_NUM_OUT], size_t frames);
    void reset_all();

    uint64_t frame() const { return frame_; }
    uint32_t block() const { return block_; }
    float sample_rate() const { return sr_; }
    float tempo() const { return tempo_; }
    bool check_outputs = true;     // count subnormal/non-finite/over-range samples per slot

    // ---- API v6 parts ----
    // split: plugins with parts run num_parts / process_part / process_mix instead of process()
    // (amyx-dsp --split on|off; the board's D O split=). parts_threads: 1 = the parts serially
    // (deterministic, the default), 2 = on two threads with a barrier (thread-safety test: TSan).
    // skip_part: for checks, treat that part as late (done = 0) every block (-1 = none).
    bool split = true;
    int parts_threads = 1;
    int skip_part = -1;
    bool parts_reverse = false;   // checks: the parts in reverse order (serial mode)
    bool time_parts = false;      // measure part/mix time per block (Slot::part_ns/mix_ns)

    // ---- background preparation (API v4) ----
    // Synchronous by default (offline/compare/check/bench: deterministic): after every control
    // call, each slot's background() runs until it returns 0, before the next process().
    // start_background(): a std::thread instead (realtime mode), concurrent with process().
    // It is paused around reset() and stopped before slots go away.
    void start_background();
    void stop_background();
    void run_background_sync();   // all slots, until idle (synchronous mode)
    bool bg_manual = false;       // synchronous mode, but the caller runs run_background_sync() itself
                                  // (checks: to time control calls without the background work)
    std::atomic<uint64_t> bg_calls{0};   // background() calls
    std::atomic<uint64_t> bg_in_process{0};   // background() invoked while process() runs on the same thread (must stay 0)
    uint32_t swaps(size_t slot, uint32_t *late) const;   // the plugin's swap_stats (0 if not reported)

  private:
    void dispatch_midi(const uint8_t *m, size_t n, int only_slot);
    void after_control();         // background(): synchronously, or wake the thread
    void bg_pause();
    void bg_resume();
    void run_split(Slot &s, amyx_dsp_io_t &io);
    // the part thread (parts_threads = 2): runs the odd parts while the caller runs the even ones
    std::thread part_thread_;
    std::mutex part_mu_;
    std::condition_variable part_cv_;
    uint64_t part_gen_ = 0, part_done_ = 0;
    bool part_quit_ = false;
    std::function<void()> part_job_;
    std::thread bg_thread_;
    std::atomic<bool> bg_async_{false}, bg_stop_{false}, bg_wake_{false}, bg_paused_{false}, bg_busy_{false};
    std::atomic<bool> in_process_{false};
    std::thread::id proc_thread_;
    float sr_;
    uint32_t block_;
    uint64_t frame_ = 0;
    std::vector<Slot> slots_;
    std::vector<float> zero_, scratch_[AMYX_DSP_NUM_OUT];
    // SPSC queue
    std::vector<Event> q_;
    std::atomic<uint32_t> qh_{0}, qt_{0};
    // MIDI clock -> tempo
    double clock_t0_ = -1;
    uint32_t clock_ticks_ = 0;
    float tempo_ = 120.0f;
};

void *aligned_zalloc(size_t n);    // 16-byte aligned, zeroed (free with aligned_free)
void aligned_free(void *p);

} // namespace amyx_dsp
