// schedule.hpp -- timed control events for offline runs: CLI --set/--at, script files, MIDI files
//
// Script file, one event per line ('#' comments), times in seconds:
//   0.0  set   <slot>.<param> <value>
//   1.0  ramp  <slot>.<param> <from> <to> <duration>
//   0.5  midi  90 3c 64            raw MIDI (hex), to all slots (or: midi@<slot> ...)
//   2.0  note  60 100 0.5 [ch]     note on (velocity 0..127), note off after 0.5 s
//   1.0  cc    74 100 [ch]
//   1.0  bend  -4096 [ch]          -8192..8191
//   0.0  tempo 120
//   0.0  preset <slot> <index>
//   3.0  reset [<slot>]
// Generic forms (expanded by resolve() against the plugin's parameter table / presets; for
// category stimulus scripts that work with any plugin, tulip/amyboard/dsp/profiles/stimulus):
//   1.0  sweep <slot>.<param|*> <from> <to> <duration>   ramp in normalized units (0 = min,
//                                                         1 = max); * = every parameter
//   1.0  steps <slot>.<param|*stepped> <interval>        every integer value min..max in turn
//                                                         (*stepped: all stepped params, one
//                                                         after another), then back to the default
//   1.0  presets <slot> <interval>                       every preset in turn
//   1.0  wiggle <slot> <interval> <count>                 "occasional tweaks": every interval one
//                                                         continuous param (round robin) ramps over
//                                                         1 s to a +-10 % offset and back
//   1.0  cv <ch> <volts>                                  CV in <ch> (0/1) via the CV loop (board:
//                                                         CV out 1 = pitch CV from notes + bend on
//                                                         the CV cable; only ch 0 can be driven)
//   1.0  cvlfo <ch> <hz> <lo V> <hi V> <dur> [shape] [rate] an LFO on CV in <ch>: sine|square|saw|
//                                                         random (sample & hold), updated at <rate>
//                                                         Hz (default 100; the board reads CV every 2 ms)
//   0.0  cvmap <cv0|cv1> <slot>.<param|@N|@stepped0> <lo> <hi>   the board's D M src=cvN map,
//                                                         lo/hi normalized (0..1 of the range);
//                                                         @N = the N-th continuous param (from 0),
//                                                         @stepped0 = the first stepped one (model)
//   0.0  setopt <slot>.<param> <value>                    set, if the plugin has the param
//  30.0  phase <name>                                     a phase boundary (profile runner: the
//                                                         stats of each phase separately)
// <slot> is a slot label (the plugin name unless renamed with -p name@label) or its index.
#pragma once

#include "slot_host.hpp"

#include <functional>
#include <string>
#include <vector>

namespace amyx_dsp {

struct Timed {
    double t;
    Event e;
    std::string slot_param;   // unresolved "slot.param" (resolved by resolve())
    // ramp
    bool ramp = false;
    float from = 0, to = 0;
    double dur = 0;
    // generic forms (expanded by resolve())
    enum Gen : uint8_t { None, Sweep, Steps, Presets, Wiggle, CvMapGen, SetOpt } gen = None;
    double interval = 0;
    int count = 0;
};

class Schedule {
  public:
    void add_script_line(const std::string &line, int lineno = 0);   // throws
    void add_script_file(const std::string &path);
    void add_midi_file(const std::string &path);                     // Standard MIDI File, type 0/1
    void add_set(double t, const std::string &assignment);           // "slot.param=value"
    void resolve(SlotHost &h);                                       // slot/param names -> indices
    // apply everything due before frame `frame` (call before each block, processing thread)
    void run_until(SlotHost &h, uint64_t frame);
    // instead of applying to h: hand each due event (ramps: their current value) to `sink`
    // (the board runner sends them as SysEx/MIDI); `frame` in h's sample rate
    void run_until(SlotHost &h, uint64_t frame, const std::function<void(const Event &)> &sink);
    double end_time() const;
    void scale_time(double f);   // all times and durations x f (compress a stimulus script)
    // remove and return the events of one type (time, event), sorted (e.g. CV events, which the
    // board runner plays on its own fast thread)
    std::vector<std::pair<double, Event>> take(Event::Type type);
    // "phase" lines: (start time, name), in order
    const std::vector<std::pair<double, std::string>> &phases() const { return phases_; }
    size_t size() const { return ev_.size(); }

  private:
    std::vector<Timed> ev_;
    std::vector<std::pair<double, std::string>> phases_;
    std::vector<Timed> active_ramps_;
    size_t next_ = 0;
    bool sorted_ = false;
};

void split_slot_param(const std::string &s, std::string *slot, std::string *param);

} // namespace amyx_dsp
