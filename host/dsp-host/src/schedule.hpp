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
// <slot> is a slot label (the plugin name unless renamed with -p name@label) or its index.
#pragma once

#include "slot_host.hpp"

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
    double end_time() const;
    size_t size() const { return ev_.size(); }

  private:
    std::vector<Timed> ev_;
    std::vector<Timed> active_ramps_;
    size_t next_ = 0;
    bool sorted_ = false;
};

void split_slot_param(const std::string &s, std::string *slot, std::string *param);

} // namespace amyx_dsp
