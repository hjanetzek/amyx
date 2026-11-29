// libamyx -- host library for the AMYboard USB expander (usb-expander-plan.md §4).
//
// The AMYboard in expander mode (caf0:4019) is a class-compliant USB device: UAC2 audio
// (playback 2 or 4 ch, capture 2 ch, S16_LE, 44100 Hz fixed, implicit feedback), USB-MIDI with
// three cables (Synth, DIN, CV) and a CDC REPL (development only; libamyx never uses it). This
// header is the umbrella: discovery here, audio in <amyx/audio.hpp>, MIDI in <amyx/midi.hpp>,
// the SysEx control client in <amyx/control.hpp>.
//
// Errors: every call that can fail throws amyx::Error (a std::runtime_error) with a readable
// message; amyx::Timeout (derived) for control requests that got no reply.
//
// Thread safety (whole library):
// - discover(), find_board(), wait_for_board(): reentrant (they only read sysfs/procfs and
//   query ALSA), callable from any thread.
// - Audio, MidiPort and Control objects: each method may be called from any thread, but
//   open()/close() must not race with other calls on the same object (open/close from one
//   "owner" thread). send() and Control requests are internally serialized.
// - Callbacks (audio output/input, MIDI listeners) run on library-owned threads: the RtAudio
//   output and input threads (realtime, two separate threads), RtMidi's input thread or the
//   rawmidi reader thread. Never call close() of the same object from inside its callback.
#pragma once

#include <chrono>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

namespace amyx {

constexpr unsigned kSampleRate = 44100;   // the default firmware's rate; use Board::rate /
                                          // AudioInfo::rate (a 48 kHz build exists, Phase 4e)
constexpr unsigned kUsbVendor = 0xcaf0;
constexpr unsigned kExpanderProduct = 0x4019;

struct Error : std::runtime_error {
    using std::runtime_error::runtime_error;
};
struct Timeout : Error {
    using Error::Error;
};

// The three USB-MIDI cables of the expander, in cable (= rawmidi subdevice, = sequencer port)
// order.
enum class Role { Synth = 0, Din = 1, Cv = 2 };
const char *role_name(Role r);                       // "synth", "din", "cv"
std::optional<Role> role_from_name(const std::string &s); // synth|din|cv or 0|1|2

struct MidiPortInfo {
    Role role;
    int card = -1;
    int rawmidi_device = 0;      // hw:<card>,<device>,<subdevice>
    int subdevice = 0;
    std::string name;            // subdevice name from the driver, e.g. "AMYboard Synth"
    int seq_client = -1;         // ALSA sequencer address (-1: no sequencer, rawmidi only)
    int seq_port = -1;
    std::string rawmidi_name() const;   // "hw:4,0,1"
};

struct Board {
    int card = -1;               // ALSA card index
    std::string id;              // ALSA card id, e.g. "AMYboard" (or "AMYboard_1")
    std::string name;            // ALSA card name
    std::string serial;          // USB serial number: the stable key for multiple boards
    std::string usb_product, usb_manufacturer, usb_path; // usb_path: sysfs bus path, e.g. "5-4.3"
    unsigned vid = 0, pid = 0, bcd = 0;
    bool expander = false;       // caf0:4019 (expander descriptor)
    bool pcm_playback = false, pcm_capture = false;  // PCM device 0 present
    unsigned max_out_channels = 0;   // from /proc/asound/cardN/stream0 (4 with the 4-ch alt)
    unsigned max_in_channels = 0;
    std::vector<unsigned> rates;     // sample rates of the PCM ("Rates:" in stream0, all alts)
    unsigned rate = 0;               // the native rate: the one rate both directions offer
                                     // (0 = unknown/ambiguous; the AMYboard has exactly one)
    std::vector<MidiPortInfo> midi;  // one per cable, sorted by role

    std::string pcm_name() const;    // "hw:CARD=<id>,DEV=0"
    const MidiPortInfo *port(Role r) const;
};

// All AMYboards (USB VID caf0, or ALSA card id "AMYboard*"), by card index. Reads sysfs/procfs
// and the ALSA control/sequencer interfaces; opens no PCM or rawmidi device.
std::vector<Board> discover();

// sel: "" = the first board; otherwise a USB serial (exact or unique prefix), an ALSA card id,
// or a card index. Returns nullopt if nothing matches.
std::optional<Board> find_board(const std::string &sel = "");

// Polls discover() until a board matching sel appears with its PCM (and, if need_midi, its
// MIDI ports) -- e.g. after a reboot, when the card index and sequencer client can change.
// Throws Timeout.
Board wait_for_board(const std::string &sel, std::chrono::milliseconds timeout, bool need_midi = true);

// Library version, e.g. "0.4.0".
const char *version();

} // namespace amyx

#include "amyx/audio.hpp"
#include "amyx/control.hpp"
#include "amyx/midi.hpp"
