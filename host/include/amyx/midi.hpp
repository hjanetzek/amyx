// libamyx MIDI: one of the board's three USB-MIDI cables by role, through the ALSA sequencer
// (RtMidi; shareable with other clients) or ALSA rawmidi (lowest latency, exclusive: EBUSY when
// a sequencer client holds the substream). MidiApi::Auto prefers the sequencer and falls back to
// rawmidi when the host has no sequencer (e.g. a kernel without CONFIG_SND_SEQUENCER).
//
// Listeners get complete messages (status byte first; SysEx as one F0..F7 message; realtime
// bytes as their own 1-byte messages) on the library's input thread (RtMidi's thread or the
// rawmidi reader thread). Several listeners may be attached (Control attaches one).
// send() is thread-safe; it accepts any byte stream (several messages, running status).
#pragma once

#include <cstdint>
#include <functional>
#include <initializer_list>
#include <memory>
#include <string>
#include <vector>

namespace amyx {

struct Board;
enum class Role;

enum class MidiApi { Auto, Seq, RawMidi };
const char *midi_api_name(MidiApi a);

using MidiFn = std::function<void(const uint8_t *msg, size_t len)>;

class MidiPort {
  public:
    MidiPort();
    ~MidiPort();
    MidiPort(const MidiPort &) = delete;
    MidiPort &operator=(const MidiPort &) = delete;

    void open(const Board &board, Role role, MidiApi api = MidiApi::Auto, bool input = true, bool output = true);
    void close();
    bool is_open() const;
    MidiApi api() const;          // the API actually used
    Role role() const;
    std::string description() const;   // e.g. "seq 32:0 AMYboard Synth" / "rawmidi hw:4,0,0"

    void send(const uint8_t *data, size_t len);
    void send(const std::vector<uint8_t> &m) { send(m.data(), m.size()); }
    void send(std::initializer_list<uint8_t> m) { send(std::vector<uint8_t>(m)); }
    void note_on(int ch, int note, int vel);      // ch 1..16
    void note_off(int ch, int note);
    void cc(int ch, int num, int value);
    void pitch_bend(int ch, int value);           // -8192..8191

    int add_listener(MidiFn fn);  // returns an id for remove_listener()
    void remove_listener(int id);

  private:
    struct Impl;
    std::unique_ptr<Impl> d_;
};

// Splits a MIDI byte stream into complete messages (running status, SysEx, interleaved
// realtime). Used for rawmidi input and for send() on the sequencer.
class MidiParser {
  public:
    template <class F> void feed(const uint8_t *p, size_t n, F &&emit) {
        for (size_t i = 0; i < n; i++)
            byte(p[i], emit);
    }

  private:
    template <class F> void byte(uint8_t b, F &emit);
    std::vector<uint8_t> sysex_;
    bool in_sysex_ = false;
    uint8_t status_ = 0, msg_[3] = {0, 0, 0};
    unsigned need_ = 0, have_ = 0;
};

template <class F> void MidiParser::byte(uint8_t b, F &emit) {
    if (b >= 0xF8) {                 // realtime: anywhere, never affects state
        emit(&b, 1);
        return;
    }
    if (b == 0xF0) {
        in_sysex_ = true;
        sysex_.assign(1, b);
        status_ = 0;
        return;
    }
    if (in_sysex_) {
        if (b == 0xF7) {
            sysex_.push_back(b);
            emit(sysex_.data(), sysex_.size());
            in_sysex_ = false;
            return;
        }
        if (b < 0x80) {
            sysex_.push_back(b);
            return;
        }
        in_sysex_ = false;           // a status byte ends an unterminated SysEx: drop it
    }
    if (b >= 0x80) {
        msg_[0] = b;
        have_ = 1;
        if (b >= 0xF0) {             // system common (F1..F6): no running status
            status_ = 0;
            need_ = (b == 0xF1 || b == 0xF3) ? 2 : b == 0xF2 ? 3 : 1;
        } else {
            status_ = b;
            need_ = ((b & 0xF0) == 0xC0 || (b & 0xF0) == 0xD0) ? 2 : 3;
        }
    } else {
        if (have_ == 0) {            // data byte: running status
            if (!status_)
                return;
            msg_[0] = status_;
            have_ = 1;
            need_ = ((status_ & 0xF0) == 0xC0 || (status_ & 0xF0) == 0xD0) ? 2 : 3;
        }
        msg_[have_++] = b;
    }
    if (have_ >= need_ && need_) {
        emit(msg_, need_);
        have_ = 0;
        if (msg_[0] >= 0xF0)
            need_ = 0;
    }
}

} // namespace amyx
