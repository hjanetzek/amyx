# amyx-test - AMYboard USB expander host test tool
# backends: SDL3 (C) and RtAudio/RtMidi (C++); MIDI: alsa rawmidi or RtMidi
CC      ?= cc
CXX     ?= c++
PKGS    := sdl3 alsa rtaudio rtmidi
CFLAGS  ?= -O2
CXXFLAGS ?= -O2
CFLAGS  += -Wall -Wextra -std=gnu11 $(shell pkg-config --cflags $(PKGS))
CXXFLAGS += -Wall -Wextra -std=c++17 $(shell pkg-config --cflags $(PKGS))
LDLIBS  += $(shell pkg-config --libs $(PKGS)) -lm -lpthread

OBJS := amyx_test.o amyx_audio.o amyx_midi.o amyx_card.o amyx_rtaudio.o amyx_rtmidi.o
HDRS := amyx_audio.h amyx_midi.h amyx_card.h amyx_rtaudio.h amyx_rtmidi.h

all: amyx-test

# link with the C++ driver (libstdc++ for RtAudio/RtMidi)
amyx-test: $(OBJS)
	$(CXX) $(LDFLAGS) -o $@ $(OBJS) $(LDLIBS)

%.o: %.c $(HDRS)
	$(CC) $(CFLAGS) -c -o $@ $<

%.o: %.cpp $(HDRS)
	$(CXX) $(CXXFLAGS) -c -o $@ $<

clean:
	rm -f amyx-test $(OBJS)

.PHONY: all clean
