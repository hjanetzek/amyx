# amyx-test - AMYboard USB expander host test tool (SDL3 + alsa-lib)
CC      ?= cc
PKGS    := sdl3 alsa
CFLAGS  ?= -O2
CFLAGS  += -Wall -Wextra -std=gnu11 $(shell pkg-config --cflags $(PKGS))
LDLIBS  += $(shell pkg-config --libs $(PKGS)) -lm

OBJS := amyx_test.o amyx_audio.o amyx_midi.o amyx_card.o

all: amyx-test

amyx-test: $(OBJS)
	$(CC) $(LDFLAGS) -o $@ $(OBJS) $(LDLIBS)

%.o: %.c amyx_audio.h amyx_midi.h amyx_card.h
	$(CC) $(CFLAGS) -c -o $@ $<

clean:
	rm -f amyx-test $(OBJS)

.PHONY: all clean
