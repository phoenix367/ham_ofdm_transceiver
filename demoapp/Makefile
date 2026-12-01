# Console demo app over the virtual channel driver.
# The C stack comes from ../cport (generated headers included).

CC      = gcc
# larger station buffers than the MCU-modest cport defaults: file
# transfers up to ~4 KB per message
# BURST_STREAM_MAX raised from the MCU-modest cport default of 8: it
# sizes two static buffers (~4.7 kB per block), and the measured win is
# real -- a 14 KB transfer goes from 9 transmissions to 6.
# -ffunction-sections/-fdata-sections + --gc-sections: the app builds its
# waveform through the streaming transmitter, so the frame-at-once path
# (and tx.c's 4.3 MB g_sig with it) is unreferenced and the linker drops
# it. Without section GC the linker pulls in whole objects and the buffer
# stays, which is what made it invisible in earlier size measurements.
CFLAGS  = -std=c99 -Wall -Wextra -O2 -ffunction-sections -fdata-sections \
          -DST_MSG_MAX=4096 -DST_ASM_MAX=8192 \
          -DBURST_STREAM_MAX=16
LDFLAGS += -Wl,--gc-sections
BUILD   = build
CPORT   = ../cport

CSRC = $(CPORT)/src/arena.c $(CPORT)/src/fft.c $(CPORT)/src/dsp.c $(CPORT)/src/bits.c \
       $(CPORT)/src/conv.c $(CPORT)/src/ldpc.c $(CPORT)/src/packets.c \
       $(CPORT)/src/tx.c $(CPORT)/src/rx_demod.c $(CPORT)/src/rx_detect.c \
       $(CPORT)/src/rx_stream.c $(CPORT)/src/link.c $(CPORT)/src/station.c \
       $(CPORT)/src/ident.c $(CPORT)/src/usb_proto.c usb_host.c

# The full-screen console (tui.c) needs ncursesw; without it the build
# still succeeds and the console stays a line console (tui.h).
NCURSES_CFLAGS := $(shell pkg-config --cflags ncursesw 2>/dev/null)
NCURSES_LIBS   := $(shell pkg-config --libs ncursesw 2>/dev/null)
ifeq ($(NCURSES_LIBS),)
TUI_DEFS = -DTUI_NONE
endif

all: $(BUILD)/ofdm_console $(BUILD)/usb_soak

$(CPORT)/src/rom_tables.h:
	$(MAKE) -C $(CPORT) src/rom_tables.h

$(BUILD):
	mkdir -p $(BUILD)

$(BUILD)/tui.o: tui.c tui.h | $(BUILD)
	$(CC) $(CFLAGS) $(NCURSES_CFLAGS) $(TUI_DEFS) -c -o $@ tui.c

$(BUILD)/ofdm_console: app.c tui.h $(BUILD)/tui.o $(CSRC) $(CPORT)/src/rom_tables.h | $(BUILD)
	$(CC) $(CFLAGS) $$(pkg-config --cflags libusb-1.0) $(LDFLAGS) \
	    -o $@ app.c $(BUILD)/tui.o $(CSRC) -lm -lz \
	    $$(pkg-config --libs libusb-1.0) $(NCURSES_LIBS)

# usb_soak SERIAL SECONDS [TAP_DECIM] [READ_TIMEOUT_MS]: counts losses in
# the board -> host stream under the audio tap (usb_host.c's reader rule)
$(BUILD)/usb_soak: usb_soak.c usb_host.c usb_host.h $(CPORT)/src/usb_proto.c | $(BUILD)
	$(CC) $(CFLAGS) $$(pkg-config --cflags libusb-1.0) -o $@ usb_soak.c \
	    usb_host.c $(CPORT)/src/usb_proto.c $$(pkg-config --libs libusb-1.0)

clean:
	rm -rf $(BUILD)

.PHONY: all clean
