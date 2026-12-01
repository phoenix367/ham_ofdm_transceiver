# TinyUSB integration for the OFDM modem

Brings the modem up as its own USB device on an STM32H743, using
TinyUSB's dwc2 port. `../src/usb_proto.c` and `../src/usb_desc.h` are
shared with the host driver, so device and host cannot drift apart.

    tusb_config.h      one vendor interface, 2 bulk endpoints, nothing else
    usb_descriptors.c  TinyUSB callbacks fed from usb_desc.h
    bsp_stm32h7.c      PWR / clocks / pins / NVIC, register level
    usb_radio_main.c   the firmware: the station over USB, with the
                       board's own DAC/ADC as its radio (`make radiofw`)

Most of this file is the record of the USB bring-up. That ran on two
stub-PHY images, `usb_main.c` (from RAM over JTAG) and `usb_flash_main.c`
(flashed). Both were removed on 2026-12-01, superseded by
`usb_radio_main.c`, and had not linked since the channel debug mode. The
lessons below still hold for the radio firmware.

## Dependencies: submodules, checked out on demand

TinyUSB's STM32 port needs ST's CMSIS device headers, which need ARM's
CMSIS core headers -- ~150 MB of third-party source. It is not copied
into this repository's history, but it is not left to a clone in `/tmp`
either: all three are **git submodules pinned by commit** under
`cport/third_party/`, so the tree an image was built from is recorded
in the commit that built it.

    make -C cport deps        # once per checkout
    make -C cport radiofw

`deps` is `git submodule update --init --depth 1` on those three paths
and nothing else. A plain `git clone` deliberately leaves them
uninitialised -- the Python model and the host tools need none of it --
and every firmware target checks for a real header before compiling
(`check-deps`), because an uninitialised submodule is an empty
directory that exists, and the failure a hundred lines into TinyUSB
reads like a broken port.

The pins are shallow (`shallow = true` in `.gitmodules`): GitHub serves
an exact SHA at depth 1, so one commit per tree is fetched, not
CMSIS_5's gigabyte of history. To build against your own checkouts
instead:

    make -C cport radiofw TINYUSB=<path> CMSIS_H7=<path> CMSIS5=<path>

Nothing else in `cport/` depends on any of it.

## Running it

The firmware is flash-resident. Flash it watched (skill `flash-boards`):

    cd cport && ../venv/bin/python bench/flash_boards.py

The radio firmware's beacon (`g_beacon`, at the start of AXI RAM,
0x24000000) is read over JTAG by the `read-beacons` skill. (The
removed bring-up image reported through its own progress struct at
0x20000000, a different layout.)

## Two things that cost real time

**VDD33USB has two sources and they need opposite settings.** A board
that feeds it from its own 3.3 V rail wants `USB33DEN` alone; a board
that derives it from VBUS also wants `USBREGEN`. Setting `USBREGEN` on
the first kind does not just waste a regulator -- `USB33RDY` stays low
and the device never comes up. Measured on the part: `PWR_CR3` read
`0x03000042` with both enables set and ready clear, then `0x05000042`
the instant `USBREGEN` was cleared. `ofdm_usb_bsp_supply_ready()` now
tries external first and falls back, and records which worked.

**A RAM-resident image has no vector table.** TinyUSB enables the OTG
interrupt in the NVIC from inside `dcd_init()`; with no table installed,
the first USB interrupt vectors through whatever VTOR still points at.
So the bring-up image masks the line and polls `tud_int_handler()`
instead. A flashed build should install a table and use
`ofdm_usb_bsp_irq_enable()`.

## Status: enumerates

Confirmed on a live STM32H743 with the image running from RAM:

    Bus 001 Device 035: ID 1209:0001 Generic pid.codes Test PID
      bDeviceClass          255 Vendor Specific Class
      iProduct                2 OFDM Modem
      iSerial                 3 240041000551333438363436
      bInterfaceClass       255 Vendor Specific Class
      bInterfaceSubClass     79 (0x4F)
      bInterfaceProtocol      1   (2 since the frame CRC, usb_proto.h)
        bEndpointAddress     0x01  EP 1 OUT
        bEndpointAddress     0x81  EP 1 IN

and device-side `stage` = 6 (mounted), `used_regulator` = 0. The serial
is the part's own 96-bit unique ID, which is the whole point: two modems
on one host are distinguishable, and `/dev/ofdm-modem-<serial>` is
stable.

Remaining to talk to it: the raw node comes up `root:root`, so libusb
cannot open it as a user until the rule is installed --

    sudo cp host/99-ofdm-modem.rules /etc/udev/rules.d/
    sudo udevadm control --reload && sudo udevadm trigger

## Three things that cost real time

**A USB-C-to-C cable will not work on most dev boards.** They omit the
CC pull-down resistors (Rd, 5.1 kOhm) that mark the board as a device,
so a C-to-C host never detects an attach and never sources VBUS.
Nothing appears on the bus and every register on the device reads
correct, which is an expensive combination to debug. A C-to-A cable
needs no CC negotiation and works. This is what the first failure was.

**VDD33USB has two sources needing OPPOSITE settings.** A board feeding
it from its own 3.3 V rail wants `USB33DEN` alone; one deriving it from
VBUS also wants `USBREGEN`. Setting `USBREGEN` on the first kind does
not just waste a regulator -- `USB33RDY` stays low and the device never
comes up. Measured: `PWR_CR3` = `0x03000042` with both enables set and
ready clear, then `0x05000042` the instant `USBREGEN` was cleared.
`ofdm_usb_bsp_supply_ready()` tries external first and falls back,
recording which worked. The board under test uses the external supply.

**A RAM-resident image has no vector table, and faults vanish into the
previous firmware.** TinyUSB enables the OTG interrupt inside
`dcd_init()`, so the bring-up image masks the line and polls
`tud_int_handler()`. But that only covers interrupts: after poking
`DCTL` over JTAG and restarting in place, the image faulted and `PC`
came back as `0x080051be` -- the *resident* firmware's HardFault
handler, reached through the stale VTOR. The beacon showed `stage` 4,
`loops` 1 and nothing else, which looks like a hang. Restart from a
clean core (`SYSRESETREQ` via `0xE000ED0C = 0x05FA0004`) rather than
in place; `reset halt` does not work here because NRST is not wired to
the probe. A flashed build should install its own table and report
faults.

## Status of the station binding: WORKING

`usb_main.c` runs a real `station_t` behind the endpoints through
`usb_modem.c`, interrupt-driven with its own vector table, with a stub
PHY (no codec on this board, so the link layer's timers and rate ladder
run for real while the samples go nowhere). Verified on the part:

    open #1  drained 1924 stale bytes   ping ok   submit ok   resyncs 0
    open #2  drained  185               ping ok   submit ok   resyncs 0
    open #3  drained  111               ping ok   submit ok   resyncs 0
    killed mid-read at 3 s, reopened:
             drained   37               ping ok   submit ok   resyncs 0

    beacon after: isr_count 293, fault 0, dropped 0, write_avail 401

### What the stall was

For most of a day the station image enumerated, answered nothing, and
went quiet after one packet. The instrumentation that finally settled
it read, at the moment of the stall:

    txq_len       0        staging queue empty
    write_avail 150        of a 512-byte TinyUSB TX FIFO
    tx_bytes    399

362 bytes were sitting INSIDE TinyUSB's transmit FIFO, unsent -- and
362 = 29 (the `RSP_INFO` reply) + 9 x 37 (status frames), exactly, while
399 - 362 = 37 = precisely one status frame ever reached the wire. An
earlier reading of the same numbers as "the device stops producing" was
wrong: it was producing fine, and TinyUSB was accepting the frames into
a FIFO it never drained. The endpoint was wedged after its first
transfer, and `tud_vendor_write_flush()` refuses to start another while
it believes one is in flight.

The cause is an interaction between an ordinary host habit and TinyUSB's
clear-stall handling, confirmed from the source:

1. The device pushes status unprompted every 0.5 s, so by the time a
   host opens it, EP_IN is already **armed** in hardware with a frame
   waiting for an IN token. (The stub image never spoke first, which is
   the only reason it worked.)
2. The host driver called `clear_halt(EP_IN)` on open -- a common
   recovery idiom, and one I had added myself three fixes earlier.
3. `usbd_edpt_clear_stall` (`usbd.c:1698`) clears its software BUSY flag
   *unconditionally* -- its own comment calls this "long-standing
   behavior" -- while the dwc2 `dcd_edpt_clear_stall` (`dcd_dwc2.c:715`)
   only clears the STALL bit and resets the PID. **Nothing disarms the
   hardware.**
4. The next flush sees "not busy" and re-arms the endpoint on top of the
   live transfer: DIEPTSIZ rewritten with EPENA already set, which the
   dwc2 core does not define. One packet escapes; the completion no
   longer matches what TinyUSB thinks it started; BUSY never clears.
5. Side signature: `isr_count` climbs to tens of millions, because the
   TX-FIFO-empty interrupt is level-triggered and stays asserted.

Tested by prediction, both ways. Gating status frames until the host had
spoken (so EP_IN was idle at open) made the first open work and -- as
the mechanism predicts -- every later open still wedged, since by then
the device was pushing again. That is what turned a hypothesis into a
cause.

### The fix

Host-side: **consume the armed transfer instead of resetting the
endpoint.** `_UsbTransport` reads EP_IN with short timeouts until it
goes quiet and discards what it finds (the parser resyncs past stale
frames anyway). `clear_halt` is kept for EP_OUT only, where three
consecutive opens against an armed endpoint were measured harmless.
The device is unchanged in behaviour: it pushes status whenever mounted,
which is the right thing for a modem to do, and is the case a driver
must handle.

The device is not made robust to `clear_halt(EP_IN)` itself; that would
mean changing TinyUSB's clear-stall path, which is its business and not
this project's. Any other host driver for this device must drain, not
reset.

### Five hypotheses disproven on the way, each by measurement

- the diagnostic firehose (gated behind `UP_CFG_DIAG_STREAM`, off by
  default, and shed under backpressure -- right on its own merits, but
  not the cause);
- loop starvation under polling (rate-limiting the station restored
  the loop from 6.6 M to 14.5 M iterations; stall unchanged);
- cache versus dwc2 DMA (`CFG_TUD_DWC2_DMA_ENABLE` defaults to 0 --
  slave mode, the CPU copies every byte);
- polling instead of interrupts (a real hypothesis in slave mode; made
  genuinely interrupt-driven, 12.4 M ISRs, no faults, stall unchanged);
- the clock (`s_cycles` read 52.6 s of real time).

Three unrelated bugs fixed on the way: a drain loop that removed bytes
from the queue before checking the endpoint had room (discarding data
mid-frame); `station_on_tx_end()` never being called; and an unhandled
SysTick that a catch-all fault handler treated as fatal (`ICSR` 0x80F,
`CFSR`/`HFSR` zero) -- genuine faults now stop and report, unexpected
interrupts are masked, counted and survived.

## Flashed: the modem survives a reset

(History: both images named here were removed on 2026-12-01, and the
commands below no longer build. Today's firmware is `radiofw`, flashed
with `bench/flash_boards.py`. The two changes it lists carried over to
`usb_radio_main.c`.)

`usb_main.c` ran from RAM over JTAG; `usb_flash_main.c` was the same
device flashed to 0x08000000, so the board was a USB OFDM modem on
power-up with no debugger involved.

```bash
make -C cport usbflash        # gone: see above
openocd -f tools/esp32-probe/stm32h7-rbb.cfg -c init -c halt \
  -c "program cport/build/usb_flash.elf verify" -c exit
```

`target/startup_flash.c` brings up the 400 MHz clock, FPU and vector
table from cold (the RAM images inherited all three from whatever was
resident). Two changes from the RAM build:

- **the station clock is SysTick, not DWT.** DWT's cycle counter is not
  clocked without a debugger attached, so a standalone image that reads
  it stalls the bus -- proven with the heartbeat, which froze on that
  exact `ldr`.
- **interrupts vector through the FLASH table.** `OTG_FS_Handler` and
  `SysTick_Handler` in `usb_flash_main.c` are the strong definitions the
  startup left weak; no RAM vector table.

Verified: reset with nothing loaded, then `1209:0001` on the bus,
beacon `stage 5` (mounted) with SysTick `ms` climbing, and the host
driver opens it by serial and exchanges a message -- all with the
debugger idle.

**Reverting the board.** Flashing erased the resident firmware (54 KB,
sector 0), backed up first to
`~/Downloads/stm32h743_flash_sector0_backup.bin`:

```bash
openocd -f tools/esp32-probe/stm32h7-rbb.cfg -c init -c halt \
  -c "flash write_image erase ~/Downloads/stm32h743_flash_sector0_backup.bin 0x08000000 bin" -c exit
```
