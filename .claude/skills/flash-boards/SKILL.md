---
name: flash-boards
description: Flash the radio firmware onto one or both boards of the stand, watched - pre-flight (nothing holding the boards, a working bridge proven by a beacon read), a watchdog that prints progress and kills a stalled or overlong flash, a bridge restart and retry, and a check that each board really reset onto the new image. Use whenever new firmware must reach the boards; never run a bare `make flash-radio-*` unattended.
---

# Flashing the boards, watched

```bash
cd cport
../venv/bin/python bench/flash_boards.py              # build radiofw, flash B then A
../venv/bin/python bench/flash_boards.py --boards a   # one board
../venv/bin/python bench/flash_boards.py --check      # pre-flight only, nothing written
../venv/bin/python bench/flash_boards.py --selftest   # the watchdog, no hardware
```

Run it in the background (`run_in_background`) and wait for the
completion notice; the last line is `FLASH OK` (exit 0) or
`FLASH INCOMPLETE` (exit 1), and exit 2 means pre-flight refused.
About 4 minutes per board (221/222 s measured), so ~8 for both.

## What it checks, and when

1. **Nothing holds the boards**: `ofdm_console`, `board_bench.py`,
   `board_console.py`, `audio_tap.py`, the webvoice server, the KISS and
   IP bridges. Flashing resets a board under them. `--force` overrides.
2. **One OpenOCD at a time**: a second session fails with "Bad file
   descriptor", so a running one is a refusal, not a retry.
3. **The bridge works, proven, not assumed**: started if absent;
   restarted if it holds a deleted tty or one recreated after it started;
   then a beacon read of both boards must succeed within 120 s, else the
   bridge is restarted once and the read repeated. Both boards' uptimes
   are recorded here.
4. **`radiofw` builds** (incremental; `--no-build` skips).
5. **Each flash is watched**: a line every 15 s (`--poll`) with elapsed
   time and the CPU time of the flash's process group. A healthy flash
   gains ~0.5 s of OpenOCD CPU per 10 s. Less than 0.2 s gained over 60 s
   (`--stall`) is a stall; 600 s (`--timeout`) is the ceiling. Either
   kills the group, restarts the bridge and retries once (`--retries`).
6. **A board passes on its own line only**: `stmA flashed and reset`
   for A. An `Error` line, or the other board's line, is a failure.
7. **Each board really reset**: a second beacon read must show an uptime
   smaller than the time since its flash ended. The old image still
   running looks exactly like the new one otherwise.

## Rules, each one earned

- **`make bridge` cannot see a wedged bridge.** It asks only whether
  something listens on :3335. On 2026-11-29 the bridge stopped talking
  to the probe (last tty I/O at 12:44, the device node never recreated)
  and a bare `make flash-radio-b` sat 21 minutes at 0 s of OpenOCD CPU,
  writing nothing. Only a read through the bridge proves it; a fresh
  bridge (it reopens the port, which resets the ESP32) fixed it.
- **A killed OpenOCD session can be what wedges it.** Never kill a flash
  or a beacon read mid-transaction and then start another on the same
  bridge without the pre-flight read.
- **A stall mid-flash means flash again, not give up.** The image is
  erased and rewritten whole, so a retry after a half-written attempt is
  the recovery. A board left half-flashed still answers JTAG.
- **Never `reset` a target from the probe**: nSRST is shared and
  restarts both boards. `ab_flash` resets only its own board
  (SYSRESETREQ), which is why a flash of B leaves A running.
- **`make bridge-stop` exits 144 now and then** and takes a `&&` chain
  with it. The script checks the process state afterwards instead of
  trusting the status; do the same by hand.
- **No `/dev/ttyUSB*` at all**: brltty took the CH340 after a hub
  re-enumeration. Stopping `brltty-udev` and replugging is the operator's
  job, and it resets both boards.
- **Board letters are JTAG targets**: stmA is board1 (USB serial
  `3200...`, the bench's A), stmB is `2400...`.

## After flashing

The boards come up on the RADIO link (the boot values since
2026-12-02): `rx_input` 1 (PA0), `ptt_lead` 400, `mic_gain` -6, ids 0,
no callsign. A debugging session on the board-to-board wire attaches
with `--config demoapp/wire.conf` (or `board_bench.py --config
rx_input=0,ptt_lead=0,mic_gain=0`). For counters
beyond the uptime, read the beacons (read-beacons skill).
