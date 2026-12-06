#!/usr/bin/env python3
"""Flash the radio firmware onto the stand's boards, WATCHED.

    ../venv/bin/python bench/flash_boards.py              # build, flash B then A
    ../venv/bin/python bench/flash_boards.py --boards a   # one board
    ../venv/bin/python bench/flash_boards.py --check      # pre-flight only
    ../venv/bin/python bench/flash_boards.py --selftest   # the watchdog, no hardware

(run from cport/). `make flash-radio-a/b` alone has no progress output
and no timeout: on 2026-11-29 the bridge stopped talking to the probe
(its last tty I/O was at 12:44; the device node was NOT recreated --
its birth time was the day before), and OpenOCD sat on its socket for
21 minutes with 0 s of CPU and nothing written. A fresh bridge, which
reopens the port and so resets the ESP32, fixed it. `make bridge` cannot
see a wedged bridge -- it only asks whether something listens on :3335,
and a wedged one still does. This script:

  1. pre-flight: nothing else holds the boards (consoles, bench, voice
     server, another OpenOCD); a bridge is up, and is restarted if it
     holds a deleted tty or one recreated after it started (a real
     re-enumeration); and -- the check that catches a WEDGED bridge --
     both boards answer a beacon read through it within a bounded time,
     else the bridge is restarted once and the read repeated (their
     uptimes are recorded);
  2. builds `radiofw` (incremental);
  3. flashes each board under a watchdog: every --poll seconds it prints
     elapsed time and the CPU time of the flash's process group (OpenOCD
     gains ~0.5 s per 10 s while it works). No CPU progress for --stall
     seconds, or --timeout overall, kills the group; the bridge is then
     restarted and the board retried (--retries);
  4. passes a board only on its own "stmX flashed and reset" line, and
     then checks with a second beacon read that it really RESET (uptime
     smaller than the time since its flash ended) -- the old image still
     running is otherwise indistinguishable from the new one.

Exit 0 = every requested board flashed, verified and reset.
"""
import argparse
import os
import re
import signal
import subprocess
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
CPORT = os.path.dirname(HERE)
# the interpreter running this script: the repository venv as documented,
# /opt/venv in the build container (docker/)
PY = sys.executable
CLK = os.sysconf("SC_CLK_TCK")

# programs that hold a board over USB; flashing resets the board under them
HOLDERS = ("board_bench.py", "board_console.py", "audio_tap.py",
           "webvoice/server.py", "kiss_bridge.py", "ip_tun.py",
           "voice_bcast.py")


def ts():
    return time.strftime("%H:%M:%S")


def say(msg):
    print(f"{ts()} {msg}", flush=True)


# --- /proc helpers ----------------------------------------------------------

def _stat(pid):
    try:
        with open(f"/proc/{pid}/stat") as f:
            s = f.read()
    except OSError:
        return None
    # comm may contain spaces: split after the closing parenthesis
    rest = s[s.rindex(")") + 2:].split()
    return rest           # rest[0] = state (field 3), rest[3] = session ...


def cpu_s(pid):
    r = _stat(pid)
    return (int(r[11]) + int(r[12])) / CLK if r else 0.0   # utime + stime


def session_cpu(sid):
    """CPU seconds of every live process in session `sid` (make, sh,
    OpenOCD, grep -- dominated by OpenOCD)."""
    total = 0.0
    for d in os.listdir("/proc"):
        if d.isdigit():
            r = _stat(d)
            if r and int(r[3]) == sid:
                total += (int(r[11]) + int(r[12])) / CLK
    return total


def start_epoch(pid):
    r = _stat(pid)
    with open("/proc/stat") as f:
        btime = int(next(l for l in f if l.startswith("btime")).split()[1])
    return btime + int(r[19]) / CLK if r else None


def cmdline(pid):
    try:
        with open(f"/proc/{pid}/cmdline", "rb") as f:
            return f.read().replace(b"\0", b" ").decode(errors="replace").strip()
    except OSError:
        return ""


def find_procs(pattern):
    me = os.getpid()
    out = []
    for d in os.listdir("/proc"):
        if d.isdigit() and int(d) != me:
            c = cmdline(d)
            if c and re.search(pattern, c):
                out.append((int(d), c))
    return out


# --- pre-flight -------------------------------------------------------------

def holders():
    found = [(p, c) for p, c in find_procs(r"ofdm_console")
             if c.split()[0].endswith("ofdm_console")]
    for h in HOLDERS:
        found += [(p, c) for p, c in find_procs(re.escape(h))
                  if "python" in c.split()[0]]
    return found


def bridge_pids():
    return [p for p, c in find_procs(r"rbb_bridge\.py") if "python" in c.split()[0]]


def bridge_stale(pid):
    """A reason the bridge's tty is not the probe's current one, or None.
    This sees a re-enumeration only; a bridge wedged on a live tty passes
    it, and is caught by the beacon read in main()."""
    m = re.search(r"--port\s+(\S+)", cmdline(pid))
    port = m.group(1) if m else None
    try:
        for fd in os.listdir(f"/proc/{pid}/fd"):
            t = os.readlink(f"/proc/{pid}/fd/{fd}")
            if "tty" in t and "(deleted)" in t:
                return f"its handle on {t} was deleted (probe re-enumerated)"
    except OSError:
        pass
    if port:
        if not os.path.exists(port):
            return f"{port} is gone (probe re-enumerated elsewhere?)"
        st = start_epoch(pid)
        if st is not None and os.stat(port).st_ctime > st + 1:
            return (f"{port} was recreated at "
                    f"{time.strftime('%H:%M:%S', time.localtime(os.stat(port).st_ctime))}, "
                    f"after the bridge started at "
                    f"{time.strftime('%H:%M:%S', time.localtime(st))}")
    return None


def make(target, timeout=60):
    try:
        r = subprocess.run(["make", target], cwd=CPORT, capture_output=True,
                           text=True, timeout=timeout)
        return r.returncode, (r.stdout + r.stderr).strip()
    except subprocess.TimeoutExpired:
        return -1, f"make {target} timed out"


def restart_bridge():
    # bridge-stop exits 144 now and then (a known quirk): the state is
    # checked afterwards instead of trusting its status
    make("bridge-stop", 20)
    for _ in range(20):
        if not bridge_pids():
            break
        time.sleep(0.5)
    for p in bridge_pids():
        os.kill(p, signal.SIGKILL)
    rc, out = make("bridge", 40)
    say(f"bridge restarted: {out.splitlines()[-1] if out else rc}")
    return bool(bridge_pids())


def ensure_bridge():
    if not any(os.path.exists(f"/dev/ttyUSB{i}") for i in range(8)):
        say("no /dev/ttyUSB* -- the probe is unplugged, or brltty took it "
            "(stop brltty-udev and replug; that resets both boards)")
        return False
    pids = bridge_pids()
    if not pids:
        rc, out = make("bridge", 40)
        say(f"bridge started: {out.splitlines()[-1] if out else rc}")
        return bool(bridge_pids())
    for p in pids:
        why = bridge_stale(p)
        if why:
            say(f"bridge {p} is STALE: {why}")
            return restart_bridge()
    say(f"bridge {pids[0]} up and current")
    return True


def read_uptimes(timeout=120):
    """{board letter: uptime s} from a beacon read, or None if the bridge
    does not reach the boards."""
    try:
        r = subprocess.run([PY, os.path.join(HERE, "radio_beacon.py")], cwd=CPORT,
                           capture_output=True, text=True, timeout=timeout)
    except subprocess.TimeoutExpired:
        return None
    up, cur = {}, None
    for line in r.stdout.splitlines():
        m = re.match(r"=== stm([AB]) ===", line)
        if m:
            cur = m.group(1).lower()
        m = re.match(r"\s+up (\d+) s", line)
        if m and cur:
            up[cur] = int(m.group(1))
    return up or None


# --- the watched flash ------------------------------------------------------

def watch(cmd, board, poll, stall, timeout, cwd=CPORT, bridge=None):
    """Run cmd in its own session and watch it. Returns (verdict, seconds,
    lines): verdict OK / FAILED / STALLED / TIMEOUT."""
    t0 = time.time()
    p = subprocess.Popen(cmd, cwd=cwd, stdout=subprocess.PIPE,
                         stderr=subprocess.STDOUT, text=True,
                         start_new_session=True)
    lines = []
    reader = threading.Thread(target=lambda: lines.extend(p.stdout), daemon=True)
    reader.start()
    hist = [(0.0, 0.0)]                    # (elapsed, session cpu)
    verdict = None
    while True:
        try:
            p.wait(timeout=poll)
            break
        except subprocess.TimeoutExpired:
            pass
        el = time.time() - t0
        cpu = session_cpu(p.pid)
        hist.append((el, cpu))
        back = [c for e, c in hist if e <= el - stall]
        gain = cpu - back[-1] if back else None
        b = f", bridge cpu {cpu_s(bridge):.1f} s" if bridge else ""
        say(f"  stm{board.upper()} {el:5.0f} s  flash cpu {cpu:5.1f} s"
            + (f" (+{gain:.1f} in {stall:.0f} s)" if gain is not None else "") + b)
        if gain is not None and gain < 0.2:
            verdict = "STALLED"
        elif el > timeout:
            verdict = "TIMEOUT"
        if verdict:
            try:
                os.killpg(p.pid, signal.SIGTERM)
                p.wait(timeout=3)
            except (ProcessLookupError, subprocess.TimeoutExpired):
                try:
                    os.killpg(p.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
                p.wait()
            break
    reader.join(2.0)
    secs = time.time() - t0
    text = [l.rstrip() for l in lines if l.strip()]
    if verdict is None:
        ok = any(f"stm{board.upper()} flashed and reset" in l for l in text)
        verdict = "OK" if ok and p.returncode == 0 else "FAILED"
    return verdict, secs, text


def selftest():
    """The watchdog against stand-ins: no hardware, a few seconds."""
    cases = [
        ("a silent hang (the stale bridge) is STALLED",
         ["sh", "-c", "sleep 600"], "STALLED", dict(stall=3, timeout=60)),
        ("a busy run that never ends is TIMEOUT, not STALLED",
         ["sh", "-c", "while :; do :; done"], "TIMEOUT", dict(stall=3, timeout=5)),
        ("the board's own line is OK",
         ["sh", "-c", "i=0; while [ $i -lt 30000 ]; do i=$((i+1)); done;"
          " echo 'stmB flashed and reset'"], "OK", dict(stall=30, timeout=60)),
        ("the OTHER board's line is not",
         ["sh", "-c", "echo 'stmA flashed and reset'"], "FAILED",
         dict(stall=30, timeout=60)),
        ("an OpenOCD error is FAILED",
         ["sh", "-c", "echo 'Error: failed: -4'; exit 0"], "FAILED",
         dict(stall=30, timeout=60)),
    ]
    fails = 0
    for name, cmd, want, kw in cases:
        v, secs, _ = watch(cmd, "b", poll=1.0, cwd="/", **kw)
        ok = v == want
        fails += not ok
        print(f"[{'PASS' if ok else 'FAIL'}] {name}: {v} after {secs:.1f} s")
    print("selftest:", "ok" if not fails else f"{fails} failed")
    return 1 if fails else 0


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--boards", default="b,a", help="order to flash (default b,a)")
    ap.add_argument("--no-build", action="store_true")
    ap.add_argument("--poll", type=float, default=15.0, help="progress line every N s")
    ap.add_argument("--stall", type=float, default=60.0,
                    help="no CPU progress for this long = stalled (healthy: ~3 s per 60 s)")
    ap.add_argument("--timeout", type=float, default=600.0,
                    help="per board (healthy: ~220 s)")
    ap.add_argument("--retries", type=int, default=1,
                    help="after a stall/timeout: restart the bridge and retry")
    ap.add_argument("--check", action="store_true", help="pre-flight only")
    ap.add_argument("--force", action="store_true", help="flash even with holders attached")
    ap.add_argument("--selftest", action="store_true")
    a = ap.parse_args()
    if a.selftest:
        return selftest()

    boards = [b.strip().lower() for b in a.boards.split(",") if b.strip()]
    if any(b not in ("a", "b") for b in boards):
        ap.error("--boards takes a and/or b")

    # 1. pre-flight
    h = holders()
    if h:
        say("these hold the boards over USB:")
        for p, c in h:
            print(f"    {p}  {c[:100]}")
        if not a.force:
            say("stop them first (or --force)")
            return 2
    ocd = find_procs(r"(^|/)openocd\s")
    if ocd:
        say(f"another OpenOCD is running ({ocd[0][0]}): one session at a time")
        return 2
    if not ensure_bridge():
        say("no working bridge")
        return 1
    up0 = read_uptimes()
    if not up0 or not all(b in up0 for b in boards):
        say(f"the bridge does not reach the boards (beacon read: {up0}); "
            "restarting it once")
        if not restart_bridge() or not (up0 := read_uptimes()) \
                or not all(b in up0 for b in boards):
            say("still no beacon from the boards -- check the probe and power")
            return 1
    say("boards answer: " + ", ".join(f"stm{b.upper()} up {up0[b]} s" for b in sorted(up0)))
    if a.check:
        say("pre-flight ok")
        return 0

    # 2. build
    if not a.no_build:
        rc, out = make("radiofw", 900)
        if rc != 0:
            print(out[-3000:])
            say("radiofw did not build")
            return 1
        say("radiofw built")

    # 3. flash, watched
    done = {}
    for b in boards:
        for attempt in range(a.retries + 1):
            bp = (bridge_pids() or [None])[0]
            say(f"flashing stm{b.upper()} (attempt {attempt + 1})")
            v, secs, lines = watch(["make", f"flash-radio-{b}"], b, a.poll,
                                   a.stall, a.timeout, bridge=bp)
            for l in lines:
                print(f"    | {l}")
            say(f"stm{b.upper()}: {v} in {secs:.0f} s")
            if v == "OK":
                done[b] = (time.time(), secs)
                break
            if v == "FAILED" or attempt == a.retries:
                break
            if not restart_bridge():
                break
        if b not in done:
            say(f"stm{b.upper()} NOT flashed; stopping here")
            break

    # 4. did each flashed board really reset?
    ok = len(done) == len(boards)
    if done:
        up1 = read_uptimes() or {}
        for b, (t_end, secs) in done.items():
            since = time.time() - t_end
            u = up1.get(b)
            reset = u is not None and u <= since + 30
            ok &= reset
            say(f"stm{b.upper()}: flashed in {secs:.0f} s; "
                + (f"reset, up {u} s" if reset else
                   f"NOT reset? up {u} s, {since:.0f} s after its flash"))
    say("FLASH OK" if ok else "FLASH INCOMPLETE")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
