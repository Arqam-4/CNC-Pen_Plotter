#!/usr/bin/env python3
"""
send_gcode.py - stream G-code (or an SVG) straight to the GRBL Arduino. No UGS needed.
Can RESUME a plot after the Arduino resets or the USB drops.

    python send_gcode.py drawing.svg                 convert with make_gcode.py, then plot
    python send_gcode.py drawing.gcode               plot an existing G-code file
    python send_gcode.py drawing.gcode --port COM3   choose the port (Linux: /dev/ttyUSB0)
    python send_gcode.py drawing.gcode --dry-run     only check the file, do not touch the machine

Pause button:
  While plotting, press P (or Space) in the terminal. The machine stops at once and asks:
     R = resume from the exact spot     U = pen up     D = pen down     Q = quit (progress saved)
  U and D can be used as often as you like before you press R.
  Do NOT touch the pen or the paper while paused.

Auto resume:
  If the plot fails while the script is running (Arduino reset, USB drop, error),
  the script stops the machine, lifts the pen and asks only:  Resume? [Y/n]
  Do NOT touch the pen or the paper. Fix the cause (for example plug the cable back in),
  then press Enter or Y. The script reconnects by itself and continues from that point.
  s = skip the G-code line where it stopped, then resume (s5 = skip 5 lines).
      Use this if the Arduino resets again and again at the same place.
  n = quit (progress stays saved in <file>.resume.json).

Manual resume (if you closed the script):
  1. fix the cause, keep the PAPER where it is,
  2. move the pen BY HAND back to the SAME origin (bottom-left corner), pen up,
  3. run the very same command again. It offers to resume where the pen was.
  --resume   resume without asking        --restart   throw the saved position away, start over

Safety built in:
  * The whole file is checked BEFORE connecting: every X/Y must be inside 0..230 / 0..190.
  * The Arduino is polled with '?' all the time. If it stays silent for WATCHDOG seconds,
    sends an error, raises an alarm, or resets by itself, the job is stopped.
  * On any stop the script holds the motion, soft-resets GRBL and lifts the pen (M3 S200).

Needs:  pip install pyserial        (CLOSE UGS first: only one program can use the port)
"""
import argparse
import hashlib
import json
import math
import os
import re
import subprocess
import sys
import time
from pathlib import Path

# ----------------------------- machine settings -----------------------------
X_MAX = 230.0
Y_MAX = 190.0
BAUD = 115200
PEN_UP_S = 200       # M3 S200 -> pen up
PEN_DOWN_S = 90      # M3 S90  -> pen down
PEN_DELAY = 0.3      # seconds to let the servo move
PEN_UP_LINE = "M3 S%d" % PEN_UP_S
RX_BUFFER = 120      # GRBL's serial buffer is 128 bytes; stay safely below
WATCHDOG = 5.0       # seconds of total silence from the Arduino before we stop
STATUS_EVERY = 0.4   # seconds between '?' status requests
SEARCH_BACK = 80     # how many lines before the last acknowledged one to search when resuming
ON_PATH_TOL = 0.35   # mm: positions this close to a segment count as "on" it (step size is 0.2 mm)
RETRY_WAIT = 2.0     # seconds to wait before reconnecting after a failure
# -----------------------------------------------------------------------------

ERRORS = {
    1: "G-code letter with no number", 2: "bad number format", 3: "invalid $ statement",
    8: "not idle (machine busy)", 9: "locked out by an alarm - unlock first",
    20: "unsupported or invalid G-code command", 21: "two commands from the same group",
    22: "feed rate missing", 23: "command needs an integer value", 33: "invalid target position",
}


class PlotError(Exception):
    pass


class PauseRequest(Exception):
    """Raised when you press P or Space while plotting."""


class KeyWatcher:
    """Watches the keyboard without waiting. P or Space = pause. Works on Linux, macOS and Windows."""

    def __init__(self):
        self.on = False
        self.old = None
        self.fd = None

    def __enter__(self):
        try:
            if sys.stdin.isatty():
                if os.name == "nt":
                    self.on = True
                else:
                    import termios
                    import tty
                    self.fd = sys.stdin.fileno()
                    self.old = termios.tcgetattr(self.fd)
                    tty.setcbreak(self.fd)           # Ctrl+C still works in this mode
                    self.on = True
        except Exception:  # noqa: BLE001
            self.on = False
        return self

    def __exit__(self, *exc):
        self.on = False
        if self.old is not None:
            try:
                import termios
                termios.tcsetattr(self.fd, termios.TCSAFLUSH, self.old)   # also drops stray key presses
            except Exception:  # noqa: BLE001
                pass
            self.old = None
        return False

    def pressed(self):
        if not self.on:
            return False
        hit = False
        try:
            if os.name == "nt":
                import msvcrt
                while msvcrt.kbhit():
                    ch = msvcrt.getwch()
                    if ch.lower() == "p" or ch == " ":
                        hit = True
            else:
                import select
                while select.select([self.fd], [], [], 0)[0]:
                    ch = os.read(self.fd, 1).decode("ascii", "ignore")
                    if not ch:
                        break
                    if ch.lower() == "p" or ch == " ":
                        hit = True
        except Exception:  # noqa: BLE001
            return False
        return hit


# ------------------------------- file checking -------------------------------
def load_gcode(path):
    out = []
    for n, raw in enumerate(Path(path).read_text().splitlines(), 1):
        s = re.sub(r"\(.*?\)", "", raw).split(";")[0].strip().upper().replace(" ", "")
        if s:
            out.append((n, s))
    return out


def check_gcode(lines):
    """Refuse anything that could leave X 0..230 / Y 0..190."""
    for n, s in lines:
        if s.startswith("$"):
            raise PlotError("line %d: '%s' is a GRBL setting, not allowed inside a plot file" % (n, s))
        if re.search(r"G91(?!\.)", s):
            raise PlotError("line %d: relative mode G91 is not allowed (cannot verify limits)" % n)
        if re.search(r"G0*[23](?!\d)", s):
            raise PlotError("line %d: arcs G2/G3 are not allowed (cannot verify limits)" % n)
        if re.search(r"G20(?!\d)", s):
            raise PlotError("line %d: inch mode G20 is not allowed, use millimetres" % n)
        for axis, val in re.findall(r"([XY])([-+]?\d*\.?\d+)", s):
            v = float(val)
            top = X_MAX if axis == "X" else Y_MAX
            if v < 0 or v > top:
                raise PlotError("line %d: %s%g is outside the machine area (0..%g)" % (n, axis, v, top))
    return len(lines)


# ----------------------------------- resume ----------------------------------
def fingerprint(lines):
    return hashlib.sha1("\n".join(s for _, s in lines).encode()).hexdigest()


def analyze(lines):
    """Replay the file: for each line, where the pen is before/after it, pen state and feed."""
    x = y = 0.0
    down, feed = False, None
    out = []
    for n, s in lines:
        rec = dict(n=n, bx=x, by=y, bdown=down, bfeed=feed, move=False)
        m = re.search(r"M0*3(?!\d).*?S(\d+\.?\d*)", s)
        if m:
            down = float(m.group(1)) < (PEN_UP_S + PEN_DOWN_S) / 2
        f = re.search(r"F(\d+\.?\d*)", s)
        if f:
            feed = float(f.group(1))
        if re.search(r"G0*[01](?!\d)", s) and re.search(r"[XY]", s):
            for ax, val in re.findall(r"([XY])([-+]?\d*\.?\d+)", s):
                if ax == "X":
                    x = float(val)
                else:
                    y = float(val)
            rec["move"] = True
        rec.update(ax=x, ay=y)
        out.append(rec)
    return out


def seg_dist(px, py, ax, ay, bx, by):
    dx, dy = bx - ax, by - ay
    L = dx * dx + dy * dy
    t = 0.0 if L == 0 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / L))
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))


def find_resume_index(an, pos, ack_idx):
    """Index of the move line whose segment contains the last known pen position.
    The pen can never be ahead of the last acknowledged line, and the position report is a
    little old, so resuming at the START of that segment can only re-draw, never skip."""
    lo, hi = max(0, ack_idx - SEARCH_BACK), min(len(an) - 1, ack_idx)
    cands = [(seg_dist(pos[0], pos[1], a["bx"], a["by"], a["ax"], a["ay"]), i)
             for i, a in enumerate(an[lo:hi + 1], lo) if a["move"]]
    if not cands:
        return max(0, ack_idx)
    best = min(d for d, _ in cands)
    return min(i for d, i in cands if d <= best + ON_PATH_TOL)   # earliest = safest (re-draw)


def resume_lines(an, lines, i):
    a = an[i]
    pre = [(0, "G21G90G17G94"), (0, PEN_UP_LINE), (0, "G4P%g" % PEN_DELAY),
           (0, "G0X%.3fY%.3f" % (a["bx"], a["by"]))]
    if a["bdown"]:
        pre += [(0, "M3S%d" % PEN_DOWN_S), (0, "G4P%g" % PEN_DELAY)]
    if a["bfeed"]:
        pre.append((0, "F%g" % a["bfeed"]))
    return pre + lines[i:]


class Tracker:
    """Remembers where the pen is (in file coordinates) and saves it to the resume file."""

    def __init__(self, path, fp, total, no2idx, start_idx):
        self.path, self.fp, self.total, self.no2idx = path, fp, total, no2idx
        self.ack_idx = start_idx
        self.pos = None
        self.m0 = None
        self.o = (0.0, 0.0)      # file coordinates of the spot where this run started (G92 value)
        self.armed = False
        self.last_save = 0.0

    def on_status(self, mpos, wpos):
        if not self.armed:
            return
        if wpos:
            self.pos = wpos
        elif mpos and self.m0:
            self.pos = (mpos[0] - self.m0[0] + self.o[0], mpos[1] - self.m0[1] + self.o[1])

    def on_ack(self, no):
        if no in self.no2idx:
            self.ack_idx = self.no2idx[no]

    def save(self, force=False):
        now = time.time()
        if self.pos is None or (not force and now - self.last_save < 1.0):
            return
        self.last_save = now
        data = dict(version=1, fingerprint=self.fp, total=self.total, ack_idx=self.ack_idx,
                    pos=list(self.pos), saved=time.strftime("%Y-%m-%d %H:%M:%S"))
        tmp = str(self.path) + ".tmp"
        Path(tmp).write_text(json.dumps(data))
        os.replace(tmp, self.path)

    def finish(self):
        try:
            Path(self.path).unlink()
        except FileNotFoundError:
            pass


def parse_skip(ans):
    """'s' -> 1 line, 's5' -> 5 lines."""
    digits = re.sub(r"\D", "", ans)
    return max(1, int(digits)) if digits else 1


def choose_start(rpath, fp, an, lines, resume_flag):
    """Return the index to start from (0 = from the beginning)."""
    try:
        info = json.loads(Path(rpath).read_text())
    except Exception:  # noqa: BLE001
        print("note: ignoring unreadable resume file %s" % rpath)
        return 0
    if info.get("fingerprint") != fp or info.get("total") != len(lines):
        print("note: %s belongs to a different (or changed) file, ignoring it" % Path(rpath).name)
        return 0
    i = find_resume_index(an, tuple(info["pos"]), int(info["ack_idx"]))
    print("A previous run of this file stopped (%s) at about X%.1f Y%.1f,"
          % (info.get("saved", "?"), info["pos"][0], info["pos"][1]))
    print("  = G-code line %d, %.0f%% of the file." % (lines[i][0], 100.0 * i / len(lines)))
    if not resume_flag:
        ans = input("Resume from there? [Y/n/s]  (n = start from the beginning, "
                    "s = skip this line, s5 = skip 5) ").strip().lower()
        if ans.startswith("n"):
            Path(rpath).unlink()
            return 0
        if ans.startswith("s"):
            skip = parse_skip(ans)
            i = min(i + skip, len(lines) - 1)
            print("Skipping %d line(s). Resuming at G-code line %d." % (skip, lines[i][0]))
    return i


# ------------------------------- GRBL connection -----------------------------
class Grbl:
    def __init__(self, ser):
        self.ser = ser
        self.buf = b""
        self.pending = []          # (line_no, text, nbytes) sent but not yet acknowledged
        self.state = None
        self.status_count = 0
        self.mpos = None
        self.wpos = None
        self.acked = 0
        self.banner = False
        self.running = False
        self.tracker = None
        self.keys = None           # KeyWatcher while plotting
        self.guard = False         # True once the pen origin is set: any Arduino reset after that is an error
        self.last_rx = time.time()
        self.last_poll = 0.0

    def used(self):
        return sum(p[2] for p in self.pending)

    def pump(self, poll=True):
        data = self.ser.read(self.ser.in_waiting or 1)
        now = time.time()
        if data:
            self.last_rx = now
            self.buf += data
            while b"\n" in self.buf:
                line, self.buf = self.buf.split(b"\n", 1)
                self.handle(line.decode("ascii", "replace").strip())
        if poll:
            if now - self.last_poll >= STATUS_EVERY:
                self.ser.write(b"?")
                self.last_poll = now
            if now - self.last_rx > WATCHDOG:
                raise PlotError("the Arduino has been silent for %.0f s (cable, power or crash?)" % WATCHDOG)
            if self.running and self.keys and self.keys.pressed():
                raise PauseRequest()

    def handle(self, line):
        if not line:
            return
        if line == "ok":
            if self.pending:
                no = self.pending.pop(0)[0]
                self.acked += 1
                if self.tracker and self.running:
                    self.tracker.on_ack(no)
        elif line.startswith("error:"):
            code = int(re.sub(r"\D", "", line) or 0)
            src = self.pending[0] if self.pending else None
            where = "line %d '%s'" % (src[0], src[1]) if src else "a command"
            raise PlotError("GRBL rejected %s: error %d (%s)" % (where, code, ERRORS.get(code, "see GRBL docs")))
        elif line.startswith("ALARM:"):
            raise PlotError("GRBL alarm: %s" % line)
        elif line.startswith("<"):
            self.state = line[1:].split("|")[0].split(":")[0]
            self.status_count += 1
            mp = re.search(r"MPos:([-\d.]+),([-\d.]+)", line)
            wp = re.search(r"WPos:([-\d.]+),([-\d.]+)", line)
            self.mpos = (float(mp.group(1)), float(mp.group(2))) if mp else None
            self.wpos = (float(wp.group(1)), float(wp.group(2))) if wp else None
            if self.tracker and self.running:
                self.tracker.on_status(self.mpos, self.wpos)
            if self.running and self.state == "Alarm":
                raise PlotError("GRBL went into ALARM state")
        elif line.startswith("Grbl"):
            if self.running:
                raise PlotError("the Arduino RESET in the middle of the job (power dip or USB glitch)")
            if self.guard:
                raise PlotError("the Arduino RESET right after reconnecting, so the pen position was lost")
            self.banner = True
        elif line.startswith("[MSG"):
            print("  " + line)

    def send_line(self, no, text):
        nb = len(text) + 1
        while self.used() + nb > RX_BUFFER:
            self.pump()
        self.ser.write((text + "\n").encode("ascii"))
        self.pending.append((no, text, nb))

    def send_wait(self, text):
        self.send_line(0, text)
        while self.pending:
            self.pump()

    def read_position(self):
        """Ask for one status report and return (mpos, wpos)."""
        seq = self.status_count
        self.ser.write(b"?")
        end = time.time() + 2
        while self.status_count == seq and time.time() < end:
            self.pump(poll=False)
        return self.mpos, self.wpos


def find_port():
    from serial.tools import list_ports
    cands = [p for p in list_ports.comports()
             if re.search(r"arduino|ch340|ch341|usb serial|ttyusb|ttyacm|cp210|ftdi",
                          " ".join(filter(None, [p.description, p.manufacturer, p.device])), re.I)]
    if len(cands) == 1:
        return cands[0].device
    ports = list_ports.comports()
    raise PlotError("could not pick the port automatically. Use --port. Ports found: %s"
                    % (", ".join("%s (%s)" % (p.device, p.description) for p in ports) or "none"))


def connect(port, baud, unlock):
    import serial
    ser = serial.Serial(port, baud, timeout=0.05)   # opening the port resets most Arduinos
    g = Grbl(ser)
    end = time.time() + 6
    while time.time() < end and not g.banner:
        g.pump(poll=False)
    if not g.banner:                                 # board did not reset: ask for a status instead
        ser.write(b"\r\n?")
        end = time.time() + 2
        while time.time() < end and g.status_count == 0:
            g.pump(poll=False)
    if not g.banner and g.status_count == 0:
        ser.close()
        raise PlotError("no answer from GRBL on %s at %d baud (wrong port, baud or firmware?)" % (port, baud))
    g.last_rx = time.time()
    g.read_position()
    if g.state == "Alarm":
        if not unlock:
            ser.close()
            raise PlotError("GRBL is in ALARM state. Run again with --unlock if it is safe to do so")
        g.send_wait("$X")
    print("Connected to GRBL on %s" % port)
    return g


def emergency_stop(g):
    """Hold, soft-reset, unlock, pen up. Never raises."""
    try:
        g.running = False
        g.ser.write(b"!")
        end = time.time() + 3
        seen = b""
        while time.time() < end and b"<Hold" not in seen and b"<Idle" not in seen:
            seen += g.ser.read(g.ser.in_waiting or 1)
            g.ser.write(b"?")
            time.sleep(0.1)
        g.ser.write(b"\x18")
        time.sleep(1.5)
        g.ser.reset_input_buffer()
        g.ser.write(b"$X\n")
        time.sleep(0.3)
        g.ser.write((PEN_UP_LINE + "\n").encode())
        time.sleep(0.5)
        print("Motion stopped and pen lifted (M3 S200).")
    except Exception as e:  # noqa: BLE001
        print("Could not lift the pen automatically: %s" % e)


# ------------------------------------ pause ----------------------------------
def hold_machine(g, tracker):
    """Feed hold, read the exact pen position, then soft-reset to throw away the queued moves."""
    g.running = False
    g.guard = False                                  # we are about to reset on purpose
    seq = g.status_count
    g.ser.write(b"!")
    end = time.time() + 3
    while time.time() < end and not (g.status_count > seq and g.state in ("Hold", "Idle")):
        g.ser.write(b"?")
        g.pump(poll=False)
        time.sleep(0.05)
    mpos, wpos = g.read_position()
    if tracker:
        tracker.on_status(mpos, wpos)                # exact position, now that the pen has stopped
        tracker.save(True)
    g.ser.write(b"\x18")                             # soft reset (position is kept while holding)
    time.sleep(1.5)
    g.ser.reset_input_buffer()
    g.pending = []
    g.buf = b""


def set_pen(g, line, word):
    try:
        g.last_rx = time.time()                      # the watchdog must not count the time you spent thinking
        g.send_wait(line)
        time.sleep(PEN_DELAY)
        print("Pen %s." % word)
    except Exception as e:  # noqa: BLE001
        print("Could not move the pen: %s" % e)


def pause_menu(g):
    """Returns "resume" or "quit"."""
    print("PAUSED. Do not touch the pen or the paper: the position is saved.")
    while True:
        try:
            ans = input("[R] resume   [U] pen up   [D] pen down   [Q] quit  > ").strip().lower()
        except (EOFError, KeyboardInterrupt):
            ans = "q"
        if ans in ("", "r"):
            return "resume"
        if ans == "u":
            set_pen(g, PEN_UP_LINE, "up")
        elif ans == "d":
            set_pen(g, "M3 S%d" % PEN_DOWN_S, "down")
        elif ans == "q":
            set_pen(g, PEN_UP_LINE, "up")
            print("Stopped. Progress is saved. To continue later, put the pen at the SAME origin\n"
                  "(pen up) and run the same command again.")
            return "quit"
        else:
            print("Type R, U, D or Q.")


# ---------------------------------- streaming --------------------------------
def fmt(t):
    return "%d:%02d" % (t // 60, t % 60)


def stream(g, lines):
    total = len(lines)
    t0 = time.time()
    last = [0.0]

    def show(force=False):
        now = time.time()
        if g.tracker:
            g.tracker.save()
        if force or now - last[0] > 0.5:
            last[0] = now
            pct = 100.0 * g.acked / total
            sys.stdout.write("\r  %5.1f%%  %d/%d lines  elapsed %s " % (pct, g.acked, total, fmt(now - t0)))
            sys.stdout.flush()

    g.running = True
    g.acked = 0                                     # do not count the setup lines
    for no, text in lines:
        g.send_line(no, text)
        show()
    while g.pending:
        g.pump()
        show()
    seq = g.status_count                            # now wait until the machine has really finished
    while not (g.status_count > seq + 1 and g.state == "Idle"):
        g.pump()
        show()
    show(True)
    print("\nDone in %s." % fmt(time.time() - t0))
    g.running = False


# ------------------------------- one plotting attempt ------------------------
def run_once(a, lines, an, fp, rpath, start, origin):
    """Connect, plot from line index `start`, with the pen currently at file position `origin`.
    Returns (status, start, origin). status is "done", "failed" or "quit".
    On "failed", start/origin are updated to the point where the pen stopped."""
    g = None
    tracker = None
    try:
        run_lines = lines if start == 0 else resume_lines(an, lines, start)
        check_gcode(run_lines)
        port = a.port or find_port()
        g = connect(port, a.baud, a.unlock)
        g.guard = True                               # a reset from here on would silently lose the pen origin
        g.send_wait(PEN_UP_LINE)
        mpos, wpos = g.read_position()               # where the pen is BEFORE we set the origin
        g.send_wait("G92 X%.3f Y%.3f" % origin)      # first run: 0,0.  After a failure: where the pen stopped
        tracker = Tracker(rpath, fp, len(lines), {no: i for i, (no, _) in enumerate(lines)}, start)
        tracker.m0 = mpos if mpos else (0.0, 0.0)
        tracker.o = origin
        tracker.armed = True
        g.tracker = tracker
        if start:
            print("Resuming at G-code line %d (%.0f%%)." % (lines[start][0], 100.0 * start / len(lines)))
        with KeyWatcher() as kw:
            g.keys = kw
            if kw.on:
                print("Press P or Space to pause.")
            stream(g, run_lines)
        g.keys = None
        tracker.finish()
        return "done", start, origin
    except KeyboardInterrupt:
        print("\nStopped by you (Ctrl+C).")
        status = "quit"
    except PauseRequest:
        print("\nPausing...")
        status = "paused"
        try:
            hold_machine(g, tracker)
        except Exception as e:  # noqa: BLE001
            print("Could not pause cleanly: %s" % e)
            status = "failed"
    except PlotError as e:
        print("\nSTOPPED: %s" % e)
        status = "failed"
    except Exception as e:  # noqa: BLE001  (cable unplugged, port busy, ...)
        print("\nSTOPPED: %s" % e)
        status = "failed"
    # ---- stopped: save progress, make the machine safe ----
    if tracker:
        tracker.save(True)
        tracker.armed = False
        if tracker.pos is not None:
            print("Progress saved.")
            start = find_resume_index(an, tracker.pos, tracker.ack_idx)
            origin = tuple(tracker.pos)
    if g and status == "paused":
        action = pause_menu(g)
        try:
            g.ser.close()
        except Exception:  # noqa: BLE001
            pass
        return ("quit" if action == "quit" else "paused"), start, origin
    if g:
        emergency_stop(g)
        try:
            g.ser.close()
        except Exception:  # noqa: BLE001
            pass
    return status, start, origin


# -------------------------------------- main ---------------------------------
def main():
    ap = argparse.ArgumentParser(description="Send an SVG/G-code file straight to the GRBL plotter")
    ap.add_argument("file", help=".svg or .gcode")
    ap.add_argument("--port")
    ap.add_argument("--baud", type=int, default=BAUD)
    ap.add_argument("--dry-run", action="store_true", help="check the file only, do not connect")
    ap.add_argument("--yes", action="store_true", help="skip the 'pen is at 0,0' question")
    ap.add_argument("--resume", action="store_true", help="resume a stopped plot without asking")
    ap.add_argument("--restart", action="store_true", help="forget a stopped plot and start from the beginning")
    ap.add_argument("--unlock", action="store_true", help="send $X if GRBL starts in ALARM state")
    ap.add_argument("--fit", action="store_true", help="(SVG only) scale drawing to fill the area")
    ap.add_argument("--no-inkscape", action="store_true", help="(SVG only) do not call Inkscape")
    a = ap.parse_args()

    src = Path(a.file)
    if not src.exists():
        sys.exit("file not found: %s" % src)
    try:
        if src.suffix.lower() == ".svg":
            out = src.with_suffix(".gcode")
            cmd = [sys.executable, str(Path(__file__).with_name("make_gcode.py")), str(src), "-o", str(out)]
            cmd += (["--fit"] if a.fit else []) + (["--no-inkscape"] if a.no_inkscape else [])
            subprocess.run(cmd, check=True)
            src = out
        lines = load_gcode(src)
        n = check_gcode(lines)
        print("%s: %d lines, all inside X0-%g Y0-%g - OK" % (src.name, n, X_MAX, Y_MAX))
        if a.dry_run:
            return
        an = analyze(lines)
        fp = fingerprint(lines)
        rpath = Path(str(src) + ".resume.json")
        start = 0
        if a.restart:
            if rpath.exists():
                rpath.unlink()
        elif rpath.exists():
            start = choose_start(rpath, fp, an, lines, a.resume)
        check_gcode(lines if start == 0 else resume_lines(an, lines, start))
        if not a.yes:
            where = ("the SAME origin as the first time (bottom-left corner of the same paper)" if start
                     else "the bottom-left corner of the paper (this becomes 0,0)")
            input("Move the pen BY HAND to %s,\npen up, and press Enter to start (Ctrl+C to cancel)... " % where)
    except PlotError as e:
        sys.exit("ERROR: %s" % e)
    except (subprocess.CalledProcessError, KeyboardInterrupt):
        sys.exit("cancelled")

    origin = (0.0, 0.0)          # file position of the pen when the first attempt starts
    while True:
        status, start, origin = run_once(a, lines, an, fp, rpath, start, origin)
        if status == "done":
            return
        if status == "quit":
            sys.exit(1)
        if status == "paused":                       # you chose R: reconnect and go on from the pause point
            time.sleep(RETRY_WAIT)
            continue
        # the plot failed: ask one question, then reconnect and continue at the stopped point
        try:
            ans = input("\nResume from G-code line %d (%.0f%%)? [Y/n/s]  (s = skip this line, s5 = skip 5) "
                        % (lines[start][0], 100.0 * start / len(lines))).strip().lower()
        except (EOFError, KeyboardInterrupt):
            ans = "n"
        if ans.startswith("n"):
            print("Not resuming. Progress is saved. To continue later, put the pen at the SAME origin\n"
                  "(pen up) and run the same command again.")
            sys.exit(1)
        if ans.startswith("s"):
            skip = parse_skip(ans)
            start = min(start + skip, len(lines) - 1)
            print("Skipping %d line(s). Resuming at G-code line %d." % (skip, lines[start][0]))
        time.sleep(RETRY_WAIT)


if __name__ == "__main__":
    main()
