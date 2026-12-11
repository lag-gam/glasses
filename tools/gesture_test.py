#!/usr/bin/env python3
"""
gesture_test.py - guided test of the eye gestures and head axes, with a scorecard.

    python3.12 tools/gesture_test.py /dev/cu.usbmodemXXXX

Four steps, each one skippable with k:
  1. Calibrate the eyes (SPACE-driven).
  2. Check the IMU axis mapping from three head poses, against config.h.
  3. Prompted trials: left winks, right winks, natural blinks, both-eyes holds.
     The board is paused, so nothing clicks on the laptop, but the firmware
     still reports every eye episode and why a gesture missed.
  4. Free practice with the board armed: try the real drag and drop.

q quits at any point. Everything is logged to logs/ (git-ignored).
"""
import os
import random
import re
import select
import statistics
import sys
import termios
import time
import tty

import serial

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
LOGDIR = os.path.join(REPO, "logs")
CONFIG = os.path.join(REPO, "firmware", "stm32", "app", "config.h")

GATES = {0: "armed", 1: "paused", 2: "calibrating"}
COL_AX, COL_EYE_L, COL_EYE_R, COL_CLOSE_L, COL_CLOSE_R, COL_GATE = 1, 7, 8, 11, 12, 13
PINNED_LOW, PINNED_HIGH = 300, 3900       # match EYE_PINNED_* in config.h
GOOD_SWING = 40     # firmware needs 30 (EYE_MIN_SPAN_COUNTS) and 6x noise; 40 leaves margin
EYE_LINE = re.compile(r"eye: (miss, )?(.*?) (\d+)ms peak L=(-?\d+) R=(-?\d+)")

TRIALS = [
    ("wink L", "wink your LEFT eye, about half a second", 8),
    ("wink R", "wink your RIGHT eye, about half a second", 8),
    ("blink", "blink normally, once", 5),
    ("both held", "close BOTH eyes together, open at the beep", 5),
]


class Quit(Exception):
    pass


def out(text=""):
    sys.stdout.write(text + "\n")
    sys.stdout.flush()


def heading(text):
    out("\n" + text + "\n" + "-" * len(text))


class Board:
    def __init__(self, port, log):
        self.s = serial.Serial(port, 115200, timeout=0)
        self.log = log
        self.t0 = time.monotonic()
        self.buf = b""
        self.rows = []       # (host seconds, [15 ints])
        self.msgs = []       # (host seconds, text)
        self.echo = True

    def now(self):
        return time.monotonic() - self.t0

    def send(self, key):
        self.s.write(key)
        self.log.write(f"{self.now():.3f}\tKEY\t{key.decode()!r}\n")

    def pump(self, timeout):
        """Read the board for up to timeout seconds. Returns a key, if one was pressed."""
        fd = sys.stdin.fileno()
        ready, _, _ = select.select([self.s.fileno(), fd], [], [], max(0.0, timeout))
        key = None
        if fd in ready:
            key = sys.stdin.read(1)
            if key == "q":
                raise Quit
        if self.s.fileno() in ready:
            try:
                self.buf += self.s.read(4096)
            except serial.SerialException:
                raise SystemExit("\nBoard disconnected. Plug it back in and rerun.")
            *lines, self.buf = self.buf.split(b"\n")
            for raw in lines:
                self._line(raw.decode(errors="replace").strip())
        return key

    def _line(self, line):
        if not line or line.startswith("t,"):
            return
        t = self.now()
        f = line.split(",")
        if len(f) >= 15 and f[0].isdigit():
            try:
                self.rows.append((t, [int(x) for x in f[:15]]))
                self.log.write(f"{t:.3f}\tCSV\t{line}\n")
            except ValueError:
                pass
            return
        m = re.match(r"\[\d+\]\s*(.*)", line)
        text = m.group(1) if m else line
        self.msgs.append((t, text))
        self.log.write(f"{t:.3f}\tMSG\t{text}\n")
        if self.echo:
            out(f"\r\033[K    board: {text}")

    def wait(self, secs):
        end = self.now() + secs
        while self.now() < end:
            self.pump(end - self.now())

    def key(self, valid):
        while True:
            k = self.pump(0.2)
            if k and k in valid:
                return k

    def gate(self):
        return GATES.get(self.rows[-1][1][COL_GATE]) if self.rows else None

    def set_gate(self, want):
        for _ in range(4):
            self.wait(0.3)
            if self.gate() == want:
                return True
            if self.gate() in ("armed", "paused"):
                self.send(b"p")
            self.wait(0.3)
        return self.gate() == want

    def msg_since(self, start, needles, timeout):
        end = self.now() + timeout
        while self.now() < end:
            for _, text in self.msgs[start:]:
                if any(n in text for n in needles):
                    return text
            self.pump(0.1)
        return None


# ---------- 1. aim and calibrate ----------

def aim_label(v):
    if v < PINNED_LOW:
        return "TOO CLOSE"
    if v > PINNED_HIGH:
        return "SEES NOTHING"
    return "in range"


def aim(b):
    """Live readout until SPACE or k. Each sensor should be in range and swing when you blink."""
    out("Live readings from the last 2 s. Blink slowly a few times while you adjust.")
    out(f"Good: 'in range' (not near 0 or 4095) and a blink swing of {GOOD_SWING}+.")
    out("(Calibration itself needs 30+ counts and 6x the sensor's noise.)")
    out("SPACE to calibrate, k to skip and keep the current calibration.\n")
    while True:
        k = b.pump(0.1)
        if k in (" ", "k"):
            out()
            return k
        recent = [v for t, v in b.rows if t >= b.now() - 2.0]
        if not recent:
            continue
        parts = []
        for name, col in (("L", COL_EYE_L), ("R", COL_EYE_R)):
            vals = [v[col] for v in recent]
            swing = max(vals) - min(vals)
            ok = "ok" if swing >= GOOD_SWING and aim_label(vals[-1]) == "in range" else ".."
            parts.append(f"{name} {vals[-1]:4d} {aim_label(vals[-1]):<12} swing {swing:4d} {ok}")
        sys.stdout.write("\r\033[K" + "   |   ".join(parts))
        sys.stdout.flush()


def calibrate(b):
    heading("1. Aim the sensors and calibrate")
    out("Glasses on, sitting the way you will for the demo.")
    out("Each sensor should look at the eye itself (where the upper lid comes down),")
    out("a few millimetres away, not at the cheek or the lower lid.")
    while aim(b) == " ":
        start = len(b.msgs)
        b.send(b" ")
        out("Eyes OPEN, looking at the screen. Press SPACE.")
        b.key(" ")
        b.send(b" ")
        if not b.msg_since(start, ["open measured"], 6):
            out("No answer from the board; is it calibrating? Try again.")
            continue
        out("Now CLOSE both eyes and press SPACE. Keep them shut until the beep.")
        b.key(" ")
        b.send(b" ")
        res = b.msg_since(start, ["cal: done", "kept old", "cancelled"], 8)
        if res and "cal: done" in res:
            b.wait(0.5)
            out("Calibrated.")
            return
        b.wait(0.5)
        out("Calibration did not pass. Re-aim the sensor named above, then try again.\n")


# ---------- 2. head axes ----------

POSES = [
    ("level", "Sit up, head level, looking at the screen."),
    ("down", "Look DOWN at your desk, about 30 degrees, and hold."),
    ("left", "Tilt your head toward your LEFT shoulder, about 30 degrees, and hold."),
]


def read_axis_config():
    cfg = {}
    try:
        for line in open(CONFIG):
            m = re.match(r"#define AXIS_(FWD|LEFT|UP)_(IDX|SIGN)\s+\(?([+-]?\d)\)?", line)
            if m:
                cfg[(m.group(1), m.group(2))] = int(m.group(3))
    except OSError:
        pass
    return cfg


def axes(b):
    heading("2. Check the head-sensor axes")
    out("Tilting the head only moves the cursor the right way if config.h matches")
    out("how the MPU-6050 is mounted. Three poses, two seconds each.")
    out("SPACE to start, k to skip.")
    if b.key(" k") == "k":
        return
    means = {}
    for name, text in POSES:
        out(text + " Press SPACE when you're there.")
        b.key(" ")
        start = b.now() + 0.3
        b.wait(1.8)
        rs = [v for t, v in b.rows if t >= start]
        if not rs or all(v[1] == v[2] == v[3] == 0 for v in rs):
            out("No IMU data (all zeros). Check the MPU-6050 wiring, then rerun.")
            return
        means[name] = [statistics.mean(v[COL_AX + i] for v in rs) / 16384.0 for i in range(3)]
        g = means[name]
        out(f"    ax={g[0]:+.2f} g  ay={g[1]:+.2f} g  az={g[2]:+.2f} g")
    lvl, dn, lf = means["level"], means["down"], means["left"]
    up = max(range(3), key=lambda i: abs(lvl[i]))
    up_s = 1 if lvl[up] > 0 else -1
    rest = [i for i in range(3) if i != up]
    d_dn = [dn[i] - lvl[i] for i in range(3)]
    d_lf = [lf[i] - lvl[i] for i in range(3)]
    fwd = max(rest, key=lambda i: abs(d_dn[i]))
    left = [i for i in rest if i != fwd][0]
    fwd_s = -1 if d_dn[fwd] > 0 else 1      # looking down makes FWD read negative
    left_s = -1 if d_lf[left] > 0 else 1    # left ear down makes LEFT read negative
    if abs(lvl[up]) < 0.8 or abs(d_dn[fwd]) < 0.25 or abs(d_lf[left]) < 0.25:
        out("Warning: a pose was too small or not still. Rerun and tilt further.")

    def vec(i, s):
        v = [0, 0, 0]
        v[i] = s
        return v
    F, L, U = vec(fwd, fwd_s), vec(left, left_s), vec(up, up_s)
    det = (F[0] * (L[1] * U[2] - L[2] * U[1]) - F[1] * (L[0] * U[2] - L[2] * U[0])
           + F[2] * (L[0] * U[1] - L[1] * U[0]))
    if det != 1:
        out("Warning: these poses don't form a proper rotation. Was the tilt to the LEFT? Rerun.")
    names = "XYZ"
    want = {("FWD", "IDX"): fwd, ("FWD", "SIGN"): fwd_s, ("LEFT", "IDX"): left,
            ("LEFT", "SIGN"): left_s, ("UP", "IDX"): up, ("UP", "SIGN"): up_s}
    out(f"Measured: forward = {'+-'[fwd_s < 0]}{names[fwd]}, left = {'+-'[left_s < 0]}{names[left]}, "
        f"up = {'+-'[up_s < 0]}{names[up]}")
    b.log.write(f"{b.now():.3f}\tAXES\t{want}\n")
    if read_axis_config() == want:
        out("config.h already matches. Head tilt should move the cursor correctly.")
    else:
        out("config.h does NOT match. Put these in firmware/stm32/app/config.h and re-flash:")
        for axis in ("FWD", "LEFT", "UP"):
            out(f"    #define AXIS_{axis}_IDX     {want[(axis, 'IDX')]}")
            out(f"    #define AXIS_{axis}_SIGN    ({want[(axis, 'SIGN')]:+d})")


# ---------- 3. trials ----------

def parse_eye(text):
    m = EYE_LINE.match(text)
    if not m:
        return None
    return {"miss": bool(m.group(1)), "kind": m.group(2), "ms": int(m.group(3)),
            "L": int(m.group(4)), "R": int(m.group(5))}


def score(expected, eps):
    actions = [e["kind"] for e in eps if not e["miss"] and e["kind"] != "blink"]
    misses = [e for e in eps if e["miss"]]
    if expected == "blink":
        ok = not actions
        got = actions[0] if actions else ("blink" if eps else "ignored")
    else:
        ok = bool(actions) and actions[0] == expected
        if actions:
            got = ", then ".join(actions)
        elif misses:
            got = "missed: " + "; ".join(f"{e['kind']} ({e['ms']} ms)" for e in misses)
        elif eps:
            got = "only a blink"
        else:
            got = "nothing crossed the closed line"
    return ok, got


def trials(b):
    heading("3. Gesture trials")
    n = sum(c for _, _, c in TRIALS)
    out(f"{n} prompts in random order, about two minutes. Each prompt gives you 3 s.")
    out("The board is paused, so nothing clicks; it still reports what it saw.")
    out("Keep your head still and eyes open between prompts. q stops early.")
    out("SPACE to start, k to skip.")
    if b.key(" k") == "k":
        return []
    if not b.set_gate("paused"):
        out("Could not pause the board; trials skipped.")
        return []
    seq = [(e, t) for e, t, c in TRIALS for _ in range(c)]
    random.shuffle(seq)
    b.echo = False
    results = []
    try:
        for i, (exp, text) in enumerate(seq, 1):
            out(f"\n[{i}/{n}] get ready: {text}")
            b.wait(1.5)
            out(f"      >>> {text.upper()} NOW\a")
            t_go, m0 = b.now(), len(b.msgs)
            b.log.write(f"{t_go:.3f}\tTRIAL\t{i}\t{exp}\n")
            if exp == "both held":
                b.wait(1.3)
                out("      open\a")
                b.wait(1.7)
            else:
                b.wait(3.0)
            eps = [p for p in (parse_eye(m) for _, m in b.msgs[m0:]) if p]
            rows = [v for t, v in b.rows if t >= t_go]
            pk_l = max((v[COL_CLOSE_L] for v in rows), default=0)
            pk_r = max((v[COL_CLOSE_R] for v in rows), default=0)
            ok, got = score(exp, eps)
            results.append({"exp": exp, "ok": ok, "got": got, "eps": eps, "L": pk_l, "R": pk_r})
            b.log.write(f"{b.now():.3f}\tRESULT\t{i}\t{exp}\t{'ok' if ok else 'FAIL'}\t{got}\tpeakL={pk_l}\tpeakR={pk_r}\n")
            out(f"      {'ok  ' if ok else 'FAIL'} {got}   (closed: L {pk_l}%  R {pk_r}%, closed line 60%)")
    except Quit:
        out("\nStopped early.")
    finally:
        b.echo = True
    summary(results)
    return results


def summary(results):
    if not results:
        return
    heading("Scorecard")
    for exp, _, _ in TRIALS:
        rs = [r for r in results if r["exp"] == exp]
        if rs:
            out(f"  {exp:<10} {sum(r['ok'] for r in rs):>2} / {len(rs)} correct")
    reasons = {}
    for r in results:
        if not r["ok"]:
            reasons[r["got"].split(" (")[0]] = reasons.get(r["got"].split(" (")[0], 0) + 1
    if reasons:
        out("\n  What went wrong:")
        for why, c in sorted(reasons.items(), key=lambda x: -x[1]):
            out(f"    {c} x {why}")
    hints = []
    for exp, eye, other in (("wink L", "L", "R"), ("wink R", "R", "L")):
        rs = [r for r in results if r["exp"] == exp]
        if not rs:
            continue
        own = statistics.median(r[eye] for r in rs)
        opp = statistics.median(r[other] for r in rs)
        out(f"\n  {exp}: winking eye reaches {own:.0f}% closed, the open eye {opp:.0f}% (median)")
        if own < 75:
            hints.append(f"{exp}: the winking eye only reaches {own:.0f}%. Aim that sensor closer to the lid and recalibrate.")
        if opp > 45:
            hints.append(f"{exp}: the other eye squints to {opp:.0f}% while you wink, close to the 60% line.")
    if any("wink too short" in r["got"] for r in results):
        hints.append("Some winks were shorter than 180 ms. Hold each wink a little longer.")
    if any("not together" in r["got"] for r in results):
        hints.append("Some both-eye closes were more than 80 ms apart, so no drag fired.")
    if any(r["exp"] == "blink" and not r["ok"] for r in results):
        hints.append("A natural blink fired a gesture. That's the worst failure; tell Claude which.")
    if hints:
        out("\n  Hints:")
        for h in hints:
            out("    - " + h)


# ---------- 4. free practice ----------

def practice(b):
    heading("4. Free practice: the real drag and drop")
    out("The board will be ARMED: winks click and head tilt moves the cursor.")
    out("Put a file and a folder on screen. Close both eyes ~1 s on the file to pick it up,")
    out("tilt to the folder, close both eyes ~1 s again to drop.")
    out("SPACE to arm, k to skip. p pauses, q ends the test.")
    if b.key(" k") == "k":
        return
    b.set_gate("armed")
    b.log.write(f"{b.now():.3f}\tPRACTICE\tstart\n")
    while True:
        k = b.pump(0.2)
        if k == "p":
            b.send(b"p")


def main():
    if len(sys.argv) != 2:
        sys.exit("usage: gesture_test.py /dev/cu.usbmodemXXXX  (ls /dev/cu.usbmodem* to find it)")
    os.makedirs(LOGDIR, exist_ok=True)
    path = os.path.join(LOGDIR, time.strftime("gesture_test_%Y%m%d_%H%M%S.log"))
    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    with open(path, "w") as log:
        b = Board(sys.argv[1], log)
        tty.setcbreak(fd)
        try:
            b.wait(0.5)
            if not b.rows:
                b.send(b"r")
                b.wait(0.8)
            if not b.rows:
                raise SystemExit("No data from the board. Is this the Nucleo's port?")
            calibrate(b)
            axes(b)
            trials(b)
            practice(b)
        except (Quit, KeyboardInterrupt):
            pass
        finally:
            termios.tcsetattr(fd, termios.TCSADRAIN, old)
            try:
                if b.gate() == "calibrating":
                    b.send(b"x")
                drags = [m for _, m in b.msgs if m.startswith("drag ")]
                if drags and drags[-1] == "drag held" and b.gate() == "armed":
                    b.send(b"p")         # pausing releases a held drag
                    out("\nPaused the board so a held drag doesn't stay pressed.")
                b.send(b"r")             # stop the stream
                time.sleep(0.1)
            except serial.SerialException:
                pass
    out(f"\nLog saved: {path}")


if __name__ == "__main__":
    main()
