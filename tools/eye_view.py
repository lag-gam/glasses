#!/usr/bin/env python3
"""
eye_view.py - live view of both eye sensors, for aiming and calibrating them.

Shows each sensor's raw reading (lower = more IR reflected back), how closed
the firmware thinks that eye is, and OPEN / CLOSED as the firmware decides it.
Board messages (clicks, calibration) print above the live line.

Keys:
    SPACE  calibrate step by step (start, measure open, close eyes, measure closed)
    x      cancel calibration
    p      pause / resume clicks
    s      status
    q      quit (Ctrl-C works too)

    pip install pyserial
    python3 tools/eye_view.py /dev/cu.usbmodemXXXX
"""
import select
import shutil
import sys
import termios
import time
import tty

import serial

WIDTH = 12
FORWARD = b" xps"


def bar(v):
    n = max(0, min(WIDTH, int(v * WIDTH / 4095)))
    return "#" * n + "." * (WIDTH - n)


def main():
    if len(sys.argv) != 2:
        sys.exit("usage: eye_view.py /dev/cu.usbmodemXXXX  (ls /dev/cu.usbmodem* to find it)")
    s = serial.Serial(sys.argv[1], 115200, timeout=0)

    # Is the CSV stream already on? If not, turn it on.
    time.sleep(0.3)
    if b"," not in s.read(4096):
        s.write(b"r")

    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    tty.setcbreak(fd)            # keys arrive one at a time; Ctrl-C still works
    print("SPACE calibrate · x cancel · p pause · s status · q quit\n")

    buf = b""
    state = ["open", "open"]
    try:
        while True:
            ready, _, _ = select.select([fd, s.fileno()], [], [], 0.2)
            if fd in ready:
                k = sys.stdin.read(1).encode()
                if k == b"q":
                    break
                if k in FORWARD:
                    s.write(k)
            if s.fileno() not in ready:
                continue
            try:
                buf += s.read(4096)
            except serial.SerialException:
                print("\n\nBoard disconnected (USB unplugged or reset). Plug it back in and rerun.")
                return
            *lines, buf = buf.split(b"\n")
            live = None
            for raw in lines:
                line = raw.decode(errors="replace").strip()
                f = line.split(",")
                if len(f) >= 15 and f[0].isdigit():
                    live = f
                elif line and not line.startswith("t,"):
                    sys.stdout.write("\r\033[K" + line + "\n")   # board message
            if live:
                eye = (int(live[7]), int(live[8]))
                pct = (int(live[11]), int(live[12]))
                for i in (0, 1):     # same 60 / 40 hysteresis as the firmware
                    if pct[i] > 60:
                        state[i] = "CLOSED"
                    elif pct[i] < 40:
                        state[i] = "open"
                text = (f"L {eye[0]:4d} {bar(eye[0])} {state[0]:6s} {pct[0]:4d}%  |  "
                        f"R {eye[1]:4d} {bar(eye[1])} {state[1]:6s} {pct[1]:4d}%")
                cols = shutil.get_terminal_size((80, 24)).columns
                sys.stdout.write("\r\033[K" + text[:cols - 1])   # never wrap
                sys.stdout.flush()
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old)
        try:
            s.write(b"r")        # stop the stream
            time.sleep(0.1)
        except serial.SerialException:
            pass
        print("\nStopped.")


if __name__ == "__main__":
    main()
