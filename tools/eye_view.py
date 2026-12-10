#!/usr/bin/env python3
"""
eye_view.py - live view of both eye sensors, for aiming them on the frame.

Pauses the mouse output first, so nothing clicks while you adjust, then shows
each sensor's raw reading as a bar. Lower means more IR reflected back.
Aim each sensor so the number changes by a few hundred or more when you
close that eye. Ctrl-C to quit; the board stays paused (type c in the
console to calibrate, which also resumes it).

    pip install pyserial
    python3 tools/eye_view.py /dev/cu.usbmodemXXXX
"""
import sys
import time

import serial

WIDTH = 40


def bar(v):
    n = int(v * WIDTH / 4095)
    return "#" * n + "." * (WIDTH - n)


def read_for(s, sec):
    end = time.time() + sec
    out = b""
    while time.time() < end:
        out += s.read(4096)
    return out.decode(errors="replace")


def main():
    if len(sys.argv) != 2:
        sys.exit("usage: eye_view.py /dev/cu.usbmodemXXXX  (ls /dev/cu.usbmodem* to find it)")
    s = serial.Serial(sys.argv[1], 115200, timeout=0.1)

    read_for(s, 0.3)
    streaming = sum(1 for l in read_for(s, 0.3).splitlines() if l[:1].isdigit() and "," in l) > 3
    s.write(b"s")
    if "gate=armed" in read_for(s, 0.8):
        s.write(b"p")          # pause: no clicks or cursor while adjusting
        read_for(s, 0.3)
    if not streaming:
        s.write(b"r")

    lo = [4095, 4095]
    hi = [0, 0]
    print("Paused. Watching eyeL / eyeR. Ctrl-C to quit.\n")
    buf = b""
    try:
        while True:
            buf += s.read(4096)
            *lines, buf = buf.split(b"\n")
            for raw in lines[-1:]:
                f = raw.decode(errors="replace").strip().split(",")
                if len(f) < 15 or not f[0].isdigit():
                    continue
                l, r = int(f[7]), int(f[8])
                for i, v in enumerate((l, r)):
                    lo[i] = min(lo[i], v)
                    hi[i] = max(hi[i], v)
                sys.stdout.write(
                    f"\rL {l:4d} {bar(l)} swing {hi[0]-lo[0]:4d}   "
                    f"R {r:4d} {bar(r)} swing {hi[1]-lo[1]:4d} "
                )
                sys.stdout.flush()
    except KeyboardInterrupt:
        pass
    s.write(b"r")              # stop the stream
    read_for(s, 0.2)
    print("\nStopped. Board left paused; type c in the console to calibrate.")


if __name__ == "__main__":
    main()
