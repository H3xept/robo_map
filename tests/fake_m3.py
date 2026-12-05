#!/usr/bin/env python3
"""A stand-in for the walk program `m3`, for the Gorino sidecar (robomap/devices/gorino_sidecar.py). It reads the
same keys in a raw terminal and prints the same lines as `src/main.py --task walk` of mg-infer-python with the
keyboard input. It moves nothing, so it is also the first check of a sidecar on the robot. It runs on Python 3.9.

    python3 fake_m3.py [start=SECONDS] [fail=walk] [vx_max=KEYS] [deaf=1] [trace=FILE]

start     the pause between the HOME pose and the keyboard help: the time that the walk program needs to start
fail      walk: the key v fails, as when the joints are too far from the start pose of the walk
vx_max    the highest forward speed in keys (one key is 0.1 m/s). The walk program has 4.
deaf      1: the key q does nothing
trace     also write each line into this file: it stays readable when the terminal is gone
"""
import os
import signal
import sys
import termios
import time
import tty

UP, DOWN, LEFT, RIGHT = b"\x1b[A", b"\x1b[B", b"\x1b[D", b"\x1b[C"
HELP = ("Keyboard controls:", "  [v]      toggle move 'walk'", "  [i]      toggle IMU/gyro display",
        "  [r]      toggle state recording (off at startup)",
        "  [arrows] vx (up/down, 0.1 m/s per press), vtheta (left/right)", "  [x]      reset velocity to zero",
        "  [q]      stop scheduler")


class Stop(Exception):
    """A signal asked the program to stop."""


def main() -> int:
    options = dict(word.split("=", 1) for word in sys.argv[1:])

    def out(text: str) -> None:
        if "trace" in options:
            with open(options["trace"], "a") as file:
                file.write(text + "\n")
        try:
            os.write(1, (text + "\r\n").encode())
        except OSError:
            pass                                  # the terminal is gone

    def stop(number, frame):
        raise Stop(number)

    for name in (signal.SIGTERM, signal.SIGHUP):
        signal.signal(name, stop)
    saved = termios.tcgetattr(0)
    try:
        out("Measured HOME joints are stable; selected policy is OFF.")
        time.sleep(float(options.get("start", 0)))
        out("Starting control loop at 50.0 Hz")
        for line in HELP:
            out(line)
        tty.setraw(0)                             # as the walk program: this drops the keys that came before
        return keys(options, out)
    except Stop as stopped:
        out(f"Signal {stopped.args[0]}: torque off")
        return 0
    finally:
        try:
            termios.tcsetattr(0, termios.TCSADRAIN, saved)
        except termios.error:
            pass


def keys(options: dict, out) -> int:
    walk, vx, vtheta, rest = False, 0, 0, b""
    vx_max = int(options.get("vx_max", 4))
    while True:
        data = os.read(0, 64)
        if not data:
            return 0
        rest += data
        while rest:
            size = 3 if rest[:1] == b"\x1b" else 1
            if len(rest) < size:
                break                             # the rest of an arrow key comes with the next read
            key, rest = rest[:size], rest[size:]
            if key == b"q" and options.get("deaf") != "1":
                out("Stop requested")
                out("Stop requested through stop flag")
                return 0
            if key == b"v":
                walk = not walk
                if walk and options.get("fail") == "walk":
                    out("RuntimeError: joint 4 is 0.31 rad from the start pose of the walk")
                    return 1
                vx = vtheta = 0
                out("Move 'walk' enabled" if walk else "Move 'walk' disabled")
            elif key == b"x":
                vx = vtheta = 0
                out("Velocity reset to zero")
            elif key in (UP, DOWN):
                vx = max(-vx_max, min(vx_max, vx + (1 if key == UP else -1)))
                out(f"vx={vx / 10:.1f} m/s")
            elif key in (LEFT, RIGHT):
                vtheta = max(-10, min(10, vtheta + (1 if key == LEFT else -1)))
                out(f"vtheta={vtheta / 10:.1f} rad/s")


if __name__ == "__main__":
    sys.exit(main())
