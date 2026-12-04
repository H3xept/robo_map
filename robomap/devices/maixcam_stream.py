"""Runs on the MaixCAM2 when the board is on the USB cable. Sends the newest camera picture to the station.

  python3 -u maixcam_stream.py [--fps 2]

The station starts this program over ssh. Each picture goes to standard output as one frame: a 4-byte big-endian
length, then the JPEG bytes. The program stops when standard input closes (Ctrl-C at the station closes it), and on
SIGTERM and SIGHUP. Log lines go to standard error. A board without the cable runs maixcam_snapshot.py instead.
Python standard library and the maix library only.
"""
import argparse
import os
import signal
import struct
import sys
import threading
import time

pictures = os.fdopen(os.dup(1), "wb")   # the picture stream
os.dup2(2, 1)                            # the maix library prints to standard output: keep that out of the stream

from maix import camera

parser = argparse.ArgumentParser()
parser.add_argument("--fps", type=float, default=2.0, help="pictures per second")
args = parser.parse_args()
stop = threading.Event()


def log(text: str) -> None:
    print(f"[camera] {text}", file=sys.stderr, flush=True)


def wait_for_end_of_input() -> None:
    while os.read(0, 65536):   # raw reads: a blocked sys.stdin read aborts the interpreter at exit
        pass
    stop.set()


def write_frame(jpeg: bytes) -> None:
    pictures.write(struct.pack(">I", len(jpeg)) + jpeg)
    pictures.flush()


threading.Thread(target=wait_for_end_of_input, daemon=True).start()
for sig in (signal.SIGTERM, signal.SIGHUP):
    # a killed process leaves its video group in the driver, and every later camera open fails until a reboot
    signal.signal(sig, lambda *_: stop.set())

cam = camera.Camera(1280, 720)
try:
    for _ in range(30):         # the exposure settles
        cam.read()
    log(f"sending {args.fps:g} pictures per second")
    due = time.monotonic()
    while not stop.is_set():
        try:
            image = cam.read()  # waits for the next frame; reading every frame keeps the sent picture fresh
        except RuntimeError:
            if stop.wait(0.5):  # a stop signal makes the read fail ("Buffer empty"); its handler runs just after
                break
            raise
        now = time.monotonic()
        if now >= due:
            due = max(due + 1 / args.fps, now)
            write_frame(bytes(image.to_jpeg(95).to_bytes()))
except BrokenPipeError:     # the ssh session is gone
    pass
finally:
    cam.close()
log("stopped")
