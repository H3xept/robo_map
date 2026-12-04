"""Runs on the MaixCAM2; m1/tools/live.py on the Mac starts it over ssh.

  python3 -u live_camera.py [pictures per second, default 2]

Writes the newest camera picture to standard output: a 4-byte big-endian length, then the JPEG bytes.
Log lines go to standard error. Stops when standard input closes (Ctrl-C on the Mac closes it), and on SIGTERM or SIGHUP.
"""
import os
import signal
import struct
import sys
import threading
import time

pictures = os.fdopen(os.dup(1), "wb")   # the picture stream
os.dup2(2, 1)                            # the maix library prints to standard output: keep that out of the stream

from maix import camera

fps = float(sys.argv[1]) if len(sys.argv) > 1 else 2.0
stop = threading.Event()


def wait_for_end_of_input() -> None:
    while os.read(0, 65536):   # raw reads: a blocked sys.stdin read aborts the interpreter at exit
        pass
    stop.set()


threading.Thread(target=wait_for_end_of_input, daemon=True).start()
for sig in (signal.SIGTERM, signal.SIGHUP):
    # a killed process leaves its video group in the driver, and every later camera open fails until a reboot
    signal.signal(sig, lambda *_: stop.set())

cam = camera.Camera(1280, 720)
try:
    for _ in range(30):         # the exposure settles
        cam.read()
    print(f"[camera] sending {fps:g} pictures per second", file=sys.stderr, flush=True)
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
            due = max(due + 1 / fps, now)
            jpeg = bytes(image.to_jpeg(95).to_bytes())
            pictures.write(struct.pack(">I", len(jpeg)) + jpeg)
            pictures.flush()
except BrokenPipeError:     # the ssh session is gone
    pass
finally:
    cam.close()
print("[camera] stopped", file=sys.stderr, flush=True)
