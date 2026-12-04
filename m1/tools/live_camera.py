"""Runs on the MaixCAM2; m1/tools/live.py on the Mac starts it over ssh.

  python3 -u live_camera.py [pictures per second, default 2]

Writes the newest camera picture to standard output: a 4-byte big-endian length, then the JPEG bytes.
Log lines go to standard error. Stops when standard input closes (Ctrl-C on the Mac closes it).
"""
import os
import struct
import sys
import threading
import time

pictures = os.fdopen(os.dup(1), "wb")   # the picture stream
os.dup2(2, 1)                            # the maix library prints to standard output: keep that out of the stream

from maix import camera

fps = float(sys.argv[1]) if len(sys.argv) > 1 else 2.0
stop = threading.Event()
threading.Thread(target=lambda: (sys.stdin.buffer.read(), stop.set()), daemon=True).start()

cam = camera.Camera(1280, 720)
for _ in range(30):         # the exposure settles
    cam.read()
print(f"[camera] sending {fps:g} pictures per second", file=sys.stderr, flush=True)
due = time.monotonic()
try:
    while not stop.is_set():
        image = cam.read()  # waits for the next frame; reading every frame keeps the sent picture fresh
        now = time.monotonic()
        if now >= due:
            due = max(due + 1 / fps, now)
            jpeg = bytes(image.to_jpeg(95).to_bytes())
            pictures.write(struct.pack(">I", len(jpeg)) + jpeg)
            pictures.flush()
except BrokenPipeError:     # the ssh session is gone
    pass
print("[camera] stopped", file=sys.stderr, flush=True)
