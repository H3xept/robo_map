"""Runs on the MaixCAM2. Saves 2 pictures per second until a line arrives on stdin (the Enter key on the Mac).

  python3 -u maixcam_record.py /root/m1-rec

Picture n is taken n / 2 seconds after the start, so the names match the frames of a video at 2 frames per second.
"""
import sys
import threading
from pathlib import Path

from maix import camera, time

FPS = 2
out = Path(sys.argv[1])
out.mkdir(parents=True)
stop = threading.Event()
threading.Thread(target=lambda: (sys.stdin.readline(), stop.set()), daemon=True).start()

cam = camera.Camera(1280, 720)
for _ in range(30):         # the exposure settles
    cam.read()
start = time.ticks_ms()
count = 0
print("RECORDING", flush=True)
while not stop.is_set():
    image = cam.read()      # read every frame, so that a saved picture is never an old one
    if time.ticks_ms() - start >= count * 1000 // FPS:
        count += 1
        image.save(str(out / f"{count:05d}.jpg"), 95)
        if count % (10 * FPS) == 0:
            print(f"{count // FPS} s", flush=True)
print(f"STOPPED {count} pictures", flush=True)
