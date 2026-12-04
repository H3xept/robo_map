"""Runs on the MaixCAM2. Sends the newest camera picture to the station, in one of two ways.

  python3 -u maixcam_stream.py [--fps 2]
      The board is on the USB cable and the station starts this program over ssh. Each picture goes to standard
      output as one frame: a 4-byte big-endian length, then the JPEG bytes. The program stops when standard input
      closes (Ctrl-C at the station closes it).

  python3 -u maixcam_stream.py --post http://<Mac>:8781/api/picture?camera=<name> --token <token> [--fps 2]
      The board is on a power bank and on the venue WiFi. Each picture goes to the inbox of the station as one
      HTTP POST. A picture that the station does not take is dropped: the next picture is newer.

Log lines go to standard error. Both ways stop on SIGTERM and SIGHUP.
Python standard library and the maix library only.
"""
import argparse
import http.client
import os
import signal
import struct
import sys
import threading
import time
from urllib.parse import urlsplit

pictures = os.fdopen(os.dup(1), "wb")   # the picture stream
os.dup2(2, 1)                            # the maix library prints to standard output: keep that out of the stream

from maix import camera

parser = argparse.ArgumentParser()
parser.add_argument("--fps", type=float, default=2.0, help="pictures per second")
parser.add_argument("--post", help="address of the station inbox, with the camera name")
parser.add_argument("--token", default="", help="the inbox token of the station")
args = parser.parse_args()
stop = threading.Event()


def log(text: str) -> None:
    print(f"[camera] {text}", file=sys.stderr, flush=True)


def wait_for_end_of_input() -> None:
    while os.read(0, 65536):   # raw reads: a blocked sys.stdin read aborts the interpreter at exit
        pass
    stop.set()


class Inbox:
    """Posts pictures to the station over one kept connection."""

    def __init__(self, address: str, token: str):
        url = urlsplit(address)
        self.host, self.port = url.hostname, url.port or 80
        self.path = url.path + ("?" + url.query if url.query else "")
        self.headers = {"Content-Type": "image/jpeg", "Authorization": f"Bearer {token}"}
        self.connection, self.failed = None, False

    def send(self, jpeg: bytes) -> None:
        try:
            if self.connection is None:
                self.connection = http.client.HTTPConnection(self.host, self.port, timeout=5)
            self.connection.request("POST", self.path, jpeg, self.headers)
            response = self.connection.getresponse()
            response.read()
            if response.status >= 400:
                raise OSError(f"the station answered {response.status}")
            if self.failed:
                log("the station takes pictures again")
            self.failed = False
        except (OSError, http.client.HTTPException) as error:
            if not self.failed:     # one line per outage, not one per picture
                log(f"cannot send a picture to the station: {error}")
            self.failed = True
            if self.connection is not None:
                self.connection.close()
            self.connection = None


def write_frame(jpeg: bytes) -> None:
    pictures.write(struct.pack(">I", len(jpeg)) + jpeg)
    pictures.flush()


if args.post:
    send = Inbox(args.post, args.token).send
else:
    send = write_frame
    threading.Thread(target=wait_for_end_of_input, daemon=True).start()
for sig in (signal.SIGTERM, signal.SIGHUP):
    # a killed process leaves its video group in the driver, and every later camera open fails until a reboot
    signal.signal(sig, lambda *_: stop.set())

cam = camera.Camera(1280, 720)
try:
    for _ in range(30):         # the exposure settles
        cam.read()
    log(f"sending {args.fps:g} pictures per second" + (f" to {args.post}" if args.post else ""))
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
            send(bytes(image.to_jpeg(95).to_bytes()))
except BrokenPipeError:     # the ssh session is gone
    pass
finally:
    cam.close()
log("stopped")
