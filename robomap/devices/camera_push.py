"""Runs on a Linux device with a camera, for example the Orange Pi of the shoulder robot. Sends the newest
camera picture to the inbox of the station.

  python3 -u camera_push.py --post "http://<Mac>:8781/api/picture?camera=<name>" --token <token>
                            [--device 0] [--fps 2] [--width 1280 --height 720]

--device is a camera number, a device path (/dev/video1) or a video file. A video file plays once, one frame per
sent picture: use it to test the way from this device to the dashboard without a camera.

A picture that the station does not take is dropped: the next picture is newer. Only one program can open a
camera: this program fails at the start when another program holds the device.
Needs OpenCV (python3-opencv). Stops on SIGTERM, SIGHUP and Ctrl-C.
"""
import argparse
import http.client
import signal
import sys
import threading
import time
from urllib.parse import urlsplit

import cv2

parser = argparse.ArgumentParser()
parser.add_argument("--post", required=True, help="address of the station inbox, with the camera name")
parser.add_argument("--token", required=True, help="the inbox token of the station")
parser.add_argument("--device", default="0", help="camera number, device path or video file")
parser.add_argument("--fps", type=float, default=2.0, help="pictures per second")
parser.add_argument("--width", type=int, default=1280)
parser.add_argument("--height", type=int, default=720)
args = parser.parse_args()
stop = threading.Event()


def log(text: str) -> None:
    print(f"[camera] {text}", file=sys.stderr, flush=True)


class Inbox:
    """Posts pictures to the station over one kept connection. The same class is in maixcam_stream.py: each
    device program is one file, so that one scp installs it."""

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


for sig in (signal.SIGTERM, signal.SIGHUP, signal.SIGINT):
    signal.signal(sig, lambda *_: stop.set())

cam = cv2.VideoCapture(int(args.device) if args.device.isdigit() else args.device)
if not cam.isOpened():
    sys.exit(f"[camera] cannot open the camera {args.device}. Does another program hold it?")
recording = cam.get(cv2.CAP_PROP_FRAME_COUNT) > 0      # a file has a frame count, a camera does not
if not recording:
    cam.set(cv2.CAP_PROP_FRAME_WIDTH, args.width)
    cam.set(cv2.CAP_PROP_FRAME_HEIGHT, args.height)
    cam.set(cv2.CAP_PROP_BUFFERSIZE, 1)
inbox = Inbox(args.post, args.token)
log(f"sending {args.fps:g} pictures per second to {args.post}")
due = time.monotonic()
while not stop.is_set():
    ok, frame = cam.read()      # a camera waits for its next frame here; reading every frame keeps the picture fresh
    if not ok:
        log("the video ended" if recording else "the camera gives no picture")
        break
    if recording and stop.wait(max(0.0, due - time.monotonic())):   # a file has no clock: one frame per sent picture
        break
    now = time.monotonic()
    if now >= due:
        due = max(due + 1 / args.fps, now)
        inbox.send(cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 95])[1].tobytes())
cam.release()
log("stopped")
