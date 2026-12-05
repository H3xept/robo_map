"""Runs on a Linux device with a camera, for example the Orange Pi of the shoulder robot. Sends the newest
camera picture to the inbox of the station.

  python3 -u camera_push.py --post "http://<Mac>:8781/api/picture?camera=<name>" --token <token>
                            [--device 0] [--fps 2] [--width 1280 --height 720]

--device is a camera number, a device path (/dev/video1), the address of a video stream or a video file. A video
file plays once, one frame per sent picture: use it to test the way from this device to the dashboard without a
camera.

Each sent picture is the frame that the camera gives at that moment, also when the picture before it took seconds
to reach the station. A picture that the station does not take is dropped: the next picture is newer. Only one
program can open a camera: this program fails at the start when another program holds the device.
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
parser.add_argument("--device", default="0", help="camera number, device path, stream address or video file")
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


class Live(threading.Thread):
    """Takes every frame from a camera or stream at once, and gives the frame of the moment when the sender asks.

    A camera or stream keeps the frames that nobody took and gives the oldest first. The stream of the robot
    dashboard has about 90 frames per second, and a picture needs 0.5 s or more to reach the station on a weak
    WiFi. A sender that takes one frame per picture then gets frames that are a minute old, with a picture that
    almost stands. So this thread takes the frames also while a picture is on its way."""

    def __init__(self, cam):
        super().__init__(daemon=True)
        self.cam, self.turn = cam, threading.Condition()    # turn guards the three values below
        self.wanted, self.frame, self.ended = False, None, False

    def run(self) -> None:
        while not stop.is_set():
            ok = self.cam.grab()                # waits for the next frame of the camera
            with self.turn:
                if ok and not self.wanted:
                    continue                    # nobody sends this frame: drop it without making a picture of it
                if ok:
                    ok, self.frame = self.cam.retrieve()
                self.wanted, self.ended = False, not ok
                self.turn.notify()
            if not ok:
                return

    def next(self):
        """The first frame that the camera gives from now on. None when the camera gives no picture, and at a stop."""
        with self.turn:
            self.wanted = True
            while self.frame is None and not self.ended and not stop.is_set():
                self.turn.wait(0.2)
            frame, self.frame = self.frame, None
            return frame


def next_of_file():
    ok, frame = cam.read()
    return frame if ok else None


for sig in (signal.SIGTERM, signal.SIGHUP, signal.SIGINT):
    signal.signal(sig, lambda *_: stop.set())

cam = cv2.VideoCapture(int(args.device) if args.device.isdigit() else args.device)
if not cam.isOpened():
    sys.exit(f"[camera] cannot open the camera {args.device}. Does another program hold it?")
recording = cam.get(cv2.CAP_PROP_FRAME_COUNT) > 0      # a file has a frame count, a camera does not
live = None
if not recording:
    cam.set(cv2.CAP_PROP_FRAME_WIDTH, args.width)
    cam.set(cv2.CAP_PROP_FRAME_HEIGHT, args.height)
    cam.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    live = Live(cam)
    live.start()
take = live.next if live else next_of_file              # a file has no clock: one frame per sent picture
inbox = Inbox(args.post, args.token)
log(f"sending {args.fps:g} pictures per second to {args.post}")
due = time.monotonic()
while not stop.wait(max(0.0, due - time.monotonic())):
    frame = take()
    if frame is None:
        if not stop.is_set():
            log("the video ended" if recording else "the camera gives no picture")
        break
    due = max(due + 1 / args.fps, time.monotonic())
    inbox.send(cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 95])[1].tobytes())
stop.set()
if live:
    live.join(2)
if not (live and live.is_alive()):      # a thread that still waits for a frame must keep its camera
    cam.release()
log("stopped")
