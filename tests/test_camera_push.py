import os
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

PROGRAM = Path(__file__).resolve().parent.parent / "robomap" / "devices" / "camera_push.py"
FRAME_S = 0.01      # the stream of the test makes 100 frames per second
SEND_S = 0.25       # the station of the test needs this long for one picture

# OpenCV for the test: a stream that keeps the frames that nobody took and gives the oldest first, as the MJPEG
# stream of the robot dashboard does. A "picture" is the time at which the stream made its frame.
STREAM = f"""
import time

CAP_PROP_FRAME_COUNT, CAP_PROP_FRAME_WIDTH, CAP_PROP_FRAME_HEIGHT, CAP_PROP_BUFFERSIZE = range(4)
IMWRITE_JPEG_QUALITY = 1


class Picture:
    def __init__(self, made):
        self.made = made

    def tobytes(self):
        return repr(self.made).encode()


class VideoCapture:
    def __init__(self, device):
        self.start, self.taken = time.time(), -1

    def isOpened(self):
        return True

    def get(self, key):
        return 0

    def set(self, key, value):
        return True

    def grab(self):
        self.taken += 1
        time.sleep(max(0.0, self.start + self.taken * {FRAME_S} - time.time()))
        return True

    def retrieve(self):
        return True, Picture(self.start + self.taken * {FRAME_S})

    def read(self):
        self.grab()
        return self.retrieve()

    def release(self):
        pass


def imencode(kind, picture, options):
    return True, picture
"""


class SlowStation(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"
    ages: list[float]

    def log_message(self, *args) -> None:
        pass

    def do_POST(self) -> None:
        arrived = time.time()
        self.ages.append(arrived - float(self.rfile.read(int(self.headers["Content-Length"]))))
        time.sleep(SEND_S)
        self.send_response(202)
        self.send_header("Content-Length", "0")
        self.end_headers()


class CameraPushTest(unittest.TestCase):
    def test_a_picture_is_fresh_when_the_pictures_before_it_were_slow(self):
        ages: list[float] = []
        server = ThreadingHTTPServer(("127.0.0.1", 0), type("Station", (SlowStation,), {"ages": ages}))
        threading.Thread(target=server.serve_forever, daemon=True).start()
        self.addCleanup(server.server_close)
        self.addCleanup(server.shutdown)
        with tempfile.TemporaryDirectory() as folder:
            Path(folder, "cv2.py").write_text(STREAM)
            sender = subprocess.Popen(
                [sys.executable, "-u", str(PROGRAM), "--device", "http://robot/stream.mjpg", "--fps", "20", "--token", "t",
                 "--post", f"http://127.0.0.1:{server.server_address[1]}/api/picture?camera=shoulder-camera"],
                env={**os.environ, "PYTHONPATH": folder}, stderr=subprocess.DEVNULL)
            self.addCleanup(sender.kill)
            limit = time.monotonic() + 20
            while len(ages) < 6 and time.monotonic() < limit:
                time.sleep(0.05)
            sender.terminate()
            self.assertEqual(sender.wait(5), 0, "the sender stops when it gets SIGTERM")
        # A sender that takes one frame per picture sends the sixth picture more than 1 s after the stream made it.
        self.assertGreaterEqual(len(ages), 6)
        self.assertLess(max(ages[:6]), 0.15)


if __name__ == "__main__":
    unittest.main()
