"""The supervised stream of a MaixCAM2 on the USB cable (cameras.MaixcamUsb), without a board: a fake usb_board()
finds the board while it is present, and a fake ssh runs a local program that sends JPEG frames as the camera
program does."""
import contextlib
import io
import subprocess
import sys
import threading
import time
import unittest
from unittest import mock

from robomap.station import cameras
from robomap.station.settings import Camera
from robomap.station.tracker import Tracker

MAP_LOADED = {"state": "ready", "message": "Map loaded: 3 map frames"}
LOCATOR_LOST = {"state": "lost", "message": "the locate service ended. The station tries again."}


def program(picture: bytes, count: int = 10**6) -> str:
    """A camera program: `count` frames of `picture`, 20 per second, then it ends. It also ends when its standard
    input closes, as maixcam_stream.py does (raw reads, as there: a blocked sys.stdin read aborts at exit)."""
    return (f"import os, struct, sys, threading, time\n"
            f"def wait_for_end_of_input():\n"
            f"    while os.read(0, 65536):\n"
            f"        pass\n"
            f"    os._exit(0)\n"
            f"threading.Thread(target=wait_for_end_of_input, daemon=True).start()\n"
            f"for _ in range({count}):\n"
            f"    sys.stdout.buffer.write(struct.pack('>I', {len(picture)}) + {picture!r}); sys.stdout.buffer.flush()\n"
            f"    time.sleep(0.05)\n"
            f"os._exit(0)\n")


def hanging(picture: bytes = b"") -> str:
    """A camera program that sends one picture (or none), then hangs: it neither sends nor reads its standard input."""
    send = f"sys.stdout.buffer.write(struct.pack('>I', {len(picture)}) + {picture!r}); sys.stdout.buffer.flush()\n"
    return "import struct, sys, time\n" + (send if picture else "") + "time.sleep(60)\n"


class FakeRemote:
    def __init__(self, board: "FakeBoard", host: str):
        self.board, self.host, self.forgotten = board, host, False

    def run(self, remote: str, stdin: bytes | None = None, timeout: float = 30) -> str:
        return ""

    def start(self, remote: str) -> subprocess.Popen:
        with self.board.lock:
            source = self.board.programs[min(self.board.starts, len(self.board.programs) - 1)]
            self.board.starts += 1
            process = subprocess.Popen([sys.executable, "-c", source], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                       stderr=subprocess.PIPE)
            self.board.processes.append(process)
            return process

    def forget(self) -> None:
        self.forgotten = True


class FakeBoard:
    """The board on the cable: usb_board() finds it while present; each start runs the next program, the last one
    again and again."""

    def __init__(self, *programs: str, present: bool = True):
        self.programs, self.present, self.host = list(programs), present, "root@10.15.125.1"
        self.lock = threading.Lock()
        self.lookups = self.starts = 0
        self.remotes: list[FakeRemote] = []
        self.processes: list[subprocess.Popen] = []

    def find(self) -> str:
        self.lookups += 1
        if not self.present:
            raise RuntimeError("no MaixCAM2 on the USB cable")
        return self.host

    def remote(self, host: str, password: str | None = None) -> FakeRemote:
        self.remotes.append(FakeRemote(self, host))
        return self.remotes[-1]


def until(test, seconds: float = 5) -> None:
    end = time.monotonic() + seconds
    while not test():
        if time.monotonic() > end:
            raise AssertionError("the condition did not hold in time")
        time.sleep(0.01)


class MaixcamUsbTest(unittest.TestCase):
    def setUp(self):
        self.console = io.StringIO()
        self.enterContext(contextlib.redirect_stdout(self.console))
        self.tracker = Tracker()
        self.tracker.add_camera("maixcam", MAP_LOADED["state"], MAP_LOADED["message"])

    def start(self, board: FakeBoard, **timing) -> tuple[cameras.MaixcamUsb, threading.Thread]:
        self.enterContext(mock.patch.object(cameras, "usb_board", board.find))
        self.enterContext(mock.patch.object(cameras, "Remote", board.remote))
        usb = cameras.MaixcamUsb(Camera("maixcam", "maixcam-usb", 745.0), self.tracker, **timing)
        thread = threading.Thread(target=usb.run, daemon=True)
        thread.start()
        self.addCleanup(self.stop, usb, board)
        return usb, thread

    def stop(self, usb: cameras.MaixcamUsb, board: FakeBoard) -> None:
        usb.stop_and_check()
        for process in board.processes:
            process.kill()
            process.wait()
            for stream in (process.stdin, process.stdout, process.stderr):
                stream.close()

    def state(self) -> dict:
        return self.tracker.camera_state("maixcam")

    def picture(self) -> bytes | None:
        frame = self.tracker.frame("maixcam")
        return frame and frame.jpeg

    def test_the_station_starts_without_the_board_and_streams_once_it_comes(self):
        board = FakeBoard(program(b"jpeg"), present=False)
        _, thread = self.start(board, pause_s=0.02)
        until(lambda: board.lookups >= 3)
        self.assertTrue(thread.is_alive())
        self.assertEqual(self.state(), {"state": "lost", "message": cameras.ABSENT})
        self.assertIsNone(self.picture())
        board.present = True
        until(lambda: self.picture() == b"jpeg")
        until(lambda: self.state() == MAP_LOADED)

    def test_a_stream_that_ends_starts_the_program_again(self):
        board = FakeBoard(program(b"first", count=3), program(b"second"))
        self.start(board, pause_s=0.02)
        until(lambda: self.picture() == b"second")
        self.assertEqual(board.starts, 2)
        until(lambda: self.state() == MAP_LOADED)

    def test_a_silent_stream_ends_the_session_and_starts_again(self):
        board = FakeBoard(hanging(b"first"), program(b"second"))
        self.start(board, pause_s=0.02, silence_s=0.3)
        until(lambda: self.picture() == b"first")
        until(lambda: self.picture() == b"second")
        self.assertIsNotNone(board.processes[0].poll(), "the ssh session of the silent stream still runs")

    def test_a_program_that_never_sends_a_picture_ends_and_starts_again(self):
        board = FakeBoard(hanging(), program(b"second"))
        self.start(board, pause_s=0.02, start_s=0.3)
        until(lambda: self.picture() == b"second")
        self.assertIsNotNone(board.processes[0].poll(), "the ssh session of the silent stream still runs")

    def test_a_stop_during_the_retry_pause_returns_at_once_and_starts_nothing_more(self):
        board = FakeBoard(program(b"first", count=1))
        usb, thread = self.start(board)                 # the pause of 3 s of the station
        until(lambda: self.state()["state"] == "lost")  # the stream ended: the pause began
        began = time.monotonic()
        self.assertEqual(usb.stop_and_check(), "board maixcam: no camera program runs")
        self.assertLess(time.monotonic() - began, 1)
        thread.join(1)
        self.assertFalse(thread.is_alive())
        self.assertEqual(board.starts, 1)

    def test_a_lost_of_the_locate_service_stays_when_the_board_comes_back(self):
        board = FakeBoard(program(b"jpeg"), present=False)
        self.start(board, pause_s=0.02)
        until(lambda: self.state()["message"] == cameras.ABSENT)
        self.tracker.set_camera("maixcam", LOCATOR_LOST["state"], LOCATOR_LOST["message"])
        until(lambda: board.lookups >= 3)               # tries of the board after the lost of the locate service
        board.present = True
        until(lambda: self.picture() == b"jpeg")        # the board gives back its state before the first picture
        self.assertEqual(self.state(), LOCATOR_LOST)

    def test_an_outage_prints_one_line_not_one_per_try(self):
        board = FakeBoard(program(b"jpeg"), present=False)
        self.start(board, pause_s=0.01)
        until(lambda: board.lookups >= 10)
        board.present = True
        until(lambda: self.picture() == b"jpeg")
        lines = self.console.getvalue().splitlines()
        self.assertEqual(sum(cameras.ABSENT in line for line in lines), 1, lines)
        self.assertEqual(sum("pictures again from root@10.15.125.1" in line for line in lines), 1, lines)

    def test_each_address_has_one_remote_and_the_old_one_forgets_its_password(self):
        board = FakeBoard(program(b"jpeg", count=1))
        self.start(board, pause_s=0.01)
        until(lambda: board.starts >= 3)
        self.assertEqual(len(board.remotes), 1)         # one askpass file for the tries at the same address
        board.host = "root@10.96.137.1"                 # the board came back with another subnet
        until(lambda: len(board.remotes) == 2)
        self.assertTrue(board.remotes[0].forgotten)
        self.assertFalse(board.remotes[1].forgotten)


if __name__ == "__main__":
    unittest.main()
