"""The camera sources that the station starts by itself. A camera of the kind push needs no source here: the
device posts its pictures to the inbox (server.py)."""
import os
import subprocess
import threading
import time
from collections import deque

from robomap import wire
from robomap.station.settings import ROOT, Camera
from robomap.station.ssh import Remote, finish, show_lines, usb_board

PROGRAM = ROOT / "robomap" / "devices" / "maixcam_stream.py"
# The snapshot app (devices/maixcam_snapshot.py) holds the camera when the board started it at boot. It writes this file.
STOP_SNAPSHOT_APP = ('pid=$(cat /tmp/robomap_snapshot.pid 2>/dev/null) && kill "$pid" 2>/dev/null && '
                     'echo "stopped the snapshot app (it starts again at the next boot)" && '
                     'for _ in $(seq 50); do kill -0 "$pid" 2>/dev/null || break; sleep 0.1; done; ')
# The pattern names the running program only: this shell names the file too, and pkill must not end it
COPY_PROGRAM = STOP_SNAPSHOT_APP + 'pkill -f "python3 -u /root/[m]aixcam_stream.py"; cat > /root/maixcam_stream.py'
PAUSE_S = 3         # between the end of a stream and the next try
# A stream without a picture for this long has ended. ssh notices a dead link only after 30 s (ServerAliveInterval
# 5 s x ServerAliveCountMax 6, in Remote), and a hung camera program sends nothing but keeps the session open.
SILENCE_S = 10
START_S = 20        # the first picture of a stream: the program loads the maix library and lets the exposure settle
ABSENT = "no MaixCAM2 on the USB cable; the station tries again"
AGAIN = " The station tries again."


class MaixcamUsb:
    """A MaixCAM2 that the Mac reaches over ssh (the USB cable). The station copies the camera program to the
    board and starts it; the pictures come back through the ssh session. When the stream ends or goes silent, the
    station finds the board again and starts the program again, until the station stops. The station starts also
    when the board is absent: the camera shows lost until the board appears.

    The board and the locate service share one camera state in the tracker. The board gives back the state that
    its lost covered only while its own lost still shows: it never ends a lost of the locate service."""

    def __init__(self, camera: Camera, tracker, pause_s: float = PAUSE_S, silence_s: float = SILENCE_S,
                 start_s: float = START_S):
        self.camera, self.tracker, self.name = camera, tracker, f"board {camera.name}"
        self.password = os.environ.get("MAIXCAM_PASSWORD", "sipeed")
        self.pause_s, self.silence_s, self.start_s = pause_s, silence_s, start_s
        self.lock = threading.Lock()            # guards remote and process against a stop during a start
        self.stopping = threading.Event()
        self.remote: Remote | None = None
        self.process: subprocess.Popen | None = None
        self.recent: deque = deque(maxlen=30)
        self.last = 0.0                         # time.monotonic() of the newest picture
        self.shown: str | None = None           # the lost message that the board set, until pictures flow again
        self.covered: dict | None = None        # the camera state that this lost covered
        self.outage: str | None = None          # the cause of the last console line about a problem

    def run(self) -> None:
        """Give the pictures of the board to the tracker, and start again after each end, until stop_and_check.
        Call it in a thread."""
        while not self.stopping.is_set():
            ended = self.stream()
            if self.stopping.is_set():
                return
            self.lose(*ended)
            self.stopping.wait(self.pause_s)

    def stream(self) -> tuple[str, str, str]:
        """One try: find the board, start the camera program, give its pictures to the tracker until the stream
        ends or goes silent. Returns the cause, the message for the camera state and the details for the console."""
        try:
            host = self.camera.host or usb_board()      # again on each try: macOS may name the port anew
        except RuntimeError:
            return "absent", ABSENT, ""                 # also while the board boots (about 20 s)
        with self.lock:
            if self.stopping.is_set():
                return "stopped", "", ""
            remote = self.connect(host)
        try:
            stopped = remote.run(COPY_PROGRAM, stdin=PROGRAM.read_bytes())
            with self.lock:
                if self.stopping.is_set():
                    return "stopped", "", ""
                self.process = process = remote.start(
                    f"exec python3 -u /root/maixcam_stream.py --fps {self.camera.fps:g}")
        except (RuntimeError, OSError, subprocess.TimeoutExpired) as error:
            return "failed", f"cannot start the camera program on {host}." + AGAIN, f"\n  {error}"
        if stopped.strip():
            print(f"[{self.name}] {stopped.strip()}", flush=True)
        if self.outage is None:
            print(f"[{self.name}] the camera program runs on {host}", flush=True)

        def keep(line: str) -> bool:
            return line.startswith("[camera]") or "Error" in line or "Traceback" in line

        self.recent.clear()
        came, ended = threading.Event(), threading.Event()     # the first picture came (or the stream ended)
        lines = threading.Thread(target=show_lines, args=(process.stderr, self.name, keep, self.recent), daemon=True)
        lines.start()
        reader = threading.Thread(target=self.read, args=(process, host, came, ended), daemon=True)
        reader.start()
        limit = self.start_s
        if came.wait(limit):
            limit = self.silence_s
            while not ended.wait(max(0.0, self.last + limit - time.monotonic())):
                if time.monotonic() - self.last >= limit:
                    break
        if not ended.is_set():
            finish(process, 0)                          # end the ssh session now: it may hang for 30 s
            reader.join(5)                              # no picture of this stream reaches the next one
            return "silent", f"the board sent no picture for {limit:g} s." + AGAIN, ""
        finish(process, 5)
        lines.join(1)                                   # the last lines of the program
        return ("ended", "the camera stream from the board ended." + AGAIN,
                "\n  Its last lines:\n  " + "\n  ".join(self.recent))

    def read(self, process: subprocess.Popen, host: str, came: threading.Event, ended: threading.Event) -> None:
        try:
            while (jpeg := wire.read_frame(process.stdout)) is not None:
                self.last = time.monotonic()
                if not came.is_set():
                    self.recover(host)
                    came.set()
                self.tracker.submit(self.camera.name, jpeg)
        finally:
            ended.set()
            came.set()

    def connect(self, host: str) -> Remote:
        """The Remote for host. Each Remote with a password writes an askpass file: keep the Remote while the address
        stays, and remove the file of the old one when the address changes."""
        if self.remote is None or self.remote.host != host:
            if self.remote is not None:
                self.remote.forget()
            self.remote = Remote(host, self.password)
        return self.remote

    def lose(self, cause: str, message: str, details: str) -> None:
        """Show the camera lost with message. One console line per cause of an outage, not one per try. A lost of the
        locate service stays: it says why itself, and the board must not give back ready over it."""
        if cause != self.outage:
            print(f"[{self.name}] {message}{details}", flush=True)
            self.outage = cause
        state = self.tracker.camera_state(self.camera.name) or {}
        mine = self.shown is not None and state.get("message") == self.shown
        if mine and message == self.shown:
            return
        if not mine:
            if state.get("state") == "lost":
                return
            self.covered = state
        self.tracker.set_camera(self.camera.name, "lost", message)
        self.shown = message

    def recover(self, host: str) -> None:
        """Pictures flow again: give back the camera state that the lost of the board covered, unless another part
        of the station changed the state since (gorino.watch_camera does the same)."""
        if self.outage is not None:
            print(f"[{self.name}] pictures again from {host}", flush=True)
        self.outage = None
        state = self.tracker.camera_state(self.camera.name) or {}
        if self.shown is not None and state.get("message") == self.shown:
            back = self.covered or {"state": "ready", "message": "Pictures from the board"}
            self.tracker.set_camera(self.camera.name, back["state"], back["message"])
        self.shown = self.covered = None

    def stop_and_check(self) -> str:
        self.stopping.set()
        with self.lock:
            finish(self.process, 5)
            remote = self.remote
        if remote is None:
            return f"{self.name}: the station never found the board"
        try:
            left = remote.run('pgrep -f "[m]aixcam_stream.py" || true').split()
            if left:
                remote.run('pkill -f "[m]aixcam_stream.py" || true')
                return f"{self.name}: camera program {' '.join(left)} still ran after the stop, ended it"
            return f"{self.name}: no camera program runs"
        finally:
            remote.forget()
