"""The camera sources that the station starts by itself. A camera of the kind push needs no source here: the
device posts its pictures to the inbox (server.py)."""
import os
import threading
from collections import deque

from robomap import wire
from robomap.station.settings import ROOT, Camera
from robomap.station.ssh import Remote, finish, show_lines, usb_board

PROGRAM = ROOT / "robomap" / "devices" / "maixcam_stream.py"
# The snapshot app (devices/maixcam_snapshot.py) holds the camera when the board started it at boot. It writes this file.
STOP_SNAPSHOT_APP = ('pid=$(cat /tmp/robomap_snapshot.pid 2>/dev/null) && kill "$pid" 2>/dev/null && '
                     'echo "stopped the snapshot app (it starts again at the next boot)" && '
                     'for _ in $(seq 50); do kill -0 "$pid" 2>/dev/null || break; sleep 0.1; done; ')


class MaixcamUsb:
    """A MaixCAM2 that the Mac reaches over ssh (the USB cable). The station copies the camera program to the
    board and starts it; the pictures come back through the ssh session."""

    def __init__(self, camera: Camera):
        self.camera = camera
        self.remote = Remote(camera.host or usb_board(), os.environ.get("MAIXCAM_PASSWORD", "sipeed"))
        self.process, self.recent = None, deque(maxlen=30)

    def start(self, on_picture, on_end) -> None:
        """on_picture(jpeg) for each picture; on_end(text) once, when the stream ends."""
        # The pattern names the running program only: this shell names the file too, and pkill must not end it
        stopped = self.remote.run(STOP_SNAPSHOT_APP + 'pkill -f "python3 -u /root/[m]aixcam_stream.py"; '
                                  'cat > /root/maixcam_stream.py', stdin=PROGRAM.read_bytes())
        if stopped.strip():
            print(f"[board {self.camera.name}] {stopped.strip()}", flush=True)
        self.process = self.remote.start(f"exec python3 -u /root/maixcam_stream.py --fps {self.camera.fps:g}")

        def keep(line: str) -> bool:
            return line.startswith("[camera]") or "Error" in line or "Traceback" in line

        name = f"board {self.camera.name}"
        threading.Thread(target=show_lines, args=(self.process.stderr, name, keep, self.recent), daemon=True).start()
        threading.Thread(target=self.pictures, args=(on_picture, on_end), daemon=True).start()

    def pictures(self, on_picture, on_end) -> None:
        while (jpeg := wire.read_frame(self.process.stdout)) is not None:
            on_picture(jpeg)
        on_end("the camera stream from the board ended. Its last lines:\n  " + "\n  ".join(self.recent))

    def stop_and_check(self) -> str:
        finish(self.process, 5)
        try:
            left = self.remote.run('pgrep -f "[m]aixcam_stream.py" || true').split()
            if left:
                self.remote.run('pkill -f "[m]aixcam_stream.py" || true')
                return f"board {self.camera.name}: camera program {' '.join(left)} still ran after the stop, ended it"
            return f"board {self.camera.name}: no camera program runs"
        finally:
            self.remote.forget()
