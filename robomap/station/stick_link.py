"""The Bluetooth link of the voice stick.

A voice stick with the setting "link ble" uses Bluetooth Low Energy, not WiFi (robomap/devices/stick_voice). With a
[stick] section in station.toml, the station runs the bridge robomap/voice/stick_bridge.py as a child process: the
bridge needs the package bleak, which the station does not have. The bridge connects to the stick and posts the
speech and the stick posts of the stick to the inbox of the station, with the inbox token.
"""
import os
import shlex
import subprocess
import threading
from collections import deque

from robomap.station import settings as config
from robomap.station.ssh import finish, show_lines


class StickBridge:
    """The bridge process. It starts again `restart_s` after it ended, until the station stops."""

    def __init__(self, stick: config.Stick, inbox: config.Inbox, restart_s: float = 10):
        host = inbox.bind if inbox.bind not in ("", "0.0.0.0") else "127.0.0.1"
        self.command = [*shlex.split(stick.python), "-m", "robomap.voice.stick_bridge",
                        "--inbox", f"http://{host}:{inbox.port}"]
        self.environment = {**os.environ, "STATION_INBOX_TOKEN": inbox.token}   # not in the command: `ps` shows that
        self.restart_s = restart_s
        self.lock = threading.Lock()            # guards the process against a stop during a start
        self.process: subprocess.Popen | None = None
        self.stopping = threading.Event()
        self.recent: deque = deque(maxlen=30)

    def run(self) -> None:
        """Run the bridge and print its log lines, until stop_and_check. Call it in a thread."""
        while True:
            with self.lock:
                if self.stopping.is_set():
                    return
                try:
                    self.process = subprocess.Popen(self.command, cwd=config.ROOT, env=self.environment,
                                                    stdin=subprocess.PIPE, stdout=subprocess.DEVNULL,
                                                    stderr=subprocess.PIPE, start_new_session=True)
                except OSError as error:
                    print(f"[stick] cannot start the Bluetooth bridge {self.command[0]!r}: {error}", flush=True)
                    return
            show_lines(self.process.stderr, "stick", bool, self.recent)      # returns when the process ends
            self.process.wait()
            if self.stopping.is_set():
                return
            print(f"[stick] the Bluetooth bridge ended; the station starts it again in {self.restart_s:g} s", flush=True)
            self.stopping.wait(self.restart_s)

    def stop_and_check(self) -> str:
        self.stopping.set()
        with self.lock:
            finish(self.process, 5)             # the bridge ends when its standard input closes
        return "voice stick: the Bluetooth bridge has ended"
