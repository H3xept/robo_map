"""ssh from the station to the other machines: the Halo, a MaixCAM2 board."""
import os
import shlex
import subprocess
import tempfile
from collections import deque
from pathlib import Path


class Remote:
    """ssh to one machine. With a password the login uses it (the MaixCAM2); without, the ssh key of the Mac."""

    def __init__(self, host: str, password: str | None = None):
        self.host, self.env = host, dict(os.environ)
        self.options = ["-o", "ConnectTimeout=8", "-o", "ServerAliveInterval=5", "-o", "ServerAliveCountMax=6"]
        self.askpass: Path | None = None
        if password is None:
            self.options += ["-o", "BatchMode=yes"]
        else:
            self.askpass = Path(tempfile.mkstemp(prefix="station-askpass-")[1])
            self.askpass.write_text(f"#!/bin/sh\necho {shlex.quote(password)}\n")
            self.askpass.chmod(0o700)
            self.env.update(SSH_ASKPASS=str(self.askpass), SSH_ASKPASS_REQUIRE="force")
            self.options += ["-o", "ControlPath=none", "-o", "PubkeyAuthentication=no",
                             "-o", "StrictHostKeyChecking=accept-new"]

    def command(self, remote: str) -> list[str]:
        return ["ssh", *self.options, self.host, remote]

    def run(self, remote: str, stdin: bytes | None = None, timeout: float = 30) -> str:
        done = subprocess.run(self.command(remote), input=stdin, capture_output=True, env=self.env,
                              timeout=timeout, start_new_session=True)
        if done.returncode != 0:
            raise RuntimeError(f"{self.host}: {remote!r} failed: {done.stderr.decode(errors='replace').strip()}")
        return done.stdout.decode(errors="replace")

    def start(self, remote: str) -> subprocess.Popen:
        # own session: Ctrl-C reaches only the station, which then stops the remote programs in order
        return subprocess.Popen(self.command(remote), stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                stderr=subprocess.PIPE, env=self.env, start_new_session=True)

    def forget(self) -> None:
        if self.askpass:
            self.askpass.unlink(missing_ok=True)


def show_lines(stream, prefix: str, keep, recent: deque) -> None:
    """Print the log lines of a remote program that `keep` accepts; remember the last ones for error messages."""
    for raw in iter(stream.readline, b""):
        line = raw.decode(errors="replace").rstrip()
        recent.append(line)
        if keep(line):
            print(f"[{prefix}] {line}", flush=True)


def finish(process: subprocess.Popen | None, seconds: float) -> None:
    """Close standard input (the remote program stops on that), then wait; end ssh if it hangs."""
    if process is None:
        return
    try:
        process.stdin.close()
    except OSError:
        pass
    try:
        process.wait(seconds)
    except subprocess.TimeoutExpired:
        process.terminate()
        process.wait(5)
