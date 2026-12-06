"""Arm motions recorded on the teleoperation rig of the Halo, for the robot arm of the station to play back.

The rig: the reBot Arm 102 leader drives a second reBot Arm B601-DM (the follower) on can0 of the Halo, through Roborun.
The follower has the same motors and the same zero as the robot arm of the station, so its motor angles play back
unchanged on the robot arm.

Record a take. First start the leader run on the Halo (~/.config/roborun/leader/run.sh), so the follower follows the leader:

    python3 -m robomap.station.motion wave --seconds 12 --host pablo@192.168.117.117

The tool listens to the CAN bus of the Halo and sends nothing to it. It counts down, records the motor angles of the
follower, cuts the still time at the start and at the end, prints the size of the motion, and asks whether the take
becomes the motion of the station. Each take also goes to data/motions/<name>-<time>.json.

The motion of the station is robomap/station/motions/<name>.json:
    {"name": "wave", "recorded": "...", "source": "...", "hz": 50, "joints": [1, 2, 3, 4, 5, 6, 7],
     "frames": [[degrees of J1, ..., degrees of J7], ...]}
The motions of the SO-101 arm (robomap/station/so101.py) have the same format, with the joints J1 to J6.
"""
import argparse
import json
import math
import re
import shutil
import subprocess
import sys
import threading
import time
from datetime import datetime
from pathlib import Path

from robomap.station import settings
from robomap.station.ssh import Remote

MOTIONS = Path(__file__).resolve().parent / "motions"
TAKES = settings.DATA / "motions"
JOINTS = (1, 2, 3, 4, 5, 6, 7)
P_MAX = 12.5            # radians at each end of the 16-bit motor angle, on the follower and on the robot arm
HZ = 50                 # frames per second; the arm program sends one target each 20 ms
STILL_DEG = 2.0         # a joint farther than this from the first pose: the motion has started
MARGIN_S = 0.3          # still time kept before and after the motion
SOURCE = "follower of the teleoperation rig on can0 of the Halo"
# one motor reply in the format of `candump -L`: (time) can0 011#117F9D7FF7E11E1C (reply id 0x10 + joint)
REPLY = re.compile(r"^\((\d+\.\d+)\) \S+ 01([1-7])#([0-9A-Fa-f]{16})\s*$")


def heard(line: str) -> tuple[float, int, float, int] | None:
    """(time, joint, degrees, motor state) of one motor reply, or None for another line. State 1 is "on"."""
    match = REPLY.match(line)
    if not match:
        return None
    joint, data = int(match[2]), bytes.fromhex(match[3])
    if data[0] & 0xF != joint:
        return None
    radians = P_MAX * (2 * int.from_bytes(data[1:3], "big") / 65535 - 1)
    return float(match[1]), joint, math.degrees(radians), data[0] >> 4


def frames(replies: list, hz: float = HZ) -> list[list[float]]:
    """The angles of all joints, `hz` times per second, interpolated between the replies of each motor.
    `replies` is a list of (time, joint, degrees) in the order of time."""
    tracks: dict[int, list] = {joint: [] for joint in JOINTS}
    for at, joint, degrees in replies:
        tracks[joint].append((at, degrees))
    silent = [f"J{joint}" for joint, track in tracks.items() if len(track) < 2]
    if silent:
        raise ValueError(f"these motors of the follower did not answer: {', '.join(silent)}")
    begin = max(track[0][0] for track in tracks.values())
    end = min(track[-1][0] for track in tracks.values())
    cursor = dict.fromkeys(JOINTS, 0)
    rows = []
    for step in range(int((end - begin) * hz) + 1):
        at, row = begin + step / hz, []
        for joint in JOINTS:
            track, i = tracks[joint], cursor[joint]
            while track[i + 1][0] < at:
                i += 1
            cursor[joint] = i
            (t0, a0), (t1, a1) = track[i], track[i + 1]
            row.append(a0 + (a1 - a0) * (at - t0) / (t1 - t0) if t1 > t0 else a1)
        rows.append(row)
    return rows


def trimmed(rows: list, hz: float = HZ) -> list:
    """The rows from MARGIN_S before the first move to MARGIN_S after the last move."""
    def apart(row, pose):
        return max(abs(a - b) for a, b in zip(row, pose))

    moving = [i for i, row in enumerate(rows) if apart(row, rows[0]) > STILL_DEG]
    if not moving:
        raise ValueError(f"the follower did not move more than {STILL_DEG:g} degrees")
    settling = [i for i, row in enumerate(rows) if apart(row, rows[-1]) > STILL_DEG]
    margin = round(MARGIN_S * hz)
    return rows[max(0, moving[0] - margin):min(len(rows), settling[-1] + margin + 1)]


def summary(rows: list, hz: float = HZ, joints: tuple = JOINTS) -> str:
    """The time, and per joint the range and the top speed, as a table."""
    lines = [f"{len(rows) / hz:.1f} s ({len(rows)} frames at {hz:g} per second)",
             "joint   start    end    min    max   top speed"]
    for index, joint in enumerate(joints):
        values = [row[index] for row in rows]
        top = max((abs(b - a) * hz / 2 for a, b in zip(values, values[2:])), default=0.0)
        lines.append(f"J{joint}   {values[0]:7.1f}{values[-1]:7.1f}{min(values):7.1f}{max(values):7.1f}"
                     f"   {top:5.0f} deg/s")
    return "\n".join(lines)


def text(name: str, rows: list, hz: float = HZ, joints: tuple = JOINTS, source: str = SOURCE) -> str:
    """The motion file: one frame per line, so that git shows a new take as a readable change."""
    head = {"name": name, "recorded": datetime.now().astimezone().isoformat(timespec="seconds"), "source": source,
            "hz": hz, "joints": list(joints)}
    body = ",\n".join("  " + json.dumps([round(angle, 2) for angle in row]) for row in rows)
    return json.dumps(head, indent=1)[:-2] + ',\n "frames": [\n' + body + "\n ]\n}\n"


def load(name: str, joints: tuple = JOINTS, how: str = "") -> dict:
    """The motion robomap/station/motions/<name>.json of the joints `joints`. `how` is the command that records it.
    Raises ValueError with the reason."""
    path = MOTIONS / f"{name}.json"
    shown = path.relative_to(settings.ROOT)
    try:
        recorded = json.loads(path.read_text())
    except OSError:
        how = how or f"python3 -m robomap.station.motion {name} --host <rig>"
        raise ValueError(f"{shown} does not exist. Record it: {how}") from None
    except ValueError as error:
        raise ValueError(f"{shown} is not valid JSON: {error}") from None
    frames = recorded.get("frames") if isinstance(recorded, dict) else None
    if (not isinstance(frames, list) or len(frames) < 2 or recorded.get("joints") != list(joints)
            or recorded.get("hz") != HZ or any(not isinstance(row, list) or len(row) != len(joints) for row in frames)):
        raise ValueError(f"{shown} is not a motion of the joints J{joints[0]} to J{joints[-1]} at {HZ} frames per second")
    return recorded


def speak(word: str) -> None:
    """Say the word aloud on the Mac (the hands of the person are on the leader arm), and print it."""
    print(word, flush=True)
    if shutil.which("say"):
        subprocess.Popen(["say", word])


def record(host: str, seconds: float) -> list:
    """The replies (time, joint, degrees) of the follower motors during `seconds`, after a count-down."""
    ssh = Remote(host).start(f"exec timeout {seconds + 60:.0f} candump -L can0,010:7F0")
    replies: list = []
    latest: dict[int, tuple[float, int]] = {}
    alive = threading.Event()

    def read():
        for line in ssh.stdout:
            reply = heard(line.decode(errors="replace"))
            if reply:
                at, joint, degrees, state = reply
                latest[joint] = degrees, state
                replies.append((at, joint, degrees))
                alive.set()

    threading.Thread(target=read, daemon=True).start()
    try:
        if not alive.wait(8):
            ssh.terminate()
            why = ssh.stderr.read().decode(errors="replace").strip()
            raise SystemExit(f"No motor replies on can0 of {host}. Is Roborun running there? {why}")
        time.sleep(0.2)
        off = [f"J{joint}" for joint, (_, state) in sorted(latest.items()) if state != 1]
        if off:
            print(f"Warning: the motors {', '.join(off)} of the follower are off, so the follower does not follow the "
                  "leader. Start the leader run on the Halo first.")
        for word in ("3", "2", "1"):
            speak(word)
            time.sleep(1)
        speak("go")
        first, began = len(replies), time.monotonic()
        try:
            while (elapsed := time.monotonic() - began) < seconds:
                angles = "  ".join(f"J{joint} {latest[joint][0]:+6.1f}" for joint in sorted(latest))
                print(f"\r{elapsed:5.1f} s  {angles}  (Ctrl-C ends the take)", end="", flush=True)
                time.sleep(0.1)
        except KeyboardInterrupt:
            pass
        print()
        speak("done")
        return replies[first:]
    finally:
        ssh.terminate()


def main() -> None:
    parser = argparse.ArgumentParser(description="Record an arm motion on the teleoperation rig of the Halo.")
    parser.add_argument("name", help="name of the motion, for example wave")
    parser.add_argument("--seconds", type=float, default=12.0, help="length of the take (default 12)")
    parser.add_argument("--host", required=True, help="ssh address of the machine with the teleoperation rig on can0")
    args = parser.parse_args()
    if not settings.NAME.match(args.name):
        parser.error("the name must be 1 to 40 letters, digits, - or _")
    host = args.host
    try:
        rows = trimmed(frames(record(host, args.seconds)))
    except ValueError as error:
        sys.exit(f"The take has no motion: {error}.")
    print(summary(rows))
    take = TAKES / f"{args.name}-{datetime.now():%Y%m%d-%H%M%S}.json"
    take.parent.mkdir(parents=True, exist_ok=True)
    take.write_text(text(args.name, rows))
    print(f"The take is in {take}.")
    target = MOTIONS / f"{args.name}.json"
    if input(f"Make this take the motion {target.relative_to(settings.ROOT)}? [y/N] ").strip().lower() == "y":
        target.parent.mkdir(exist_ok=True)
        target.write_text(take.read_text())
        print(f"Saved {target}.")


if __name__ == "__main__":
    main()
