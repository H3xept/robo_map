"""Gives the voice stick (an M5Stack StickS3 with robomap/devices/stick_voice) its settings over the USB cable.
Runs on the Mac. Python standard library only.

  python3 robomap/devices/stick_setup.py --ssid "<WiFi name>"      WiFi, station address and token
  python3 robomap/devices/stick_setup.py --show                     the settings and the WiFi state of the stick
  python3 robomap/devices/stick_setup.py --talk 3                   record 3 s now, as if a person held the button
  python3 robomap/devices/stick_setup.py --lamp lamp --mode lamp   hold A for IMU control, no microphone
  python3 robomap/devices/stick_setup.py --mode voice              restore voice without rebooting

The program asks for the WiFi password, so that the password stays out of the shell history. STICK_WIFI_PASSWORD
gives it without the question. The stick only uses 2.4 GHz WiFi.
--station is the inbox of the station; the default is this Mac on the network and the [inbox] port of
station.toml. --token is the [inbox] token; the default comes from station.toml. Run the program again when the
address of the Mac changes. The stick keeps its settings in its flash, also through a new firmware.
The lamp target (--lamp) is persistent; --mode voice/lamp is explicitly volatile and every boot starts in voice
mode. Changing mode requires both buttons released and no recording. IMU modes never record, and --talk is refused.
Arm IMU is selected by the station's voice/MCP imu_control command, not USB provisioning. The stick polls the
authenticated /api/imu status while idle; a new selection generation enters Arm IMU after both buttons release.
Hold A to clutch yaw/pitch; B disables the arm selection and returns to voice, even before the first clutch.
A reboot stays in voice and does not resume an existing selection. --mode voice also disables a selected arm.
"""
import argparse
import getpass
import glob
import os
import select
import socket
import sys
import termios
import time
import tomllib
import tty
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]


def mac_address() -> str:
    """The address of this Mac on the network that leads outside. No packet leaves: UDP connect only picks a route."""
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
        probe.connect(("192.0.2.1", 9))
        return probe.getsockname()[0]


def inbox_settings(path: Path) -> dict:
    try:
        return tomllib.loads(path.read_text()).get("inbox", {})
    except FileNotFoundError:
        return {}


class Stick:
    """The serial port of the stick: one command line out, the "ok" or "error" line back."""

    def __init__(self, port: str):
        self.fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        tty.setraw(self.fd)
        termios.tcflush(self.fd, termios.TCIOFLUSH)
        self.buffer = b""

    def close(self) -> None:
        os.close(self.fd)

    def lines(self, seconds: float):
        """The lines that the stick writes during `seconds`."""
        end = time.monotonic() + seconds
        while (left := end - time.monotonic()) > 0:
            while b"\n" in self.buffer:
                line, self.buffer = self.buffer.split(b"\n", 1)
                yield line.decode(errors="replace").strip()
            if select.select([self.fd], [], [], left)[0]:
                try:
                    self.buffer += os.read(self.fd, 4096)
                except BlockingIOError:
                    pass

    def ask(self, line: str, seconds: float = 5) -> str:
        os.write(self.fd, line.encode() + b"\n")
        for answer in self.lines(seconds):
            if answer.startswith(("ok", "error")):
                if answer.startswith("error"):
                    raise RuntimeError(f"the stick refused {line.split(' ', 2)[:2]}: {answer}")
                return answer
        raise TimeoutError(f"the stick did not answer {line.split(' ', 1)[0]!r} within {seconds} s: is the firmware "
                           "robomap/devices/stick_voice on it?")

    def wait_until_ready(self) -> str:
        """Opening the port can restart the stick: ask until it answers."""
        for _ in range(10):
            try:
                return self.ask("show", 2)
            except TimeoutError:
                continue
        raise TimeoutError("the stick does not answer: is the firmware robomap/devices/stick_voice on it?")


def main() -> int:
    parser = argparse.ArgumentParser(prog="python3 robomap/devices/stick_setup.py", description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--port", help="serial port of the stick (default: the only /dev/cu.usbmodem*)")
    parser.add_argument("--ssid", help="the name of the WiFi network (2.4 GHz)")
    parser.add_argument("--station", help="the inbox of the station, http://<Mac address>:<port>")
    parser.add_argument("--token", help="the [inbox] token of station.toml")
    parser.add_argument("--config", type=Path, default=ROOT / "station.toml", help="settings of the station")
    parser.add_argument("--lamp", metavar="NAME", help="persist the exact configured lamp robot name (default on stick: lamp)")
    parser.add_argument("--mode", choices=("voice", "lamp"), help="switch mode for this boot with both buttons released; voice disables Arm IMU")
    parser.add_argument("--show", action="store_true", help="show the settings and current volatile mode of the stick")
    parser.add_argument("--talk", type=float, metavar="SECONDS", help="record now for this time, then send")
    args = parser.parse_args()
    if args.mode == "lamp" and args.talk is not None:
        parser.error("--talk cannot be used with --mode lamp")
    if args.lamp is not None and (not args.lamp.strip() or "\n" in args.lamp or "\r" in args.lamp):
        parser.error("--lamp needs a nonempty, single-line robot name")

    ports = [args.port] if args.port else glob.glob("/dev/cu.usbmodem*")
    if len(ports) != 1:
        parser.error(f"name the port of the stick with --port; found {ports or 'no /dev/cu.usbmodem*'}")
    stick = Stick(ports[0])
    try:
        shown = stick.wait_until_ready()
        if args.ssid:
            inbox = inbox_settings(args.config)
            token = args.token or inbox.get("token")
            if not token:
                parser.error(f"give --token, or set [inbox] token in {args.config}")
            station = args.station or f"http://{mac_address()}:{inbox.get('port', 8781)}"
            password = os.environ.get("STICK_WIFI_PASSWORD") or getpass.getpass(f"Password of the WiFi {args.ssid}: ")
            for key, value in (("station", station), ("token", token), ("password", password), ("ssid", args.ssid)):
                stick.ask(f"set {key} {value}")
            print(f"[setup] the stick sends to {station}/api/speech; it joins the WiFi {args.ssid}")
            deadline = time.monotonic() + 20                     # the stick joins the WiFi within a few seconds
            while "wifi=connected" not in (shown := stick.ask("show")) and time.monotonic() < deadline:
                time.sleep(1)
        if args.lamp is not None:
            stick.ask(f"set lamp {args.lamp}")
        if args.mode is not None:
            print(f"[setup] {stick.ask(f'mode {args.mode}')}")
        if args.show or args.ssid or args.lamp is not None or args.mode is not None:
            shown = stick.ask("show")
            print(f"[setup] {shown}")
        if args.talk:
            stick.ask(f"talk {args.talk:g}")
            print(f"[setup] the stick records for {args.talk:g} s")
            for line in stick.lines(args.talk + 70):
                if line.startswith("[stick]"):
                    print(line)
                if line.startswith("[stick] sent") or line.startswith("[stick] too short"):
                    break
    except (OSError, RuntimeError, TimeoutError) as error:
        print(f"[setup] {error}", file=sys.stderr)
        return 1
    finally:
        stick.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
