"""Puts the snapshot app on a MaixCAM2 over the USB cable, so that the board works without the cable: worn on the
body with a power bank, it joins the WiFi at boot and sends snapshots to the inbox of this station.

  python3 -m robomap.station.board install <camera> [--board root@<address>] [--station <name>] [--wifi <SSID>]
  python3 -m robomap.station.board status [--board root@<address>]
  python3 -m robomap.station.board remove [--board root@<address>]

--board is the ssh address of the board. The default is the board on the USB cable: each board has an address of
its own there (10.15.125.1, 10.96.137.1), and the program finds it.

install copies robomap/devices/maixcam_snapshot.py into the app folder of the board and writes its config.json:
the inbox address, the inbox token, and the fps of the camera in station.toml. It sets the app to start at boot,
starts it, and waits for its first log line. Install again after a change of the camera, the token or the port.

--station is the name or address that the board posts to. The default is the Bonjour name of this Mac
(<LocalHostName>.local). The board finds that name by multicast DNS on the network, so a new WiFi address of the
Mac needs no new install. Give an address when the network blocks multicast DNS.
--wifi sets the network that the board joins at boot. The password comes from BOARD_WIFI_PASSWORD, or the program
asks for it. The board keeps both in /boot/wifi.ssid and /boot/wifi.pass.

The password of the board is MAIXCAM_PASSWORD (default sipeed). Python standard library only.
"""
import argparse
import getpass
import json
import os
import socket
import subprocess
import sys
import time
from pathlib import Path

from robomap.station import settings as config
from robomap.station.cameras import STOP_SNAPSHOT_APP
from robomap.station.settings import ROOT
from robomap.station.ssh import Remote, usb_board

APP_ID = "robomap_snapshot"
APP_DIR = f"/maixapp/apps/{APP_ID}"
LOG = "/maixapp/tmp/robomap_snapshot.log"
PROGRAM = ROOT / "robomap" / "devices" / "maixcam_snapshot.py"
APP_YAML = (f"id: {APP_ID}\nname: robomap snapshot\nversion: 1.0.0\nauthor: robomap\n"
            "desc: Sends the snapshots of a worn camera to the robomap station\n")
REGISTER = "python3 /maixapp/apps/gen_app_info.py > /dev/null"     # the launcher lists the apps of app.info
START_S = 40                                                       # the launcher restarts, the camera settles


def say(text: str) -> None:
    print(f"[board] {text}", flush=True)


def local_name() -> str:
    """The Bonjour name of this Mac, for example leonardos-MacBook-Pro-3.local."""
    try:
        name = subprocess.run(["scutil", "--get", "LocalHostName"], capture_output=True, text=True, check=True).stdout
    except (OSError, subprocess.CalledProcessError):
        name = socket.gethostname()
    return name.strip().removesuffix(".local") + ".local"


def app_config(settings: config.Settings, camera: config.Camera, station: str) -> dict:
    """The config.json of the app on the board."""
    return {"post": f"http://{station}:{settings.inbox.port}/api/picture?camera={camera.name}",
            "token": settings.inbox.token, "fps": camera.fps}


def join_wifi(remote: Remote, ssid: str, password: str) -> None:
    remote.run("cat > /boot/wifi.ssid", stdin=ssid.encode())
    remote.run("cat > /boot/wifi.pass", stdin=password.encode())
    if remote.run("touch /boot/wifi.sta && rm -f /boot/wifi.ap && "
                  "test -e /boot/wpa_supplicant.conf && echo own || true").strip():
        say("warning: /boot/wpa_supplicant.conf on the board wins over /boot/wifi.ssid; remove it to use this network")
    remote.run("systemctl restart wifi")
    for _ in range(30):
        address = wifi_address(remote)
        if address:
            say(f"the board joined {ssid}: {address}")
            return
        time.sleep(1)
    say(f"the board did not get an address on {ssid} within 30 s. Check the name and the password, then install again")


def wifi_address(remote: Remote) -> str:
    return remote.run("ip -4 -o addr show wlan0 | awk '{print $4}' | cut -d/ -f1").strip()


def install(remote: Remote, settings: config.Settings, camera: config.Camera, station: str) -> None:
    say(f"copying the snapshot app for camera {camera.name}")
    stopped = remote.run(STOP_SNAPSHOT_APP + f"mkdir -p {APP_DIR} && cat > {APP_DIR}/main.py", stdin=PROGRAM.read_bytes())
    if stopped.strip():
        say(stopped.strip())
    remote.run(f"cat > {APP_DIR}/app.yaml", stdin=APP_YAML.encode())
    remote.run(f"umask 077 && cat > {APP_DIR}/config.json", stdin=json.dumps(app_config(settings, camera, station)).encode())
    remote.run(f"{REGISTER} && printf %s {APP_ID} > /maixapp/auto_start.txt")
    say("the app starts at boot; restarting the launcher to start it now")
    remote.run(f"rm -f {LOG}; systemctl restart launcher")
    for _ in range(START_S):
        time.sleep(1)
        log = remote.run(f"cat {LOG} 2>/dev/null || true")
        if "sending" in log or "failed" in log:
            break
    else:
        log = ""
    for line in log.splitlines():
        say(f"app: {line}")
    if "sending" not in log:
        raise RuntimeError(f"the app wrote no start line within {START_S} s. Look at {LOG} on the board")


def status(remote: Remote) -> None:
    say(remote.run("echo \"start at boot: $(cat /maixapp/auto_start.txt 2>/dev/null || echo none)\"; "
                   "pid=$(cat /tmp/robomap_snapshot.pid 2>/dev/null) && kill -0 \"$pid\" 2>/dev/null "
                   "&& echo \"the app runs: process $pid\" || echo 'the app does not run'; "
                   "echo \"name: $(hostname).local, WiFi network: $(cat /boot/wifi.ssid 2>/dev/null)\"").strip())
    say(f"WiFi address: {wifi_address(remote) or 'none'}")
    for line in remote.run(f"tail -n 8 {LOG} 2>/dev/null || true").splitlines():
        say(f"app: {line}")


def remove(remote: Remote) -> None:
    stopped = remote.run(STOP_SNAPSHOT_APP + f"grep -qx {APP_ID} /maixapp/auto_start.txt 2>/dev/null "
                         f"&& rm -f /maixapp/auto_start.txt; rm -rf {APP_DIR}; {REGISTER}; systemctl restart launcher")
    say(stopped.strip() or "the app did not run")
    say("removed the snapshot app; the board shows the app menu at boot again")


def main() -> int:
    parser = argparse.ArgumentParser(prog="python3 -m robomap.station.board", description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("action", choices=["install", "status", "remove"])
    parser.add_argument("camera", nargs="?", help="install: the [[camera]] of station.toml (kind push) that the board is")
    parser.add_argument("--board", help="ssh address of the board (default: the board on the USB cable)")
    parser.add_argument("--station", help="name or address of this Mac for the board (default: <LocalHostName>.local)")
    parser.add_argument("--wifi", metavar="SSID", help="the WiFi network that the board joins at boot")
    parser.add_argument("--config", type=Path, help="settings file (default: station.toml in the repository)")
    args = parser.parse_args()
    remote = None
    try:
        remote = Remote(args.board or usb_board(), os.environ.get("MAIXCAM_PASSWORD", "sipeed"))
        if args.action == "install":
            settings = config.load(args.config)
            camera = settings.camera(args.camera or "")
            if camera is None or camera.kind != "push":
                push = ", ".join(c.name for c in settings.push_cameras) or "none"
                parser.error(f"give the name of a [[camera]] of the kind push in station.toml (push cameras: {push})")
            if args.wifi:
                join_wifi(remote, args.wifi, os.environ.get("BOARD_WIFI_PASSWORD") or getpass.getpass(f"password of {args.wifi}: "))
            install(remote, settings, camera, args.station or local_name())
            say(f"done. Unplug the board and power it from a battery. Reach it later as root@{remote.run('hostname').strip()}.local")
        elif args.action == "status":
            status(remote)
        else:
            remove(remote)
    except (config.SettingsError, RuntimeError, OSError, subprocess.TimeoutExpired) as error:
        say(str(error))
        return 1
    finally:
        if remote:
            remote.forget()
    return 0


if __name__ == "__main__":
    sys.exit(main())
