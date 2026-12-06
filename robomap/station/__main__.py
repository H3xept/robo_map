"""The station: one program on the Mac for the live map, the robots and the agent tools.

  python3 -m robomap.station                               the cameras, robots and voice commands of station.toml
  python3 -m robomap.station --record                      the same, and keep every picture and answer
  python3 -m robomap.station --replay walk-b/frames/maixcam   recorded pictures through the locator (acceptance tests)
  python3 -m robomap.station --playback venue/sample-session  a recorded session; needs no locator and no camera

The dashboard is http://127.0.0.1:8780/. Ctrl-C stops the camera programs and the locate services, then checks both.
docs/runbook.md has the steps for each device. Python standard library only: the locate services run in their own
Python ([locator] python in station.toml).
"""
import argparse
import dataclasses
import os
import signal
import subprocess
import sys
import threading
import time
import webbrowser
from functools import partial
from pathlib import Path

from robomap.station import acceptance, arm, gorino, lampos, polybot, recording, shoulder, so101
from robomap.station import settings as config
from robomap.station.agent_tools import Fleet, Switch
from robomap.station.camera_robot import CameraRobot
from robomap.station.cameras import MaixcamUsb
from robomap.station.chat import Chat
from robomap.station.journal import Journal
from robomap.station.lamp_control import Service
from robomap.station.locator import Link
from robomap.station.server import serve
from robomap.station.stick_link import StickBridge
from robomap.station.tracker import Tracker
from robomap.station.voice import SpeechError, Transcriber, Voice


def say(text: str) -> None:
    print(f"[station] {text}", flush=True)


def start_voice(transcriber: Transcriber, model: str) -> None:
    say(f"voice commands: the speech service loads {model}; the first start downloads it")
    try:
        transcriber.start()
    except SpeechError as error:
        say(f"voice commands: {error}. The next voice command tries again.")
    else:
        say("voice commands: ready. Hold Talk on the dashboard, or the button of a voice device.")


def arguments() -> argparse.Namespace:
    parser = argparse.ArgumentParser(prog="python3 -m robomap.station", description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--config", type=Path, help="settings file (default: station.toml in the repository)")
    parser.add_argument("--no-browser", action="store_true", help="do not open the dashboard in the browser")
    parser.add_argument("--record", action="store_true", help="keep every picture and answer in data/sessions/<time>/")
    parser.add_argument("--replay", metavar="FOLDER", help="folder of pictures (a path, or relative to data/) "
                                                           "instead of the cameras")
    parser.add_argument("--step", type=int, default=2, help="replay every n-th picture")
    parser.add_argument("--replay-cameras", type=int, default=1, metavar="N",
                        help="replay the folder as N cameras at the same time, to measure the rate with N cameras")
    parser.add_argument("--replay-focal", type=float, default=745.0, metavar="PX",
                        help="calibrated focal length of the camera that took the replayed pictures, in pixels "
                             "(745 = the MaixCAM2 at 1280x720, which took walk-b/frames/maixcam)")
    parser.add_argument("--compare", default="out/fixes-walk-b_frames_maixcam.csv",
                        help="batch fixes, relative to the [locator] data root, that the replay is checked against")
    parser.add_argument("--playback", metavar="SESSION", type=Path, help="folder of a recorded session")
    parser.add_argument("--speed", type=float, default=1.0, help="playback speed, 2 = twice as fast")
    parser.add_argument("--loop", action="store_true", help="start the playback again when it ends")
    args = parser.parse_args()
    if args.replay and args.playback:
        parser.error("use --replay or --playback, not both")
    if args.playback and args.record:
        parser.error("--record cannot record a playback")
    if args.speed <= 0 or args.step < 1 or args.replay_cameras < 1 or args.replay_focal <= 0:
        parser.error("--speed, --step, --replay-cameras and --replay-focal must be positive")
    return args


def run_replay(tracker: Tracker, settings: config.Settings, args, names: list[str], failures: list[str]) -> None:
    """Replay the folder as each camera of `names` at the same time, then judge each camera."""
    results: dict[str, list] = {}

    def one(name: str) -> None:
        try:
            results[name] = acceptance.replay(tracker, name, pictures, settings.port)
        except (ConnectionError, OSError) as error:
            failures.append(f"replay of camera {name}: {error}")
            tracker.stop()

    try:
        pictures = acceptance.pictures_of(args.replay, args.step)
        threads = [threading.Thread(target=one, args=(name,), daemon=True) for name in names]
        for thread in threads:
            thread.start()
        for thread in threads:
            thread.join()
        if tracker.stopping:
            return
        batch = acceptance.batch_fixes(settings.locator, args.compare, tracker.venue["floor"])
        for name in names:
            acceptance.report(name, results[name], batch)
        say("replay done. The dashboard stays open; press Ctrl-C to stop.")
    except (OSError, RuntimeError, subprocess.TimeoutExpired) as error:
        failures.append(f"replay: {error}")
        tracker.stop()


def main() -> int:
    args = arguments()
    try:
        settings = config.load(args.config)
        arm_robot = arm.Arm(settings.arm) if settings.arm else None     # loads the recorded wave
        so101_robot = so101.So101(settings.so101) if settings.so101 else None
        shoulder_robot = shoulder.Shoulder(settings.shoulder) if settings.shoulder else None
        polybot_robot = polybot.Polybot(settings.polybot) if settings.polybot else None

        def make_lamp(simulated: bool) -> lampos.Lamp:
            # IMU mode of the lamp needs the inbox: the voice stick sends its readings there.
            lamp = dataclasses.replace(settings.lamp, simulated=simulated)
            return lampos.Lamp(lamp, control=Service(lamp) if lamp.control else None, imu=bool(settings.inbox.token))
        lamp_robot = make_lamp(settings.lamp.simulated) if settings.lamp else None
    except config.SettingsError as error:
        print(f"[station] {error}", file=sys.stderr)
        return 2

    mode = "playback" if args.playback else "replay" if args.replay else "live"
    tracker = Tracker()
    try:
        gorino_robot = gorino.Gorino(settings.gorino, tracker) if settings.gorino else None
    except (OSError, ValueError) as error:              # the certificate file
        print(f"[station] [gorino] ca_file = {settings.gorino.ca_file!r}: {error}", file=sys.stderr)
        return 2
    robots = [robot for robot in (arm_robot, so101_robot, shoulder_robot, polybot_robot, gorino_robot, lamp_robot) if robot]
    robots += [CameraRobot(robot, tracker) for robot in settings.robots]
    journal = Journal(tracker.clock)
    chat = Chat(settings.gateway, os.environ.get("OPENCLAW_GATEWAY_TOKEN"), journal)
    # The switch of the dashboard links each robot except the shoulder to the robot or to its simulator (simulated/).
    gorino_camera = next((camera for camera in settings.cameras if camera.kind == "gorino"), None) if mode == "live" else None
    switches = {}
    if arm_robot:
        switches[arm_robot.name] = Switch(
            lambda on: arm.Arm(dataclasses.replace(settings.arm, simulated=on)),
            lambda robot: threading.Thread(target=arm.watch, args=(robot, fleet.changed, fleet.hear), daemon=True).start())
    if so101_robot:
        switches[so101_robot.name] = Switch(
            lambda on: so101.So101(dataclasses.replace(settings.so101, simulated=on)),
            lambda robot: threading.Thread(target=arm.watch, args=(robot, fleet.changed, fleet.hear), daemon=True).start())
    if polybot_robot:
        switches[polybot_robot.name] = Switch(
            lambda on: polybot.Polybot(dataclasses.replace(settings.polybot, simulated=on)),
            lambda robot: threading.Thread(target=polybot.watch, args=(robot, fleet.changed), daemon=True).start())
    if gorino_robot:
        def serve_gorino(robot: gorino.Gorino) -> None:
            threading.Thread(target=gorino.watch, args=(robot, fleet.changed), daemon=True).start()
            if gorino_camera:
                threading.Thread(target=gorino.watch_camera, args=(robot, tracker, gorino_camera.fps), daemon=True).start()
        switches[gorino_robot.name] = Switch(lambda on: gorino.Gorino(dataclasses.replace(settings.gorino, simulated=on), tracker),
                                             serve_gorino)
    if lamp_robot:
        switches[lamp_robot.name] = Switch(
            make_lamp, lambda robot: threading.Thread(target=lampos.watch, args=(robot,), daemon=True).start())
    for robot in settings.robots:
        switches[robot.name] = Switch(lambda on, robot=robot: CameraRobot(dataclasses.replace(robot, simulated=on), tracker),
                                      lambda robot: None)       # the fleet tick walks a simulated camera robot
    fleet = Fleet(tracker, robots, partial(chat.tell, from_person=False) if chat.available else None, journal,
                  switches=switches)
    transcriber = Transcriber(settings.voice) if settings.voice else None
    voice = transcriber and Voice(transcriber, fleet, chat.tell if chat.available else None)
    recorder = recording.Recorder(config.DATA / "sessions" / time.strftime("%Y%m%d-%H%M%S")) if args.record else None

    if mode == "replay":
        names = ["replay"] if args.replay_cameras == 1 else [f"replay-{k}" for k in range(1, args.replay_cameras + 1)]
    elif mode == "live":
        names = [camera.name for camera in settings.cameras]
    else:
        names = []
    for name in names:
        tracker.add_camera(name, "loading", "Loading the map")

    links, boards, servers, failures, bridge = [], [], [], [], None
    signal.signal(signal.SIGTERM, lambda *_: tracker.stop())
    try:
        if mode == "playback":
            venue, answers, motion = recording.load(args.playback)
            tracker.set_venue(venue)
            for name in dict.fromkeys(item["camera"] for item in answers + motion):
                tracker.add_camera(name, "ready", f"Playback of {args.playback}")
        pictures = mode == "live" and bool(settings.push_cameras)
        speech = bool(voice and settings.inbox.token)       # voice devices, for example the StickS3
        # IMU mode: the StickS3 steers the Polybot gimbal or the lamp head
        stick = bool((polybot_robot or (lamp_robot and "imu_mode" in lamp_robot.can)) and settings.inbox.token)
        inbox = settings.inbox if pictures or speech or stick else None
        servers = serve(tracker, fleet, chat, mode, settings.port, inbox and (inbox.bind, inbox.port, inbox.token),
                        voice, recorder)
        address = f"http://127.0.0.1:{settings.port}/"
        say(f"dashboard: {address}   (Ctrl-C stops everything)")
        if not chat.available:
            say("the chat of the dashboard is off: agent/start.sh starts the agent and gives the station its token")
        if pictures:
            say(f"inbox for the push cameras: http://{inbox.bind}:{inbox.port}/api/picture  (0.0.0.0 = every address of this Mac)")
        if speech:
            say(f"inbox for the voice devices: http://{inbox.bind}:{inbox.port}/api/speech  (0.0.0.0 = every address of this Mac)")
        if stick:
            say(f"inbox for the IMU mode of the voice stick: http://{inbox.bind}:{inbox.port}/api/stick")
        elif polybot_robot:
            say("IMU mode of polybot: the voice stick cannot reach the station without an [inbox] token")
        if settings.stick and inbox:
            say("voice stick: the Bluetooth bridge starts ([stick]); the first start downloads bleak")
            bridge = StickBridge(settings.stick, inbox)
            threading.Thread(target=bridge.run, daemon=True).start()
        elif settings.stick:
            say("voice stick: no Bluetooth bridge, because the inbox is off. The inbox needs [voice], or a robot "
                "with IMU mode.")
        if transcriber:
            if not chat.available:
                say("voice commands: no OPENCLAW_GATEWAY_TOKEN, so the agent gets no text. A stop word still stops "
                    "the robots. agent/start.sh sets the token.")
            threading.Thread(target=start_voice, args=(transcriber, settings.voice.model), daemon=True).start()
        threading.Thread(target=fleet.run, daemon=True).start()
        if shoulder_robot:
            threading.Thread(target=shoulder.watch, args=(shoulder_robot, fleet.changed), daemon=True).start()
        for name, switch in switches.items():
            switch.serve(fleet.robots[name])
        simulated = [robot.name for robot in robots if robot.simulated]
        if simulated:
            say(f"simulated (station.toml): {', '.join(simulated)}. The switch on the dashboard links a robot to the robot itself.")
        if stick:
            threading.Thread(target=fleet.run_imu, daemon=True).start()
        if gorino_robot:
            say(f"{gorino_robot.name}: the Onboard Console at {gorino_robot.console.origin} "
                f"(target = {gorino_robot.target}). A person starts and ends the walk run on the dashboard.")

        if mode == "playback":
            say(f"playback of {len(answers)} answers" + (f" and {len(motion)} batches of IMU samples" if motion else "")
                + f" from {args.playback}")
            threading.Thread(target=recording.play, args=(tracker, answers, motion, args.speed, args.loop),
                             kwargs={"folder": args.playback}, daemon=True).start()
        elif names:
            for name in names:
                camera = settings.camera(name) if mode == "live" else None
                mount = dataclasses.asdict(camera.mount) if camera and camera.mount else None
                focal = camera.focal_px if camera else args.replay_focal
                min_inliers = camera.min_inliers if camera else config.Camera.min_inliers
                links.append(Link(tracker, settings.locator, name, focal, min_inliers, recorder=recorder, mount=mount))
                links[-1].start()
        else:
            say("station.toml has no camera: the dashboard shows the robots only")
        if mode == "live":
            for camera in settings.cameras:
                if camera.kind == "maixcam-usb":
                    board = MaixcamUsb(camera, tracker)
                    say(f"camera {camera.name}: the station starts its program on "
                        f"{camera.host or 'the MaixCAM2 on the USB cable'}, and again after each end of the stream")
                    boards.append(board)
                    threading.Thread(target=board.run, daemon=True).start()
                elif camera.kind == "gorino":
                    say(f"camera {camera.name}: the pictures come from the Onboard Console of {gorino_robot.name}")
                else:
                    say(f"camera {camera.name} sends its pictures to the inbox")
        if mode == "replay":
            threading.Thread(target=run_replay, args=(tracker, settings, args, names, failures), daemon=True).start()
        if not args.no_browser:
            webbrowser.open(address)
        while not tracker.stopping:
            time.sleep(0.5)
    except KeyboardInterrupt:
        pass
    except (ConnectionError, RuntimeError, OSError, ValueError, subprocess.TimeoutExpired) as error:
        failures.append(str(error))
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)     # a second Ctrl-C must not cut the stop short
        tracker.stop()
        print()
        say("stopping (up to 20 s)")
        for server in servers:
            server.shutdown()
        with fleet.changed:
            linked = list(fleet.robots.values())          # a switch may have replaced a robot of the start
        walking = [robot for robot in linked if robot.kind == "gorino" and robot.state != "off"]
        for robot in walking:
            say(f"ending the walk run of {robot.name}: the robot switches its motors off")
        for robot in linked:
            robot.halt()
            robot.close()
        for robot in walking:
            if robot.state != "off":
                say(f"{robot.name} did not confirm the end of its walk run: look at the robot, and at Run details "
                    "in its Onboard Console")
        for part in (*boards, *links, *([transcriber] if transcriber else []), *([bridge] if bridge else [])):
            try:
                say(part.stop_and_check())
            except (RuntimeError, OSError, subprocess.TimeoutExpired) as error:
                say(f"could not check after the stop: {error}")
        if recorder:
            say(recorder.close(tracker.venue))
    for failure in failures:
        say(f"stopped because {failure}")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
