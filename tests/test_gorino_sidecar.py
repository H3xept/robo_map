"""The Gorino sidecar with the real client of the station (onboard.Console) and a stand-in for the walk program
(tests/fake_m3.py) in a real terminal. The times are real, and short."""
import contextlib
import dataclasses
import os
import subprocess
import sys
import tempfile
import time
import unittest
import urllib.error
import urllib.request
from unittest import mock

from robomap.devices import gorino_sidecar
from robomap.station import gorino, onboard, settings
from robomap.station.agent_tools import Fleet
from robomap.station.tracker import Tracker
from tests.test_sim import ROOM
from tests.test_station import free_port

HERE = os.path.dirname(os.path.abspath(__file__))
FAKE_M3 = [sys.executable, os.path.join(HERE, "fake_m3.py")]
SIDECAR = os.path.join(os.path.dirname(HERE), "robomap", "devices", "gorino_sidecar.py")
# A camera recorder as /opt/teleop/camrec.py of the robot: each picture appears under its last name at once.
RECORDER = '''
import os, sys, time
out = sys.argv[sys.argv.index("--out") + 1]
head = b"\\xff\\xd8\\xff\\xc0\\x00\\x11\\x08" + (720).to_bytes(2, "big") + (1280).to_bytes(2, "big") + bytes(10)
for number in range(1, 100000):
    with open(os.path.join(out, ".frame_new"), "wb") as file:
        file.write(head + number.to_bytes(4, "big"))
    os.replace(os.path.join(out, ".frame_new"), os.path.join(out, "frame_%06d.jpg" % number))
    time.sleep(0.05)
'''


def wait(check, seconds: float = 4.0):
    """Ask `check` again and again until it gives a true value. Returns its newest value."""
    deadline = time.monotonic() + seconds
    while True:
        value = check()
        if value or time.monotonic() > deadline:
            return value
        time.sleep(0.03)


class Robot(unittest.TestCase):
    """A sidecar with the stand-in walk program, and the client of the station."""

    def setUp(self):
        quiet = mock.patch.object(gorino_sidecar, "say", lambda text: None)
        quiet.start()
        self.addCleanup(quiet.stop)

    def sidecar(self, *options: str, camera=None, **times) -> onboard.Console:
        """Start a sidecar whose walk program gets `options`. Returns the client for it."""
        self.side = gorino_sidecar.Sidecar([*FAKE_M3, *options], camera,
                                           **{"walk_delay_s": 0.05, "stand_after_s": 0.4, "end_after_s": 3.0, **times})
        server = gorino_sidecar.serve(self.side, 0)
        self.addCleanup(server.server_close)
        self.addCleanup(server.shutdown)
        self.addCleanup(self.side.close, 5)               # first: the walk program of the test ends
        self.console = onboard.Console(f"http://127.0.0.1:{server.server_address[1]}", timeout=2.0)
        return self.console

    def log(self) -> str:
        """What the walk program printed."""
        return self.console.send(self.console.origin + "/api/sidecar/log")[0].decode()

    def beat(self, check, seconds: float = 4.0):
        """As `wait`, with the heartbeat of the station."""
        def step():
            self.console.pulse(self.session)
            return check()
        return wait(step, seconds)

    def submit(self) -> int:
        """Open the walk run and send it to the robot. Returns its task."""
        prepared = self.console.prepare()
        self.session, self.original = prepared.session, prepared.stage.original
        return self.console.submit(self.session, prepared.stage.request)

    def stand(self) -> tuple[int, onboard.Live]:
        """A walk run in which the robot stands. Returns its task and its walk."""
        task = self.submit()
        first = self.console.prepare_start(self.session)
        self.console.submit_start(self.session, first.request)
        live = self.beat(lambda: self.console.handback(task)[1])
        self.assertIsNotNone(live, self.log())
        return task, live

    def speed(self, live: onboard.Live, speed: tuple[int, int]) -> bytes:
        """Send a speed as the station does. Returns the ID of its Start."""
        start = self.console.prepare_start(self.session, live, speed)
        self.console.submit_start(self.session, start.request)
        return start.original

    def adopted(self, task: int):
        live = self.console.handback(task)[1]
        return live and live.adopted


class WalkRunTest(Robot):
    def test_first_start_waits_for_the_keyboard_of_the_walk_program_and_then_the_robot_stands(self):
        console = self.sidecar("start=0.6")                      # the walk program reads keys after 0.6 s
        task = self.submit()
        first = console.prepare_start(self.session)
        console.submit_start(self.session, first.request)        # the station sends the first Start at once
        self.assertEqual(console.handback(task), (False, None, ""))
        self.assertEqual(console.start_state(self.session, first.original), "Running")
        live = self.beat(lambda: console.handback(task)[1])
        self.assertEqual(live, onboard.Live("m3_walk", "1", "1", (-400, 400), (-1000, 1000), (0, 0), (100, 100)), self.log())
        self.assertTrue(self.beat(lambda: console.start_state(self.session, first.original) == "Finished"))
        with self.assertRaises(onboard.Refused):                 # a second first Start would switch the walk off again
            console.submit_start(self.session, console.prepare_start(self.session).request)
        self.beat(lambda: False, 0.3)
        self.assertEqual((self.adopted(task), self.log().count("Move 'walk'")), ((0, 0), 1))

    def test_robot_takes_the_speed_of_the_station_and_reports_it(self):
        console = self.sidecar()
        task, live = self.stand()
        start = self.speed(live, (200, -300))
        self.assertTrue(self.beat(lambda: self.adopted(task) == (200, -300)), self.log())
        self.assertTrue(self.beat(lambda: console.start_state(self.session, start) == "Finished"))
        self.speed(live, (-100, 400))                            # back through zero, and to the other side
        self.assertTrue(self.beat(lambda: self.adopted(task) == (-100, 400)), self.log())
        self.speed(live, (0, 0))
        self.assertTrue(self.beat(lambda: self.adopted(task) == (0, 0)), self.log())
        self.assertEqual(console.handback(task)[0], False)       # the robot stands: the walk run goes on

    def test_reported_speed_is_the_speed_of_the_walk_program_not_the_speed_that_the_station_asked_for(self):
        console = self.sidecar("vx_max=3")                       # this walk program stops at 0.3 m/s
        task, live = self.stand()
        start = self.speed(live, (400, 0))
        self.assertTrue(self.beat(lambda: self.adopted(task) == (300, 0)), self.log())
        self.beat(lambda: False, 1.0)                            # the sidecar presses the key again; nothing changes
        self.assertEqual(self.adopted(task), (300, 0))
        self.assertEqual(console.start_state(self.session, start), "Running")

    def test_speed_that_the_walk_program_cannot_take_is_refused(self):
        console = self.sidecar()
        task, live = self.stand()
        other_run = dataclasses.replace(live, generation="7")
        for walk, speed in ((live, (250, 0)), (live, (500, 0)), (live, (0, 150)), (live, (0, -1100)), (other_run, (100, 0))):
            with self.subTest(speed=speed, generation=walk.generation), self.assertRaises(onboard.Refused) as refused:
                console.prepare_start(self.session, walk, speed)
            self.assertEqual(refused.exception.status, 422)
        self.beat(lambda: False, 0.5)
        self.assertEqual(self.adopted(task), (0, 0))

    def test_silent_station_makes_the_robot_stand_and_then_ends_the_walk_run(self):
        console = self.sidecar(stand_after_s=0.4, end_after_s=2.0)
        task, live = self.stand()
        self.speed(live, (200, 100))
        self.assertTrue(self.beat(lambda: self.adopted(task) == (200, 100)), self.log())
        silent = time.monotonic()                                # from here, the station sends no heartbeat
        self.assertTrue(wait(lambda: self.adopted(task) == (0, 0), 1.5), self.log())
        self.assertLess(time.monotonic() - silent, 1.5)
        self.assertEqual(console.handback(task)[0], False)       # it stands in the walk: the motors are on
        over, _, detail = wait(lambda: console.handback(task)[0] and console.handback(task))
        self.assertTrue(over, self.log())
        self.assertGreater(time.monotonic() - silent, 1.5)       # long after the robot stood
        self.assertIn("silent for 2 s", detail)
        self.assertIn("Stop requested", self.log())
        with self.assertRaises(onboard.Refused) as refused:      # the station learns it from its next heartbeat
            console.pulse(self.session)
        self.assertEqual(refused.exception.status, 409)

    def test_walk_program_that_fails_ends_the_walk_run_with_its_last_line(self):
        console = self.sidecar("fail=walk")
        task = self.submit()
        console.submit_start(self.session, console.prepare_start(self.session).request)
        over, live, detail = wait(lambda: console.handback(task)[0] and console.handback(task))
        self.assertEqual((over, live), (True, None), self.log())
        self.assertIn("code 1", detail)
        self.assertIn("0.31 rad from the start pose", detail)
        self.assertEqual(console.cancel(self.original), task)    # the station ends the run that it named: no error
        console.prepare()                                        # and the next walk run can start

    def test_cancel_stops_the_walk_program_with_its_stop_key(self):
        console = self.sidecar()
        task, live = self.stand()
        self.speed(live, (100, 0))
        self.assertEqual(console.cancel(self.original), task)
        self.assertTrue(wait(lambda: console.handback(task)[0]), self.log())
        self.assertIn("Stop requested", self.log())
        self.assertNotIn("Signal", self.log())
        self.assertEqual(console.handback(task)[2], "")          # the station asked for the end: the robot names no reason

    def test_cancel_before_the_walk_program_reads_keys_ends_the_session_with_a_signal(self):
        console = self.sidecar("start=30")                       # the stop key would wait 30 s in the terminal
        task = self.submit()
        console.submit_start(self.session, console.prepare_start(self.session).request)
        self.assertTrue(wait(lambda: "HOME" in self.log()))      # the motors are on
        self.assertEqual(console.cancel(self.original), task)
        self.assertTrue(wait(lambda: console.handback(task)[0]), self.log())
        self.assertIn("Signal 15", self.log())

    def test_walk_program_that_ignores_its_stop_key_gets_a_signal(self):
        waits = mock.patch.object(gorino_sidecar, "QUIT_WAIT_S", 0.3)
        waits.start()
        self.addCleanup(waits.stop)
        console = self.sidecar("deaf=1")
        task, _ = self.stand()
        console.cancel(self.original)
        self.assertTrue(wait(lambda: console.handback(task)[0]), self.log())
        self.assertIn("Signal 15", self.log())

    def test_cancel_of_a_run_that_the_robot_never_got(self):
        console = self.sidecar()
        prepared = console.prepare()
        self.assertIsNone(console.cancel(prepared.stage.original))
        self.assertEqual(self.log(), "no walk session yet\n")
        with self.assertRaises(onboard.Refused) as refused:
            console.cancel(b"another run")
        self.assertEqual((refused.exception.status, refused.exception.disposition), (422, "NotAdmitted"))
        console.prepare()                                        # the cancelled run does not block the next one

    def test_second_walk_run_is_refused_while_the_first_is_on_the_robot(self):
        console = self.sidecar()
        task, _ = self.stand()
        with self.assertRaises(onboard.Refused) as refused:
            console.prepare()
        self.assertEqual(refused.exception.status, 409)
        console.cancel(self.original)
        self.assertTrue(wait(lambda: console.handback(task)[0]), self.log())
        console.prepare()

    def test_stop_of_the_sidecar_ends_the_walk_run(self):
        console = self.sidecar()
        task, _ = self.stand()
        self.side.close(5)
        self.assertEqual(console.handback(task), (True, None, "The sidecar stopped."))
        self.assertIn("Stop requested", self.log())
        with self.assertRaises(onboard.Refused):                 # a sidecar that stops takes no new walk run
            console.prepare()


class GuardTest(Robot):
    def test_web_page_of_another_site_cannot_start_a_walk_run(self):
        console = self.sidecar()
        page = console.load()
        request = urllib.request.Request(console.origin + "/api/motion/prepare", b"bipedal_walk", method="POST", headers={
            "Origin": "https://example.com", "X-Console-Instance": page.instance, "Content-Type": "text/plain"})
        with self.assertRaises(urllib.error.HTTPError) as refused:
            urllib.request.urlopen(request, timeout=2)
        refused.exception.close()
        self.assertEqual(refused.exception.code, 403)
        console.prepare()                                        # no walk run exists: this one is the first

    def test_client_of_an_older_sidecar_must_read_the_page_again(self):
        console = self.sidecar()
        console.page = dataclasses.replace(console.load(), instance="an older start")
        with self.assertRaises(onboard.Changed):
            console.prepare()
        self.assertEqual(console.load().backend, onboard.BACKENDS["m3"])


class KilledSidecarTest(unittest.TestCase):
    def test_walk_program_stops_when_the_sidecar_dies(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        trace, port = os.path.join(folder.name, "trace"), free_port()
        session = " ".join([*FAKE_M3, f"trace={trace}"])
        sidecar = subprocess.Popen([sys.executable, SIDECAR, "--port", str(port), "--session", session, "--camera", ""],
                                   stderr=subprocess.DEVNULL)
        self.addCleanup(sidecar.wait)
        self.addCleanup(sidecar.kill)
        console = onboard.Console(f"http://127.0.0.1:{port}", timeout=2.0)

        def page():
            try:
                return console.load()
            except onboard.Unreachable:
                return None
        self.assertIsNotNone(wait(page))
        prepared = console.prepare()
        console.submit(prepared.session, prepared.stage.request)

        def printed() -> str:
            try:
                with open(trace) as file:
                    return file.read()
            except FileNotFoundError:
                return ""
        self.assertTrue(wait(lambda: "stop scheduler" in printed()))
        sidecar.kill()                                           # no time to end the walk run
        self.assertTrue(wait(lambda: "Signal 1: torque off" in printed()), printed())


class CameraTest(Robot):
    def camera(self) -> gorino_sidecar.Camera:
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        with open(os.path.join(folder.name, "recorder.py"), "w") as file:
            file.write(RECORDER)
        return gorino_sidecar.Camera([sys.executable, file.name], os.path.join(folder.name, "frames"), 5.0)

    def frame(self):
        try:
            return self.console.frame()
        except onboard.Refused:
            return None

    def test_newest_picture_of_the_recorder_goes_to_the_station(self):
        camera = self.camera()
        os.makedirs(camera.folder)
        with open(os.path.join(camera.folder, "frame_999999.jpg"), "wb") as file:
            file.write(b"a picture of an older start of the sidecar")
        self.sidecar(camera=camera)
        first = wait(self.frame)
        self.assertEqual((first.jpeg, first.width, first.height, first.stride), (True, 1280, 720, 1280))
        later = wait(lambda: (frame := self.frame()).sequence != first.sequence and frame)
        self.assertGreater(int.from_bytes(later.data[-4:], "big"), int.from_bytes(first.data[-4:], "big"))
        self.assertTrue(wait(lambda: int.from_bytes(self.frame().data[-4:], "big") >= 30))
        self.assertNotIn("frame_000001.jpg", os.listdir(camera.folder))      # the pictures do not fill the memory

    def test_camera_that_stopped_gives_no_old_picture(self):
        camera = self.camera()
        self.sidecar(camera=camera)
        self.assertIsNotNone(wait(self.frame))
        camera.stop()
        camera.recorder.wait(5)
        for name in os.listdir(camera.folder):
            with contextlib.suppress(FileNotFoundError):         # the sidecar removes older pictures
                os.utime(os.path.join(camera.folder, name), (time.time() - 10, time.time() - 10))
        with self.assertRaises(onboard.Refused) as refused:
            self.console.frame()
        self.assertEqual(refused.exception.status, 503)

    def test_sidecar_without_the_camera_says_so(self):
        console = self.sidecar()
        with self.assertRaises(onboard.Refused) as refused:
            console.frame()
        self.assertEqual(refused.exception.status, 404)


class StationTest(Robot):
    """The station of `[gorino] target = "m3"` with the sidecar: the control thread of the station, in real time."""

    def station(self, *options: str) -> None:
        console = self.sidecar(*options)
        self.tracker = Tracker()
        self.addCleanup(self.tracker.stop)
        self.tracker.add_camera("head")
        self.tracker.set_venue(ROOM)
        self.robot = gorino.Gorino(settings.Gorino(console=console.origin, camera="head", target="m3"), self.tracker, console)
        self.fleet = Fleet(self.tracker, [self.robot])
        self.robot.step(self.fleet.changed)

    def spin(self, until, seconds: float = 6.0):
        def step():
            self.robot.step(self.fleet.changed)
            self.fleet.tick()
            return until()
        return wait(step, seconds)

    def card(self) -> dict:
        return self.fleet.get_state()["robots"][0]

    def test_walk_task_runs_on_the_speed_steps_of_the_walk_program_and_the_end_stops_the_program(self):
        self.station()
        self.assertEqual((self.card()["console"], self.card()["problem"]), ("m3 walk session", None))
        self.fleet.walk_run("gorino", "start")
        self.assertTrue(self.spin(lambda: self.robot.state == "standing"), self.card())
        task = self.fleet.walk("gorino", seconds=1, forward_m_s=0.17, turn_deg_s=-10)["task"]
        self.assertTrue(self.spin(lambda: self.robot.state == "walking"), self.card())
        self.assertEqual(self.card()["speed"], {"forward_m_s": 0.1, "turn_deg_s": -5.7})     # 0.1 m/s and -0.1 rad/s
        self.assertTrue(self.spin(lambda: self.fleet.tasks[task].public()["state"] == "done"), self.card())
        self.assertTrue(self.spin(lambda: self.robot.state == "standing"), self.card())
        self.fleet.walk_run("gorino", "end")
        self.assertTrue(self.spin(lambda: self.robot.state == "off"), self.card())
        self.assertIn("Stop requested", self.log())
        self.assertIsNone(self.card()["problem"])

    def test_card_shows_why_the_walk_program_ended_the_walk_run(self):
        self.station("fail=walk")
        self.fleet.walk_run("gorino", "start")
        self.assertTrue(self.spin(lambda: self.robot.state == "starting"))
        self.assertTrue(self.spin(lambda: self.robot.state == "off"), self.card())
        self.assertIn("The robot ended the walk run: The walk program ended by itself with code 1", self.card()["problem"])
        self.assertIn("0.31 rad from the start pose", self.card()["problem"])

    def test_note_about_a_slow_start_goes_away_when_the_robot_stands(self):
        slow = mock.patch.object(gorino, "START_WAIT_S", 0.2)
        slow.start()
        self.addCleanup(slow.stop)
        self.station("start=1.0")
        self.fleet.walk_run("gorino", "start")
        self.assertTrue(self.spin(lambda: self.card()["problem"] == gorino.LATE), self.card())
        self.assertEqual(self.card()["run"], "starting")
        self.assertTrue(self.spin(lambda: self.robot.state == "standing"), self.card())
        self.spin(lambda: False, 0.2)
        self.assertIsNone(self.card()["problem"])


if __name__ == "__main__":
    unittest.main()
