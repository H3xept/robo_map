import json
import math
import shutil
import threading
import time
import unittest
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from robomap.station import gorino, onboard, settings
from robomap.station.agent_tools import STOP_PRESSED, Fleet, Refused
from robomap.station.chat import Chat
from robomap.station.server import serve
from robomap.station.tracker import Tracker
from tests.test_sim import ROOM, Clock
from tests.test_station import call, free_port

FFMPEG = shutil.which("ffmpeg")
PAGE = ('<html><head><meta name="console-instance" content="{instance}"><meta name="media-origin" content="">'
        '</head><body><span class="chip backend">{backend}</span></body></html>')


class FakeConsole:
    """An Onboard Web Console with a robot behind it, as onboard.py describes them. The robot follows the speed of
    its newest Start: `advance` moves it. `drop` names the paths whose answer gets lost: the Console does the
    request, and then closes the connection."""

    def __init__(self):
        self.instance, self.backend = "one", "Board runtime"
        self.forward, self.yaw = [-0.1, 0.25], [-0.5, 0.5]      # the range of the speed of the robot: m/s and rad/s
        self.x, self.y, self.heading = 2.0, 1.0, 0.0            # the robot on the floor: metres and degrees
        self.drift = 0                                          # the walk policy turns this much by itself: mrad/s
        self.steps = None                                       # the speed steps that the robot names: m/s, rad/s
        self.posts: list[str] = []
        self.speeds: list[tuple[int, int]] = []                 # every speed that the robot took
        self.drop: set[str] = set()
        self.session_ended = False                              # the Console closed the session: a pulse gets 409
        self.settle_reads = 1                                   # the robot confirms the end of a run after these reads
        self.picture = (b"", "image/jpeg", 0, 0, 0, "0")        # bytes, type, width, height, stride, sequence
        self.count = 0
        self.session = self.original = self.request = None      # the walk run
        self.task = None
        self.phase = None                                       # None, "Supporting" or "Walking"
        self.adopted = None
        self.starts: dict[bytes, tuple] = {}                    # the request of a Start -> its ID and its speed
        self.finished: set[bytes] = set()                       # the IDs of the Starts that are over
        self.cancelled = self.settled = False
        self.lock = threading.Lock()
        fake = self

        class Handler(BaseHTTPRequestHandler):
            protocol_version = "HTTP/1.1"

            def log_message(self, *args):
                pass

            def do_GET(self):
                self.answer(None)

            def do_POST(self):
                self.answer(self.rfile.read(int(self.headers.get("Content-Length") or 0)))

            def answer(self, body):
                with fake.lock:
                    status, payload, headers = fake.handle(self.path, body, self.headers)
                    lost = self.path in fake.drop
                if lost:
                    self.close_connection = True
                    return
                data = payload if isinstance(payload, bytes) else json.dumps(payload).encode()
                self.send_response(status)
                for name, value in {"Content-Type": "application/json", **headers, "Content-Length": len(data)}.items():
                    self.send_header(name, str(value))
                self.end_headers()
                self.wfile.write(data)

        self.server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
        self.origin = f"http://127.0.0.1:{self.server.server_address[1]}"
        threading.Thread(target=self.server.serve_forever, daemon=True).start()

    def close(self):
        self.server.shutdown()
        self.server.server_close()

    def restart(self):
        """The Console starts again. The robot keeps its walk run."""
        self.instance, self.session = self.instance + "+", None

    def advance(self, seconds: float):
        with self.lock:
            forward, yaw = self.adopted or (0, 0)
        if (forward, yaw) != (0, 0):
            yaw += self.drift
        self.heading += math.degrees(yaw / 1000) * seconds
        self.x += forward / 1000 * math.cos(math.radians(self.heading)) * seconds
        self.y += forward / 1000 * math.sin(math.radians(self.heading)) * seconds

    def handle(self, path, body, headers):
        if headers.get("Origin") != self.origin:
            return 403, {"detail": "wrong origin"}, {}
        if body is None and path == "/":
            return 200, PAGE.format(instance=self.instance, backend=self.backend).encode(), {"Content-Type": "text/html"}
        if headers.get("X-Console-Instance") != self.instance:
            return 409, {"detail": "the Console restarted"}, {"X-Console-Changed": "true"}
        if body is None:
            return self.read(path)
        self.posts.append(path)
        owner = self.session is not None and headers.get("X-Motion-Session") == self.session
        if path == "/api/motion/prepare":
            if self.original and not self.settled:
                return 409, {"detail": "a run is active"}, {}
            self.count += 1
            self.session, self.original, self.request = f"session-{self.count}", bytes([1, self.count]), bytes([2, self.count])
            self.task = self.phase = self.adopted = None
            self.cancelled = self.settled = False
            return 200, {"original": list(self.original), "request": list(self.request), "session": self.session,
                         "heartbeat_ms": 500}, {}
        if path == "/api/motion/cancel":
            if body != self.original:
                return 422, {"detail": "no such run", "disposition": "NotAdmitted"}, {}
            if self.task is None:
                self.settled = True
                return 200, {"disposition": "PreventedAdmission"}, {}
            self.cancelled, self.phase, self.adopted = True, None, None
            self.settled = self.settle_reads == 0
            return 200, {"task_id": self.task}, {}
        if not owner or self.session_ended:
            return 409, {"detail": "the session ended"}, {}
        if path == "/api/motion/pulse":
            return 200, {}, {}
        if path == "/api/motion/submit" and body == self.request and self.task is None:
            self.task = 40 + self.count
            return 200, {"task_id": self.task}, {}
        if path == "/api/motion/start/prepare":
            speed = None
            if headers.get("Content-Type") == "application/json":
                update = json.loads(body)
                target = update["target"]
                speed = (target["forward_mm_per_s"], target["yaw_mrad_per_s"])
                inside = (self.forward[0] * 1000 <= speed[0] <= self.forward[1] * 1000
                          and self.yaw[0] * 1000 <= speed[1] <= self.yaw[1] * 1000 and target["lateral_mm_per_s"] == 0)
                if (update["mode"], update["grant"], update["device_generation"]) != ("bipedal_walk", "7", "3") or not inside:
                    return 422, {"detail": "the robot does not take this speed"}, {}
            elif body != b"bipedal_walk":
                return 422, {"detail": "no such skill"}, {}
            number = len(self.starts) + 1
            self.starts[bytes([4, number])] = (bytes([3, number]), speed)
            return 200, {"original": [3, number], "request": [4, number]}, {}
        if path == "/api/motion/start/submit" and body in self.starts and self.task is not None:
            original, speed = self.starts[body]
            self.finished.add(original)
            if speed is None:
                self.phase = "Supporting"
            else:
                self.adopted, self.phase = speed, "Walking" if speed != (0, 0) else "Supporting"
                self.speeds.append(speed)
            return 200, {}, {}
        if path == "/api/motion/start/original" and body in self.finished:
            return 200, {"state": "Finished"}, {}
        return 422, {"detail": f"the runtime rejected {path}"}, {}

    def read(self, path):
        if path == "/api/motion/actions":
            return 200, {"manual_actions": ["bipedal_walk"]}, {}
        if path == "/api/media/camera":
            data, kind, width, height, stride, sequence = self.picture
            return 200, data, {"Content-Type": kind, "X-Camera-Width": width, "X-Camera-Height": height,
                               "X-Camera-Stride": stride, "X-Camera-Sequence": sequence}
        if self.task is not None and path == f"/api/task-handbacks/{self.task}":
            if self.cancelled and not self.settled:
                self.settle_reads -= 1
                self.settled = self.settle_reads <= 0
            adoption = self.adopted and {"commanded_velocity": {
                "forward_m_per_s": self.adopted[0] / 1000, "lateral_m_per_s": 0.0, "yaw_rad_per_s": self.adopted[1] / 1000}}
            control = {"forward_m_per_s": self.forward, "lateral_m_per_s": [0.0, 0.0], "yaw_rad_per_s": self.yaw}
            if self.steps:
                control["forward_step_m_per_s"], control["yaw_step_rad_per_s"] = self.steps
            walk = self.phase and {"grant": "7", "device_generation": "3", "mode": "bipedal_walk", "phase": self.phase,
                                   "last_adoption": adoption, "walk_control": control}
            return 200, {"task_id": self.task, "executions": [{"locomotion": walk}], "settled": self.settled}, {}
        return 404, {"detail": "not here"}, {}


def config(console: str, **changes) -> settings.Gorino:
    return settings.Gorino(console=console, camera="head", **changes)


def jpeg_size(data: bytes) -> tuple[int, int]:
    """Width and height of a JPEG, from its frame header."""
    at = 2
    while data[at] == 0xFF:
        marker, length = data[at + 1], int.from_bytes(data[at + 2:at + 4], "big")
        if marker in (0xC0, 0xC1, 0xC2):
            return int.from_bytes(data[at + 7:at + 9], "big"), int.from_bytes(data[at + 5:at + 7], "big")
        at += 2 + length
    raise ValueError("no frame header")


class Station(unittest.TestCase):
    """The station with one Gorino in the room VENUE. The test makes each step of the control thread itself, on
    its own clock."""
    VENUE = ROOM

    def setUp(self):
        self.clock = Clock()
        self.clock.now = 100.0
        self.fake = FakeConsole()
        self.addCleanup(self.fake.close)
        self.tracker = Tracker(clock=lambda: int(self.clock.now * 1000))
        self.addCleanup(self.tracker.stop)
        self.tracker.add_camera("head")
        self.tracker.set_venue(self.VENUE)
        self.robot = gorino.Gorino(config(self.fake.origin), self.tracker,
                                   onboard.Console(self.fake.origin, clock=self.clock, timeout=2.0), self.clock)
        self.fleet = Fleet(self.tracker, [self.robot], monotonic=self.clock)
        self.sees = True                                         # the locator gives the position of the camera
        self.robot.step(self.fleet.changed)                      # the first answer of the Console

    def spin(self, seconds: float, until=None) -> bool:
        """Let the time pass in steps of 0.1 s: the robot moves, the locator answers, the station controls."""
        for _ in range(round(seconds * 10)):
            self.clock.now += 0.1
            self.fake.advance(0.1)
            if self.sees:
                self.tracker.record({"camera": "head", "fix": True, "x": self.fake.x, "y": self.fake.y,
                                     "heading_deg": self.fake.heading, "inliers": 90}, taken=self.tracker.clock())
            self.robot.step(self.fleet.changed)
            self.fleet.tick()
            if until and until():
                return True
        return False

    def stand(self):
        self.fleet.walk_run("gorino", "start")
        self.assertTrue(self.spin(3, lambda: self.robot.state == "standing"), self.robot.problem)

    def task(self, number: int) -> dict:
        return self.fleet.tasks[number].public()

    def card(self) -> dict:
        return self.fleet.get_state()["robots"][0]


class GorinoTest(Station):
    def test_start_of_the_walk_run_makes_the_robot_stand(self):
        self.assertEqual((self.card()["run"], self.card()["link"], self.card()["problem"]), ("off", "ok", None))
        self.stand()
        self.assertEqual([path for path in self.fake.posts if "pulse" not in path][:4],
                         ["/api/motion/prepare", "/api/motion/submit", "/api/motion/start/prepare", "/api/motion/start/submit"])
        self.assertEqual([self.fake.posts.count(path) for path in ("/api/motion/prepare", "/api/motion/submit")], [1, 1])
        self.assertEqual((self.fake.phase, self.fake.speeds), ("Supporting", []))
        self.assertEqual((self.card()["run"], self.card()["console"]), ("standing", "Board runtime"))
        with self.assertRaisesRegex(Refused, "standing already"):
            self.fleet.walk_run("gorino", "start")

    def test_station_keeps_the_heartbeat_while_the_robot_stands(self):
        self.stand()
        self.fake.posts.clear()
        self.spin(5)
        self.assertGreaterEqual(self.fake.posts.count("/api/motion/pulse"), 8)      # the Console wants one each 0.5 s
        self.assertEqual(set(self.fake.posts), {"/api/motion/pulse"})

    def test_simulator_console_gets_no_motion_when_the_settings_name_the_robot(self):
        self.fake.backend = "MuJoCo simulation"
        self.fake.restart()                                      # the Console started again, with the simulator
        self.fleet.walk_run("gorino", "start")
        self.spin(1)
        self.assertEqual(self.fake.posts, [])
        self.assertEqual(self.card()["run"], "off")
        self.assertIn("'MuJoCo simulation'", self.card()["problem"])
        self.spin(3)                                             # the next look at the Console: the card says it
        with self.assertRaisesRegex(Refused, "starts no motion"):
            self.fleet.walk_run("gorino", "start")

    def test_lost_answer_to_the_submit_ends_the_run_and_sends_no_second_submit(self):
        self.fake.drop.add("/api/motion/submit")
        self.fleet.walk_run("gorino", "start")
        self.spin(0.1)
        self.assertEqual(self.fake.task, 41)                     # the run is on the robot, and the station does not know it
        self.fake.drop.clear()
        self.assertTrue(self.spin(5, lambda: self.robot.state == "off"))
        self.assertEqual(self.fake.posts.count("/api/motion/submit"), 1)
        self.assertEqual((self.fake.cancelled, self.fake.settled, self.fake.phase), (True, True, None))
        self.assertIn("The walk run did not start", self.card()["problem"])
        self.assertIn("switches its motors off", self.card()["problem"])

    def test_walk_keeps_the_speed_inside_the_range_of_the_robot_and_then_stands(self):
        self.stand()
        self.fake.forward = [-0.1, 0.15]                         # the robot takes less than the 0.2 m/s of the settings
        self.spin(0.5)
        answer = self.fleet.walk("gorino", seconds=2, forward_m_s=0.2, turn_deg_s=-10)
        self.assertEqual(answer["seconds"], 4)
        self.assertTrue(self.spin(1, lambda: self.robot.state == "walking"))
        self.assertEqual(self.card()["speed"], {"forward_m_s": 0.15, "turn_deg_s": -10.0})
        began = self.clock.now
        self.assertTrue(self.spin(5, lambda: self.task(answer["task"])["state"] == "done"))
        self.assertAlmostEqual(self.clock.now - began, 2.0, delta=0.5)
        self.spin(1)
        self.assertEqual(self.fake.speeds, [(150, -175), (0, 0)])
        self.assertEqual((self.card()["run"], self.fake.cancelled), ("standing", False))

    def test_walk_refuses_a_speed_above_the_settings_and_a_walk_without_speed(self):
        self.stand()
        for arguments, expected in (({"forward_m_s": 0.3}, "forward_m_s must be from -0.2 to 0.2"),
                                    ({"turn_deg_s": 25}, "turn_deg_s from -20 to 20"),
                                    ({"forward_m_s": 0.1, "seconds": 31}, "seconds from 0.5 to 30"),
                                    ({}, "use stop")):
            with self.subTest(arguments=arguments), self.assertRaisesRegex(Refused, expected):
                self.fleet.walk("gorino", **{"seconds": 2, **arguments})
        self.spin(1)
        self.assertEqual(self.fake.speeds, [])

    def test_stop_button_makes_the_robot_stand_and_keeps_the_walk_run(self):
        self.stand()
        task = self.fleet.walk("gorino", seconds=20, forward_m_s=0.2)["task"]
        self.assertTrue(self.spin(1, lambda: self.robot.state == "walking"))
        self.fleet.press_stop()
        self.spin(0.2)                                           # zero speed does not wait for the next speed change
        self.assertEqual(self.fake.speeds, [(200, 0), (0, 0)])
        self.spin(2)
        self.assertEqual((self.task(task)["state"], self.card()["run"], self.fake.phase, self.fake.cancelled),
                         ("stopped", "standing", "Supporting", False))
        with self.assertRaisesRegex(Refused, STOP_PRESSED):
            self.fleet.walk("gorino", seconds=2, forward_m_s=0.1)

    def test_end_of_the_walk_run_cancels_it_and_waits_for_the_robot(self):
        self.stand()
        task = self.fleet.walk("gorino", seconds=20, forward_m_s=0.2)["task"]
        self.spin(1)
        self.fake.settle_reads = 3
        self.fleet.walk_run("gorino", "end")
        self.spin(0.3)
        self.assertEqual((self.fake.cancelled, self.fake.settled, self.card()["run"]), (True, False, "ending"))
        with self.assertRaisesRegex(Refused, "ending already"):
            self.fleet.walk_run("gorino", "start")               # no second run while the robot holds the first one
        self.assertTrue(self.spin(5, lambda: self.robot.state == "off"))
        self.assertTrue(self.fake.settled)
        self.assertEqual(self.task(task)["state"], "stopped")
        with self.assertRaisesRegex(Refused, "not in a walk run"):
            self.fleet.goto("gorino", x=3.0, y=3.0)
        self.stand()                                             # the next run starts
        self.assertEqual(self.fake.count, 2)

    def test_restart_of_the_console_ends_the_walk_run_and_fails_the_task(self):
        self.stand()
        task = self.fleet.walk("gorino", seconds=20, forward_m_s=0.2)["task"]
        self.spin(1)
        self.fake.restart()
        self.assertTrue(self.spin(5, lambda: self.robot.state == "off"))
        self.assertEqual((self.fake.cancelled, self.fake.settled), (True, True))
        self.assertEqual(self.task(task)["state"], "failed")
        self.assertIn("restarted", self.task(task)["note"])
        self.assertIn("switches its motors off", self.card()["problem"])

    def test_closed_session_ends_the_walk_run(self):
        self.stand()
        self.fake.session_ended = True                           # the heartbeat was late: the Console closed the session
        self.assertTrue(self.spin(5, lambda: self.robot.state == "off"))
        self.assertEqual((self.fake.cancelled, self.fake.settled), (True, True))
        self.assertIn("closed the walk run", self.card()["problem"])

    def test_goto_walks_the_robot_to_the_point_and_makes_it_stand(self):
        self.fake.heading = 180.0                                # the robot looks away from the point
        self.stand()
        answer = self.fleet.goto("gorino", x=3.5, y=3.0)
        self.assertEqual(self.card()["route"][-1], [3.5, 3.0])
        self.assertTrue(self.spin(answer["seconds"], lambda: self.task(answer["task"])["state"] != "running"))
        self.assertEqual(self.task(answer["task"])["state"], "done")
        self.spin(1)
        # The steady position runs a few millimetres ahead while the robot slows down: it predicts at the last speed.
        self.assertLess(math.dist((self.fake.x, self.fake.y), (3.5, 3.0)), gorino.REACH_M + 0.02)
        self.assertEqual((self.fake.speeds[-1], self.card()["run"], self.fake.cancelled), ((0, 0), "standing", False))
        self.assertNotIn("route", self.card())

    def test_goto_through_a_gap_narrower_than_the_clearance_is_refused(self):
        self.fake.x, self.fake.y = 4.0, 1.0
        self.stand()
        with self.assertRaisesRegex(Refused, "walls close it off"):      # the gap of ROOM is 1 m; clearance_m is 0.5
            self.fleet.goto("gorino", x=6.0, y=1.0)
        self.assertEqual(self.card()["task"], None)

    def test_goto_without_a_current_position_makes_the_robot_stand_and_then_fails(self):
        self.stand()
        task = self.fleet.goto("gorino", x=4.0, y=1.0)["task"]
        self.assertTrue(self.spin(3, lambda: self.fake.adopted == (200, 0)))
        self.sees = False                                        # the locator loses the camera
        self.spin(gorino.POSE_MAX_AGE_S + 1)
        self.assertEqual((self.fake.adopted, self.task(task)["state"]), ((0, 0), "running"))
        self.assertTrue(self.spin(gorino.POSE_WAIT_S + 1, lambda: self.task(task)["state"] == "failed"))
        self.assertIn("no current position", self.task(task)["note"])
        self.assertEqual((self.card()["run"], self.fake.cancelled), ("standing", False))

    def test_goto_needs_a_walk_run_and_a_current_position(self):
        with self.assertRaisesRegex(Refused, "A person starts the walk run"):
            self.fleet.goto("gorino", x=3.0, y=3.0)
        self.sees = False
        self.stand()
        with self.assertRaisesRegex(Refused, "no current position of gorino"):
            self.fleet.goto("gorino", x=3.0, y=3.0)
        self.assertEqual(self.fake.speeds, [])

    def test_lost_console_shows_on_the_card_and_refuses_a_start(self):
        self.fake.drop.update({"/", "/api/motion/actions"})
        self.spin(gorino.SILENT_S + 1)
        self.assertEqual(self.card()["link"], "lost")
        with self.assertRaisesRegex(Refused, "no link to gorino"):
            self.fleet.walk_run("gorino", "start")

    def test_dashboard_starts_and_ends_the_walk_run(self):
        port = free_port()
        servers = serve(self.tracker, self.fleet, Chat("http://127.0.0.1:9", None, self.fleet.journal), "live", port, None)
        self.addCleanup(lambda: [(server.shutdown(), server.server_close()) for server in servers])
        post = {"Content-Type": "application/json"}
        status, state = call(port, "/api/gorino/run", json.dumps({"robot": "gorino", "action": "start"}).encode(), post)
        self.assertEqual((status, state["robots"][0]["robot"]), (200, "gorino"))
        self.assertTrue(self.spin(3, lambda: self.robot.state == "standing"))
        walk = {"tool": "walk", "arguments": {"robot": "gorino", "seconds": 5, "turn_deg_s": 20}}
        status, state = call(port, "/api/command", json.dumps(walk).encode(), post)
        self.assertEqual((status, state["robots"][0]["task"]["kind"]), (200, "walk"))
        self.assertTrue(self.spin(1, lambda: self.fake.adopted == (0, 349)))
        status, answer = call(port, "/api/gorino/run", json.dumps({"robot": "gorino", "action": "pause"}).encode(), post)
        self.assertEqual((status, answer["error"]), (409, "action must be start or end"))
        self.assertEqual(call(port, "/api/gorino/run", json.dumps({"robot": "gorino", "action": "end"}).encode(), post)[0], 200)
        self.assertTrue(self.spin(5, lambda: self.robot.state == "off"))
        self.assertTrue(self.fake.settled)

    def test_straight_walk_holds_its_heading_against_the_drift_of_the_walk_policy(self):
        self.stand()
        self.fake.drift = 60                                     # 3.4 degrees per second: 34 degrees in 10 s without the station
        start = (self.fake.x, self.fake.y)
        answer = self.fleet.walk_straight("gorino", metres=2)
        self.assertEqual((answer["seconds"], answer["forward_m_s"]), (12, 0.2))
        self.assertTrue(self.spin(answer["seconds"], lambda: self.task(answer["task"])["state"] != "running"))
        self.assertEqual(self.task(answer["task"])["state"], "done")
        self.assertAlmostEqual(self.fake.x - start[0], 2.0, delta=0.15)
        self.assertLess(abs(self.fake.y - start[1]), 0.15)
        self.assertLess(abs(self.fake.heading), 5)
        self.spin(1)
        self.assertEqual((self.fake.speeds[-1], self.card()["run"]), ((0, 0), "standing"))

    def test_straight_walk_without_a_position_walks_on_without_the_correction(self):
        self.stand()
        self.sees = False
        self.fake.drift = 60
        answer = self.fleet.walk_straight("gorino", metres=-0.5)       # back: the robot takes 0.1 m/s back at most
        self.assertEqual(answer["forward_m_s"], -0.1)
        self.assertTrue(self.spin(answer["seconds"], lambda: self.task(answer["task"])["state"] != "running"))
        self.assertEqual(self.task(answer["task"])["state"], "done")
        self.assertEqual(self.fake.speeds, [(-100, 0), (0, 0)])

    def test_circle_on_the_speed_steps_of_m3_closes_against_the_drift(self):
        self.fake.steps = (0.1, 0.1)                             # the steps of the walk program m3 behind the sidecar
        self.fake.drift = -40                                    # the robot turns less than it should
        self.stand()
        start = (self.fake.x, self.fake.y)
        answer = self.fleet.walk_circle("gorino", radius_m=1)
        self.assertEqual((answer["radius_m"], answer["forward_m_s"], answer["turn_deg_s"]), (1.0, 0.2, 11.5))
        self.assertTrue(self.spin(answer["seconds"], lambda: self.task(answer["task"])["state"] != "running"))
        self.assertEqual(self.task(answer["task"])["state"], "done")
        self.assertAlmostEqual(self.fake.heading, 360, delta=10)      # one turn step of m3 is 5.7 degrees per second
        self.assertLess(math.dist((self.fake.x, self.fake.y), start), 0.3)
        self.assertTrue(all(speed[0] in (0, 200) and speed[1] % 100 == 0 for speed in self.fake.speeds))

    def test_circle_turns_right_and_refuses_a_walk_that_is_too_long(self):
        self.stand()
        answer = self.fleet.walk_circle("gorino", radius_m=0.5, direction="right", laps=0.5)
        self.assertEqual((answer["radius_m"], answer["turn_deg_s"]), (0.5, -20.0))
        self.assertTrue(self.spin(answer["seconds"], lambda: self.task(answer["task"])["state"] != "running"))
        self.assertAlmostEqual(self.fake.heading, -180, delta=5)
        for arguments, expected in (({"radius_m": 3, "laps": 3}, "longest is 180 s"),
                                    ({"radius_m": 0.2}, "radius_m must be from 0.3 to 3"),
                                    ({"radius_m": 1, "direction": "up"}, "left or right")):
            with self.subTest(arguments=arguments), self.assertRaisesRegex(Refused, expected):
                self.fleet.walk_circle("gorino", **arguments)
        with self.assertRaisesRegex(Refused, "metres must be from 0.1 to 10"):
            self.fleet.walk_straight("gorino", metres=0.05)

    def test_walk_by_hand_lasts_while_the_dashboard_renews_it(self):
        self.stand()
        for _ in range(7):                                       # a held W key: the page renews it every 0.2 s or so
            self.fleet.drive("gorino", forward=1, turn=0)
            self.spin(0.3)
        renewed = self.clock.now - 0.3
        self.assertEqual((len(self.fleet.tasks), self.task(1)["state"], self.card()["run"]), (1, "running", "walking"))
        self.assertTrue(self.spin(2, lambda: self.task(1)["state"] != "running"))   # the page stopped renewing
        self.assertEqual(self.task(1)["state"], "done")
        self.assertAlmostEqual(self.clock.now - renewed, gorino.HAND_LEASE_S, delta=0.15)
        self.spin(0.5)
        self.assertEqual((self.fake.speeds, self.card()["run"]), ([(200, 0), (0, 0)], "standing"))

    def test_release_of_the_keys_makes_the_robot_stand_at_once(self):
        self.stand()
        self.fleet.drive("gorino", forward=0, turn=-1)
        self.assertTrue(self.spin(1, lambda: self.fake.adopted == (0, -349)))
        self.fleet.drive("gorino", forward=0, turn=0)
        self.assertEqual(self.task(1)["state"], "done")
        self.spin(0.2)
        self.assertEqual(self.fake.speeds, [(0, -349), (0, 0)])
        for forward, turn in ((2, 0), (True, 0), (0.5, 0)):
            with self.subTest(forward=forward), self.assertRaisesRegex(Refused, "each be -1, 0 or 1"):
                self.fleet.drive("gorino", forward=forward, turn=turn)
        self.fleet.press_stop()
        with self.assertRaisesRegex(Refused, STOP_PRESSED):
            self.fleet.drive("gorino", forward=1, turn=0)
        self.fleet.drive("gorino", forward=0, turn=0)             # a release after STOP is no mistake
        self.fleet.walk_run("gorino", "end")
        self.assertTrue(self.spin(5, lambda: self.robot.state == "off"))
        self.fleet.drive("gorino", forward=0, turn=0)             # nor after the end of the walk run
        with self.assertRaisesRegex(Refused, "not in a walk run"):
            self.fleet.drive("gorino", forward=1, turn=0)


class OpenRoomTest(Station):
    VENUE = {**ROOM, "walls": [[0, 0, 10, 0], [10, 0, 10, 6], [10, 6, 0, 6], [0, 6, 0, 0], [5, 0, 5, 4]]}    # a gap of 2 m

    def test_goto_around_a_wall_stays_off_the_wall(self):
        self.fake.x, self.fake.y = 4.0, 1.0
        self.stand()
        answer = self.fleet.goto("gorino", x=6.0, y=1.0)         # the wall at x 5 is between: the way goes over its end
        nearest = math.inf
        for _ in range(answer["seconds"] * 2):
            self.spin(0.5)
            nearest = min(nearest, math.dist((self.fake.x, self.fake.y), (5.0, min(self.fake.y, 4.0))))
            if self.task(answer["task"])["state"] != "running":
                break
        self.assertEqual(self.task(answer["task"])["state"], "done")
        self.assertGreater(nearest, 0.3)                         # clearance_m is 0.5; the robot cuts the corners a little
        self.assertLess(math.dist((self.fake.x, self.fake.y), (6.0, 1.0)), gorino.REACH_M)


class ShutdownTest(unittest.TestCase):
    def test_stop_of_the_station_ends_the_walk_run_and_waits_for_the_robot(self):
        fake = FakeConsole()
        self.addCleanup(fake.close)
        tracker = Tracker()
        self.addCleanup(tracker.stop)
        robot = gorino.Gorino(config(fake.origin), tracker)
        fleet = Fleet(tracker, [robot])
        threading.Thread(target=gorino.watch, args=(robot, fleet.changed), daemon=True).start()
        deadline = time.monotonic() + 5
        while robot.link() != "ok" and time.monotonic() < deadline:
            time.sleep(0.02)
        fleet.walk_run("gorino", "start")
        while robot.state != "standing" and time.monotonic() < deadline:
            time.sleep(0.02)
        self.assertEqual(robot.state, "standing")
        fake.settle_reads = 2                                    # the robot needs a moment to give its motors back
        robot.halt()
        robot.close()
        self.assertEqual((fake.cancelled, fake.settled, robot.state), (True, True, "off"))


class CameraTest(unittest.TestCase):
    def setUp(self):
        self.fake = FakeConsole()
        self.addCleanup(self.fake.close)
        self.tracker = Tracker()
        self.addCleanup(self.tracker.stop)
        self.tracker.add_camera("head")
        self.robot = gorino.Gorino(config(self.fake.origin), self.tracker)

    def test_jpeg_picture_goes_to_the_tracker_once(self):
        self.fake.picture = (b"\xff\xd8 a picture", "image/jpeg", 640, 480, 640, "12")
        self.assertEqual(gorino.relay(self.robot, self.tracker, None), "12")
        self.assertEqual(self.tracker.frame("head")[::2], (b"\xff\xd8 a picture", 1))
        self.assertEqual(gorino.relay(self.robot, self.tracker, "12"), "12")       # the same picture again
        self.assertEqual(self.tracker.frame("head").n, 1)
        self.fake.picture = (b"\xff\xd8 the next", "image/jpeg", 640, 480, 640, "13")
        self.assertEqual(gorino.relay(self.robot, self.tracker, "12"), "13")
        self.assertEqual(self.tracker.frame("head")[::2], (b"\xff\xd8 the next", 2))

    @unittest.skipUnless(FFMPEG, "needs ffmpeg")
    def test_nv12_picture_becomes_a_jpeg_without_the_padding_of_its_rows(self):
        width, height, stride = 64, 48, 80
        luma = b"".join(bytes([200] * width + [0] * (stride - width)) for _ in range(height))
        self.fake.picture = (luma + bytes([128]) * (stride * height // 2), "application/octet-stream", width, height, stride, "1")
        gorino.relay(self.robot, self.tracker, None, FFMPEG)
        jpeg = self.tracker.frame("head").jpeg
        self.assertEqual(jpeg[:2], b"\xff\xd8")
        self.assertEqual(jpeg_size(jpeg), (width, height))

    def test_nv12_picture_with_too_few_bytes_is_refused(self):
        self.fake.picture = (bytes(100), "application/octet-stream", 64, 48, 64, "1")
        with self.assertRaisesRegex(ValueError, "64x48"):
            gorino.relay(self.robot, self.tracker, None)
        self.assertIsNone(self.tracker.frame("head"))


class SteerTest(unittest.TestCase):
    def test_robot_turns_on_the_spot_towards_a_point_at_its_side(self):
        self.assertEqual(gorino.steer((0.0, 0.0, 0.0), [(0.0, 2.0)], 0.2, 0.35), (0.0, 0.35))       # at its left
        self.assertEqual(gorino.steer((0.0, 0.0, 0.0), [(0.0, -2.0)], 0.2, 0.35), (0.0, -0.35))     # at its right
        self.assertEqual(gorino.steer((0.0, 0.0, 170.0), [(-2.0, -1.0)], 0.2, 0.35)[1], 0.35)        # across +-180 degrees

    def test_robot_slows_down_before_the_last_point_only(self):
        self.assertEqual(gorino.steer((0.0, 0.0, 0.0), [(0.5, 0.0), (5.0, 0.0)], 0.2, 0.35), (0.2, 0.0))
        self.assertEqual(gorino.steer((0.0, 0.0, 0.0), [(0.5, 0.0)], 0.2, 0.35), (0.1, 0.0))

    def test_speed_snaps_to_the_steps_of_a_robot_that_names_them(self):
        walk = {"mode": "m3_walk", "grant": "1", "device_generation": "1", "phase": "Supporting", "last_adoption": None,
                "walk_control": {"forward_m_per_s": [-0.4, 0.4], "lateral_m_per_s": [0.0, 0.0], "yaw_rad_per_s": [-1.0, 1.0],
                                 "forward_step_m_per_s": 0.1, "yaw_step_rad_per_s": 0.1}}
        live = onboard.live_of(walk)
        self.assertEqual(gorino.clamp(live, 0.2, -0.35), (200, -300))        # on a step, and between two steps
        self.assertEqual(gorino.clamp(live, 0.19, 0.29), (100, 200))         # never faster than the task asks
        self.assertEqual(gorino.clamp(live, 0.02, -0.03), (100, -100))       # a slow robot still walks and turns
        self.assertEqual(gorino.clamp(live, 0.0, 0.0), (0, 0))
        self.assertEqual(gorino.clamp(live, 0.9, -3.0), (400, -1000))        # inside the range
        del walk["walk_control"]["forward_step_m_per_s"], walk["walk_control"]["yaw_step_rad_per_s"]
        self.assertEqual(gorino.clamp(onboard.live_of(walk), 0.137, -0.351), (137, -351))    # the Console of Onboard

    def test_reached_points_leave_the_path(self):
        path = [(0.1, 0.0), (0.2, 0.1), (3.0, 0.0)]
        gorino.steer((0.0, 0.0, 0.0), path, 0.2, 0.35)
        self.assertEqual(path, [(3.0, 0.0)])
        self.assertEqual(gorino.steer((2.9, 0.0, 0.0), path, 0.2, 0.35), (0.0, 0.0))
        self.assertEqual(path, [])

    def test_circle_speed_takes_the_nearest_radius_and_then_the_fastest_speed(self):
        m3 = onboard.Live("m3_walk", "1", "1", (-400, 400), (-1000, 1000), None, (100, 100))
        self.assertEqual(gorino.circle_speed(m3, 1.0, 0.2, 0.349), (200, 200))      # 0.1 / 0.1 is 1 m too, but slower
        self.assertEqual(gorino.circle_speed(m3, 0.4, 0.2, 0.349), (100, 300))      # 0.33 m: the nearest
        self.assertEqual(gorino.circle_speed(m3, 3.0, 0.2, -0.349), (200, -100))    # 2 m: the largest it can
        console = onboard.Live("bipedal_walk", "7", "3", (-100, 250), (-500, 500), None)
        self.assertEqual(gorino.circle_speed(console, 0.3, 0.2, 0.349), (105, 349))  # the turn limit sets the speed


class SettingsTest(unittest.TestCase):
    CAMERA = '[[camera]]\nname = "head"\nkind = "gorino"\nfocal_px = 600\n'

    def test_gorino_section_with_its_camera(self):
        loaded = settings.parse(self.CAMERA + '[gorino]\nconsole = "https://gorino.local:8443"\ncamera = "head"\nturn_deg_s = 15')
        self.assertEqual(loaded.gorino, settings.Gorino(console="https://gorino.local:8443", camera="head", turn_deg_s=15))
        self.assertEqual(loaded.push_cameras, [])                # the station reads the pictures: no inbox, no token

    def test_mistakes_are_named(self):
        section = '[gorino]\ncamera = "head"\n'
        cases = {
            self.CAMERA: "the camera of [gorino]",
            self.CAMERA + section: "console",
            self.CAMERA + section + 'console = "https://gorino.local:8443/console"': "without a path",
            self.CAMERA + section + 'console = "gorino.local:8443"': "without a path",
            self.CAMERA + section + 'console = "https://gorino.local"\ntarget = "sim"': "target must be one of",
            self.CAMERA + section + 'console = "https://gorino.local"\nspeed_m_s = 2': "speed_m_s must be",
            '[[camera]]\nname = "head"\nkind = "maixcam-usb"\nfocal_px = 600\n' + section + 'console = "https://gorino.local"':
                "must name a camera of the kind gorino",
            self.CAMERA + section + 'console = "https://gorino.local"\n[[robot]]\nname = "body"\ncamera = "head"': "one robot only",
        }
        for text, expected in cases.items():
            with self.subTest(text=text), self.assertRaises(settings.SettingsError) as error:
                settings.parse(text)
            self.assertIn(expected, str(error.exception))


if __name__ == "__main__":
    unittest.main()
