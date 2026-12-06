"""The switch of the dashboard: a configured robot runs on the robot itself or on its simulator (Fleet.simulate)."""
import dataclasses
import json
import random
import socket
import time
import unittest
import urllib.error
import urllib.request

from robomap.station import settings
from robomap.station.agent_tools import Fleet, Refused, Switch
from robomap.station.camera_robot import CameraRobot
from robomap.station.chat import Chat
from robomap.station.server import serve
from robomap.station.shoulder import Shoulder
from robomap.station.tracker import Tracker
from tests.test_sim import ROOM


class Stub:
    """A robot adapter that links at once: enough for the fleet to start a task or a walk run on it."""
    camera = ""

    def __init__(self, name: str, kind: str, simulated: bool):
        self.name, self.kind, self.simulated = name, kind, simulated
        self.can = ["goto"]
        self.state = "off"
        self.halts, self.closed = 0, False

    def link(self) -> str:
        return "ok"

    def halt(self) -> None:
        self.halts += 1

    def close(self) -> None:
        self.closed = True

    def tick(self) -> None:
        pass

    def describe(self) -> dict:
        return {"link": "ok", "problem": None}


def stub_switch(name: str, kind: str, made: list) -> Switch:
    def make(simulated: bool) -> Stub:
        made.append(Stub(name, kind, simulated))
        return made[-1]
    return Switch(make, lambda robot: None)


def until(test, seconds: float = 2.0) -> bool:
    deadline = time.monotonic() + seconds
    while not test():
        if time.monotonic() > deadline:
            return False
        time.sleep(0.01)
    return True


class SwitchTest(unittest.TestCase):
    def setUp(self):
        self.tracker = Tracker()
        self.tracker.set_venue(ROOM)
        self.made: list[Stub] = []
        self.first = Stub("arm", "arm", False)
        self.shoulder = Shoulder(settings.Shoulder(host="nobody@nowhere"))
        self.fleet = Fleet(self.tracker, [self.first, self.shoulder], switches={"arm": stub_switch("arm", "arm", self.made)})

    def robot(self, name: str) -> dict:
        return next(robot for robot in self.fleet.get_state()["robots"] if robot["robot"] == name)

    def test_switch_puts_a_new_adapter_in_place_stops_the_task_and_closes_the_old_adapter(self):
        task = self.fleet.start("arm", "goto", "point 1")
        self.fleet.simulate("arm", True)
        self.assertEqual(task.state, "stopped")
        self.assertEqual(self.first.halts, 1)
        self.assertIs(self.fleet.robots["arm"], self.made[0])
        self.assertTrue(until(lambda: self.first.closed))
        self.assertEqual((self.robot("arm")["simulated"], self.robot("arm")["switchable"]), (True, True))
        self.assertEqual([(e["robot"], e["simulated"]) for e in self.fleet.journal.events() if e["kind"] == "simulate"],
                         [("arm", True)])

    def test_switch_to_the_side_that_runs_already_changes_nothing(self):
        self.fleet.simulate("arm", False)
        self.assertIs(self.fleet.robots["arm"], self.first)
        self.assertEqual((self.made, self.first.closed), ([], False))

    def test_robot_without_a_simulator_is_refused(self):
        self.assertEqual((self.robot("shoulder")["simulated"], self.robot("shoulder")["switchable"]), (False, False))
        with self.assertRaises(Refused) as refusal:
            self.fleet.simulate("shoulder", True)
        self.assertIn("has no simulator", str(refusal.exception))

    def test_walk_run_must_end_before_the_switch(self):
        walker = Stub("gorino", "gorino", False)
        walker.state = "standing"
        fleet = Fleet(self.tracker, [walker], switches={"gorino": stub_switch("gorino", "gorino", self.made)})
        with self.assertRaises(Refused) as refusal:
            fleet.simulate("gorino", True)
        self.assertIn("end the walk run first", str(refusal.exception))
        self.assertIs(fleet.robots["gorino"], walker)

    def test_a_failed_link_keeps_the_old_adapter(self):
        def fails(simulated: bool):
            raise OSError("no such certificate file")
        self.fleet.switches["arm"] = Switch(fails, lambda robot: None)
        with self.assertRaises(Refused) as refusal:
            self.fleet.simulate("arm", True)
        self.assertIn("no such certificate file", str(refusal.exception))
        self.assertIs(self.fleet.robots["arm"], self.first)
        self.assertFalse(self.first.closed)

    def test_report_of_a_replaced_arm_program_ends_no_task(self):
        self.fleet.simulate("arm", True)
        task = self.fleet.start("arm", "goto", "point 1")
        self.fleet.hear(self.first, {"motion": "failed", "why": "the old program ended"})
        self.assertEqual(task.state, "running")


class SimulatedCameraRobotTest(unittest.TestCase):
    """A [[robot]] that carries a camera: its simulator walks on the free floor and gives the positions of the camera."""

    def setUp(self):
        self.tracker = Tracker()
        self.tracker.add_camera("body", "lost", "the board does not answer")
        self.tracker.set_venue(ROOM)
        config = settings.Robot(name="body", camera="body")

        def make(simulated: bool) -> CameraRobot:
            return CameraRobot(dataclasses.replace(config, simulated=simulated), self.tracker, rng=random.Random(4))
        self.fleet = Fleet(self.tracker, [make(False)], switches={"body": Switch(make, lambda robot: None)})

    def robot(self) -> dict:
        return self.fleet.get_state()["robots"][0]

    def test_simulator_gives_positions_and_hides_the_lost_camera_until_the_switch_goes_off(self):
        self.assertEqual(self.robot()["link"], "lost")
        self.fleet.simulate("body", True)
        self.fleet.tick()
        robot = self.robot()
        self.assertEqual((robot["simulated"], robot["link"]), (True, "ok"))
        self.assertTrue(0 < robot["pose"]["x"] < 10 and 0 < robot["pose"]["y"] < 6)
        real = {"camera": "body", "fix": True, "x": 99.0, "y": 99.0, "heading_deg": 0.0}
        self.tracker.record(real, self.tracker.clock())              # the real locator still answers: dropped
        self.assertLess(self.robot()["pose"]["x"], 10)

        self.fleet.simulate("body", False)
        self.assertTrue(until(lambda: "body" not in self.tracker.simulated))
        robot = self.robot()
        self.assertEqual((robot["simulated"], robot["link"], robot["pose"]), (False, "lost", None))
        self.assertEqual(self.tracker.camera_state("body")["state"], "lost")


class SimulateRouteTest(unittest.TestCase):
    def setUp(self):
        self.tracker = Tracker()
        with socket.socket() as probe:
            probe.bind(("127.0.0.1", 0))
            self.port = probe.getsockname()[1]
        self.made: list[Stub] = []
        self.fleet = Fleet(self.tracker, [Stub("lamp", "lampos", False)], switches={"lamp": stub_switch("lamp", "lampos", self.made)})
        self.servers = serve(self.tracker, self.fleet, Chat("http://127.0.0.1:9", None, self.fleet.journal), "live", self.port, None)

    def tearDown(self):
        self.tracker.stop()
        for server in self.servers:
            server.shutdown()
            server.server_close()

    def post(self, message: dict) -> tuple[int, dict]:
        request = urllib.request.Request(f"http://127.0.0.1:{self.port}/api/simulate", data=json.dumps(message).encode(),
                                         headers={"Content-Type": "application/json"})
        try:
            with urllib.request.urlopen(request, timeout=5) as response:
                return response.status, json.loads(response.read())
        except urllib.error.HTTPError as error:
            with error:
                return error.code, json.loads(error.read())

    def test_route_switches_the_robot_and_answers_with_the_state(self):
        status, state = self.post({"robot": "lamp", "simulated": True})
        self.assertEqual((status, state["robots"][0]["simulated"]), (200, True))

    def test_route_refuses_a_wrong_message_and_an_unknown_robot(self):
        self.assertEqual(self.post({"robot": "lamp", "simulated": "yes"})[0], 400)
        status, answer = self.post({"robot": "nobody", "simulated": True})
        self.assertEqual(status, 409)
        self.assertIn("unknown robot", answer["error"])
        self.assertEqual(self.made, [])


if __name__ == "__main__":
    unittest.main()
