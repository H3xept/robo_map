"""The real Gorino control of the station against its simulator (simulated/gorino.py): the Onboard Console on
127.0.0.1 and a body on the floor plan. The times are real, and short."""
import math
import threading
import time
import unittest
import urllib.request
from unittest import mock

from robomap.devices import gorino_sidecar
from robomap.station import gorino, onboard, settings, sim
from robomap.station.simulated import gorino as simulated
from robomap.station.tracker import Tracker

OPEN = {"walls": [[0, 0, 6, 0], [6, 0, 6, 6], [6, 6, 0, 6], [0, 6, 0, 0]], "stops": [], "floor": {}, "notes": [],
        "bounds": [0, 0, 6, 6], "places": []}
SHORT = {"HOME_S": 0.05, "READY_S": 0.05, "WALK_DELAY_S": 0.05, "POLICY_S": 0.05, "KEY_S": 0.05, "QUIT_S": 0.1}


def wait(check, seconds: float = 3.0):
    """Ask `check` again and again until it gives a true value. Returns its newest value."""
    deadline = time.monotonic() + seconds
    while not (value := check()) and time.monotonic() < deadline:
        time.sleep(0.02)
    return value


class SimulatedGorinoTest(unittest.TestCase):
    def setUp(self):
        for name, value in SHORT.items():
            patch = mock.patch.object(simulated, name, value)
            patch.start()
            self.addCleanup(patch.stop)
        quiet = mock.patch.object(gorino_sidecar, "say")
        quiet.start()
        self.addCleanup(quiet.stop)
        self.tracker = Tracker()
        self.addCleanup(self.tracker.stop)
        self.tracker.add_camera("head")
        self.tracker.set_venue(OPEN)
        self.lock = threading.Lock()
        self.robot = gorino.Gorino(settings.Gorino(console="", camera="head", simulated=True), self.tracker)
        self.addCleanup(self.robot.close)
        self.thread = threading.Thread(target=gorino.watch, args=(self.robot, self.lock), daemon=True)

    def position(self) -> dict | None:
        return self.tracker.positions().get("head")

    def state(self, wanted: str) -> bool:
        return wait(lambda: self.robot.state == wanted)

    def ended(self):
        def take():
            with self.lock:
                return self.robot.tick()
        return wait(take, 4.0)

    def test_walk_run_moves_the_published_position_and_stop_makes_the_robot_stand(self):
        self.thread.start()
        self.assertTrue(wait(lambda: self.robot.link() == "ok" and self.position()), self.robot.problem)
        self.assertEqual((self.robot.simulated, self.robot.problem, self.position()["source"]), (True, "", "sim"))
        self.assertEqual(self.tracker.camera_state("head")["state"], "ready")
        with self.lock:
            self.assertIsNotNone(self.robot.refusal())
            self.robot.start_run()
        self.assertTrue(self.state("standing"), self.robot.problem)

        # A walk forward, or back when a wall is ahead: the body walks it, and the task is done.
        start = self.position()
        ahead = (start["x"] + math.cos(math.radians(start["heading_deg"])), start["y"] + math.sin(math.radians(start["heading_deg"])))
        forward = 0.3 if sim.Floor(OPEN).visible((start["x"], start["y"]), ahead) else -0.3
        with self.lock:
            self.robot.walk(forward, 0.0, 0.5)
        self.assertTrue(self.state("walking"), self.robot.problem)
        self.assertEqual(self.ended(), ("done", ""))
        self.assertTrue(self.state("standing"))
        time.sleep(0.3)                                          # the newest position comes after the robot stands
        moved = self.position()
        self.assertAlmostEqual(math.dist((start["x"], start["y"]), (moved["x"], moved["y"])), 0.15, delta=0.08)

        # STOP in the middle of a long walk: the robot stands, and the walk run goes on.
        with self.lock:
            self.robot.walk(0.0, 0.3, 10.0)
        self.assertTrue(self.state("walking"), self.robot.problem)
        with self.lock:
            self.robot.halt()
        self.assertTrue(self.state("standing"))
        time.sleep(0.3)
        turned = self.position()["heading_deg"]
        time.sleep(0.3)
        self.assertEqual(self.position()["heading_deg"], turned)

        with self.lock:
            self.robot.end_run()
        self.assertTrue(self.state("off"), self.robot.problem)
        self.robot.close()
        self.thread.join(2.0)
        self.assertFalse(self.thread.is_alive())
        self.assertNotIn("head", self.tracker.simulated)
        self.assertIsNone(self.position())                       # no simulated position stays on the map
        with self.assertRaises(OSError):
            urllib.request.urlopen(self.robot.simulator.origin + "/", timeout=1.0)

    def test_close_during_a_walk_run_ends_the_run_and_every_thread(self):
        self.thread.start()
        with self.lock:
            self.robot.start_run()
        self.assertTrue(self.state("standing"), self.robot.problem)
        with self.assertRaisesRegex(onboard.Refused, "active"):            # a second station gets no run now
            onboard.Console(self.robot.simulator.origin).prepare()
        began = time.monotonic()
        self.robot.close()
        self.thread.join(2.0)
        self.assertFalse(self.thread.is_alive())
        self.assertLess(time.monotonic() - began, 3.0)
        self.assertEqual((self.robot.state, self.robot.simulator.console.run.over()), ("off", True))
        self.assertFalse(self.robot.simulator.thread.is_alive())

    def test_close_before_the_control_thread_starts_ends_it_at_once(self):
        self.robot.close()
        self.assertNotIn("head", self.tracker.simulated)
        self.thread.start()
        self.thread.join(2.0)
        self.assertFalse(self.thread.is_alive())
        camera = threading.Thread(target=gorino.watch_camera, args=(self.robot, self.tracker, 2.0), daemon=True)
        camera.start()
        camera.join(1.0)
        self.assertFalse(camera.is_alive())


if __name__ == "__main__":
    unittest.main()
