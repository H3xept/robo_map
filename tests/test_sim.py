import math
import random
import unittest

from robomap.station import sim
from robomap.station.agent_tools import STOP_PRESSED, Fleet, Refused
from robomap.station.tracker import Tracker

# A room of 10 m by 6 m. A wall at x 5 splits it up to y 5, so the way from the left half to the right half goes
# through the gap at the top. A closed box at x 8 to 9.5, y 1 to 2.5 has free floor inside that no robot reaches.
ROOM = {"walls": [[0, 0, 10, 0], [10, 0, 10, 6], [10, 6, 0, 6], [0, 6, 0, 0], [5, 0, 5, 5],
                  [8, 1, 9.5, 1], [9.5, 1, 9.5, 2.5], [9.5, 2.5, 8, 2.5], [8, 2.5, 8, 1]],
        "stops": [], "floor": {}, "notes": [], "bounds": [0, 0, 10, 6],
        "places": [{"name": "left", "x": 2.0, "y": 1.0}, {"name": "right", "x": 7.0, "y": 1.0}]}


class Clock:
    def __init__(self):
        self.now = 0.0

    def __call__(self) -> float:
        return self.now


class FloorTest(unittest.TestCase):
    def setUp(self):
        self.floor = sim.Floor(ROOM)

    def test_route_goes_around_the_wall_and_crosses_only_free_floor(self):
        route = self.floor.route((2.0, 1.0), (7.0, 1.0))
        self.assertEqual(route[-1], (7.0, 1.0))
        self.assertTrue(any(y > 5.0 for _, y in route), route)          # through the gap at the top
        for a, b in zip([(2.0, 1.0), *route], route):
            self.assertTrue(self.floor.visible(a, b), (a, b))

    def test_point_in_a_wall_moves_to_the_nearest_free_floor(self):
        x, y = self.floor.route((2.0, 1.0), (5.0, 3.0))[-1]
        self.assertLess(x, 5.0 - sim.RADIUS_M)                           # the near side of the wall
        self.assertLess(math.dist((x, y), (5.0, 3.0)), sim.RADIUS_M + 2 * sim.CELL_M)

    def test_closed_off_and_outside_points_are_unreachable(self):
        with self.assertRaisesRegex(sim.Unreachable, "close it off"):
            self.floor.route((2.0, 1.0), (8.75, 1.75))
        with self.assertRaisesRegex(sim.Unreachable, "outside the floor plan"):
            self.floor.route((2.0, 1.0), (12.0, 1.0))


class SimFleetTest(unittest.TestCase):
    def setUp(self):
        self.tracker = Tracker()
        self.tracker.set_venue(ROOM)
        self.clock = Clock()
        self.fleet = Fleet(self.tracker, [], monotonic=self.clock)
        self.fleet.rng = random.Random(7)
        self.name = self.fleet.add_sim()
        self.robot = self.fleet.robots[self.name]
        self.robot.x, self.robot.y = 2.0, 1.0                            # a known start, in the left half

    def tearDown(self):
        self.tracker.stop()

    def run_for(self, seconds: float, step: float = 0.1) -> list[tuple[float, float]]:
        trail = []
        for _ in range(round(seconds / step)):
            self.clock.now += step
            self.fleet.tick()
            trail.append((self.robot.x, self.robot.y))
        return trail

    def test_goto_ends_done_at_the_setpoint_and_the_tracker_has_the_position(self):
        answer = self.fleet.call("goto", {"robot": self.name, "place": "right"}, by="dashboard")
        self.run_for(answer["seconds"])
        self.assertEqual(self.fleet.tasks[answer["task"]].state, "done")
        position = self.tracker.positions()[self.name]
        self.assertEqual(position["source"], "sim")
        self.assertAlmostEqual(position["x"], 7.0, places=2)
        self.assertAlmostEqual(position["y"], 1.0, places=2)

    def test_follow_visits_the_points_in_order(self):
        answer = self.fleet.follow(self.name, [{"x": 3.0, "y": 4.0}, {"x": 1.0, "y": 1.0}])
        trail = self.run_for(answer["seconds"])
        first = next(k for k, p in enumerate(trail) if math.dist(p, (3.0, 4.0)) < 0.01)
        last = next(k for k, p in enumerate(trail) if math.dist(p, (1.0, 1.0)) < 0.01)
        self.assertLess(first, last)
        self.assertEqual(self.fleet.tasks[answer["task"]].state, "done")

    def test_robot_walks_at_random_without_a_command_and_stands_still_while_stop_is_pressed(self):
        trail = self.run_for(sim.PAUSE_S[1] + 10)
        self.assertGreater(max(math.dist(p, (2.0, 1.0)) for p in trail), 1.0)

        self.fleet.press_stop()
        frozen_at = (self.robot.x, self.robot.y)
        trail = self.run_for(sim.HOLD_S + 10)
        self.assertTrue(all(p == frozen_at for p in trail))
        with self.assertRaises(Refused) as refusal:
            self.fleet.goto(self.name, place="left")
        self.assertEqual(str(refusal.exception), STOP_PRESSED)

        self.fleet.release()
        trail = self.run_for(sim.HOLD_S + 10)
        self.assertGreater(max(math.dist(p, frozen_at) for p in trail), 1.0)

    def test_unreachable_goto_is_refused_with_the_reason_and_starts_no_task(self):
        with self.assertRaises(Refused) as refusal:
            self.fleet.call("goto", {"robot": self.name, "x": 8.75, "y": 1.75}, by="dashboard")
        self.assertIn("walls close it off", str(refusal.exception))
        self.assertEqual(self.fleet.tasks, {})
        refused = self.fleet.journal.events()[-1]
        self.assertEqual((refused["kind"], refused["by"]), ("refused", "dashboard"))

    def test_remove_takes_the_robot_and_its_marker_off(self):
        self.run_for(0.2)
        self.assertIn(self.name, self.tracker.positions())
        self.fleet.remove_sim(self.name)
        self.assertNotIn(self.name, self.tracker.positions())
        with self.assertRaises(Refused):
            self.fleet.goto(self.name, place="left")


if __name__ == "__main__":
    unittest.main()
