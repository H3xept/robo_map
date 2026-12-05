import math
import unittest

from robomap.station.fusion import Fusion

STEP_MS = 100          # the board sends 10 IMU samples per second
WALKING = 0.4          # shake of a body that walks, m/s²
STANDING = 0.01


class Walk:
    """A body on the plan that the test moves, and the IMU samples and camera fixes that it gives."""

    def __init__(self, fusion: Fusion, bias_dps: float = 0.0):
        self.fusion, self.bias = fusion, bias_dps
        self.t, self.x, self.y, self.heading, self.yaw = 0, 0.0, 0.0, 0.0, 0.0
        self.samples: list[tuple[int, float, float]] = []

    def go(self, seconds: float, speed: float, turn_dps: float = 0.0) -> None:
        """Move for `seconds`; the samples wait in self.samples until send()."""
        for _ in range(round(seconds * 1000 / STEP_MS)):
            self.t += STEP_MS
            self.heading += turn_dps * STEP_MS / 1000
            self.yaw += (turn_dps + self.bias) * STEP_MS / 1000
            h = math.radians(self.heading)
            self.x += speed * math.cos(h) * STEP_MS / 1000
            self.y += speed * math.sin(h) * STEP_MS / 1000
            self.samples.append((self.t, self.yaw, WALKING if speed or turn_dps else STANDING))

    def send(self) -> list[dict]:
        samples, self.samples = self.samples, []
        return self.fusion.motion(samples)

    def fix(self, t: int | None = None, dx: float = 0.0, dy: float = 0.0):
        """A camera fix of the picture at time t (default now), off the true position by dx, dy."""
        return self.fusion.fix(self.t if t is None else t, self.x + dx, self.y + dy, self.heading)


class FusionTest(unittest.TestCase):
    def setUp(self):
        self.fusion = Fusion()
        self.walk = Walk(self.fusion)

    def walk_straight(self, seconds: int) -> None:
        """Walk east at 1 m/s with one fix per second, so that the filter knows the speed."""
        self.walk.go(0.1, 0.0)
        self.walk.send()
        self.walk.fix()
        for _ in range(seconds):
            self.walk.go(1.0, 1.0)
            self.walk.send()
            self.walk.fix()

    def test_without_a_fix_the_path_turns_with_the_gyroscope(self):
        self.walk_straight(4)
        self.walk.go(1.0, 1.0, turn_dps=90.0)          # a left turn that no camera fix shows
        points = self.walk.send()
        self.assertEqual(len(points), 10)
        end = points[-1]
        self.assertAlmostEqual(end["heading_deg"], 90.0, delta=8.0)
        self.assertGreater(end["y"], 0.4)              # the path bends left, towards +y
        self.assertAlmostEqual(math.dist((end["x"], end["y"]), (self.walk.x, self.walk.y)), 0.0, delta=0.4)

    def test_a_far_fix_is_refused_and_three_in_a_row_start_the_path_again(self):
        self.walk_straight(4)
        for k in range(1, 4):
            self.walk.go(1.0, 1.0)
            path = self.walk.send()
            correction = self.walk.fix(dy=6.0)          # the locator matched a picture to the wrong place
            if k < 3:
                self.assertTrue(correction.refused)
                self.assertIsNone(correction.start)
                self.assertAlmostEqual(path[-1]["y"], 0.0, delta=0.3)
        self.assertFalse(correction.refused)
        self.assertEqual(correction.start, self.walk.t)
        self.assertEqual((correction.points[0]["x"], correction.points[0]["y"]), (round(self.walk.x, 3), 6.0))

    def test_a_late_fix_rewrites_the_path_from_the_time_of_its_picture(self):
        self.walk_straight(4)
        picture = self.walk.t + 1000
        self.walk.go(2.0, 1.0)
        before = self.walk.send()                      # the samples come before the fix of the picture
        correction = self.fusion.fix(picture, 5.0, 0.5, 0.0)    # the true position then was (5, 0)
        self.assertFalse(correction.refused)
        self.assertEqual(correction.start, picture)
        self.assertEqual([p["t"] for p in correction.points], list(range(picture, self.walk.t + 1, STEP_MS)))
        self.assertGreater(correction.points[-1]["y"], before[-1]["y"] + 0.1)     # the whole later path moved

    def test_a_standing_body_stays_and_the_gyroscope_bias_does_not_turn_it(self):
        walk = Walk(self.fusion, bias_dps=2.0)
        walk.go(0.1, 0.0)
        walk.send()
        walk.fix()
        walk.go(4.5, 0.0)                              # 9° of bias; the path ends 5 s after the fix
        end = walk.send()[-1]
        self.assertAlmostEqual(end["heading_deg"], 0.0, delta=3.0)
        self.assertAlmostEqual(math.hypot(end["x"], end["y"]), 0.0, delta=0.05)

    def test_the_path_ends_five_seconds_after_the_last_fix(self):
        self.walk_straight(2)
        self.walk.go(6.0, 1.0)
        points = self.walk.send()
        self.assertEqual(points[-1]["t"], self.walk.t - 1000)
        self.assertIsNotNone(self.walk.fix())          # the next fix starts the path again


if __name__ == "__main__":
    unittest.main()
