import importlib
import math
import random
import sys
import types
import unittest

from robomap.station.fusion import DEAD_RECKONING_MS, Fusion, Odometry, fix_sd_m


class Wearer:
    """A person who walks with the board: the true pose, and the odometry that the board reports. The board yaw is the
    true heading minus an offset that the filter does not know."""

    def __init__(self, run: str = "a1", step_m: float = 0.65, offset_deg: float = 40.0):
        self.x, self.y, self.heading = 10.0, 10.0, 0.0
        self.run, self.step_m, self.offset = run, step_m, offset_deg
        self.steps, self.sx, self.sy, self.taken = 0, 0.0, 0.0, 1_000_000

    def walk(self, steps: int = 2, turn_deg: float = 0.0) -> None:
        """One second: turn, then walk."""
        self.heading += turn_deg
        for _ in range(steps):
            self.x += self.step_m * math.cos(math.radians(self.heading))
            self.y += self.step_m * math.sin(math.radians(self.heading))
            self.steps += 1
            self.sx += math.cos(math.radians(self.yaw()))
            self.sy += math.sin(math.radians(self.yaw()))
        self.taken += 1000

    def yaw(self) -> float:
        return self.heading - self.offset

    def odometry(self) -> Odometry:
        return Odometry(self.run, self.steps, self.yaw(), self.sx, self.sy)

    def answer(self, fix: bool = True, dx: float = 0.0) -> dict:
        if not fix:
            return {"camera": "c", "fix": False, "x": None, "y": None, "heading_deg": None, "inliers": 4}
        return {"camera": "c", "fix": True, "x": self.x + dx, "y": self.y, "heading_deg": self.heading, "inliers": 150}

    def error(self, answer: dict) -> float:
        return math.hypot(answer["x"] - self.x, answer["y"] - self.y)


class FusionTest(unittest.TestCase):
    def setUp(self):
        self.fusion, self.wearer = Fusion(), Wearer()

    def fuse(self, **answer) -> dict:
        return self.fusion.fuse(self.wearer.answer(**answer), self.wearer.taken, self.wearer.odometry())

    def walk_with_fixes(self, seconds: int = 15) -> None:
        for _ in range(seconds):
            self.wearer.walk()
            self.fuse()

    def test_without_odometry_the_answer_stays_as_the_locator_gave_it(self):
        answer = self.wearer.answer()
        self.assertEqual(self.fusion.fuse(dict(answer), self.wearer.taken, None), answer)

    def test_a_false_match_far_from_the_steps_is_refused(self):
        self.walk_with_fixes()
        self.wearer.walk()
        answer = self.fuse(dx=5.0)
        self.assertTrue(answer["fix"])
        self.assertEqual(answer["source"], "imu")
        self.assertIn("5.0 m from where the steps put the wearer", answer["refused_fix"])
        self.assertLess(self.wearer.error(answer), 0.3)
        self.assertAlmostEqual(answer["visual"]["x"], self.wearer.x + 5.0)

    def test_steps_and_turns_carry_the_pose_through_pictures_without_a_fix(self):
        self.walk_with_fixes()
        self.wearer.walk(turn_deg=90.0)             # the wearer turns left and walks on to the north
        for _ in range(4):
            answer = self.fuse(fix=False)
            self.assertEqual((answer["fix"], answer["source"]), (True, "imu"))
            self.assertLess(self.wearer.error(answer), 0.4)
            self.assertAlmostEqual(answer["heading_deg"], 90.0, delta=3.0)
            self.wearer.walk()
        for _ in range(DEAD_RECKONING_MS // 1000):
            self.wearer.walk()
            answer = self.fuse(fix=False)
        self.assertFalse(answer["fix"])             # too long without a fix of a picture

    def test_three_refused_fixes_that_agree_start_the_filter_again(self):
        self.fuse(dx=6.0)                           # the first fix was a false match
        for refused in range(2):
            self.wearer.walk()
            self.assertIn("refused_fix", self.fuse())
        self.wearer.walk()
        answer = self.fuse()
        self.assertEqual(answer["source"], "fused")
        self.assertNotIn("refused_fix", answer)
        self.assertLess(self.wearer.error(answer), 1e-6)

    def test_a_new_run_of_the_board_is_not_predicted_across(self):
        self.walk_with_fixes()
        self.wearer = Wearer(run="b2")              # the app started again: every total is 0
        answer = self.fuse()                        # 10 m from the old track, which is where the wearer is now
        self.assertNotIn("refused_fix", answer)
        self.assertEqual((answer["x"], answer["y"]), (10.0, 10.0))

    def test_the_fused_track_is_closer_to_the_walk_than_the_picture_fixes(self):
        rnd, wearer = random.Random(7), Wearer(step_m=0.62)
        seen, fused = [], []
        for second in range(200):
            turn = rnd.choice([0.0, 0.0, rnd.uniform(-40, 40)])
            if not (4 < wearer.x < 36 and 4 < wearer.y < 26):      # stay in the hall: turn to its centre
                turn = math.degrees(math.atan2(15 - wearer.y, 20 - wearer.x)) - wearer.heading
                turn = (turn + 180) % 360 - 180
            wearer.walk(rnd.choice([1, 2, 2]), turn)
            answer = wearer.answer(fix=rnd.random() > 0.1)
            if answer["fix"]:
                answer["inliers"] = rnd.randint(35, 400)
                sd = fix_sd_m(answer["inliers"]) * 0.7
                answer["x"] += rnd.gauss(0, sd)
                answer["y"] += rnd.gauss(0, sd)
                answer["heading_deg"] += rnd.gauss(0, 3)
                if rnd.random() < 0.05:             # a false match puts the fix 3 to 8 m away
                    angle, distance = rnd.uniform(0, 2 * math.pi), rnd.uniform(3, 8)
                    answer["x"] += distance * math.cos(angle)
                    answer["y"] += distance * math.sin(angle)
                seen.append(wearer.error(answer))
            answer = self.fusion.fuse(answer, wearer.taken, wearer.odometry())
            if answer["fix"]:
                fused.append(wearer.error(answer))

        def rms(errors: list[float]) -> float:
            return math.sqrt(sum(e * e for e in errors) / len(errors))

        self.assertGreater(len(fused), len(seen))   # the steps fill the pictures without a fix
        self.assertLess(rms(fused), 0.5 * rms(seen))
        self.assertLess(sorted(fused)[int(0.95 * len(fused))], 0.6)


def snapshot_app():
    """robomap/devices/maixcam_snapshot.py without the maix library of the board."""
    sys.modules.setdefault("maix", types.SimpleNamespace(app=None, camera=None))
    try:
        return importlib.import_module("robomap.devices.maixcam_snapshot")
    finally:
        if isinstance(sys.modules.get("maix"), types.SimpleNamespace):
            del sys.modules["maix"]


class OdometerTest(unittest.TestCase):
    UP = (-0.2, 9.6, -1.2)                          # the accelerometer of the worn board, standing still (IMU axes)

    def setUp(self):
        self.app = snapshot_app()
        self.odometer = self.app.Odometer("a1")
        self.now = 0.0
        size = math.sqrt(sum(u * u for u in self.UP))
        self.unit = [u / size for u in self.UP]

    def feed(self, seconds: float, vertical, turn_dps: float = 0.0) -> None:
        """Samples at 60 per second: `vertical(t)` m/s² along up, and a turn around up in degrees per second."""
        for _ in range(round(seconds * 60)):
            a = 9.81 + vertical(self.now)
            self.odometer.add(tuple(a * u for u in self.unit), tuple(turn_dps * u for u in self.unit), self.now)
            self.now += 1 / 60

    def test_walking_counts_one_step_per_bounce_and_standing_counts_none(self):
        self.feed(5, lambda t: 0.3 * math.sin(2 * math.pi * 1.5 * t))       # sway while standing
        self.assertEqual(self.odometer.steps, 0)
        self.feed(10, lambda t: 2.5 * math.sin(2 * math.pi * 2 * t))        # 2 steps per second
        self.assertIn(self.odometer.steps, (19, 20, 21))

    def test_a_left_turn_adds_to_yaw_and_turns_the_direction_of_the_steps(self):
        bounce = lambda t: 2.5 * math.sin(2 * math.pi * 2 * t)  # noqa: E731
        self.feed(2, bounce)
        self.feed(3, lambda t: 0.0, turn_dps=30.0)                          # a quarter turn to the left
        self.assertAlmostEqual(self.odometer.yaw_deg, 90.0, delta=1.0)
        self.feed(2, bounce)
        steps = self.odometer.steps
        self.assertAlmostEqual(self.odometer.sx, steps / 2, delta=1.0)       # half the steps east, half north
        self.assertAlmostEqual(self.odometer.sy, steps / 2, delta=1.0)
        self.assertEqual(self.odometer.odometry().split(",")[:2], ["a1", str(steps)])


if __name__ == "__main__":
    unittest.main()
