import math
import unittest

from robomap.station.steady import SteadyFilter

STEP_MS = 1000         # the locator gives about one fix per second


class SteadyTest(unittest.TestCase):
    def setUp(self):
        self.filter = SteadyFilter()
        self.t = 0

    def fix(self, x: float, y: float, inliers: int = 100, heading: float = 90.0):
        self.t += STEP_MS
        return self.filter.fix(self.t, x, y, heading, inliers)

    def stand(self, count: int, x: float = 5.0, y: float = 5.0) -> None:
        """Fixes of a camera that stands at x, y, off by up to 0.2 m as the locator gives them."""
        for k in range(count):
            self.assertFalse(self.fix(x + 0.2 * math.sin(k), y + 0.2 * math.cos(k)).refused)

    def test_a_single_far_fix_is_refused_and_the_position_stays(self):
        self.stand(6)
        spike = self.fix(7.2, 8.0, inliers=45, heading=70.0)     # a pose from false matches, 3.7 m away
        self.assertTrue(spike.refused)
        self.assertLess(math.dist((spike.x, spike.y), (5.0, 5.0)), 0.3)
        self.assertEqual(spike.heading_deg, 90.0)
        back = self.fix(5.1, 4.9)
        self.assertFalse(back.refused)
        self.assertLess(math.dist((back.x, back.y), (5.0, 5.0)), 0.3)

    def test_two_far_fixes_that_agree_start_the_filter_at_the_new_place(self):
        self.stand(6)
        self.assertTrue(self.fix(12.0, 5.0).refused)
        moved = self.fix(12.3, 5.2)
        self.assertFalse(moved.refused)
        self.assertEqual((moved.x, moved.y), (12.3, 5.2))

    def test_two_far_fixes_that_disagree_are_both_refused(self):
        self.stand(6)
        self.assertTrue(self.fix(12.0, 5.0).refused)
        self.assertTrue(self.fix(5.0, 11.0).refused)

    def test_a_walk_keeps_every_fix_and_follows_the_camera(self):
        self.stand(3, 0.0, 0.0)
        for k in range(1, 21):                                  # east at 0.7 m/s, then north
            x, y = (0.7 * k, 0.0) if k <= 10 else (7.0, 0.7 * (k - 10))
            steady = self.fix(x + 0.1 * math.sin(3 * k), y + 0.1 * math.cos(3 * k))
            self.assertFalse(steady.refused, k)
        self.assertLess(math.dist((steady.x, steady.y), (7.0, 7.0)), 0.5)

    def test_a_fix_after_a_long_gap_starts_the_filter_again(self):
        self.stand(6)
        self.t += 6000                                          # no fix for 6 s: the camera may be anywhere
        far = self.fix(20.0, 3.0)
        self.assertFalse(far.refused)
        self.assertEqual((far.x, far.y), (20.0, 3.0))


if __name__ == "__main__":
    unittest.main()
