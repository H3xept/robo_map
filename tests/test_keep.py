import unittest

from robomap.locator.keep import keeps_fix

STRONG = (16.0, 32.0, -104.0)       # the last strong fix of a camera: x, y in plan metres, heading in degrees


class KeepsFixTest(unittest.TestCase):
    def test_weak_pose_at_the_last_strong_fix_is_kept(self):
        self.assertTrue(keeps_fix(STRONG, 16.5, 32.6, -101.0, inliers=7))

    def test_weak_pose_far_from_the_last_strong_fix_is_no_fix(self):
        # a pose from false matches: measured 10 m away
        self.assertFalse(keeps_fix(STRONG, 24.0, 38.0, -104.0, inliers=7))

    def test_weak_pose_that_looks_another_way_is_no_fix(self):
        self.assertFalse(keeps_fix(STRONG, 16.0, 32.0, -34.0, inliers=7))

    def test_heading_is_compared_across_the_turn_from_180_to_minus_180(self):
        self.assertTrue(keeps_fix((16.0, 32.0, 175.0), 16.0, 32.0, -178.0, inliers=7))

    def test_too_few_inliers_are_no_fix_even_at_the_same_place(self):
        self.assertFalse(keeps_fix(STRONG, 16.0, 32.0, -104.0, inliers=5))

    def test_camera_without_a_strong_fix_keeps_nothing(self):
        self.assertFalse(keeps_fix(None, 16.0, 32.0, -104.0, inliers=11))


if __name__ == "__main__":
    unittest.main()
