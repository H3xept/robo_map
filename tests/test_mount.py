import unittest

from robomap.locator.mount import tilt_error_deg, wearer_pose


class WearerPoseTest(unittest.TestCase):
    def test_chest_camera_sits_in_front_of_the_wearer(self):
        # the camera at (5, 2) looks along +y; the wearer stands 0.15 m behind it and looks the same way
        self.assertEqual(wearer_pose(5.0, 2.0, 90.0, {"forward_m": 0.15}), (5.0, 1.85, 90.0))

    def test_camera_that_looks_left_gives_the_heading_of_the_wearer(self):
        # worn on the left shoulder, looking left: the camera looks along -x, so the wearer looks along +y
        x, y, heading = wearer_pose(0.0, 0.0, 180.0, {"yaw_deg": 90.0, "left_m": 0.2})
        self.assertEqual(heading, 90.0)
        self.assertAlmostEqual(x, 0.2)
        self.assertAlmostEqual(y, 0.0)

    def test_heading_wraps_to_minus_180_to_180(self):
        self.assertEqual(wearer_pose(0.0, 0.0, -170.0, {"yaw_deg": 30.0})[2], 160.0)

    def test_no_mount_keeps_the_camera_pose(self):
        self.assertEqual(wearer_pose(1.0, 2.0, 30.0, {}), (1.0, 2.0, 30.0))


class TiltErrorTest(unittest.TestCase):
    def test_angle_between_measured_and_posed_gravity(self):
        self.assertAlmostEqual(tilt_error_deg([0.0, 1.0, 0.0], [0.0, 1.0, 0.0]), 0.0)
        self.assertAlmostEqual(tilt_error_deg([0.0, 1.0, 0.0], [0.0, 0.0, 2.0]), 90.0)
        self.assertAlmostEqual(tilt_error_deg([0.0, 1.0, 0.0], [0.0, -1.0, 0.0]), 180.0)


if __name__ == "__main__":
    unittest.main()
