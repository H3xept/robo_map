import unittest

from robomap.station import motion


class RecordTest(unittest.TestCase):
    def test_a_motor_reply_of_the_bus_gives_its_joint_and_angle(self):
        at, joint, degrees, state = motion.heard("(1796423118.202289) can0 011#117F9D7FF7E11E1C")
        self.assertEqual((at, joint, state), (1796423118.202289, 1, 1))
        self.assertAlmostEqual(degrees, -2.153, places=3)
        self.assertIsNone(motion.heard("(1796423118.202289) can0 012#117F9D7FF7E11E1C"))   # the reply names J1, not J2
        self.assertIsNone(motion.heard("(1796423118.202289) can0 001#7F85800171FFF800"))   # a command, not a reply

    def test_frames_interpolate_each_motor_from_the_time_all_motors_answered(self):
        replies = sorted([(0.0 if joint != 3 else 0.2, joint, 0.0) for joint in motion.JOINTS] +
                         [(1.0, joint, 50.0) for joint in motion.JOINTS])
        rows = motion.frames(replies, hz=50)
        self.assertEqual(len(rows), 41)                     # from 0.2 s, when J3 answered first, to 1.0 s
        self.assertAlmostEqual(rows[0][0], 10.0)            # J1 at 0.2 s
        self.assertAlmostEqual(rows[0][2], 0.0)             # J3 at its first reply
        self.assertAlmostEqual(rows[-1][2], 50.0)

    def test_trim_keeps_the_motion_and_a_short_still_time_around_it(self):
        bump = [10.0 - abs(10 - i) for i in range(21)]     # 0 up to 10 and back to 0
        rows = [[angle] for angle in [0.0] * 100 + bump + [0.0] * 100]
        kept = motion.trimmed(rows, hz=50)
        margin = round(motion.MARGIN_S * 50)
        self.assertEqual(len(kept), 15 + 2 * margin)        # frames 103..117 are more than 2 degrees from rest
        self.assertEqual((kept[0], kept[-1]), ([0.0], [0.0]))
        with self.assertRaises(ValueError):
            motion.trimmed([[0.0]] * 50 + [[1.5]] * 50, hz=50)


if __name__ == "__main__":
    unittest.main()
