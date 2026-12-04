import math
import unittest

from robomap.devices import arm_sidecar as sidecar


def recording(columns: dict, frames: int) -> dict:
    """A wave at 50 frames per second: joint -> degrees as a function of the frame. The other joints stand at 5 degrees."""
    return {"hz": 50, "frames": [[columns[joint](k) if joint in columns else 5.0 for joint in sidecar.JOINTS]
                                 for k in range(frames)]}


def degrees(plan: list, column: int = 0) -> list:
    return [math.degrees(row[column]) for row in plan]


class PlanTest(unittest.TestCase):
    def setUp(self):
        self.angles = dict.fromkeys(range(1, 8), 0.0)      # the pose of the arm at the start, radians

    def test_the_wave_plays_from_the_pose_of_the_arm_and_goes_back_to_it(self):
        self.angles[4] = math.radians(10)
        # J4 turns 20 degrees in 1 s and stays there: the take ends away from its start
        moving, plan = sidecar.planned(self.angles, recording({4: lambda k: min(20.0, 0.4 * k)}, 100), 2)
        self.assertEqual(moving, [4])                       # the joints that stand still stay off
        angles = degrees(plan)
        self.assertEqual((round(angles[0], 6), round(max(angles), 6), round(angles[-1], 6)), (10.0, 30.0, 10.0))
        top = max(abs(b - a) for a, b in zip(angles, angles[1:])) * 50
        self.assertLessEqual(top, sidecar.RETURN_DEG_S + 1e-6)
        self.assertEqual(plan[:len(plan) // 2], plan[len(plan) // 2:])     # times = 2: the wave twice

    def test_a_wave_faster_than_the_top_speed_of_a_joint_is_refused(self):
        fast = recording({5: lambda k: 30.0 * math.sin(2 * math.pi * 2 * k / 50)}, 100)    # 2 swings per second
        with self.assertRaises(sidecar.Refusal) as refusal:
            sidecar.planned(self.angles, fast, 1)
        self.assertIn("J5", str(refusal.exception))

    def test_the_shoulder_stops_at_its_rest_end(self):
        self.angles[2] = math.radians(0.8)
        # J2 first goes 4 degrees toward its rest end, then rises 44 degrees
        rise = recording({2: lambda k: 0.04 * k if k < 100 else 4 - 0.22 * (k - 100)}, 300)
        moving, plan = sidecar.planned(self.angles, rise, 1)
        angles = degrees(plan)
        self.assertAlmostEqual(max(angles), sidecar.LIMITS_DEG[2][1])
        self.assertAlmostEqual(min(angles), 0.8 + 4 - 0.22 * 199)

    def test_an_mit_command_matches_the_frame_that_the_rig_sends(self):
        # J1 of the rig on can0 of the Halo: id 001, 7F 85 80 01 71 FF F8 00 (stiffness 45, damping 5, no speed)
        target = 25 * 0x7F85 / 65535 - 12.5
        self.assertEqual(sidecar.mit(1, target, 0.0, (12.5, 10.0, 28.0)).hex(" ").upper(), "7F 85 80 01 71 FF F8 00")


if __name__ == "__main__":
    unittest.main()
