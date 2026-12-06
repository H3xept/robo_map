import math
import queue
import threading
import time
import unittest
from unittest import mock

from robomap.devices import so101_sidecar as sidecar
from robomap.station import arm as arm_module
from robomap.station import motion, settings
from robomap.station import so101 as so101_module
from robomap.station.simulated.so101 import RANGES, REST_DEG

WAVE = motion.load("so101-wave", sidecar.JOINTS, "")


def radians(pose: dict) -> dict:
    return {joint: math.radians(angle) for joint, angle in pose.items()}


class PlanTest(unittest.TestCase):
    def test_a_wave_that_turns_a_joint_across_180_degrees_is_refused(self):
        frames = [[0, -100, 80, 60, angle, 0] for angle in (170, 175, 179.5, -179.5, -175)]
        with self.assertRaisesRegex(sidecar.Refusal, "J5 across"):
            sidecar.planned(radians(dict(zip(sidecar.JOINTS, frames[0]))), {"hz": sidecar.HZ, "frames": frames}, 1, RANGES)

    def test_a_joint_a_little_past_its_end_stop_starts_and_ends_at_the_end(self):
        start = REST_DEG | {4: 77.0}                            # the range of J4 ends at 76 degrees
        _, plan = sidecar.planned(radians(start), WAVE, 1, RANGES)
        self.assertAlmostEqual(math.degrees(plan[-1][3]), 76.0)
        self.assertLessEqual(max(math.degrees(row[3]) for row in plan), 76.0 + 1e-9)

    def test_a_joint_far_past_its_end_stop_is_refused(self):
        with self.assertRaisesRegex(sidecar.Refusal, "J4 is at 80 degrees"):
            sidecar.planned(radians(REST_DEG | {4: 80.0}), WAVE, 1, RANGES)


class SlowedTest(unittest.TestCase):
    @staticmethod
    def take(hz: float) -> list:
        """3 s of the wrist (J4) going from 0 up to 60 degrees and back, `hz` times per second."""
        return [[0, -100, 80, 30 - 30 * math.cos(2 * math.pi * hz * k / sidecar.HZ), 0, 0]
                for k in range(3 * sidecar.HZ + 1)]

    def plan(self, rows: list) -> list:
        return sidecar.planned(radians(dict(zip(sidecar.JOINTS, rows[0]))), {"hz": sidecar.HZ, "frames": rows}, 1,
                               RANGES)[1]

    def test_a_take_too_fast_for_the_arm_is_slowed_until_the_arm_program_takes_it(self):
        fast = self.take(1.5)                                    # J4 at 283 degrees per second; ends at rest at 60
        with self.assertRaisesRegex(sidecar.Refusal, "J4"):
            self.plan(fast)
        slow, factor = so101_module.slowed(fast)
        self.assertGreater(factor, 1.5)
        self.assertGreater(len(slow), 1.5 * len(fast))
        self.plan(slow)
        self.assertEqual((slow[0], slow[-1]), (fast[0], fast[-1]))

    def test_a_take_within_the_limits_stays_the_same(self):
        rows = self.take(0.2)
        self.assertEqual(so101_module.slowed(rows), (rows, 1.0))


class Servos:
    """Six STS3215 servos on a bus, as far as the arm program sees them before a motion: positions, the hidden count of
    turns, Phase bit 4, Lock and the operating mode. `clears`: a time in velocity mode clears the count."""

    def __init__(self, pose_deg: dict, turns: dict, clears: bool = True):
        self.position = {joint: sidecar.count_of(math.radians(angle)) for joint, angle in pose_deg.items()}
        self.turns, self.clears = dict.fromkeys(sidecar.JOINTS, 0) | turns, clears
        self.phase = {joint: 12 for joint in sidecar.JOINTS}
        self.lock = dict.fromkeys(sidecar.JOINTS, 0)            # as LeRobot leaves the servos with the motors off
        self.mode = dict.fromkeys(sidecar.JOINTS, 0)
        self.saved = []                                         # writes that would go to the EEPROM

    def read(self, address: int, size: int) -> dict:
        def data(joint: int) -> bytes:
            if address == sidecar.PRESENT:
                shown = self.position[joint] + (self.turns[joint] * sidecar.COUNTS if self.phase[joint] & 0x10 else 0)
                value = abs(shown) | (0x8000 if shown < 0 else 0)
                return (value.to_bytes(2, "little") + bytes(5) + bytes((30,)))[:size]
            table = {sidecar.TORQUE: {}, sidecar.PHASE: self.phase, sidecar.LOCK: self.lock, sidecar.MODE: self.mode}
            return bytes((table[address].get(joint, 0),))
        return {joint: (0, data(joint)) for joint in sidecar.JOINTS}

    def write(self, address: int, values: dict) -> None:
        for joint, data in values.items():
            if address in (sidecar.PHASE, sidecar.MODE) and not self.lock[joint]:
                self.saved.append((address, joint))
            if address == sidecar.LOCK:
                self.lock[joint] = data[0]
            elif address == sidecar.PHASE:
                self.phase[joint] = data[0]
            elif address == sidecar.MODE:
                self.mode[joint] = data[0]
                if data[0] == 1 and self.clears:
                    self.turns[joint] = 0


class FaultsTest(unittest.TestCase):
    """Readings of sensed() 20 ms apart, as during a motion: J6 reports the voltage fault bit in some of them."""

    @staticmethod
    def troubles(bits_of_j6: list) -> list:
        faults, troubles = sidecar.Faults(), []
        for step, bits in enumerate(bits_of_j6):
            seen = {joint: (0.0, 30, bits if joint == 6 else 0) for joint in sidecar.JOINTS}
            with mock.patch.object(sidecar.time, "monotonic", return_value=step * sidecar.STEP_S):
                troubles.append(faults(seen))
        return troubles

    def test_single_low_voltage_readings_are_no_trouble(self):
        self.assertEqual(self.troubles([0, 1, 0, 1, 1, 0, 1, 0]), [""] * 8)

    def test_a_voltage_fault_that_lasts_is_a_trouble(self):
        steps = round(sidecar.VOLTAGE_S / sidecar.STEP_S)
        troubles = self.troubles([1] * (steps + 1))
        self.assertEqual(troubles[:steps], [""] * steps)
        self.assertEqual(troubles[steps], "J6 reports a fault: voltage")

    def test_an_overload_is_a_trouble_at_once(self):
        self.assertEqual(self.troubles([0x20 | 0x01]), ["J6 reports a fault: overload"])


class HiddenTurnTest(unittest.TestCase):
    POSE = REST_DEG | {5: 168.0}

    def check(self, servos: Servos) -> list:
        with mock.patch.object(sidecar.time, "sleep"):
            return sidecar.checked(servos, RANGES, lambda angles: sidecar.planned(angles, WAVE, 1, RANGES),
                                   sidecar.Faults())[0]

    def assert_left_as_found(self, servos: Servos) -> None:
        self.assertEqual(servos.saved, [])
        self.assertEqual((servos.lock, servos.mode), (dict.fromkeys(sidecar.JOINTS, 0), dict.fromkeys(sidecar.JOINTS, 0)))
        self.assertEqual(servos.phase, {joint: 12 for joint in sidecar.JOINTS})

    def test_a_hidden_turn_is_cleared_before_the_motors_go_on(self):
        servos = Servos(self.POSE, {5: -1})
        plan = self.check(servos)
        self.assertEqual(servos.turns[5], 0)
        self.assertAlmostEqual(math.degrees(plan[-1][4]), 168.0, delta=0.1)
        self.assert_left_as_found(servos)

    def test_a_turn_that_stays_refuses_the_wave(self):
        servos = Servos(self.POSE, {5: 1}, clears=False)
        with self.assertRaisesRegex(sidecar.Refusal, "J5 count a turn"):
            self.check(servos)
        self.assert_left_as_found(servos)

    def test_servos_without_a_turn_keep_their_mode(self):
        servos = Servos(self.POSE, {})
        self.check(servos)
        self.assertEqual(servos.mode, dict.fromkeys(sidecar.JOINTS, 0))
        self.assert_left_as_found(servos)


class SimulatedSo101Test(unittest.TestCase):
    """The station side of the SO-101 (So101 and watch()) with the simulated arm program at the other end."""

    def setUp(self):
        self.arm = so101_module.So101(settings.So101(port="/dev/cu.usbmodem1", simulated=True))
        self.lock, self.reports = threading.Lock(), queue.Queue()
        patcher = mock.patch.object(so101_module, "SIMULATOR", so101_module.SIMULATOR + ["--speed", "20"])
        patcher.start()
        self.addCleanup(patcher.stop)
        watcher = threading.Thread(target=arm_module.watch, args=(self.arm, self.lock, self.hear))
        watcher.start()
        self.addCleanup(watcher.join, 5)
        self.addCleanup(self.arm.close)
        self.assertIn("joints", self.next_report())

    def hear(self, arm, report: dict) -> None:
        with self.lock:
            arm.hear(report)
        self.reports.put(report)

    def next_report(self) -> dict:
        deadline = time.monotonic() + 5
        while time.monotonic() < deadline:
            with self.lock:
                self.arm.tick()
            try:
                return self.reports.get(timeout=0.05)
            except queue.Empty:
                pass
        self.fail("the simulated SO-101 sent no report")

    def motions(self) -> list:
        seen = []
        while not seen or seen[-1] == "started":
            report = self.next_report()
            if "motion" in report:
                seen.append(report["motion"])
        return seen

    def test_the_recorded_wave_plays_and_the_arm_ends_at_its_start_pose(self):
        before = [joint["angle_deg"] for joint in self.arm.joints]
        with self.lock:
            self.arm.wave(1)
        self.assertEqual(self.motions(), ["started", "done"])
        self.assertIn("joints", self.next_report())
        self.assertEqual([joint["angle_deg"] for joint in self.arm.joints], before)

    def test_four_waves_are_refused(self):
        with self.lock:
            self.arm.wave(4)
        self.assertEqual(self.motions(), ["refused"])


if __name__ == "__main__":
    unittest.main()
