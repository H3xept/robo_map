import queue
import threading
import time
import unittest
from unittest import mock

from robomap.station import arm as arm_module
from robomap.station import settings
from robomap.station.arm import Arm


class SimulatedArmTest(unittest.TestCase):
    """The station side of the arm (Arm and watch()) with the simulated arm program at the other end of the link."""

    def start(self, speed: float = 20) -> None:
        """Start watch() with a simulator that plays the motions `speed` times faster, and wait for the first report."""
        self.arm, self.lock, self.reports = Arm(settings.Arm(host="", simulated=True)), threading.Lock(), queue.Queue()
        patcher = mock.patch.object(arm_module, "SIMULATOR", arm_module.SIMULATOR + ["--speed", str(speed)])
        patcher.start()
        self.addCleanup(patcher.stop)
        self.watcher = threading.Thread(target=arm_module.watch, args=(self.arm, self.lock, self.hear))
        self.watcher.start()
        self.addCleanup(self.watcher.join, 5)
        self.addCleanup(self.arm.close)
        self.assertIn("joints", self.next_report())
        self.assertEqual(self.arm.link(), "ok")

    def hear(self, arm: Arm, report: dict) -> None:
        with self.lock:
            arm.hear(report)
        self.reports.put(report)

    def next_report(self, ping: bool = True) -> dict:
        deadline = time.monotonic() + 5
        while time.monotonic() < deadline:
            if ping:
                with self.lock:
                    self.arm.tick()
            try:
                return self.reports.get(timeout=0.05)
            except queue.Empty:
                pass
        self.fail("the simulated arm sent no report")

    def motion(self, ping: bool = True) -> tuple[list, dict, list]:
        """The motion reports and the joint reports up to the end of the motion."""
        motions, joints = [], []
        while not motions or motions[-1] == "started":
            report = self.next_report(ping)
            if "motion" in report:
                motions.append(report["motion"])
                ended = report
            elif "joints" in report and motions:
                joints.append(report["joints"])
        return motions, ended, joints

    def test_a_wave_moves_its_joints_and_ends_done_at_the_start_pose(self):
        self.start()
        before = [joint["angle_deg"] for joint in self.arm.joints]
        with self.lock:
            self.arm.wave(1)
        motions, ended, joints = self.motion()
        self.assertEqual(motions, ["started", "done"])
        self.assertTrue(any(joint["state"] == "enabled" for report in joints for joint in report))
        self.assertTrue(any(joint["angle_deg"] != angle for report in joints for joint, angle in zip(report, before)))
        self.assertIn("joints", self.next_report())
        self.assertEqual([joint["angle_deg"] for joint in self.arm.joints], before)
        self.assertEqual({joint["state"] for joint in self.arm.joints}, {"disabled"})

    def test_a_graph_that_the_station_planned_is_drawn(self):
        self.start()
        drawing = self.arm.plan("x**2", -2, 2)
        self.assertGreater(self.arm.check(drawing), 10)        # from the rest pose of the simulator
        with self.lock:
            self.arm.draw(drawing)
        self.assertEqual(self.motion()[0], ["started", "done"])

    def test_stop_takes_the_arm_back_and_ends_the_wave_stopped(self):
        self.start()
        with self.lock:
            self.arm.wave(1)
        self.assertEqual(self.next_report().get("motion"), "started")
        self.next_report()
        with self.lock:
            self.arm.halt()
        motions, ended, _ = self.motion()
        self.assertEqual(motions[-1], "stopped")
        self.assertEqual(self.arm.hear(ended), ("stopped", ""))

    def test_a_wave_that_the_real_arm_refuses_is_refused(self):
        self.start()
        with self.lock:
            self.arm.wave(4)
        motions, ended, _ = self.motion()
        self.assertEqual(motions, ["refused"])
        self.assertEqual(self.arm.hear(ended), ("failed", "the arm program plays the wave 1 to 3 times"))

    def test_a_silent_station_ends_the_wave_failed(self):
        self.start(speed=5)                                     # the wave lasts longer than the silence
        with self.lock:
            self.arm.wave(1)
        motions, ended, _ = self.motion(ping=False)
        self.assertEqual(motions, ["started", "failed"])
        self.assertIn("silent", ended["why"])

    def test_close_ends_the_simulator_and_the_watch(self):
        self.start()
        simulator = self.arm.process
        self.arm.close()
        self.watcher.join(2)
        self.assertFalse(self.watcher.is_alive())
        self.assertIsNotNone(simulator.poll())
        self.assertIsNone(self.arm.pipe)

    def test_close_right_after_the_start_of_watch_ends_it(self):
        arm = Arm(settings.Arm(host="", simulated=True))
        watcher = threading.Thread(target=arm_module.watch, args=(arm, threading.Lock(), lambda arm, report: None))
        watcher.start()
        arm.close()
        watcher.join(2)
        self.assertFalse(watcher.is_alive())
        self.assertTrue(arm.process is None or arm.process.poll() is not None)


if __name__ == "__main__":
    unittest.main()
