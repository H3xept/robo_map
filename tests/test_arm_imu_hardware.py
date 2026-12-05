"""Exercise the real arm motor loop with a deterministic CAN transport and clock."""
import json
import math
import os
import struct
import threading
import time
import unittest
from collections import deque
from types import SimpleNamespace
from unittest.mock import patch

from robomap.devices import arm_sidecar as s
from robomap.station.arm import Arm
from robomap.station.settings import Arm as ArmConfig

SESSION = '0123456789abcdef0123456789abcdef'


class CanError(Exception):
    pass


class Clock:
    def __init__(self):
        self.now = 0.0

    def monotonic(self):
        return self.now

    def sleep(self, seconds):
        self.now += max(seconds, .000001)


class Bus:
    def __init__(self, degrees):
        self.angles = {j: math.radians(degrees[j - 1]) for j in range(1, 8)}
        self.enabled = set()
        self.activated = []
        self.targets = []
        self.modes = dict.fromkeys(range(1, 8), s.POSITION_SPEED)
        self.watchdogs = dict.fromkeys(range(1, 8), 0)
        self.fault_after = None

    def feedback(self, joint, state=None):
        actual = int(joint in self.enabled)
        if state is not None and actual != state:
            raise CanError('motor state mismatch')
        return struct.pack('<BfBBB', (actual << 4) | joint, self.angles[joint], 0, 25, 25)

    def register(self, joint, rid, _kind):
        return self.modes[joint] if rid == 10 else self.watchdogs[joint]

    def watchdog(self, joint, value):
        self.watchdogs[joint] = value

    def send(self, joint, data):
        if joint == 0x7ff:
            j, _, _, rid, value = struct.unpack('<BBBBI', data)
            if rid == 10:
                self.modes[j] = value
            return
        target = int.from_bytes(data[:2], 'big') / 65535 * 25 - 12.5
        self.targets.append((joint, target))
        if joint in self.enabled:
            if self.fault_after is not None and len(self.targets) >= self.fault_after:
                raise CanError('injected CAN failure')
            self.angles[joint] = target

    def system(self, joint, command):
        if command == 0xfc:
            self.enabled.add(joint)
            self.activated.append(joint)
        elif command == 0xfd:
            self.enabled.discard(joint)

    def drive_reply(self, joint, state):
        return self.feedback(joint, state)


class Inbox:
    def __init__(self, clock, events=()):
        self.clock, self.events = clock, deque(events)
        self.heard = clock.now

    def read(self, _wait):
        if not self.events or self.events[0][0] > self.clock.now + 1e-9:
            return []
        _, command = self.events.popleft()
        self.heard = self.clock.now
        if command is None:
            raise EOFError
        return [command]


def order(action, ident=1, **fields):
    return {'do': 'imu', 'action': action, 'session': SESSION, 'id': ident, **fields}


class HardwareImuTest(unittest.TestCase):
    def setUp(self):
        self.clock = Clock()
        self.reports = []
        self.bus = Bus([17, -60, -60, 0, 0, 0, 0])
        self.origin = self.bus.angles.copy()
        self.ranges = dict.fromkeys(range(1, 8), (12.5, 30.0, 28.0))
        vendor = SimpleNamespace(JOINTS=tuple(range(1, 8)), CanError=CanError,
                                 STATE={0: 'disabled', 1: 'enabled'},
                                 position=lambda data, _scale: struct.unpack_from('<f', data, 1)[0])
        for target, name, value in ((s, 'rebot', vendor), (s, 'closing', False),
                                    (s, 'emit', lambda **data: self.reports.append(data)),
                                    (s, 'drain', lambda _bus: None),
                                    (s, 'drive_replies', lambda bus, joints: {j: bus.feedback(j) for j in joints}),
                                    (s.time, 'monotonic', self.clock.monotonic),
                                    (s.time, 'sleep', self.clock.sleep)):
            manager = patch.object(target, name, value)
            manager.start()
            self.addCleanup(manager.stop)
        self.mode = s.ImuMotion()
        self.mode.handle(self.bus, Inbox(self.clock), self.ranges, order('enable'))
        self.assertTrue(self.mode.enabled)

    def events(self, end='disable', seconds=1.4, yaw=20, pitch=10):
        events = [(self.clock.now + .1 + .2 * k,
                   order('sample', 10 + k, yaw_deg=yaw, pitch_deg=pitch))
                  for k in range(math.ceil(seconds / .2))]
        if end is not None:
            events.append((self.clock.now + seconds + .15, order(end, 99)))
        return sorted(events, key=lambda item: item[0])

    def engage(self, events):
        self.mode.handle(self.bus, Inbox(self.clock, events), self.ranges, order('engage', 2))

    def assert_restored(self):
        self.assertTrue(self.mode.restored, self.mode.problem)
        for joint in range(1, 8):
            self.assertAlmostEqual(math.degrees(self.bus.angles[joint]), math.degrees(self.origin[joint]), delta=.04)
        self.assertEqual(set(self.bus.activated), {1, 3})
        self.assertEqual({joint for joint, _ in self.bus.targets}, {1, 3})
        self.assertFalse(self.bus.enabled)
        self.assertEqual(set(self.bus.modes.values()), {s.POSITION_SPEED})
        self.assertEqual(set(self.bus.watchdogs.values()), {0})

    def test_disable_returns_nonzero_enable_pose_and_never_targets_other_joints(self):
        self.engage(self.events())
        self.assert_restored()
        self.assertFalse(self.mode.enabled)
        self.assertGreater(max(q for j, q in self.bus.targets if j == 1), self.origin[1] + math.radians(1))
        self.assertLess(min(q for j, q in self.bus.targets if j == 3), self.origin[3] - math.radians(1))
        returning = [r['imu'] for r in self.reports if r.get('imu_id') == 99]
        self.assertEqual(returning[0]['state'], 'returning')
        self.assertFalse(returning[0]['restored'])
        self.assertEqual(self.reports[-2]['imu']['state'], 'disabled')

    def test_clutch_release_restores_but_does_not_recapture_origin_on_next_clutch(self):
        self.engage(self.events(end='release'))
        self.assert_restored()
        self.assertTrue(self.mode.enabled)
        self.engage(self.events(yaw=-20, pitch=-10))
        self.assert_restored()
        self.assertFalse(self.mode.enabled)
        self.assertAlmostEqual(self.mode.describe()['origin_deg'][0], 17, places=4)

    def test_station_pings_do_not_keep_stale_imu_input_alive(self):
        events = [(self.clock.now + .1, order('sample', 3, yaw_deg=20, pitch_deg=10))]
        events.extend((self.clock.now + .2 + .1 * k, {'do': 'ping'}) for k in range(12))
        self.engage(events)
        self.assert_restored()
        self.assertFalse(self.mode.enabled)
        self.assertIn('input expired', self.mode.problem)

    def test_ssh_disconnect_returns_original_pose_before_process_exits(self):
        events = self.events(end=None, seconds=.4)
        events.append((self.clock.now + .5, None))
        with self.assertRaises(EOFError):
            self.engage(events)
        self.assert_restored()
        self.assertFalse(self.mode.enabled)

    def test_old_session_cannot_move_or_renew_current_session(self):
        stale = [(self.clock.now + .1 + .1 * k,
                  {**order('sample', 10 + k, yaw_deg=30, pitch_deg=15), 'session': 'f' * 32})
                 for k in range(8)]
        self.engage(stale)
        self.assert_restored()
        self.assertTrue(all(abs(q - self.origin[j]) < math.radians(.04) for j, q in self.bus.targets))
        self.assertIn('input expired', self.mode.problem)

    def test_motor_fault_does_not_claim_return_to_origin(self):
        self.bus.fault_after = 40
        self.engage(self.events())
        self.assertEqual(self.mode.state, 'fault')
        self.assertFalse(self.mode.restored)
        self.assertFalse(self.bus.enabled)
        self.assertEqual(set(self.bus.activated), {1, 3})

    def test_original_joint_limits_remain_authoritative(self):
        self.bus.angles.update({1: math.radians(139), 2: 0., 3: math.radians(-1)})
        self.origin = self.bus.angles.copy()
        self.mode = s.ImuMotion()
        self.mode.handle(self.bus, Inbox(self.clock), self.ranges, order('enable'))
        self.engage(self.events(seconds=2, yaw=30, pitch=-15))
        self.assert_restored()
        for joint, target in self.bus.targets:
            low, high = s.LIMITS_DEG[joint]
            self.assertGreaterEqual(math.degrees(target), low - .04)
            self.assertLessEqual(math.degrees(target), high + .04)

    def test_safe_disable_after_stop_is_idempotent_without_motor_activation(self):
        self.mode.stop('STOP')
        self.mode.handle(self.bus, Inbox(self.clock), self.ranges, order('disable', 4))
        self.assertTrue(self.reports[-1]['imu_ok'])
        self.assertFalse(self.bus.activated)
        self.assertFalse(self.mode.enabled)

    def test_unsafe_start_is_refused_before_any_motor_is_enabled(self):
        self.bus.angles.update({2: math.radians(-90), 3: 0.})
        mode = s.ImuMotion()
        mode.handle(self.bus, Inbox(self.clock), self.ranges, order('enable'))
        self.assertFalse(mode.enabled)
        self.assertFalse(self.reports[-1]['imu_ok'])
        self.assertFalse(self.bus.activated)


class TransportTest(unittest.TestCase):
    def setUp(self):
        self.arm = Arm(ArmConfig(host='not-used'))
        self.read_fd, self.write_fd = os.pipe()
        os.set_blocking(self.read_fd, False)
        os.set_blocking(self.write_fd, False)
        self.arm.pipe = self.write_fd
        self.arm.heard = time.monotonic()
        self.addCleanup(os.close, self.read_fd)
        self.addCleanup(os.close, self.write_fd)

    def test_pre_stop_admission_cannot_enable_motors_after_stop(self):
        epoch = self.arm.imu_epoch
        self.arm.halt()
        with self.assertRaisesRegex(OSError, 'admission expired'):
            self.arm.imu_command('enable', expected_epoch=epoch)
        packets = [json.loads(line) for line in os.read(self.read_fd, 4096).splitlines()]
        self.assertEqual(packets, [{'do': 'stop'}])

    def test_correlated_hardware_reply_supplies_origin_and_halt_keeps_safe_exit_session(self):
        answer = []
        failed = []
        def enable():
            try:
                answer.append(self.arm.imu_command('enable', expected_epoch=self.arm.imu_epoch))
            except Exception as error:
                failed.append(error)
        thread = threading.Thread(target=enable)
        thread.start()
        deadline = time.monotonic() + 1
        command = None
        while time.monotonic() < deadline:
            try:
                command = json.loads(os.read(self.read_fd, 4096))
                break
            except BlockingIOError:
                time.sleep(.001)
        self.assertIsNotNone(command)
        state = {'enabled': True, 'state': 'ready', 'origin_deg': [17, -60, -60, 0, 0, 0],
                 'controlled_joints': [1, 3], 'restored': True, 'problem': None}
        self.arm.hear({'imu': state, 'imu_id': command['id'], 'imu_ok': True})
        thread.join(1)
        self.assertFalse(thread.is_alive())
        self.assertFalse(failed)
        self.assertEqual(answer[0]['origin_deg'], state['origin_deg'])
        self.arm.halt()
        self.assertEqual(self.arm._imu_session, command['session'])
        with self.assertRaisesRegex(ValueError, 'disable IMU'):
            self.arm.wave(1)


if __name__ == '__main__':
    unittest.main()
