"""Fleet IMU mode with the lamp: the voice stick aims the lamp head through a paired body lease. No device access."""
import threading
import unittest
from datetime import datetime, timezone

from robomap.station.agent_tools import Fleet, Refused
from robomap.station.lamp_imu import Controller, Service
from robomap.station.lampos import Lamp
from robomap.station.settings import Lamp as Config, SettingsError, parse
from robomap.station.tracker import Tracker
from tests.test_polybot_station import PolybotDouble


class Clock:
    def __init__(self):
        self.now = 100.

    def __call__(self):
        return self.now

    def advance(self, seconds):
        self.now += seconds


class SDK:
    def __init__(self):
        self.requests = []
        self.callbacks = {}
        self.failures = {}
        self.connect_failure = None
        self.closed = threading.Event()

    async def connect(self, config):
        if self.connect_failure:
            raise self.connect_failure
        return self

    async def on(self, name, callback):
        self.callbacks[name] = callback
        if name == 'body.state':
            self.emit_body()

    def emit_body(self):
        if 'body.state' in self.callbacks:
            self.callbacks['body.state']({'at': datetime.now(timezone.utc).isoformat(),
                                          'joints': {'yaw': {'deg': 20.}, 'pitch': {'deg': 10.}}})

    async def body_info(self):
        return {'known': True}

    async def request(self, op, **fields):
        self.requests.append((op, fields))
        if op in self.failures:
            raise self.failures[op]
        return {'lease': 'l_81'} if op == 'lease.take' else {'ok': True}

    async def close(self):
        self.closed.set()

    def operations(self):
        return [op for op, _ in self.requests]


class Bridge:
    closed = False

    def __init__(self):
        self.gestures = []

    def gesture(self, name, **options):
        self.gestures.append(name)
        return {'sent': True}

    def close(self):
        pass


class LampImuModeTest(unittest.TestCase):
    def setUp(self):
        self.clock = Clock()
        self.sdk = SDK()
        config = Config(imu=True)
        self.robot = Lamp(config, imu=Service(config, controller=Controller(config, clock=self.clock,
                                                                            connect=self.sdk.connect)))
        self.addCleanup(self.robot.close)
        self.bridge = Bridge()
        self.robot.attach(self.bridge)
        self.fleet = Fleet(Tracker(), [self.robot], monotonic=self.clock)

    def call(self, tool, **args):
        return self.fleet.call(tool, {'robot': 'lamp', **args})

    def stick(self, yaw_deg, pitch_deg=0., zero=False, seconds=.21):
        """One stick reading, then the IMU loop sends the aim that is due."""
        self.clock.advance(seconds)
        self.sdk.emit_body()
        answer = self.fleet.stick_reading({'yaw_deg': yaw_deg, 'pitch_deg': pitch_deg, 'zero': zero})
        self.fleet.imu_tick()
        return answer

    def test_stick_aims_the_lamp_head_through_its_own_lease(self):
        self.assertTrue(self.call('imu_mode', enabled=True)['imu_mode'])
        self.assertEqual(self.sdk.requests, [])               # connecting takes no lease and sends no motion
        answer = self.stick(0., zero=True)
        self.assertEqual(answer, {'imu_mode': True, 'robot': 'lamp', 'pan': 0, 'tilt': 0})
        self.assertEqual(self.sdk.operations(), ['lease.take'])
        self.stick(-20.)                                       # the stick turns 20 degrees to the right
        self.assertEqual(self.sdk.operations(), ['lease.take', 'lease.renew', 'joints'])
        targets = self.sdk.requests[-1][1]['targets']
        self.assertAlmostEqual(targets['yaw'], 19.2)           # the head turns right (yaw down), 4 degrees/s
        self.assertAlmostEqual(targets['pitch'], 10.)

    def test_imu_mode_off_releases_the_lease_and_frees_the_lamp_for_gestures(self):
        self.call('imu_mode', enabled=True)
        self.stick(0., zero=True)
        with self.assertRaisesRegex(Refused, 'IMU mode holds the body'):
            self.call('lamp_gesture', gesture='nod')
        self.assertEqual(self.bridge.gestures, [])
        self.assertFalse(self.call('imu_mode', enabled=False)['imu_mode'])
        self.assertTrue(self.sdk.closed.wait(2))
        self.assertEqual(self.sdk.requests[-1], ('lease.release', {'lease': 'l_81'}))
        self.call('lamp_gesture', gesture='nod')
        self.assertEqual(self.bridge.gestures, ['nod'])
        self.assertEqual(self.stick(-20.), {'imu_mode': False})
        self.assertNotIn('joints', self.sdk.operations())

    def test_stop_releases_the_lease_and_ends_imu_mode(self):
        self.call('imu_mode', enabled=True)
        self.stick(0., zero=True)
        self.fleet.press_stop()
        self.assertTrue(self.sdk.closed.wait(2))
        self.assertEqual(self.sdk.operations(), ['lease.take', 'lease.release'])
        self.assertEqual(self.stick(-20.), {'imu_mode': False})
        with self.assertRaisesRegex(Refused, 'STOP'):
            self.call('imu_mode', enabled=True)
        self.assertEqual(self.sdk.operations(), ['lease.take', 'lease.release'])

    def test_a_lamp_refusal_turns_imu_mode_off_without_retry(self):
        self.sdk.failures['lease.take'] = RuntimeError('busy: another operator owns body')
        self.call('imu_mode', enabled=True)
        self.stick(0., zero=True)
        self.assertEqual(self.stick(-20.), {'imu_mode': False})
        self.assertEqual(self.sdk.operations(), ['lease.take'])
        self.assertIn('busy: another operator owns body', repr(self.fleet.journal.events()))

    def test_unpaired_lamp_refuses_imu_mode(self):
        self.sdk.connect_failure = RuntimeError('unpaired: need one matching owner pairing with body grant')
        with self.assertRaisesRegex(Refused, 'unpaired'):
            self.call('imu_mode', enabled=True)
        self.assertEqual(self.stick(0., zero=True), {'imu_mode': False})
        self.assertEqual(self.sdk.requests, [])

    def test_imu_mode_needs_the_lamp_imu_setting_and_an_inbox_token(self):
        with self.assertRaises(SettingsError):
            parse('[lamp]\nimu = true')
        self.assertTrue(parse('[inbox]\ntoken = "t"\n[lamp]\nimu = true').lamp.imu)
        plain = Lamp(Config())
        fleet = Fleet(Tracker(), [plain])
        self.assertNotIn('imu_mode', plain.can)
        with self.assertRaisesRegex(Refused, r'\[lamp\] imu'):
            fleet.imu_mode('lamp', True)

    def test_imu_mode_steers_one_robot_at_a_time(self):
        polybot = PolybotDouble()
        fleet = Fleet(Tracker(), [polybot, self.robot], monotonic=self.clock)
        fleet.call('imu_mode', {'robot': 'polybot', 'enabled': True})
        with self.assertRaisesRegex(Refused, 'IMU mode steers polybot'):
            fleet.call('imu_mode', {'robot': 'lamp', 'enabled': True})
        self.assertFalse(self.sdk.callbacks)                  # the lamp link never opened
        fleet.call('imu_mode', {'robot': 'polybot', 'enabled': False})
        self.assertTrue(fleet.call('imu_mode', {'robot': 'lamp', 'enabled': True})['imu_mode'])
        self.clock.advance(.21)
        self.sdk.emit_body()
        self.assertEqual(fleet.stick_reading({'yaw_deg': 0., 'pitch_deg': 0., 'zero': True})['robot'], 'lamp')


if __name__ == '__main__':
    unittest.main()
