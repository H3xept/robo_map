"""Fleet tools on the paired control link of the lamp: lamp_move, and IMU mode (the voice stick aims the head).
No device access, no lampOS install."""
import asyncio
import threading
import unittest
from datetime import datetime, timezone

from robomap.station.agent_tools import Fleet, Refused
from robomap.station.lamp_control import Controller, Service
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
        self.moving = threading.Event()           # a move reached the lamp
        self.end_move = threading.Event()         # the lamp ends the move: set, it ends at once
        self.end_move.set()
        self.move_answer = {'how': 'finished', 'why': 'done'}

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

    async def move(self, frames, step_ms, *, wait=False):
        self.requests.append(('move', {'frames': frames, 'step_ms': step_ms, 'wait': wait}))
        if 'move' in self.failures:
            raise self.failures['move']
        self.moving.set()
        while not self.end_move.is_set():
            await asyncio.sleep(.005)
        return self.move_answer

    async def stop(self):
        # lamp-control's stop ends this client's own move at once.
        self.requests.append(('stop', {}))
        self.move_answer = {'how': 'cut_short', 'why': 'stop'}
        self.end_move.set()
        return {'ok': True}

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


FRAMES = [[0] * 5] * 3                     # 100 ms at the 50 ms step: the test waits little
PLAIN_ANSWER = {'ok': True}               # the reply of a lamp that does not report the end of a move


class LampFleet(unittest.TestCase):
    def setUp(self):
        self.clock = Clock()
        self.sdk = SDK()
        self.poses = []
        config = Config(control=True)
        self.robot = Lamp(config, imu=True, control=Service(config, controller=Controller(
            config, clock=self.clock, connect=self.sdk.connect, frames=self.frames)))
        self.addCleanup(self.robot.close)
        self.bridge = Bridge()
        self.robot.attach(self.bridge)
        self.fleet = Fleet(Tracker(), [self.robot], monotonic=self.clock)

    def frames(self, poses, hold_ms):
        """The SDK's poses_to_frames: it refuses a pose with yaw 29 or more, as the body's move check would."""
        self.poses.append((poses, hold_ms))
        if any(abs(pose['yaw']) >= 29 for pose in poses):
            raise ValueError('pose 1: yaw is farther than a move may take it')
        return FRAMES

    def call(self, tool, **args):
        return self.fleet.call(tool, {'robot': 'lamp', **args})

    def start_move(self, **args):
        """lamp_move on its own thread, as the MCP server calls it; returns once the move reached the lamp."""
        self.sdk.end_move.clear()
        result = {}

        def run():
            try:
                result['answer'] = self.call('lamp_move', **args)
            except Refused as refusal:
                result['refused'] = str(refusal)

        thread = threading.Thread(target=run)
        thread.start()
        self.addCleanup(thread.join, 2)
        self.addCleanup(self.sdk.end_move.set)
        self.assertTrue(self.sdk.moving.wait(2))
        return thread, result


class LampMoveTest(LampFleet):
    def test_move_plays_the_poses_under_its_own_lease_and_answers_how_it_ended(self):
        answer = self.call('lamp_move', poses=[{'yaw_deg': -20}, {'pitch_deg': 10.5}], hold_s=.25)
        self.assertEqual(answer['how'], 'finished')
        self.assertEqual(self.poses, [([{'yaw': -20., 'pitch': 0.}, {'yaw': 0., 'pitch': 10.5}], 250)])
        self.assertEqual(self.sdk.operations(), ['lease.take', 'move', 'lease.release'])
        take = self.sdk.requests[0][1]
        self.assertEqual((take['parts'], take['for_ms']), (['body'], 100 + 2000))
        self.assertEqual(self.sdk.requests[1][1], {'frames': FRAMES, 'step_ms': 50, 'wait': True})
        self.assertEqual(self.sdk.requests[2][1], {'lease': 'l_81'})
        self.call('lamp_gesture', gesture='nod')                # the body is free again
        self.assertEqual(self.bridge.gestures, ['nod'])

    def test_a_lamp_without_motion_done_gets_the_length_of_the_move(self):
        self.sdk.move_answer = PLAIN_ANSWER
        answer = self.call('lamp_move', poses=[{'yaw_deg': 5}])
        self.assertEqual((answer['how'], answer['seconds']), ('finished', .1))
        self.assertEqual(self.sdk.operations(), ['lease.take', 'move', 'lease.release'])

    def test_stop_ends_a_playing_move_at_once_and_refuses_the_next(self):
        thread, result = self.start_move(poses=[{'yaw_deg': 20}])
        self.fleet.press_stop()
        thread.join(2)
        self.assertEqual(result['answer']['how'], 'cut_short')
        self.assertTrue(self.sdk.closed.wait(2))
        self.assertEqual(self.sdk.operations(), ['lease.take', 'move', 'stop', 'lease.release'])
        with self.assertRaisesRegex(Refused, 'STOP'):
            self.call('lamp_move', poses=[{'yaw_deg': 20}])
        self.assertEqual(self.sdk.operations().count('move'), 1)

    def test_a_playing_move_holds_the_body_against_gestures_imu_mode_and_another_move(self):
        thread, result = self.start_move(poses=[{'pitch_deg': -10}])
        with self.assertRaisesRegex(Refused, 'plays a lamp_move'):
            self.call('lamp_gesture', gesture='nod')
        with self.assertRaisesRegex(Refused, 'plays a lamp_move'):
            self.call('imu_mode', enabled=True)
        with self.assertRaisesRegex(Refused, 'plays a lamp_move'):
            self.call('lamp_move', poses=[{'yaw_deg': 5}])
        self.sdk.end_move.set()
        thread.join(2)
        self.assertEqual(result['answer']['how'], 'finished')
        self.assertEqual(self.bridge.gestures, [])
        self.assertEqual(self.sdk.operations(), ['lease.take', 'move', 'lease.release'])

    def test_imu_mode_refuses_moves(self):
        self.call('imu_mode', enabled=True)
        with self.assertRaisesRegex(Refused, 'IMU mode holds the body'):
            self.call('lamp_move', poses=[{'yaw_deg': 5}])
        self.assertEqual(self.poses, [])

    def test_poses_outside_the_envelope_or_the_body_check_send_nothing(self):
        for poses, why in (([{'yaw_deg': 31}], 'yaw_deg must be a number from -30 to 30'),
                           ([{'pitch_deg': -16}], 'pitch_deg must be a number from -15 to 15'),
                           ([{'roll_deg': 5}], 'yaw_deg and pitch_deg only'),
                           ([{'yaw_deg': True}], 'yaw_deg must be a number'),
                           ([], '1 to 6 poses'), ([{'yaw_deg': 1}] * 7, '1 to 6 poses'),
                           ([{'yaw_deg': 29}], 'cannot make this move, nothing was sent')):
            with self.subTest(poses=poses), self.assertRaisesRegex(Refused, why):
                self.call('lamp_move', poses=poses)
        with self.assertRaisesRegex(Refused, 'hold_s'):
            self.call('lamp_move', poses=[{'yaw_deg': 5}], hold_s=2.5)
        self.assertEqual(self.sdk.requests, [])
        self.assertFalse(self.sdk.callbacks)                  # the control link never opened

    def test_a_failed_move_releases_the_own_lease_and_is_not_replayed(self):
        self.sdk.failures['move'] = TimeoutError('outcome unknown')
        with self.assertRaisesRegex(Refused, 'outcome unknown'):
            self.call('lamp_move', poses=[{'yaw_deg': 5}])
        self.assertTrue(self.sdk.closed.wait(2))
        self.assertEqual(self.sdk.operations(), ['lease.take', 'move', 'lease.release'])

    def test_lamp_move_needs_the_control_setting(self):
        self.assertTrue(parse('[lamp]\ncontrol = true').lamp.control)
        with self.assertRaises(SettingsError):              # the old setting name fails loudly
            parse('[lamp]\nimu = true')
        plain = Lamp(Config())
        fleet = Fleet(Tracker(), [plain])
        self.assertNotIn('lamp_move', plain.can)
        self.assertNotIn('lamp_move', [spec['name'] for spec in fleet.specs()])
        with self.assertRaisesRegex(Refused, r'\[lamp\] control'):
            fleet.lamp_move('lamp', [{'yaw_deg': 5}])


class LampImuModeTest(LampFleet):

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
        self.assertAlmostEqual(targets['yaw'], 20.8)           # the head turns right (yaw up), 4 degrees/s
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

    def test_imu_mode_needs_the_control_link_and_the_inbox(self):
        # Without an [inbox] token the stick cannot send its readings: __main__ passes imu=False.
        no_inbox = Lamp(Config(control=True), control=self.robot.control, imu=False)
        self.assertEqual([kind in no_inbox.can for kind in ('lamp_move', 'imu_mode')], [True, False])
        fleet = Fleet(Tracker(), [no_inbox])
        with self.assertRaisesRegex(Refused, r'\[inbox\] token'):
            fleet.imu_mode('lamp', True)
        plain = Lamp(Config())
        self.assertNotIn('imu_mode', plain.can)
        with self.assertRaisesRegex(Refused, r'\[lamp\] control'):
            Fleet(Tracker(), [plain]).imu_mode('lamp', True)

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
