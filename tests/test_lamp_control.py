"""Offline lamp-control consumer regressions for IMU mode; no lampOS install or device access."""
import asyncio
from copy import deepcopy
from datetime import datetime, timedelta, timezone
from types import SimpleNamespace
import unittest

from robomap.station.lamp_control import Controller

# Stick aims (stick_imu.py): pan + is right, tilt + is down. Lamp yaw + is right, pitch + is up (control.md).
# Full left and full up: lamp yaw -10, pitch +5.
LEFT_UP = {'pan': -1000, 'tilt': -1000}
LEFT_DOWN = {'pan': -1000, 'tilt': 1000}


class Clock:
    def __init__(self):
        self.now = 10.

    def __call__(self):
        return self.now

    def advance(self, seconds):
        self.now += seconds


class SDK:
    """The injected async SDK surface, with live callbacks rather than kept state."""
    def __init__(self, clock):
        self.clock = clock
        self.callbacks = {}
        self.requests = []
        self.info = {'known': True, 'joints': {'yaw': {}, 'pitch': {}}}
        self.pose = {'yaw': 24., 'pitch': -12.}
        self.lease = 'l_81'
        self.failures = {}
        self.gates = {}
        self.after_request = {}
        self.subscription_delay = 0.
        self.closed = asyncio.Event()
        self.info_reads = 0

    async def on(self, name, callback):
        self.callbacks[name] = callback
        if name == 'body.state':
            # Real SDK subscriptions can deliver before on() has returned.
            self.emit_body()
            self.clock.advance(self.subscription_delay)

    def emit_body(self, **pose):
        self.pose.update(pose)
        self.callbacks['body.state']({
            'at': datetime.now(timezone.utc).isoformat(),
            'joints': {axis: {'deg': value} for axis, value in self.pose.items()}})

    def emit_lease(self, state, *, lease=None):
        self.callbacks['lease']({'lease': self.lease if lease is None else lease,
                                 'state': state, 'why': 'conversation'})

    async def body_info(self):
        self.info_reads += 1
        return deepcopy(self.info)

    async def request(self, op, **fields):
        self.requests.append((self.clock(), op, deepcopy(fields)))
        if op in self.gates:
            entered, proceed = self.gates[op]
            entered.set()
            await proceed.wait()
        if op in self.failures:
            raise self.failures[op]
        if op in self.after_request:
            self.after_request[op]()
        if op == 'lease.take':
            return {'lease': self.lease}
        if op in {'lease.renew', 'lease.release', 'joints'}:
            return {'ok': True}
        raise AssertionError('unexpected SDK request: ' + op)

    async def close(self):
        self.closed.set()

    def calls(self, op):
        return [fields for _, name, fields in self.requests if name == op]

    def operations(self):
        return [name for _, name, _ in self.requests]


class Connector:
    def __init__(self, sdk):
        self.sdk = sdk
        self.configs = []
        self.failure = None

    async def __call__(self, config):
        self.configs.append(config)
        if self.failure:
            raise self.failure
        return self.sdk


class LampImuTest(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        self.clock = Clock()
        self.sdk = SDK(self.clock)
        self.connector = Connector(self.sdk)
        self.config = SimpleNamespace(name='desk-lamp', host='lamp-340d.local', pairing='paired-lamp', simulated=False)
        self.control = self.controller()

    def controller(self):
        control = Controller(self.config, clock=self.clock, connect=self.connector)
        self.addAsyncCleanup(control.stop)
        return control

    async def take(self, control=None):
        """Start the link, then the first aim takes the lease."""
        control = control or self.control
        await control.start()
        return await control.aim(0, 0)

    async def fresh_aim(self, aim=LEFT_DOWN, *, seconds=.21, control=None):
        self.clock.advance(seconds)
        self.sdk.emit_body()
        return await (control or self.control).aim(aim['pan'], aim['tilt'])

    def assert_own_release_only(self):
        self.assertEqual(self.sdk.calls('lease.release'), [{'lease': self.sdk.lease}])
        self.assertNotIn('stop', self.sdk.operations())
        self.assertTrue(self.sdk.closed.is_set())
        self.assertNotEqual(self.control.describe()['state'], 'held')

    async def test_off_tick_and_stop_never_connect_or_move(self):
        await self.control.tick()
        await self.control.stop('STOP')
        self.assertEqual(self.connector.configs, [])
        self.assertEqual(self.sdk.requests, [])
        self.assertEqual(self.control.describe()['state'], 'off')

    async def test_start_connects_paired_link_without_lease_or_motion(self):
        await self.control.start()
        self.assertIs(self.connector.configs[0], self.config)
        self.assertEqual(set(self.sdk.callbacks), {'body.state', 'lease'})
        self.assertEqual(self.sdk.info_reads, 1)
        self.assertEqual(self.sdk.requests, [])
        self.assertEqual(self.control.describe()['state'], 'ready')

    async def test_first_aim_takes_short_lease_without_motion(self):
        self.assertFalse(await self.take())
        self.assertEqual(self.sdk.operations(), ['lease.take'])
        take = self.sdk.calls('lease.take')[0]
        self.assertEqual(take['parts'], ['body'])
        self.assertEqual(take['for_ms'], 500)
        self.assertTrue(take['why'])
        self.assertEqual(self.control.describe()['state'], 'held')
        self.assertNotIn(self.sdk.lease, repr(self.control.describe()))

    async def test_targets_are_relative_to_live_pose_with_degree_rate_and_request_bounds(self):
        await self.take()
        self.assertTrue(await self.fresh_aim())
        self.assertEqual(self.sdk.calls('lease.renew'), [{'lease': self.sdk.lease, 'for_ms': 500}])
        request = self.sdk.calls('joints')[0]
        self.assertEqual(request['lease'], self.sdk.lease)
        self.assertEqual(request['within_ms'], 200)
        self.assertAlmostEqual(request['targets']['yaw'], 23.2)    # stick left: the lamp turns left (yaw down)
        self.assertAlmostEqual(request['targets']['pitch'], -12.8)  # stick down: lamp pitch down
        self.assertEqual(set(request['targets']), {'yaw', 'pitch'})

    async def test_fast_aims_do_not_move_or_renew(self):
        await self.take()
        self.assertFalse(await self.fresh_aim(seconds=.05))
        self.assertEqual(self.sdk.operations(), ['lease.take'])
        self.assertTrue(await self.fresh_aim(seconds=.16))
        self.assertFalse(await self.fresh_aim(seconds=.01))
        self.assertEqual(len(self.sdk.calls('lease.renew')), 1)
        self.assertEqual(len(self.sdk.calls('joints')), 1)

    async def test_envelope_stays_at_take_pose_not_moving_readback(self):
        await self.take()
        for _ in range(14):
            await self.fresh_aim(LEFT_UP)
            targets = self.sdk.calls('joints')[-1]['targets']
            self.assertLessEqual(abs(targets['yaw'] - 24.), 10.)
            self.assertLessEqual(abs(targets['pitch'] + 12.), 5.)
            self.sdk.emit_body(**targets)
        requests = [call for call in self.sdk.requests if call[1] == 'joints']
        self.assertAlmostEqual(requests[-1][2]['targets']['yaw'], 14.)
        self.assertAlmostEqual(requests[-1][2]['targets']['pitch'], -7.)
        previous_time, previous = 10., {'yaw': 24., 'pitch': -12.}
        for timestamp, _, fields in requests:
            self.assertGreaterEqual(timestamp - previous_time, .2)
            for axis in previous:
                self.assertLessEqual(abs(fields['targets'][axis] - previous[axis]), .80000001)
            previous_time, previous = timestamp, fields['targets']

    async def test_late_but_fresh_aim_cannot_accumulate_catchup_motion(self):
        await self.take()
        await self.fresh_aim(seconds=.49)
        target = self.sdk.calls('joints')[0]['targets']
        self.assertAlmostEqual(target['yaw'], 23.2)
        self.assertAlmostEqual(target['pitch'], -12.8)

    async def test_centered_aim_renews_without_spurious_joints(self):
        await self.take()
        self.assertFalse(await self.fresh_aim({'pan': 0, 'tilt': 0}))
        self.assertEqual(self.sdk.calls('joints'), [])
        self.assertEqual(len(self.sdk.calls('lease.renew')), 1)

    async def test_silent_stick_releases_lease_and_next_aim_takes_a_new_one_at_the_live_pose(self):
        await self.take()
        self.clock.advance(.499)
        self.sdk.emit_body()
        await self.control.tick()
        self.assertEqual(self.control.describe()['state'], 'held')
        self.clock.advance(.002)
        self.sdk.emit_body(yaw=30., pitch=0.)
        await self.control.tick()
        self.assertEqual(self.sdk.operations(), ['lease.take', 'lease.release'])
        self.assertFalse(self.sdk.closed.is_set())          # the link stays: IMU mode is still on
        self.assertEqual(self.control.describe()['state'], 'ready')
        self.assertFalse(await self.control.aim(*LEFT_DOWN.values()))
        self.assertEqual(self.sdk.operations(), ['lease.take', 'lease.release', 'lease.take'])
        await self.fresh_aim()
        target = self.sdk.calls('joints')[0]['targets']
        self.assertAlmostEqual(target['yaw'], 29.2)          # around the new live pose, not the old centre
        self.assertAlmostEqual(target['pitch'], -.8)
        self.assertEqual(len(self.connector.configs), 1)

    async def test_watchdog_releases_stale_body_even_after_recent_aim(self):
        await self.take()
        self.clock.advance(.4)
        await self.control.aim(*LEFT_DOWN.values())
        self.clock.advance(.11)
        await self.control.tick()
        self.assertEqual(len(self.sdk.calls('lease.renew')), 1)
        self.assertEqual(self.sdk.calls('lease.release'), [{'lease': self.sdk.lease}])
        self.assertNotEqual(self.control.describe()['state'], 'held')

    async def test_stale_body_refuses_a_new_lease_and_ends_the_link(self):
        await self.take()
        self.clock.advance(.6)
        await self.control.tick()
        with self.assertRaisesRegex(RuntimeError, 'body state stale'):
            await self.control.aim(0, 0)
        self.assertEqual(self.sdk.operations(), ['lease.take', 'lease.release'])
        self.assertTrue(self.sdk.closed.is_set())
        self.assertEqual(self.control.describe()['state'], 'refused')

    async def test_stop_releases_own_lease_and_later_aims_never_reconnect(self):
        await self.take()
        await self.control.stop('STOP')
        self.assert_own_release_only()
        with self.assertRaises(RuntimeError):
            await self.fresh_aim()
        await self.control.tick()
        self.assertEqual(self.sdk.calls('lease.renew'), [])
        self.assertEqual(self.sdk.calls('joints'), [])
        self.assertEqual(len(self.connector.configs), 1)

    async def test_stale_epoch_aim_is_refused_before_any_request(self):
        await self.control.start()
        epoch = self.control._epoch
        self.control.interrupt()
        with self.assertRaises(RuntimeError):
            await self.control.aim(0, 0, expected_epoch=epoch)
        self.assertEqual(self.sdk.requests, [])

    async def test_foreign_lease_events_do_not_interrupt_this_operator(self):
        await self.take()
        self.sdk.emit_lease('suspended', lease='someone-elses-lease')
        self.assertTrue(await self.fresh_aim())
        self.assertEqual(self.sdk.calls('lease.release'), [])

    async def test_own_lease_suspension_or_loss_ends_link_and_held_event_never_resumes(self):
        for state in ('suspended', 'expired', 'released'):
            with self.subTest(state=state):
                control = self.controller()
                self.sdk.closed.clear()
                await self.take(control)
                before = len(self.sdk.requests)
                self.sdk.emit_lease(state)
                self.sdk.emit_lease('held')
                await asyncio.wait_for(self.sdk.closed.wait(), 1.)
                with self.assertRaises(RuntimeError):
                    await self.fresh_aim(control=control)
                await control.tick()
                self.assertEqual(control.describe()['state'], 'refused')
                self.assertEqual([op for _, op, _ in self.sdk.requests[before:]], ['lease.release'])
        self.assertEqual(len(self.connector.configs), 3)

    async def test_transport_failures_are_not_replayed_and_end_the_link(self):
        for operation in ('lease.renew', 'joints'):
            with self.subTest(operation=operation):
                control = self.controller()
                await self.take(control)
                self.sdk.failures[operation] = TimeoutError('outcome unknown')
                before = len(self.sdk.requests)
                with self.assertRaisesRegex(RuntimeError, 'outcome unknown'):
                    await self.fresh_aim(control=control)
                self.sdk.failures.clear()
                with self.assertRaises(RuntimeError):
                    await self.fresh_aim(control=control)
                await control.tick()
                operations = [op for _, op, _ in self.sdk.requests[before:]]
                expected = ['lease.renew', 'lease.release'] if operation == 'lease.renew' else [
                    'lease.renew', 'joints', 'lease.release']
                self.assertEqual(operations, expected)
                self.assertEqual(control.describe()['state'], 'refused')
        self.assertEqual(len(self.connector.configs), 2)

    async def test_delayed_renew_response_cannot_send_stale_target(self):
        await self.take()

        def delayed():
            self.clock.advance(.5)
            self.sdk.emit_body()

        self.sdk.after_request['lease.renew'] = delayed
        with self.assertRaisesRegex(RuntimeError, 'too late'):
            await self.fresh_aim()
        self.assertEqual(self.sdk.calls('joints'), [])
        self.assertEqual(len(self.sdk.calls('lease.renew')), 1)
        self.assert_own_release_only()

    async def test_stop_interrupts_pending_renew_before_any_target_is_sent(self):
        await self.take()
        entered, proceed = asyncio.Event(), asyncio.Event()
        self.sdk.gates['lease.renew'] = entered, proceed
        aim_task = asyncio.create_task(self.fresh_aim())
        stop_task = None
        try:
            await asyncio.wait_for(entered.wait(), 1.)
            stop_task = asyncio.create_task(self.control.stop('STOP'))
            await asyncio.sleep(0)  # stop invalidates the captured epoch before waiting for the lock
            proceed.set()
            with self.assertRaises(RuntimeError):
                await aim_task
            await stop_task
        finally:
            proceed.set()
            await asyncio.gather(aim_task, *([stop_task] if stop_task else []), return_exceptions=True)
        self.assertEqual(self.sdk.calls('joints'), [])
        self.assertEqual(len(self.sdk.calls('lease.renew')), 1)
        self.assert_own_release_only()

    async def test_unpaired_connector_refuses_start_without_sdk_requests_or_retry(self):
        self.connector.failure = RuntimeError('unpaired: no matching body pairing')
        with self.assertRaisesRegex(RuntimeError, 'unpaired'):
            await self.control.start()
        self.assertEqual(self.control.describe()['state'], 'unpaired')
        with self.assertRaisesRegex(RuntimeError, 'unpaired'):
            await self.control.aim(0, 0)
        await self.control.tick()
        self.assertEqual(len(self.connector.configs), 1)
        self.assertEqual(self.sdk.requests, [])

    async def test_busy_body_refusal_never_steals_or_retries(self):
        self.sdk.failures['lease.take'] = RuntimeError('busy: another operator owns body')
        with self.assertRaisesRegex(RuntimeError, 'busy'):
            await self.take()
        self.assertTrue(self.sdk.closed.is_set())
        self.assertEqual(self.control.describe()['state'], 'refused')
        with self.assertRaises(RuntimeError):
            await self.fresh_aim()
        self.assertEqual(self.sdk.operations(), ['lease.take'])
        self.assertEqual(len(self.connector.configs), 1)

    async def test_unknown_body_refuses_start_before_any_request(self):
        self.sdk.info = {'known': False}
        with self.assertRaises(RuntimeError):
            await self.control.start()
        self.assertEqual(self.sdk.requests, [])
        self.assertTrue(self.sdk.closed.is_set())
        self.assertEqual(self.control.describe()['state'], 'refused')

    async def test_stale_initial_readback_refuses_lease_take(self):
        self.sdk.subscription_delay = .5
        with self.assertRaises(RuntimeError):
            await self.take()
        self.assertEqual(self.sdk.requests, [])
        self.assertTrue(self.sdk.closed.is_set())

    async def test_malformed_live_readback_invalidates_previously_good_pose(self):
        await self.take()
        self.sdk.callbacks['body.state']({
            'at': datetime.now(timezone.utc).isoformat(),
            'joints': {'yaw': {'deg': 20.}, 'pitch': {'deg': True}}})
        self.clock.advance(.21)
        with self.assertRaises(RuntimeError):
            await self.control.aim(*LEFT_DOWN.values())
        self.assertEqual(self.sdk.calls('lease.renew'), [])
        self.assertEqual(self.sdk.calls('joints'), [])
        self.assert_own_release_only()

    async def test_delayed_missing_or_invalid_source_timestamp_refuses_live_input(self):
        missing = object()
        now = datetime.now(timezone.utc)
        for timestamp in (missing, None, 'invalid', (now - timedelta(seconds=2)).isoformat(),
                          (now + timedelta(seconds=2)).isoformat()):
            with self.subTest(timestamp=timestamp):
                control = self.controller()
                await self.take(control)
                event = {'joints': {'yaw': {'deg': 24.}, 'pitch': {'deg': -12.}}}
                if timestamp is not missing:
                    event['at'] = timestamp
                self.sdk.callbacks['body.state'](event)
                before = len(self.sdk.requests)
                self.clock.advance(.21)
                with self.assertRaises(RuntimeError):
                    await control.aim(*LEFT_DOWN.values())
                self.assertEqual([op for _, op, _ in self.sdk.requests[before:]], ['lease.release'])
                self.assertEqual(control.describe()['state'], 'refused')


if __name__ == '__main__':
    unittest.main()
