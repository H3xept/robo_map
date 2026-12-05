"""Offline lamp-control consumer regressions; no lampOS install or device access."""
import asyncio
from copy import deepcopy
from datetime import datetime, timedelta, timezone
from types import SimpleNamespace
import unittest

from robomap.station.lamp_imu import Controller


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
        self.config = SimpleNamespace(name='desk-lamp', host='lamp-340d.local', pairing='paired-lamp')
        self.control = self.controller()

    def controller(self):
        control = Controller(self.config, clock=self.clock, connect=self.connector)
        self.addAsyncCleanup(control.stop)
        return control

    async def engage(self, control=None):
        return await (control or self.control).process({'robot': self.config.name, 'action': 'engage'})

    def sample(self, receipt, **fields):
        return {'robot': self.config.name, 'action': 'sample',
                'session': receipt['session'], 'token': receipt['token'],
                'yaw_deg': 10., 'pitch_deg': -5., 'age_ms': 0., **fields}

    async def release(self, receipt):
        return await self.control.process({'robot': self.config.name, 'action': 'release',
                                           'session': receipt['session']})

    async def fresh_sample(self, receipt, *, seconds=.21, **fields):
        self.clock.advance(seconds)
        self.sdk.emit_body()
        return await self.control.process(self.sample(receipt, **fields))

    def assert_own_release_only(self):
        self.assertEqual(self.sdk.calls('lease.release'), [{'lease': self.sdk.lease}])
        self.assertNotIn('stop', self.sdk.operations())
        self.assertTrue(self.sdk.closed.is_set())
        self.assertNotEqual(self.control.describe()['state'], 'held')

    async def test_idle_and_stop_never_connect_or_move(self):
        await self.control.tick()
        await self.control.stop('STOP')
        self.assertEqual(self.connector.configs, [])
        self.assertEqual(self.sdk.requests, [])
        self.assertEqual(self.control.describe()['state'], 'idle')

    async def test_engage_subscribes_live_state_takes_short_lease_without_motion(self):
        receipt = await self.engage()
        self.assertEqual(receipt['state'], 'held')
        self.assertFalse(receipt['accepted'])
        self.assertTrue(receipt['session'])
        self.assertTrue(receipt['token'])
        self.assertIs(self.connector.configs[0], self.config)
        self.assertEqual(len(self.connector.configs), 1)
        self.assertEqual(set(self.sdk.callbacks), {'body.state', 'lease'})
        self.assertEqual(self.sdk.info_reads, 1)
        self.assertEqual(self.sdk.operations(), ['lease.take'])
        take = self.sdk.calls('lease.take')[0]
        self.assertEqual(take['parts'], ['body'])
        self.assertEqual(take['for_ms'], 500)
        self.assertTrue(take['why'])
        public = repr(self.control.describe())
        self.assertNotIn(receipt['session'], public)
        self.assertNotIn(receipt['token'], public)
        self.assertNotIn(self.sdk.lease, public)

    async def test_targets_are_relative_to_readback_with_degree_rate_and_request_bounds(self):
        receipt = await self.engage()
        moved = await self.fresh_sample(receipt)
        self.assertTrue(moved['accepted'])
        self.assertEqual(moved['session'], receipt['session'])
        self.assertNotEqual(moved['token'], receipt['token'])
        self.assertEqual(self.sdk.calls('lease.renew'), [{'lease': self.sdk.lease, 'for_ms': 500}])
        request = self.sdk.calls('joints')[0]
        self.assertEqual(request['lease'], self.sdk.lease)
        self.assertEqual(request['within_ms'], 200)
        self.assertAlmostEqual(request['targets']['yaw'], 24.8)
        self.assertAlmostEqual(request['targets']['pitch'], -12.8)
        self.assertEqual(set(request['targets']), {'yaw', 'pitch'})

    async def test_fast_samples_rotate_token_but_do_not_move_or_renew(self):
        receipt = await self.engage()
        fast = await self.fresh_sample(receipt, seconds=.05)
        self.assertFalse(fast['accepted'])
        self.assertNotEqual(fast['token'], receipt['token'])
        self.assertEqual(self.sdk.operations(), ['lease.take'])
        moved = await self.fresh_sample(fast, seconds=.16)
        self.assertTrue(moved['accepted'])
        self.assertEqual(len(self.sdk.calls('joints')), 1)
        fast = await self.fresh_sample(moved, seconds=.01)
        self.assertFalse(fast['accepted'])
        self.assertEqual(len(self.sdk.calls('lease.renew')), 1)
        self.assertEqual(len(self.sdk.calls('joints')), 1)

    async def test_relative_envelope_stays_at_engage_center_not_moving_readback(self):
        receipt = await self.engage()
        for _ in range(14):
            receipt = await self.fresh_sample(receipt, yaw_deg=1000., pitch_deg=-1000.)
            targets = self.sdk.calls('joints')[-1]['targets']
            self.assertLessEqual(abs(targets['yaw'] - 24.), 10.)
            self.assertLessEqual(abs(targets['pitch'] + 12.), 5.)
            self.sdk.emit_body(**targets)
        requests = [call for call in self.sdk.requests if call[1] == 'joints']
        self.assertAlmostEqual(requests[-1][2]['targets']['yaw'], 34.)
        self.assertAlmostEqual(requests[-1][2]['targets']['pitch'], -17.)
        previous_time, previous = 10., {'yaw': 24., 'pitch': -12.}
        for timestamp, _, fields in requests:
            self.assertGreaterEqual(timestamp - previous_time, .2)
            for axis in previous:
                self.assertLessEqual(abs(fields['targets'][axis] - previous[axis]), .80000001)
            previous_time, previous = timestamp, fields['targets']

    async def test_late_but_fresh_sample_cannot_accumulate_catchup_motion(self):
        receipt = await self.engage()
        await self.fresh_sample(receipt, seconds=.49)
        target = self.sdk.calls('joints')[0]['targets']
        self.assertAlmostEqual(target['yaw'], 24.8)
        self.assertAlmostEqual(target['pitch'], -12.8)

    async def test_zero_relative_input_renews_without_spurious_joints(self):
        receipt = await self.engage()
        answer = await self.fresh_sample(receipt, yaw_deg=0., pitch_deg=0., age_ms=100.)
        self.assertFalse(answer['accepted'])
        self.assertEqual(self.sdk.calls('joints'), [])
        self.assertEqual(len(self.sdk.calls('lease.renew')), 1)

    async def test_consumed_token_replay_fails_closed_without_second_motion(self):
        receipt = await self.engage()
        message = self.sample(receipt)
        self.clock.advance(.21)
        self.sdk.emit_body()
        await self.control.process(message)
        with self.assertRaises(RuntimeError):
            await self.control.process(message)
        self.assertEqual(len(self.sdk.calls('joints')), 1)
        self.assertEqual(len(self.sdk.calls('lease.renew')), 1)
        self.assert_own_release_only()
        await self.control.tick()
        self.assertEqual(len(self.connector.configs), 1)

    async def test_expired_token_cannot_be_rescued_by_fresh_body_state(self):
        receipt = await self.engage()
        self.clock.advance(.5)
        self.sdk.emit_body()
        with self.assertRaises(RuntimeError):
            await self.control.process(self.sample(receipt))
        self.assertEqual(self.sdk.calls('lease.renew'), [])
        self.assertEqual(self.sdk.calls('joints'), [])
        self.assert_own_release_only()

    async def test_bad_sample_values_never_reach_actuator_or_renew_lease(self):
        cases = [{'age_ms': -1}, {'age_ms': 100.01}, {'age_ms': True},
                 {'age_ms': float('nan')}, {'yaw_deg': float('inf')},
                 {'pitch_deg': float('nan')}, {'yaw_deg': '1'}, {'pitch_deg': False}]
        for fields in cases:
            with self.subTest(fields=fields):
                control = self.controller()
                receipt = await self.engage(control)
                before = len(self.sdk.requests)
                self.clock.advance(.21)
                self.sdk.emit_body()
                with self.assertRaises(RuntimeError):
                    await control.process(self.sample(receipt, **fields))
                self.assertEqual([op for _, op, _ in self.sdk.requests[before:]], ['lease.release'])
                self.assertNotEqual(control.describe()['state'], 'held')

    async def test_wrong_robot_or_message_shape_never_connects(self):
        cases = [None, {}, {'robot': 'other', 'action': 'engage'},
                 {'robot': self.config.name, 'action': 'engage', 'yaw_deg': 0},
                 {'robot': self.config.name, 'action': 'resume'}]
        for message in cases:
            with self.subTest(message=message), self.assertRaises(ValueError):
                await self.control.process(message)
        self.assertEqual(self.connector.configs, [])
        self.assertEqual(self.sdk.requests, [])

    async def test_wrong_session_cannot_release_renew_or_replace_owner(self):
        receipt = await self.engage()
        wrong = {**receipt, 'session': 'another-operator'}
        with self.assertRaises(RuntimeError):
            await self.release(wrong)
        with self.assertRaises(RuntimeError):
            await self.control.process(self.sample(wrong))
        with self.assertRaises(RuntimeError):
            await self.engage()
        self.assertEqual(self.sdk.operations(), ['lease.take'])
        self.assertEqual(len(self.connector.configs), 1)
        self.assertEqual(self.control.describe()['state'], 'held')
        self.assertTrue((await self.fresh_sample(receipt))['accepted'])

    async def test_explicit_release_only_releases_own_lease_and_invalidates_session(self):
        receipt = await self.engage()
        self.assertEqual(await self.release(receipt), {'state': 'released'})
        self.assert_own_release_only()
        with self.assertRaises(RuntimeError):
            await self.control.process(self.sample(receipt))
        await self.control.tick()
        self.assertEqual(len(self.connector.configs), 1)
        self.assertEqual(self.sdk.calls('lease.renew'), [])

    async def test_busy_body_refusal_never_steals_or_retries(self):
        self.sdk.failures['lease.take'] = RuntimeError('busy: another operator owns body')
        with self.assertRaisesRegex(RuntimeError, 'busy'):
            await self.engage()
        self.assertEqual(self.sdk.operations(), ['lease.take'])
        self.assertTrue(self.sdk.closed.is_set())
        self.assertEqual(self.control.describe()['state'], 'refused')
        await self.control.tick()
        with self.assertRaises(RuntimeError):
            await self.control.process(self.sample({'session': 'unknown', 'token': 'unknown'}))
        self.assertEqual(len(self.connector.configs), 1)
        self.assertEqual(self.sdk.operations(), ['lease.take'])

    async def test_unknown_body_refuses_before_lease_take(self):
        self.sdk.info = {'known': False}
        with self.assertRaises(RuntimeError):
            await self.engage()
        self.assertEqual(self.sdk.requests, [])
        self.assertTrue(self.sdk.closed.is_set())
        self.assertEqual(self.control.describe()['state'], 'refused')

    async def test_stale_initial_readback_refuses_before_lease_take(self):
        self.sdk.subscription_delay = .5
        with self.assertRaises(RuntimeError):
            await self.engage()
        self.assertEqual(self.sdk.requests, [])
        self.assertTrue(self.sdk.closed.is_set())

    async def test_fresh_token_does_not_allow_stale_body_readback(self):
        receipt = await self.engage()
        self.clock.advance(.4)
        receipt = await self.control.process(self.sample(receipt))
        self.clock.advance(.11)
        with self.assertRaises(RuntimeError):
            await self.control.process(self.sample(receipt))
        self.assertEqual(len(self.sdk.calls('lease.renew')), 1)
        self.assertEqual(len(self.sdk.calls('joints')), 1)
        self.assert_own_release_only()

    async def test_malformed_live_readback_invalidates_previously_good_pose(self):
        receipt = await self.engage()
        self.sdk.callbacks['body.state']({
            'at': datetime.now(timezone.utc).isoformat(),
            'joints': {'yaw': {'deg': 20.}, 'pitch': {'deg': True}}})
        self.clock.advance(.21)
        with self.assertRaises(RuntimeError):
            await self.control.process(self.sample(receipt))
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
                receipt = await self.engage(control)
                event = {'joints': {'yaw': {'deg': 24.}, 'pitch': {'deg': -12.}}}
                if timestamp is not missing:
                    event['at'] = timestamp
                self.sdk.callbacks['body.state'](event)
                before = len(self.sdk.requests)
                self.clock.advance(.21)
                with self.assertRaises(RuntimeError):
                    await control.process(self.sample(receipt))
                self.assertEqual([op for _, op, _ in self.sdk.requests[before:]], ['lease.release'])
                self.assertNotEqual(control.describe()['state'], 'held')

    async def test_watchdog_releases_stale_input_without_renewing(self):
        await self.engage()
        self.clock.advance(.499)
        self.sdk.emit_body()
        await self.control.tick()
        self.assertEqual(self.control.describe()['state'], 'held')
        self.clock.advance(.002)
        self.sdk.emit_body()
        await self.control.tick()
        self.assertEqual(self.sdk.calls('lease.renew'), [])
        self.assertEqual(self.sdk.calls('joints'), [])
        self.assert_own_release_only()
        await self.control.tick()
        self.assertEqual(len(self.connector.configs), 1)

    async def test_watchdog_releases_stale_body_even_after_recent_valid_input(self):
        receipt = await self.engage()
        self.clock.advance(.4)
        await self.control.process(self.sample(receipt))
        self.clock.advance(.11)
        await self.control.tick()
        self.assertEqual(len(self.sdk.calls('lease.renew')), 1)
        self.assert_own_release_only()

    async def test_stop_never_renews_or_reconnects_and_old_input_cannot_resume(self):
        receipt = await self.engage()
        await self.control.stop('STOP')
        self.assert_own_release_only()
        with self.assertRaises(RuntimeError):
            await self.control.process(self.sample(receipt))
        await self.control.tick()
        self.assertEqual(self.sdk.calls('lease.renew'), [])
        self.assertEqual(self.sdk.calls('joints'), [])
        self.assertEqual(len(self.connector.configs), 1)

    async def test_foreign_lease_events_do_not_interrupt_this_operator(self):
        receipt = await self.engage()
        self.sdk.emit_lease('suspended', lease='someone-elses-lease')
        self.assertTrue((await self.fresh_sample(receipt))['accepted'])
        self.assertEqual(self.sdk.calls('lease.release'), [])

    async def test_own_lease_suspension_or_loss_never_resumes_on_held_event(self):
        for state in ('suspended', 'expired', 'released'):
            with self.subTest(state=state):
                control = self.controller()
                self.sdk.closed.clear()
                receipt = await self.engage(control)
                before = len(self.sdk.requests)
                self.sdk.emit_lease(state)
                self.sdk.emit_lease('held')
                await asyncio.wait_for(self.sdk.closed.wait(), 1.)
                with self.assertRaises(RuntimeError):
                    await control.process(self.sample(receipt))
                await control.tick()
                self.assertNotEqual(control.describe()['state'], 'held')
                self.assertEqual([op for _, op, _ in self.sdk.requests[before:]], ['lease.release'])
        self.assertEqual(len(self.connector.configs), 3)

    async def test_transport_failures_are_not_replayed_and_require_new_engage(self):
        for operation in ('lease.renew', 'joints'):
            with self.subTest(operation=operation):
                control = self.controller()
                receipt = await self.engage(control)
                self.sdk.failures[operation] = TimeoutError('outcome unknown')
                before = len(self.sdk.requests)
                self.clock.advance(.21)
                self.sdk.emit_body()
                with self.assertRaisesRegex(RuntimeError, 'outcome unknown'):
                    await control.process(self.sample(receipt))
                self.sdk.failures.clear()
                with self.assertRaises(RuntimeError):
                    await control.process(self.sample(receipt))
                await control.tick()
                operations = [op for _, op, _ in self.sdk.requests[before:]]
                expected = ['lease.renew', 'lease.release'] if operation == 'lease.renew' else [
                    'lease.renew', 'joints', 'lease.release']
                self.assertEqual(operations, expected)
                self.assertNotEqual(control.describe()['state'], 'held')
        self.assertEqual(len(self.connector.configs), 2)

    async def test_delayed_renew_response_cannot_send_expired_target(self):
        receipt = await self.engage()

        def delayed():
            self.clock.advance(.5)
            self.sdk.emit_body()

        self.sdk.after_request['lease.renew'] = delayed
        self.clock.advance(.21)
        self.sdk.emit_body()
        with self.assertRaises(RuntimeError):
            await self.control.process(self.sample(receipt))
        self.assertEqual(self.sdk.calls('joints'), [])
        self.assertEqual(len(self.sdk.calls('lease.renew')), 1)
        self.assert_own_release_only()

    async def test_stop_interrupts_pending_renew_before_any_target_is_sent(self):
        receipt = await self.engage()
        entered, proceed = asyncio.Event(), asyncio.Event()
        self.sdk.gates['lease.renew'] = entered, proceed
        self.clock.advance(.21)
        self.sdk.emit_body()
        sample_task = asyncio.create_task(self.control.process(self.sample(receipt)))
        stop_task = None
        try:
            await asyncio.wait_for(entered.wait(), 1.)
            stop_task = asyncio.create_task(self.control.stop('STOP'))
            await asyncio.sleep(0)  # stop invalidates the captured epoch before waiting for the lock
            proceed.set()
            with self.assertRaises(RuntimeError):
                await sample_task
            await stop_task
        finally:
            proceed.set()
            await asyncio.gather(sample_task, *([stop_task] if stop_task else []), return_exceptions=True)
        self.assertEqual(self.sdk.calls('joints'), [])
        self.assertEqual(len(self.sdk.calls('lease.renew')), 1)
        self.assert_own_release_only()

    async def test_unpaired_connector_refuses_without_sdk_requests_or_retry(self):
        self.connector.failure = RuntimeError('unpaired: no matching body pairing')
        with self.assertRaisesRegex(RuntimeError, 'unpaired'):
            await self.engage()
        self.assertEqual(self.control.describe()['state'], 'unpaired')
        await self.control.tick()
        self.assertEqual(len(self.connector.configs), 1)
        self.assertEqual(self.sdk.requests, [])
