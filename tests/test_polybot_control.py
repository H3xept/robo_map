"""Isolated protocol/consumer regressions: no SSH, Pi, microphone or PWM."""
import collections
import hmac
import json
import os
from pathlib import Path
import tempfile
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from robomap.devices import polybot_sidecar as helper
from robomap.station import polybot

KEY = bytes(range(32))


class Clock:
    def __init__(self):
        self.now = 0.

    def __call__(self):
        return self.now

    def advance(self, seconds):
        self.now += seconds


def signed(magic, request, challenge, result, pan=1500, tilt=1450, mode=0, key=KEY):
    body = helper.PACKET.pack(magic, request, challenge, result, pan, tilt, mode)
    return body + hmac.digest(key, body, 'sha256')[:16]


class TrackerPeer:
    """A deterministic authenticated UDP peer, not an actuator/backend fallback."""
    def __init__(self, clock):
        self.clock = clock
        self.incoming = collections.deque()
        self.sent = []
        self.actions = []
        self.challenge = helper.ZERO
        self.challenge_until = 0.
        self.manual_until = 0.
        self.released = False
        self.aim = None
        self.face_tracking_enabled = False
        self.busy = False
        self.allow_arm = True
        self.drop = False
        self.drop_action = None
        self.closed = False
        self.number = 0

    def setblocking(self, value):
        pass

    def connect(self, address):
        self.address = address

    def close(self):
        self.closed = True

    def recv(self, size):
        if self.incoming:
            return self.incoming.popleft()[:size]
        raise BlockingIOError

    def send(self, packet):
        self.sent.append(packet)
        body, tag = packet[:-16], packet[-16:]
        if not hmac.compare_digest(hmac.digest(KEY, body, 'sha256')[:16], tag):
            return len(packet)
        magic, request, challenge, op, pan, tilt, action = helper.PACKET.unpack(body)
        if magic != b'POL1':
            return len(packet)
        now = self.clock()
        if now >= self.manual_until:
            self.aim = None
        if op == helper.HELLO and now < self.challenge_until:
            reply = signed(b'POR1', request, helper.ZERO, 1)
        elif op != helper.HELLO and (challenge != self.challenge or now >= self.challenge_until):
            return len(packet)
        else:
            self.number += 1
            self.challenge = self.number.to_bytes(8, 'big')
            self.challenge_until = now + .45
            result = 0
            if op == helper.IDLE:
                self.aim, self.manual_until, self.released = None, 0., True
            elif op == helper.ARM:
                if not self.allow_arm:
                    result = 1
                elif not self.released:
                    result = 2
                else:
                    self.aim, self.manual_until, self.released = (0, 0), now + .45, False
            elif op == helper.AIM:
                if self.aim is None:
                    result = 2
                else:
                    self.aim, self.manual_until = (pan, tilt), now + .45
            elif op == helper.ACTION:
                if self.busy or (self.aim is not None and action not in (15, 17)):
                    result = 1
                else:
                    self.actions.append(action)
                    self.aim, self.manual_until = None, 0.
                    if action in (16, 17):
                        self.face_tracking_enabled = action == 16
            reply = signed(b'POR1', request, self.challenge, result, mode=int(self.aim is not None))
        if not self.drop and not (op == helper.ACTION and action == self.drop_action):
            self.incoming.append(reply)
        return len(packet)

    def operations(self):
        return [helper.PACKET.unpack(packet[:-16])[3] for packet in self.sent]


class Harness:
    def __init__(self):
        self.clock = Clock()
        self.peer = TrackerPeer(self.clock)
        self.tracker = helper.Tracker(KEY, self.peer, self.clock)
        self.output = []
        self.held = False
        self.control = helper.Control(self.tracker, self.output.append, self.clock,
                                      lambda: self.held, lambda: {
                                          'tracker_available': True, 'command_phase': 'idle',
                                          'face_tracking_enabled': self.peer.face_tracking_enabled,
                                          'idle_pan_us': 1500, 'idle_tilt_us': 900})
        self.control.report()
        self.ident = 0
        self.send('heartbeat')

    def message(self, do, **fields):
        self.ident += 1
        latest = next(report for report in reversed(self.output) if 'session' in report)
        return {'id': self.ident, 'session': latest['session'], 'fresh': latest['fresh'], 'do': do, **fields}

    def send(self, do, **fields):
        message = self.message(do, **fields)
        self.control.receive(message)
        return message

    def command(self, kind, **arguments):
        message = self.send('command', kind=kind, arguments=arguments)
        for _ in range(4):
            self.control.tick()
            if self.control.active is None or self.tracker.pending is not None:
                break
            self.send('heartbeat')
        return message['id']

    def result(self, ident):
        return next(report for report in reversed(self.output) if report.get('reply') == ident)

    def advance(self, seconds):
        self.clock.advance(seconds)
        self.control.tick()


class AuthenticatedProtocolTest(unittest.TestCase):
    def test_only_matching_authenticated_fresh_reply_can_accept_a_command(self):
        clock, outcomes = Clock(), []
        peer = TrackerPeer(clock)
        tracker = helper.Tracker(KEY, peer, clock)
        peer.drop = True
        tracker.send(helper.HELLO, lambda outcome, readback: outcomes.append(outcome))
        request = helper.PACKET.unpack(peer.sent[-1][:-16])[1]
        valid = signed(b'POR1', request, b'newtoken', 0)
        peer.incoming.extend((valid[:-1] + bytes([valid[-1] ^ 1]),
                              signed(b'POR1', b'foreign!', b'newtoken', 0), valid + b'x'))
        tracker.poll()
        self.assertEqual(outcomes, [])
        peer.incoming.append(valid)
        tracker.poll()
        self.assertEqual(outcomes, ['accepted'])
        tracker.send(helper.IDLE, lambda outcome, readback: outcomes.append(outcome))
        peer.incoming.append(valid)  # authenticated, but belongs to the spent request
        tracker.poll()
        self.assertEqual(outcomes, ['accepted'])
        clock.advance(helper.EXCHANGE_S)
        tracker.poll()
        self.assertEqual(outcomes, ['accepted', None])

    def test_signing_uses_only_the_fixed_loopback_tracker_and_wrong_key_cannot_succeed(self):
        clock, outcomes = Clock(), []
        peer = TrackerPeer(clock)
        tracker = helper.Tracker(b'x' * 32, peer, clock)
        tracker.send(helper.HELLO, lambda outcome, readback: outcomes.append(outcome))
        tracker.poll()
        clock.advance(helper.EXCHANGE_S)
        tracker.poll()
        self.assertEqual(peer.address, ('127.0.0.1', 8791))
        self.assertEqual(outcomes, [None])
        self.assertEqual(peer.actions, [])

    def test_lost_action_ack_is_unknown_and_action_is_never_retransmitted(self):
        h = Harness()
        h.tracker.send(helper.HELLO, lambda *_: None)
        h.tracker.poll()
        h.peer.drop = True
        ident = h.command('prompt', action='finish')
        self.assertEqual(h.peer.actions, [13])
        h.advance(helper.EXCHANGE_S + .001)
        self.assertEqual(h.result(ident)['outcome'], 'unknown')
        h.advance(1.)
        self.assertEqual(h.peer.actions, [13])
        self.assertEqual(h.peer.operations().count(helper.ACTION), 1)


class ControlSafetyTest(unittest.TestCase):
    def test_all_requested_actions_are_tracker_acknowledged_not_completion_claims(self):
        commands = [('emotion', {'mode': mode}, index + 1) for index, mode in enumerate(helper.EMOTIONS)]
        commands += [('gimbal', {'action': action}, code) for action, code in
                     (('nod', 9), ('shake', 10), ('scan', 11), ('resume', 15))]
        commands += [('prompt', {'action': action}, code) for action, code in
                     (('start', 12), ('finish', 13), ('cancel', 14))]
        commands += [('face_tracking', {'enabled': enabled}, code) for enabled, code in ((True, 16), (False, 17))]
        for kind, arguments, code in commands:
            with self.subTest(kind=kind, arguments=arguments):
                h = Harness()
                ident = h.command(kind, **arguments)
                self.assertEqual(h.result(ident)['outcome'], 'accepted')
                self.assertEqual(h.peer.actions, [code])
                self.assertNotIn(helper.ARM, h.peer.operations())
                self.assertIn('not physical completion', h.result(ident)['reason'])

    def test_aim_uses_idle_arm_and_tracker_bounds_then_expires_despite_fresh_heartbeats(self):
        h = Harness()
        ident = h.command('gimbal', action='aim', pan=1000, tilt=-1000, seconds=.25)
        self.assertEqual(h.result(ident)['outcome'], 'accepted')
        self.assertEqual(h.peer.operations(), [helper.HELLO, helper.IDLE, helper.ARM, helper.AIM])
        self.assertEqual(h.peer.aim, (1000, -1000))
        h.advance(.1)
        h.send('heartbeat')
        h.control.tick()
        self.assertEqual(h.peer.operations().count(helper.ARM), 1)
        h.advance(.151)
        h.control.tick()
        self.assertIsNone(h.control.target)
        self.assertIsNone(h.peer.aim)
        self.assertEqual(h.peer.operations()[-1], helper.IDLE)
        h.send('heartbeat')
        h.control.tick()
        self.assertEqual(h.peer.operations().count(helper.ARM), 1)

    def test_disable_preempts_aim_and_reports_actual_mode_without_claiming_parking(self):
        h = Harness()
        h.command('face_tracking', enabled=True)
        h.command('gimbal', action='aim', pan=500, seconds=2)
        before = len(h.peer.sent)
        disabled = h.command('face_tracking', enabled=False)
        self.assertEqual(h.result(disabled)['outcome'], 'accepted')
        self.assertIn('not physical completion', h.result(disabled)['reason'])
        self.assertIsNone(h.control.target)
        self.assertIsNone(h.peer.aim)
        self.assertEqual(h.peer.operations()[before:], [helper.ACTION])  # No transient return to enabled autonomy.
        h.control.report()
        state = h.output[-1]['state']
        self.assertIs(state['face_tracking_enabled'], False)
        self.assertEqual((state['idle_pan_us'], state['idle_tilt_us']), (1500, 900))
        for action in ('release', 'resume'):
            h.command('gimbal', action=action)
        h.send('stop')
        h.control.tick()
        h.control.shutdown()
        h.control.tick()
        self.assertFalse(h.peer.face_tracking_enabled)
        self.assertEqual(h.peer.actions.count(16), 1)

    def test_tracking_requires_supported_fresh_status_and_never_bypasses_inhibit(self):
        for enabled in (True, False):
            for state, reason in (({'tracker_available': True}, 'upgrade'),
                                  ({'tracker_available': False}, 'Fresh tracker status')):
                with self.subTest(enabled=enabled, state=state):
                    h = Harness()
                    h.control.status = lambda: state
                    ident = h.command('face_tracking', enabled=enabled)
                    self.assertEqual(h.result(ident)['outcome'], 'refused')
                    self.assertIn(reason, h.result(ident)['reason'])
                    self.assertEqual(h.peer.sent, [])
            h = Harness()
            h.held = True
            ident = h.command('face_tracking', enabled=enabled)
            self.assertEqual(h.result(ident)['outcome'], 'refused')
            self.assertEqual(h.peer.sent, [])

    def test_unknown_tracking_outcome_is_not_retried_or_inferred_from_ack(self):
        h = Harness()
        h.command('face_tracking', enabled=True)
        h.peer.drop_action = 17
        ident = h.command('face_tracking', enabled=False)
        h.advance(helper.EXCHANGE_S + .001)
        self.assertEqual(h.result(ident)['outcome'], 'unknown')
        h.peer.drop_action = None
        h.send('heartbeat')
        h.control.tick()
        self.assertEqual(h.peer.actions.count(17), 1)
        self.assertFalse(h.peer.face_tracking_enabled)

    def test_input_silence_releases_before_450ms_and_reconnect_does_not_rearm(self):
        h = Harness()
        h.command('gimbal', action='aim', pan=600, seconds=5)
        h.advance(helper.SILENCE_S + .001)
        h.control.tick()
        self.assertLess(h.clock(), .45)
        self.assertIsNone(h.peer.aim)
        h.send('heartbeat')
        h.control.tick()
        self.assertIsNone(h.control.target)
        self.assertEqual(h.peer.operations().count(helper.ARM), 1)
        other = helper.Control(h.tracker, h.output.append, h.clock, lambda: False, lambda: {})
        other.report()
        other.tick()
        self.assertIsNone(other.target)
        self.assertEqual(h.peer.operations().count(helper.ARM), 1)

    def test_delayed_udp_ack_cannot_arm_or_renew_without_new_station_input(self):
        h = Harness()
        h.send('command', kind='gimbal', arguments={'action': 'aim', 'seconds': 2})
        h.control.tick()
        self.assertEqual(h.peer.operations(), [helper.HELLO, helper.IDLE])
        h.advance(.1)
        self.assertNotIn(helper.ARM, h.peer.operations())
        h.send('heartbeat')
        h.control.tick()
        self.assertEqual(h.peer.operations()[-1], helper.ARM)
        h.advance(.1)
        self.assertNotIn(helper.AIM, h.peer.operations())
        h.advance(.201)
        h.control.tick()
        self.assertIsNone(h.peer.aim)
        self.assertNotIn(helper.AIM, h.peer.operations())

    def test_stale_replayed_and_foreign_inputs_cannot_renew_or_execute(self):
        h = Harness()
        message = h.send('command', kind='emotion', arguments={'mode': 'curious'})
        h.control.tick()
        h.control.receive(message)
        self.assertEqual(h.result(message['id'])['outcome'], 'refused')
        foreign = h.message('command', kind='emotion', arguments={'mode': 'love'})
        foreign['session'] = 'f' * 32
        h.control.receive(foreign)
        self.assertEqual(h.result(foreign['id'])['outcome'], 'refused')
        stale = h.message('heartbeat')
        h.clock.advance(helper.FRESH_S + .001)
        before = h.control.heartbeat
        h.control.receive(stale)
        self.assertEqual(h.result(stale['id'])['outcome'], 'refused')
        self.assertEqual(h.control.heartbeat, before)
        self.assertEqual(h.peer.actions, [1])

    def test_busy_refusal_is_visible_and_does_not_queue_an_action(self):
        h = Harness()
        h.peer.busy = True
        ident = h.command('emotion', mode='delighted')
        self.assertEqual(h.result(ident)['outcome'], 'refused')
        self.assertIn('busy', h.result(ident)['reason'])
        h.peer.busy = False
        h.advance(.1)
        h.send('heartbeat')
        h.control.tick()
        self.assertEqual(h.peer.actions, [])
        h = Harness()
        h.peer.drop = True
        first = h.command('emotion', mode='curious')
        second = h.command('emotion', mode='love')
        self.assertEqual(h.result(second)['outcome'], 'refused')
        h.advance(helper.EXCHANGE_S + .001)
        self.assertEqual(h.result(first)['outcome'], 'unknown')
        self.assertEqual(h.peer.actions, [])

    def test_arm_policy_refusal_and_lost_lease_never_trigger_automatic_rearm(self):
        h = Harness()
        h.peer.allow_arm = False
        ident = h.command('gimbal', action='aim', seconds=2)
        self.assertEqual(h.result(ident)['outcome'], 'refused')
        self.assertNotIn(helper.AIM, h.peer.operations())
        h = Harness()
        h.command('gimbal', action='aim', seconds=2)
        h.peer.aim = None  # tracker revoked its lease/policy independently
        h.advance(.1)
        h.send('heartbeat')
        h.control.tick()
        self.assertIsNone(h.control.target)
        h.advance(.1)
        h.send('heartbeat')
        h.control.tick()
        self.assertEqual(h.peer.operations().count(helper.ARM), 1)

    def test_inhibit_blocks_commands_and_can_revoke_between_handshake_steps(self):
        h = Harness()
        h.held = True
        ident = h.command('prompt', action='start')
        self.assertEqual(h.result(ident)['outcome'], 'refused')
        self.assertEqual(h.peer.sent, [])
        h = Harness()
        message = h.send('command', kind='gimbal', arguments={'action': 'aim', 'seconds': 2})
        h.held = True
        h.control.tick()
        self.assertEqual(h.result(message['id'])['outcome'], 'unknown')
        self.assertNotIn(helper.ARM, h.peer.operations())
        self.assertNotIn(helper.AIM, h.peer.operations())

    def test_stop_or_release_during_pending_arm_cannot_rearm_from_late_ack(self):
        for operation in ('stop', 'release'):
            with self.subTest(operation=operation):
                h = Harness()
                # Drive HELLO/IDLE immediately, then withhold the ARM reply.
                original_send = h.peer.send

                def send(packet):
                    op = helper.PACKET.unpack(packet[:-16])[3]
                    if op == helper.ARM:
                        h.peer.drop = True
                    return original_send(packet)
                h.peer.send = send
                ident = h.command('gimbal', action='aim', seconds=2)
                self.assertEqual(h.peer.aim, (0, 0))
                if operation == 'stop':
                    h.send('stop')
                else:
                    release = h.send('command', kind='gimbal', arguments={'action': 'release'})
                self.assertEqual(h.result(ident)['outcome'], 'unknown')
                request = helper.PACKET.unpack(h.peer.sent[-1][:-16])[1]
                h.peer.drop = False
                h.peer.incoming.append(signed(b'POR1', request, h.peer.challenge, 0, mode=1))
                h.control.tick()
                h.control.tick()
                self.assertNotIn(helper.AIM, h.peer.operations())
                self.assertIsNone(h.peer.aim)
                if operation == 'release':
                    self.assertEqual(h.result(release['id'])['outcome'], 'accepted')

    def test_eof_releases_and_cancels_prompt_without_any_new_arm(self):
        h = Harness()
        h.command('prompt', action='start')
        read_fd, write_fd = os.pipe()
        os.close(write_fd)
        try:
            helper.serve(h.control, input_fd=read_fd)
        finally:
            os.close(read_fd)
        self.assertTrue(h.control.closed)
        self.assertEqual(h.peer.actions, [12, 14])
        self.assertNotIn(helper.ARM, h.peer.operations())
        self.assertIsNone(h.control.target)

    def test_owned_prompt_keeps_cancel_auth_without_arming_and_cancels_on_silence(self):
        h = Harness()
        h.command('prompt', action='start')
        h.control.status = lambda: {'tracker_available': True, 'command_phase': 'dictating'}
        for _ in range(10):
            h.advance(.1)
            h.send('heartbeat')
            h.control.tick()
        self.assertTrue(h.control.owned_prompt)
        self.assertGreaterEqual(h.peer.operations().count(helper.IDLE), 10)
        self.assertNotIn(helper.ARM, h.peer.operations())
        h.advance(helper.SILENCE_S + .001)
        h.control.tick()
        h.control.tick()
        self.assertEqual(h.peer.actions, [12, 14])
        self.assertFalse(h.control.owned_prompt)
        self.assertNotIn(helper.ARM, h.peer.operations())

    def test_onboard_prompt_completion_ends_udp_ownership_keepalive(self):
        h = Harness()
        h.command('prompt', action='start')
        h.control.status = lambda: {'tracker_available': True, 'command_phase': 'submitting'}
        h.control.report()
        before = len(h.peer.sent)
        h.send('heartbeat')
        h.control.tick()
        self.assertFalse(h.control.owned_prompt)
        self.assertEqual(len(h.peer.sent), before)
        self.assertEqual(h.peer.actions, [12])

    def test_invalid_and_oversized_input_end_the_manual_lease(self):
        for payload in (b'{broken}\n', b'x' * (helper.MAX_LINE + 1)):
            with self.subTest(payload_length=len(payload)):
                h = Harness()
                h.command('gimbal', action='aim', seconds=2)
                read_fd, write_fd = os.pipe()
                os.write(write_fd, payload)
                os.close(write_fd)
                try:
                    with self.assertRaises(ValueError):
                        helper.serve(h.control, input_fd=read_fd)
                finally:
                    os.close(read_fd)
                self.assertIsNone(h.control.target)
                self.assertIsNone(h.peer.aim)
                self.assertEqual(h.peer.operations().count(helper.ARM), 1)

    def test_status_only_stop_and_eof_leave_preexisting_peer_and_actions_untouched(self):
        h = Harness()
        h.peer.challenge = b'foreign!'
        h.peer.challenge_until = 10.
        h.peer.aim, h.peer.manual_until = (700, -200), 10.
        h.peer.actions = [12, 1]  # independently existing onboard prompt/expression
        h.send('stop')
        h.control.tick()
        h.control.tick()
        h.control.shutdown()
        h.control.drain()
        self.assertEqual(h.peer.sent, [])
        self.assertEqual(h.peer.aim, (700, -200))
        self.assertEqual(h.peer.actions, [12, 1])

    def test_safe_preemption_expires_instead_of_queueing_an_old_cancel(self):
        h = Harness()
        h.peer.drop = True
        first = h.command('prompt', action='start')
        cancel = h.send('command', kind='prompt', arguments={'action': 'cancel'})
        self.assertEqual(h.result(first)['outcome'], 'unknown')
        h.advance(helper.FRESH_S + .001)
        self.assertEqual(h.result(cancel['id'])['outcome'], 'refused')
        self.assertEqual(h.peer.actions, [])
        self.assertNotIn(helper.ARM, h.peer.operations())

    def test_state_read_is_allowlisted_and_never_claims_udp_ownership(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'status.json'
            path.write_text(json.dumps({'updated_at': 100, 'running': True, 'stick_manual': False,
                                        'pan_us': 1500, 'tilt_us': 1450, 'command_phase': 'dictating',
                                        'face_tracking_enabled': True, 'idle_pan_us': 1500, 'idle_tilt_us': 900,
                                        'command_error': 'room transcript', 'transcript': 'private room',
                                        'key': KEY.hex(), 'expression': 'curious'}))
            state = helper.safe_status(path, now=100)
            self.assertEqual(state['command_phase'], 'dictating')
            self.assertEqual(state['pan_us'], 1500)
            self.assertIs(state['face_tracking_enabled'], True)
            self.assertIs(state['face_tracking_supported'], True)
            self.assertEqual((state['idle_pan_us'], state['idle_tilt_us']), (1500, 900))
            self.assertNotIn('private', json.dumps(state))
            self.assertNotIn('transcript', json.dumps(state))
            self.assertNotIn(KEY.hex(), json.dumps(state))
            path.write_text(json.dumps({'updated_at': 100, 'face_tracking_enabled': 0, 'idle_tilt_us': '900'}))
            legacy = helper.safe_status(path, now=100)
            self.assertIs(legacy['face_tracking_supported'], False)
            self.assertNotIn('face_tracking_enabled', legacy)
            self.assertNotIn('idle_tilt_us', legacy)
            self.assertEqual(helper.safe_status(path, now=103), {'tracker_available': False})
        h = Harness()
        for _ in range(5):
            h.advance(.1)
        self.assertEqual(h.peer.sent, [])

    def test_consumer_validation_refuses_bad_numbers_extra_fields_and_modes(self):
        invalid = [('gimbal', {'action': 'aim', 'pan': True}),
                   ('gimbal', {'action': 'aim', 'tilt': 1001}),
                   ('gimbal', {'action': 'aim', 'seconds': float('nan')}),
                   ('gimbal', {'action': 'aim', 'seconds': float('inf')}),
                   ('gimbal', {'action': 'aim', 'seconds': .09}),
                   ('gimbal', {'action': 'aim', 'seconds': 11}),
                   ('gimbal', {'action': 'aim', 'seconds': 10**1000}),
                   ('prompt', {'action': 'submit', 'text': 'arbitrary root text'}),
                   ('emotion', {'mode': 'unknown'})]
        invalid += [('face_tracking', {'enabled': value}) for value in (0, 1, 'true', 'false', None, [], {})]
        invalid += [('face_tracking', {}), ('face_tracking', {'enabled': False, 'extra': 1})]
        for kind, arguments in invalid:
            with self.subTest(kind=kind, arguments=arguments):
                h = Harness()
                ident = h.command(kind, **arguments)
                self.assertEqual(h.result(ident)['outcome'], 'refused')
                self.assertEqual(h.peer.sent, [])


class StationContractTest(unittest.TestCase):
    def setUp(self):
        self.robot = polybot.Polybot(SimpleNamespace(name='polybot', host='pi', camera='', host_key_alias='pi-control',
                                                     simulated=False))
        self.robot._pipe = 123
        self.robot._hear({'session': 'a' * 32, 'fresh': 'b' * 16,
                          'state': {'tracker_available': True, 'command_phase': 'idle', 'transport_hold': False,
                                    'face_tracking_enabled': False, 'idle_pan_us': 1500, 'idle_tilt_us': 900}})
        self.messages = collections.deque()
        self.written = threading.Event()

    def write(self, fd, data):
        self.messages.append(json.loads(data))
        self.written.set()
        return len(data)

    def call_in_thread(self, kind, **arguments):
        result = []

        def run():
            try:
                result.append(self.robot.command(kind, **arguments))
            except (OSError, ValueError) as error:
                result.append(error)
        self.written.clear()
        thread = threading.Thread(target=run)
        thread.start()
        self.assertTrue(self.written.wait(1), 'Command was never admitted.')
        return thread, result

    def test_sdk_waits_for_actual_acceptance_and_reports_finish_as_submitting(self):
        with patch.object(polybot.os, 'write', self.write):
            thread, result = self.call_in_thread('prompt', action='finish')
            self.assertEqual(result, [])
            ident = self.messages[-1]['id']
            self.robot._hear({'reply': ident, 'outcome': 'accepted', 'tracker': {'pan_us': 1500}})
            thread.join(1)
        self.assertFalse(thread.is_alive())
        self.assertTrue(result[0]['accepted'])
        self.assertIn('not agent task completion', result[0]['meaning'])

    def test_sdk_refusal_is_not_a_fake_receipt_and_busy_commands_are_not_sent(self):
        with patch.object(polybot.os, 'write', self.write):
            thread, result = self.call_in_thread('emotion', mode='love')
            with self.assertRaisesRegex(ValueError, 'busy'):
                self.robot.command('emotion', mode='sad')
            self.assertEqual(len(self.messages), 1)
            self.robot._hear({'reply': self.messages[-1]['id'], 'outcome': 'refused', 'reason': 'Tracker busy'})
            thread.join(1)
        self.assertIsInstance(result[0], ValueError)
        self.assertIn('Tracker busy', str(result[0]))

    def test_halt_does_not_wait_for_reply_and_invalidates_admission_token(self):
        epoch = self.robot.command_epoch
        with patch.object(polybot.os, 'write', self.write):
            thread, result = self.call_in_thread('gimbal', action='aim', seconds=2)
            ident = self.messages[-1]['id']
            self.robot.halt()
            thread.join(1)
            self.assertFalse(thread.is_alive())
            self.assertIsInstance(result[0], OSError)
            self.assertEqual(self.messages[-1]['do'], 'stop')
            before = len(self.messages)
            self.robot.tick()  # even a lost/refused STOP must not renew old aim
            with self.assertRaisesRegex(ValueError, 'invalidated'):
                self.robot.command('emotion', mode='curious', expected_epoch=epoch)
            self.assertEqual(len(self.messages), before)
            self.robot._hear({'reply': ident, 'outcome': 'accepted', 'tracker': {}})
            self.assertIsInstance(result[0], OSError)

    def test_release_preempts_waiter_and_has_its_own_actual_ack(self):
        with patch.object(polybot.os, 'write', self.write):
            first, first_result = self.call_in_thread('gimbal', action='aim', seconds=2)
            second, second_result = self.call_in_thread('gimbal', action='release')
            first.join(1)
            self.assertIsInstance(first_result[0], OSError)
            self.assertEqual(second_result, [])
            self.robot._hear({'reply': self.messages[-1]['id'], 'outcome': 'accepted', 'tracker': {}})
            second.join(1)
        self.assertTrue(second_result[0]['accepted'])

    def test_sdk_disable_preempts_waiter_but_ack_does_not_replace_reported_mode(self):
        with patch.object(polybot.os, 'write', self.write):
            self.robot._state['face_tracking_enabled'] = True
            first, first_result = self.call_in_thread('gimbal', action='aim', seconds=2)
            second, second_result = self.call_in_thread('face_tracking', enabled=False)
            first.join(1)
            self.assertIsInstance(first_result[0], OSError)
            self.assertEqual(second_result, [])
            self.assertEqual(self.messages[-1]['arguments'], {'enabled': False})
            self.robot._hear({'reply': self.messages[-1]['id'], 'outcome': 'accepted', 'tracker': {'mode': 0}})
            second.join(1)
            self.assertTrue(second_result[0]['accepted'])
            self.assertIn('not physical completion', second_result[0]['meaning'])
            self.assertIs(self.robot.describe()['face_tracking_enabled'], True)
            self.robot._hear({'session': 'a' * 32, 'fresh': 'c' * 16, 'state': {
                'tracker_available': True, 'face_tracking_enabled': False,
                'idle_pan_us': 1500, 'idle_tilt_us': 900, 'pan_us': 1600, 'tilt_us': 1000}})
            shown = self.robot.describe()
            self.assertTrue(shown['state_live'])
            self.assertIs(shown['face_tracking_enabled'], False)
            self.assertEqual((shown['pan_us'], shown['idle_pan_us'], shown['idle_tilt_us']), (1600, 1500, 900))
            before = len(self.messages)
            self.robot.halt()
            self.robot._disconnected()
            self.robot._pipe = 124
            self.robot._hear({'session': 'd' * 32, 'fresh': 'e' * 16, 'state': {
                'tracker_available': True, 'face_tracking_enabled': False}})
            self.robot.tick()
            self.assertEqual([m['do'] for m in list(self.messages)[before:]], ['stop'])

    def test_sdk_refuses_unsupported_unavailable_inhibited_or_invalid_tracking_before_sending(self):
        with patch.object(polybot.os, 'write', self.write):
            for value in (0, 1, 'false', None):
                with self.subTest(value=value), self.assertRaises(ValueError):
                    self.robot.command('face_tracking', enabled=value)
            for enabled in (True, False):
                for state, error in (({'tracker_available': True}, ValueError),
                                     ({'tracker_available': False, 'face_tracking_enabled': False}, OSError),
                                     ({'tracker_available': True, 'face_tracking_enabled': False, 'transport_hold': True}, ValueError)):
                    self.robot._state = state
                    with self.subTest(enabled=enabled, state=state), self.assertRaises(error):
                        self.robot.command('face_tracking', enabled=enabled)
        self.assertEqual(list(self.messages), [])

    def test_disconnect_wakes_pending_unknown_and_reconnect_sends_no_action(self):
        with patch.object(polybot.os, 'write', self.write):
            thread, result = self.call_in_thread('emotion', mode='excited')
            self.robot._disconnected()
            thread.join(1)
            self.assertIsInstance(result[0], OSError)
            self.robot._pipe = 124
            self.robot._hear({'session': 'c' * 32, 'fresh': 'd' * 16, 'state': {'command_phase': 'idle'}})
            self.robot.tick()
        self.assertEqual([message['do'] for message in self.messages], ['command'])

    def test_timeout_is_explicit_unknown_and_requests_stop_without_retry(self):
        with patch.object(polybot.os, 'write', self.write), patch.object(polybot, 'COMMAND_S', 0):
            with self.assertRaisesRegex(OSError, 'outcome unknown'):
                self.robot.command('prompt', action='start')
        self.assertEqual([message['do'] for message in self.messages], ['command', 'stop'])

    def test_close_is_final_and_fixed_ssh_command_cannot_copy_the_key(self):
        with patch.object(polybot.os, 'write', self.write):
            self.robot.close()
            with self.assertRaises(OSError):
                self.robot.command('emotion', mode='curious')
            polybot.watch(self.robot, threading.Lock())
        argv = polybot._ssh_arguments(self.robot)
        self.assertIn('StrictHostKeyChecking=yes', argv)
        self.assertIn('HostKeyAlias=pi-control', argv)
        self.assertEqual(argv[-5:], ['sudo', '-n', '/usr/bin/python3', '-I', polybot.HELPER])
        self.assertNotIn('cerberus-stick.key', ' '.join(argv))
        self.assertEqual(self.robot.link(), 'lost')


if __name__ == '__main__':
    unittest.main()
