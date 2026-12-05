"""Offline consumer fixtures from the pinned current lampOS service/topic contracts."""
import unittest

from robomap.station.agent_tools import Fleet, Refused
from robomap.station.lampos import Lamp
from robomap.station.settings import Lamp as Config, SettingsError, parse
from robomap.station.tracker import Tracker


class Glow:
    shown = None

    def __init__(self):
        self.released = False

    def release(self):
        self.released = True


class Bridge:
    closed = False

    def __init__(self):
        self.requests = []
        self.failure = None
        self.glows = []

    def gesture(self, name, **options):
        self.requests.append(('body/mood', {'gesture': name, **options}))
        if self.failure:
            raise self.failure
        return {'sent': True}

    def call(self, name, request, **options):
        self.requests.append((name, request))
        return {'outcome': 'refused', 'why': 'the lamp is muted'}

    def light(self, colour, level, **options):
        self.requests.append(('light/request', {'colour': colour, 'level': level, **options}))
        if self.glows:
            self.glows[-1].release()
        glow = Glow()
        self.glows.append(glow)
        return glow


class LampTest(unittest.TestCase):
    def setUp(self):
        self.now = 10.
        self.robot = Lamp(Config(), clock=lambda: self.now)
        self.bridge = Bridge()
        self.robot.attach(self.bridge)
        self.fleet = Fleet(Tracker(), [self.robot])

    def call(self, tool, **args):
        return self.fleet.call(tool, {'robot': 'lamp', **args})

    def test_voice_refusal_and_gesture_acceptance_are_not_successful_motion(self):
        say = self.call('lamp_say', text='Hello')
        self.assertEqual(say['response']['outcome'], 'refused')
        self.assertIn('muted', say['response']['why'])
        gesture = self.call('lamp_gesture', gesture='nod')
        self.assertEqual(gesture['completion'], 'not confirmed')
        request = self.bridge.requests[-1][1]
        self.assertFalse(request['wait'])
        self.assertEqual(request['priority'], 'skill')
        self.assertEqual(request['source'], 'skill:robomap')

    def test_timeout_is_not_replayed_and_stop_invalidates_captured_admission(self):
        self.bridge.failure = TimeoutError('outcome unknown')
        with self.assertRaisesRegex(Refused, 'unknown'):
            self.call('lamp_gesture', gesture='nod')
        self.assertEqual(len(self.bridge.requests), 1)
        epoch = self.robot.command_epoch
        self.fleet.press_stop()
        with self.assertRaises(OSError):
            self.robot.command('lamp_gesture', expected_epoch=epoch, gesture='nod')
        self.assertEqual(len(self.bridge.requests), 1)
        with self.assertRaisesRegex(Refused, 'STOP'):
            self.call('lamp_say', text='Hello')
        self.call('lamp_light', action='release')

    def test_claim_replacement_release_and_freshness(self):
        for colour in ('warm', 'blue'):
            answer = self.call('lamp_light', action='set', colour=colour, seconds=2)
            self.assertIsNone(answer['shown'])
        self.assertTrue(self.bridge.glows[0].released)
        self.call('lamp_light', action='release')
        self.assertTrue(self.bridge.glows[1].released)
        message = {'name': ['head_pitch'], 'position': [-.21168934872821848]}
        self.robot.hear('body/joint_states', message)
        message['position'][0] = 999
        self.now += 1
        shown = self.fleet.get_state()['robots'][0]
        self.assertIsNone(shown['pose'])
        reading = shown['readback']['body/joint_states']
        self.assertTrue(reading['old'])
        self.assertAlmostEqual(reading['value']['position'][0], -.21168934872821848)

    def test_bad_units_types_and_utf8_bounds_never_send(self):
        cases = [('lamp_say', {'text': 'é' * 451}), ('lamp_say', {'text': 'a\x7fb'}),
                 ('lamp_light', {'action': 'set', 'level': True}),
                 ('lamp_light', {'action': 'set', 'seconds': float('nan')}),
                 ('lamp_light', {'action': 'set', 'seconds': 31}),
                 ('lamp_gesture', {'gesture': 'scanning'}),
                 ('lamp_gesture', {'gesture': 'nod', 'priority': 'person'})]
        for tool, args in cases:
            with self.subTest(tool=tool, args=args), self.assertRaises(Refused):
                self.call(tool, **args)
        self.assertEqual(self.bridge.requests, [])

    def test_public_label_is_a_host_not_password_or_pairing_code(self):
        config = parse('[lamp]\nhost="lamp-340d.local"')
        self.assertEqual(config.lamp.host, 'lamp-340d.local')
        for text in ('[lamp]\nhost="ws://lamp-340d.local:8765"',
                     '[lamp]\npassword="340d"', '[lamp]\nname="polybot"\n[polybot]\nhost="pi"'):
            with self.assertRaises(SettingsError):
                parse(text)
