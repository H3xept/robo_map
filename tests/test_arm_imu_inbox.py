"""Generic authenticated inbox routing against a deterministic arm consumer fixture."""
import json
import unittest
import urllib.error
import urllib.request
from types import SimpleNamespace
from unittest.mock import Mock, patch

from robomap.station.agent_tools import Fleet
from robomap.station.chat import Chat
from robomap.station.server import serve
from robomap.station.tracker import Tracker
from tests.test_arm_imu_fleet import Clock, FixtureArm


class ArmInboxTest(unittest.TestCase):
    def setUp(self):
        self.arm = FixtureArm()
        self.clock = Clock()
        self.tracker = Tracker()
        self.fleet = Fleet(self.tracker, [self.arm], monotonic=self.clock)
        self.servers = serve(self.tracker, self.fleet, Chat('http://127.0.0.1:1', None, self.fleet.journal),
                             'live', 0, ('127.0.0.1', 0, 'fixture-token'))

    def tearDown(self):
        for server in self.servers:
            server.shutdown()
            server.server_close()

    def post(self, message, *, token='fixture-token', content='application/json', inbox=True, path='/api/imu'):
        server = self.servers[int(inbox)]
        body = message if isinstance(message, bytes) else json.dumps(message).encode()
        request = urllib.request.Request(f'http://127.0.0.1:{server.server_port}{path}', body,
                                         {'Content-Type': content, 'Authorization': 'Bearer ' + token,
                                          'Host': '127.0.0.1:0'})
        try:
            reply = urllib.request.urlopen(request, timeout=3)
        except urllib.error.HTTPError as error:
            reply = error
        with reply:
            return reply.status, json.load(reply)

    def test_status_is_authenticated_read_only_bounded_and_not_a_loopback_endpoint(self):
        self.assertEqual(self.post({'action': 'status'}, token='wrong')[0], 401)
        self.assertEqual(self.post({'action': 'status'}, content='text/plain')[0], 415)
        self.assertEqual(self.post({'action': 'status'}, inbox=False)[0], 404)
        self.assertEqual(self.post(b'')[0], 413)
        self.assertEqual(self.post(b' ' * 1025)[0], 413)
        self.assertEqual(self.post(b'not-json')[0], 409)
        self.assertEqual(self.post({'action': 'status', 'robot': 'arm'})[0], 409)
        code, status = self.post({'action': 'status'})
        self.assertEqual(code, 200)
        self.assertEqual(set(status), {'enabled', 'robot', 'generation', 'yaw_limit_deg', 'pitch_limit_deg'})
        self.assertFalse(status['enabled'])
        self.assertIsNone(status['robot'])
        self.assertEqual(self.arm.calls, [])
        self.fleet.press_stop()
        self.assertEqual(self.post({'action': 'status'})[0], 200)
        self.assertEqual(self.arm.calls, [])

    def test_voice_mcp_selection_drives_generic_wire_engage_sample_release_disable(self):
        request = {'jsonrpc': '2.0', 'id': 1, 'method': 'tools/call',
                   'params': {'name': 'imu_control', 'arguments': {'robot': 'arm', 'enabled': True}}}
        code, answer = self.post(request, inbox=False, path='/mcp')
        self.assertEqual(code, 200)
        self.assertFalse(answer['result']['isError'])
        _, status = self.post({'action': 'status'})
        self.assertEqual((status['enabled'], status['robot']), (True, 'arm'))
        before = list(self.arm.calls)
        self.post({'action': 'status'})
        self.assertEqual(self.arm.calls, before)
        self.assertEqual(self.post({'robot': 'unknown', 'action': 'engage'})[0], 409)
        code, held = self.post({'robot': 'arm', 'action': 'engage'})
        self.assertEqual(code, 200)
        self.assertEqual(held['state'], 'held')
        self.assertRegex(held['session'], r'^[0-9a-f]{32}$')
        self.assertRegex(held['token'], r'^[0-9a-f]{32}$')
        self.assertEqual(self.post({'robot': 'arm', 'action': 'engage'})[0], 409)
        sample = {'robot': 'arm', 'action': 'sample', 'session': held['session'], 'token': held['token'],
                  'yaw_deg': 3, 'pitch_deg': -2, 'age_ms': 0}
        code, accepted = self.post(sample)
        self.assertEqual((code, accepted['accepted']), (200, True))
        self.assertEqual(self.arm.calls[-1], ('sample', {'yaw_deg': 3, 'pitch_deg': -2}))
        code, released = self.post({'robot': 'arm', 'action': 'release', 'session': held['session']})
        self.assertEqual((code, released['state']), (200, 'released'))
        self.assertEqual(released['imu']['state'], 'returning')
        self.assertFalse(released['imu']['restored'])
        code, disabled = self.post({'robot': 'arm', 'action': 'disable'})
        self.assertEqual((code, disabled['state']), (200, 'disabled'))
        self.assertFalse(disabled['imu']['restored'])
        self.assertFalse(self.post({'action': 'status'})[1]['enabled'])
        self.assertEqual(self.post(sample)[0], 409)
        journal = repr(self.fleet.journal.events())
        self.assertNotIn(held['session'], journal)
        self.assertNotIn(held['token'], journal)

    def test_receive_age_guard_applies_to_every_action_including_status_and_disable(self):
        self.fleet.imu_control('arm', True)
        _, held = self.post({'robot': 'arm', 'action': 'engage'})
        actions = [{'action': 'status'}, {'robot': 'arm', 'action': 'engage'},
                   {'robot': 'arm', 'action': 'sample', 'session': held['session'], 'token': held['token'],
                    'yaw_deg': 1, 'pitch_deg': 1, 'age_ms': 0},
                   {'robot': 'arm', 'action': 'release', 'session': held['session']},
                   {'robot': 'arm', 'action': 'disable'}]
        before = list(self.arm.calls)
        for message in actions:
            with self.subTest(action=message['action']):
                monotonic = Mock(side_effect=[1., 1.101])
                with patch('robomap.station.server.time', SimpleNamespace(monotonic=monotonic)):
                    code, answer = self.post(message)
                self.assertEqual(code, 409)
                self.assertIn('stale', answer['error'])
        self.assertEqual(self.arm.calls, before)

    def test_stop_invalidates_stream_and_fresh_engage_cannot_rearm_it(self):
        self.fleet.imu_control('arm', True)
        _, held = self.post({'robot': 'arm', 'action': 'engage'})
        self.fleet.press_stop()
        self.assertEqual(self.post({'robot': 'arm', 'action': 'engage'})[0], 409)
        self.assertEqual(self.post({'robot': 'arm', 'action': 'sample', 'session': held['session'],
                                    'token': held['token'], 'yaw_deg': 1, 'pitch_deg': 1, 'age_ms': 0})[0], 409)
        self.fleet.release()
        self.arm.finish_return()
        self.assertFalse(self.post({'action': 'status'})[1]['enabled'])
        self.assertEqual(self.post({'robot': 'arm', 'action': 'engage'})[0], 409)
        self.assertNotIn('sample', [action for action, _ in self.arm.calls])


if __name__ == '__main__':
    unittest.main()
