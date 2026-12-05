"""HTTP -> Fleet -> paired Controller fixtures; sockets stay on loopback."""
import json
import time
import unittest
import urllib.error
import urllib.request
from datetime import datetime, timezone

from robomap.station.agent_tools import Fleet
from robomap.station.chat import Chat
from robomap.station.lamp_imu import Controller, Service
from robomap.station.lampos import Lamp
from robomap.station.server import serve
from robomap.station.settings import Lamp as Config, SettingsError, parse
from robomap.station.tracker import Tracker


class SDK:
    def __init__(self):
        self.requests = []
        self.callbacks = {}

    async def on(self, name, callback):
        self.callbacks[name] = callback
        if name == 'body.state':
            callback({'at': datetime.now(timezone.utc).isoformat(),
                      'joints': {'yaw': {'deg': 20.}, 'pitch': {'deg': 10.}}})

    async def body_info(self):
        return {'known': True}

    async def request(self, op, **fields):
        self.requests.append((op, fields))
        return {'lease': 'l_81'} if op == 'lease.take' else {'ok': True}

    async def close(self):
        pass


class InboxTest(unittest.TestCase):
    def setUp(self):
        config = Config(manual=True)
        self.sdk = SDK()
        async def connect(config):
            return self.sdk
        self.robot = Lamp(config)
        self.robot.manual = Service(config, controller=Controller(config, connect=connect))
        self.tracker = Tracker()
        self.fleet = Fleet(self.tracker, [self.robot])
        self.servers = serve(self.tracker, self.fleet, Chat('http://127.0.0.1:1', None, self.fleet.journal),
                             'live', 0, ('127.0.0.1', 0, 'fixture-token'))
        self.url = 'http://127.0.0.1:' + str(self.servers[1].server_port) + '/api/lamp-imu'

    def tearDown(self):
        self.robot.close()
        for server in self.servers:
            server.shutdown()
            server.server_close()

    def post(self, message, token='fixture-token', content='application/json'):
        request = urllib.request.Request(self.url, json.dumps(message).encode(),
                                         {'Content-Type': content, 'Authorization': 'Bearer ' + token})
        try:
            reply = urllib.request.urlopen(request, timeout=3)
        except urllib.error.HTTPError as error:
            reply = error
        with reply:
            return reply.status, json.load(reply)

    def test_auth_type_and_stop_gate_precede_lease_admission(self):
        message = {'robot': 'lamp', 'action': 'engage'}
        self.assertEqual(self.post(message, token='wrong')[0], 401)
        self.assertEqual(self.post(message, content='text/plain')[0], 415)
        self.fleet.press_stop()
        self.assertEqual(self.post(message)[0], 409)
        self.assertEqual(self.sdk.requests, [])
        self.fleet.release()
        status, engaged = self.post(message)
        self.assertEqual(status, 200)
        self.assertFalse(engaged['accepted'])
        self.assertEqual([op for op, _ in self.sdk.requests], ['lease.take'])
        self.fleet.press_stop()
        time.sleep(.05)
        status, _ = self.post({'robot': 'lamp', 'action': 'sample', 'session': engaged['session'],
                               'token': engaged['token'], 'yaw_deg': 1, 'pitch_deg': 1, 'age_ms': 0})
        self.assertEqual(status, 409)
        self.assertNotIn('joints', [op for op, _ in self.sdk.requests])
        self.assertNotIn('lease.renew', [op for op, _ in self.sdk.requests])
        self.assertIn(('lease.release', {'lease': 'l_81'}), self.sdk.requests)
        journal = repr(self.fleet.journal.events())
        self.assertNotIn(engaged['session'], journal)
        self.assertNotIn(engaged['token'], journal)

    def test_release_works_without_stop_and_wrong_session_never_releases(self):
        _, engaged = self.post({'robot': 'lamp', 'action': 'engage'})
        status, _ = self.post({'robot': 'lamp', 'action': 'release', 'session': 'other'})
        self.assertEqual(status, 409)
        self.assertEqual([op for op, _ in self.sdk.requests], ['lease.take'])
        status, answer = self.post({'robot': 'lamp', 'action': 'release', 'session': engaged['session']})
        self.assertEqual((status, answer), (200, {'state': 'released'}))
        self.assertEqual(self.sdk.requests[-1], ('lease.release', {'lease': 'l_81'}))

    def test_manual_requires_explicit_enable_and_inbox_auth_config(self):
        with self.assertRaises(SettingsError):
            parse('[lamp]\nmanual=true')
        self.assertFalse(parse('[lamp]').lamp.manual)
        self.robot.manual.close()
        self.robot.manual = None
        status, answer = self.post({'robot': 'lamp', 'action': 'engage'})
        self.assertEqual(status, 409)
        self.assertIn('disabled', answer['error'])
        self.assertEqual(self.sdk.requests, [])


if __name__ == '__main__':
    unittest.main()
