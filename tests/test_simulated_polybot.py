"""The real Polybot adapter and helper against the simulated onboard tracker: no SSH, robot or network."""
import threading
import time
import unittest
from unittest.mock import patch

from robomap.station import polybot, settings
from robomap.station.simulated.polybot import EXPRESSIONS, HOME

SCALE = .2      # expressions and prompts take a fifth of their time on the robot


class SimulatedPolybotTest(unittest.TestCase):
    def setUp(self):
        patcher = patch.object(polybot, 'SIMULATOR', polybot.SIMULATOR + ('--scale', str(SCALE)))
        patcher.start()
        self.addCleanup(patcher.stop)
        self.robot = polybot.Polybot(settings.Polybot('polybot.local', simulated=True))
        self.watch = threading.Thread(target=polybot.watch, args=(self.robot, threading.Lock()), daemon=True)
        self.stopped = threading.Event()
        self.ticker = threading.Thread(target=self.tick, daemon=True)
        self.addCleanup(self.stop)

    def tick(self):
        # The station tick, which sends the heartbeats.
        while not self.stopped.wait(.02):
            self.robot.tick()

    def stop(self):
        self.stopped.set()
        self.robot.close()
        for thread in (self.watch, self.ticker):
            if thread.ident is not None:
                thread.join(5)

    def start(self):
        self.watch.start()
        self.ticker.start()
        self.until(lambda state: state['link'] == 'ok' and state['state_live'], 5)
        time.sleep(2 * polybot.PING_S)      # the helper admits commands only after a fresh heartbeat

    def until(self, check, seconds=3.):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            state = self.robot.describe()
            if check(state):
                return state
            time.sleep(.02)
        self.fail(f'The state never matched: {self.robot.describe()}')

    def command(self, kind, **arguments):
        # A heartbeat can hold the one tracker exchange for a few ms; the helper then refuses without side effects.
        for _ in range(20):
            try:
                return self.robot.command(kind, **arguments)
            except ValueError as refusal:
                if 'command was not queued' not in str(refusal):
                    raise
            time.sleep(.03)
        self.fail('The helper stayed busy.')

    def test_emotion_names_itself_until_it_ends_then_aim_moves_gimbal_and_makes_expressions_busy(self):
        self.start()
        self.assertTrue(self.robot.command('emotion', mode='curious')['accepted'])
        started = time.monotonic()
        state = self.until(lambda state: state.get('expression') == 'curious')
        self.assertEqual(state['command_phase'], 'idle')
        self.until(lambda state: state.get('expression') is None, 3)
        self.assertGreater(time.monotonic() - started, .8 * EXPRESSIONS['curious'][0] * SCALE)

        self.assertTrue(self.command('gimbal', action='aim', pan=600, tilt=0, seconds=1)['accepted'])
        state = self.until(lambda state: state.get('stick_manual') and state.get('pan_us', 0) > HOME[0] + 50)
        self.assertEqual(state['target'], {'pan': 600, 'tilt': 0})
        with self.assertRaisesRegex(ValueError, 'busy'):
            self.robot.command('emotion', mode='love')
        # The refusal or the end of the lease releases the gimbal to the tracker, which brings it home.
        self.until(lambda state: not state.get('stick_manual') and state['target'] is None)
        self.until(lambda state: (state['pan_us'], state['tilt_us']) == HOME)

    def test_prompt_goes_through_its_phases_and_face_tracking_switches(self):
        self.start()
        self.assertTrue(self.command('face_tracking', enabled=True)['accepted'])
        self.until(lambda state: state.get('face_tracking_enabled') is True)
        self.assertTrue(self.command('prompt', action='start')['accepted'])
        self.until(lambda state: state['command_phase'] == 'dictating')
        answer = self.command('prompt', action='finish')
        self.assertIn('submitting', answer['meaning'])
        self.until(lambda state: state['command_phase'] in ('draining', 'submitting'))
        self.until(lambda state: state['command_phase'] == 'idle')
        self.assertTrue(self.command('face_tracking', enabled=False)['accepted'])
        self.until(lambda state: state.get('face_tracking_enabled') is False)

    def test_close_ends_watch_and_simulator(self):
        self.start()
        process = self.robot._process
        self.robot.close()
        self.watch.join(3)
        self.assertFalse(self.watch.is_alive())
        self.assertEqual(process.poll(), 0)       # the simulator ended on its own after SIGTERM
        self.assertEqual(self.robot.link(), 'lost')

    def test_close_before_connect_ends_watch(self):
        self.watch.start()
        self.robot.close()
        self.watch.join(3)
        self.assertFalse(self.watch.is_alive())
        self.assertIsNone(self.robot._process)


if __name__ == '__main__':
    unittest.main()
