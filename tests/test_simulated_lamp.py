"""The real lamp adapters (lampos.Lamp, lampos.watch, lamp_control.Service) against the simulated lamp of the station.
No lampOS kit, no SDK, no network."""
import threading
import time
import unittest

from robomap.station import lampos
from robomap.station.lamp_control import Service
from robomap.station.lampos import Lamp
from robomap.station.settings import Lamp as Config
from robomap.station.simulated import lamp as simulated


def until(predicate, seconds=2.):
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(.01)
    return predicate()


class SimulatedLampTest(unittest.TestCase):
    def setUp(self):
        # Each test has its own lamp: the simulated body of a name lives as long as the process.
        self.config = Config(name='sim-' + self.id().rsplit('.', 1)[-1], control=True, simulated=True)
        self.body = simulated.body(self.config.name)
        self.body.pace = 20.
        self.robot = Lamp(self.config, control=Service(self.config))
        self.addCleanup(self.robot.close)
        self.watch = threading.Thread(target=lampos.watch, args=(self.robot,), daemon=True)
        self.watch.start()
        self.assertTrue(until(lambda: self.robot.link() == 'ok'))

    def command(self, kind, **args):
        return self.robot.command(kind, expected_epoch=self.robot.command_epoch, **args)

    def readback(self, topic):
        return self.robot.describe()['readback'].get(topic, {}).get('value')

    def move(self, poses):
        return self.robot.control.move(poses, 500, epoch=self.robot.control.epoch)

    def test_gesture_plays_for_its_time_and_ends_on_the_gesture_topic(self):
        self.body.pace = 5.                                   # a nod of 0.6 s
        self.assertEqual(self.command('lamp_gesture', gesture='nod')['response'], {'sent': True})
        self.assertEqual(self.body.playing(), 'nod')
        self.assertTrue(until(lambda: (self.readback('body/gesture') or {}).get('state') == 'over'))
        self.assertEqual(self.readback('body/gesture')['name'], 'nod')
        self.assertEqual(self.body.playing(), '')
        self.assertIn('position', self.readback('body/joint_states'))

    def test_say_waits_for_the_words_and_a_muted_lamp_refuses(self):
        self.assertEqual(self.command('lamp_say', text='Hello there')['response'], {'outcome': 'spoken'})
        self.body.muted = True
        self.assertEqual(self.command('lamp_say', text='Hello')['response']['outcome'], 'refused')

    def test_light_shows_on_the_ring_until_released(self):
        answer = self.command('lamp_light', action='set', colour='blue', level=4, seconds=5)
        self.assertTrue(answer['requested'])
        self.assertTrue(until(lambda: self.readback('light/drawn') == {'on': True, 'colour': 'blue', 'level': 4}))
        self.command('lamp_light', action='release')
        self.assertTrue(until(lambda: (self.readback('light/drawn') or {}).get('on') is False))

    def test_move_through_the_control_link_finishes_and_frees_the_body(self):
        ended = self.move([{'yaw': 10., 'pitch': 0.}])
        self.assertEqual(ended['how'], 'finished')
        self.assertEqual(ended['seconds'], 1.5)
        self.assertEqual(self.robot.describe()['control_link']['state'], 'ready')
        self.command('lamp_gesture', gesture='nod')            # the lease went back: the body takes a gesture again
        self.assertEqual(self.body.playing(), 'nod')

    def test_stop_cuts_a_move_short_and_a_gesture_meanwhile_is_dropped_busy(self):
        self.body.pace = 1.                                   # a real 1.5 s move
        result = {}
        thread = threading.Thread(target=lambda: result.update(self.move([{'yaw': 20.}])))
        thread.start()
        self.addCleanup(thread.join, 3)
        self.assertTrue(until(lambda: self.body.playing() == 'control'))
        self.command('lamp_gesture', gesture='nod')
        self.assertTrue(until(lambda: (self.readback('body/gesture') or {}).get('state') == 'dropped'))
        self.assertIn('busy', self.readback('body/gesture')['why'])
        self.robot.halt()
        thread.join(2)
        self.assertEqual((result['how'], result['why']), ('cut_short', 'stop'))
        self.assertTrue(until(lambda: self.robot.describe()['control_link']['state'] == 'off'))
        self.assertEqual(self.body.playing(), '')

    def test_imu_aim_turns_the_head_under_a_short_lease(self):
        control = self.robot.control
        control.start()
        self.assertFalse(control.aim(0, 0, epoch=control.epoch))     # takes the lease; sends no target
        time.sleep(.25)
        self.assertTrue(control.aim(1000, 0, epoch=control.epoch))
        self.assertTrue(until(lambda: self.body.pose()[0] > .5))
        self.assertEqual(control.describe()['state'], 'held')

    def test_close_ends_the_watch_the_control_loop_and_the_simulator(self):
        name = f'simulated lamp {self.config.name}'
        self.assertTrue(any(thread.name == name for thread in threading.enumerate()))
        self.robot.close()
        self.watch.join(3)
        self.assertFalse(self.watch.is_alive())
        self.assertFalse(self.robot.control._thread.is_alive())
        self.assertFalse(any(thread.name == name and thread.is_alive() for thread in threading.enumerate()))

    def test_close_before_the_watch_connects_ends_the_watch(self):
        robot = Lamp(self.config, control=Service(self.config))
        robot.close()
        watch = threading.Thread(target=lampos.watch, args=(robot,), daemon=True)
        watch.start()
        watch.join(3)
        self.assertFalse(watch.is_alive())
        self.assertEqual(robot.link(), 'lost')


if __name__ == '__main__':
    unittest.main()
