"""Consumer regressions for station admissions; no SDK, motors, SSH or hardware."""
import copy
import threading
import unittest
from types import SimpleNamespace

from robomap.station.agent_tools import Fleet, Refused, Task
from robomap.station.arm import Arm
from robomap.station.tracker import Tracker


class Clock:
    def __init__(self):
        self.now = 1.

    def __call__(self):
        return self.now


class FixtureArm(Arm):
    can = ['wave', 'graph', 'imu_control']

    def __init__(self, name='arm'):
        # Only the acknowledged public Arm interface; never start its transport.
        self.name = name
        self.problem = ''
        self.connected = True
        self.calls = []
        self.before = None
        self.epoch = 0
        self.pose = [12., -23., 34., -45., 56., -67.]
        self.board = SimpleNamespace(width_m=.2, height_m=.2)
        self.state = {'enabled': False, 'state': 'disabled', 'origin_deg': None,
                      'controlled_joints': [1, 3], 'restored': True, 'problem': None}

    @property
    def imu_epoch(self):
        return self.epoch

    @property
    def imu_state(self):
        return copy.deepcopy(self.state)

    def imu_command(self, action, *, expected_epoch=None, **fields):
        if self.before:
            self.before(action)
        if expected_epoch is not None and expected_epoch != self.epoch:
            raise OSError('STOP/link loss invalidated command admission')
        self.calls.append((action, fields))
        if action == 'enable':
            self.state.update(enabled=True, state='ready', origin_deg=list(self.pose), restored=True)
        elif action == 'engage':
            self.state.update(state='held')
        elif action == 'sample':
            self.state.update(restored=False)
        elif action in ('release', 'disable'):
            self.state.update(enabled=action == 'release', state='returning', restored=False)
        return {'accepted': action == 'sample'}

    def finish_return(self):
        self.state.update(state='ready' if self.state['enabled'] else 'disabled', restored=True)

    def link(self):
        return 'ok' if self.connected else 'lost'

    def halt(self):
        self.epoch += 1
        self.state.update(enabled=False, state='returning', restored=False)

    def tick(self):
        pass

    def hear(self, report):
        self.state.update(report.get('imu', {}))
        self.problem = report.get('problem', '')

    def describe(self):
        return {'link': self.link(), 'problem': self.problem or None, 'imu': self.imu_state}


class ArmFleetTest(unittest.TestCase):
    def setUp(self):
        self.clock = Clock()
        self.arm = FixtureArm()
        self.other = FixtureArm('second')
        self.fleet = Fleet(Tracker(), [self.arm, self.other], monotonic=self.clock)

    def enable(self, name='arm'):
        return self.fleet.call('imu_control', {'robot': name, 'enabled': True})

    def engage(self):
        return self.fleet.imu({'robot': 'arm', 'action': 'engage'})

    def sample(self, held, **fields):
        return self.fleet.imu({'robot': 'arm', 'action': 'sample', 'session': held['session'],
                               'token': held['token'], 'yaw_deg': 4., 'pitch_deg': 2., 'age_ms': 0, **fields})

    def spawn(self, operation):
        outcome = []
        def run():
            try:
                outcome.append(operation())
            except Exception as error:
                outcome.append(error)
        thread = threading.Thread(target=run)
        thread.start()
        self.addCleanup(thread.join, 2)
        return thread, outcome

    def test_voice_tool_is_arm_only_and_strict_boolean(self):
        impostor = SimpleNamespace(name='polybot', kind='polybot', can=['imu_control'], camera='')
        self.fleet.robots['polybot'] = impostor
        tool = next(spec for spec in self.fleet.specs() if spec['name'] == 'imu_control')
        self.assertEqual(tool['inputSchema']['properties']['robot']['enum'], ['arm', 'second'])
        for arguments in ({'robot': 'polybot', 'enabled': True}, {'robot': 'arm', 'enabled': 1}):
            with self.assertRaises(Refused):
                self.fleet.call('imu_control', arguments)
        self.assertEqual(self.arm.calls, [])

    def test_enable_preserves_nonzero_origin_and_duplicate_never_recaptures(self):
        before = self.fleet.imu({'action': 'status'})
        enabled = self.enable()
        self.assertEqual(enabled['imu']['origin_deg'], self.arm.pose)
        self.assertEqual(enabled['imu']['controlled_joints'], [1, 3])
        status = self.fleet.imu({'action': 'status'})
        self.assertTrue(status['enabled'])
        self.assertEqual(status['robot'], 'arm')
        self.assertRegex(status['generation'], r'^[0-9a-f]{32}$')
        self.assertNotEqual(status['generation'], before['generation'])
        self.assertEqual((status['yaw_limit_deg'], status['pitch_limit_deg']), (30, 15))
        self.arm.pose = [1.] * 6
        self.assertEqual(self.enable(), enabled)
        self.assertEqual(self.arm.calls, [('enable', {})])
        with self.assertRaises(Refused):
            self.enable('second')
        self.assertEqual(self.other.calls, [])

    def test_enable_rejects_stop_link_problem_task_and_return(self):
        for reason in ('stop', 'link', 'problem', 'task', 'returning'):
            with self.subTest(reason=reason):
                arm = FixtureArm()
                fleet = Fleet(Tracker(), [arm])
                if reason == 'stop':
                    fleet.press_stop()
                elif reason == 'link':
                    arm.connected = False
                elif reason == 'problem':
                    arm.problem = 'motor fault'
                elif reason == 'task':
                    fleet.latest['arm'] = Task(1, 'arm', 'wave', '1 times')
                else:
                    arm.state['state'] = 'returning'
                with self.assertRaises(Refused):
                    fleet.call('imu_control', {'robot': 'arm', 'enabled': True})
                self.assertEqual(arm.calls, [])

    def test_wave_and_graph_refuse_during_selection_and_physical_return(self):
        self.enable()
        for tool, arguments in (('wave', {}), ('graph', {'function': 'x', 'x_min': 0, 'x_max': 1})):
            with self.assertRaises(Refused):
                self.fleet.call(tool, {'robot': 'arm', **arguments})
        answer = self.fleet.call('imu_control', {'robot': 'arm', 'enabled': False})
        self.assertEqual(answer['imu']['state'], 'returning')
        self.assertFalse(answer['imu']['restored'])
        with self.assertRaises(Refused):
            self.fleet.wave('arm')

    def test_fresh_owner_uses_only_relative_yaw_pitch_and_single_use_tokens(self):
        self.enable()
        held = self.engage()
        self.assertFalse(held['accepted'])
        self.assertEqual([action for action, _ in self.arm.calls], ['enable', 'engage'])
        with self.assertRaises(Refused):
            self.engage()
        with self.assertRaises(Refused):
            self.fleet.imu({'robot': 'second', 'action': 'engage'})
        with self.assertRaises(Refused):
            self.sample(held, session='other')
        with self.assertRaises(Refused):
            self.fleet.imu({'robot': 'arm', 'action': 'release', 'session': 'other'})
        fresh = self.sample(held, yaw_deg=90, pitch_deg=-90)
        self.assertTrue(fresh['accepted'])
        self.assertEqual(self.arm.calls[-1], ('sample', {'yaw_deg': 30, 'pitch_deg': -15}))
        self.assertNotEqual(fresh['token'], held['token'])
        with self.assertRaises(Refused):
            self.sample(held)
        self.assertFalse(self.fleet.imu({'action': 'status'})['enabled'])
        self.assertEqual([action for action, _ in self.arm.calls][-2:], ['release', 'disable'])
        journal = repr(self.fleet.journal.events())
        self.assertNotIn(held['session'], journal)
        self.assertNotIn(held['token'], journal)

    def test_release_restores_original_without_deselecting_and_reclutch_waits_for_return(self):
        original = self.enable()['imu']['origin_deg']
        held = self.engage()
        self.sample(held)
        answer = self.fleet.imu({'robot': 'arm', 'action': 'release', 'session': held['session']})
        self.assertEqual(answer['state'], 'released')
        self.assertEqual(answer['imu']['origin_deg'], original)
        self.assertFalse(answer['imu']['restored'])
        self.assertTrue(self.fleet.imu({'action': 'status'})['enabled'])
        with self.assertRaises(Refused):
            self.engage()
        self.arm.finish_return()
        self.assertNotEqual(self.engage()['session'], held['session'])
        self.assertEqual([action for action, _ in self.arm.calls].count('enable'), 1)

    def test_b_disable_without_clutch_deselects_before_return_completes(self):
        self.enable()
        generation = self.fleet.imu({'action': 'status'})['generation']
        answer = self.fleet.imu({'robot': 'arm', 'action': 'disable'})
        self.assertEqual(answer['state'], 'disabled')
        self.assertEqual(answer['imu']['state'], 'returning')
        self.assertFalse(answer['imu']['restored'])
        status = self.fleet.imu({'action': 'status'})
        self.assertFalse(status['enabled'])
        self.assertNotEqual(status['generation'], generation)
        with self.assertRaises(Refused):
            self.engage()
        self.arm.finish_return()
        self.assertTrue(self.fleet.get_state()['robots'][0]['imu']['restored'])

    def test_invalid_or_stale_samples_restore_and_never_reach_motion(self):
        for field in ({'age_ms': 101}, {'age_ms': -1}, {'yaw_deg': float('nan')},
                      {'pitch_deg': float('inf')}, {'yaw_deg': True}, {'age_ms': 10 ** 1000}):
            with self.subTest(field=field):
                self.arm.finish_return()
                self.enable()
                held = self.engage()
                before = len(self.arm.calls)
                with self.assertRaises(Refused):
                    self.sample(held, **field)
                self.assertEqual([action for action, _ in self.arm.calls[before:]], ['release', 'disable'])
        self.arm.finish_return()
        self.enable()
        held = self.engage()
        self.clock.now += .5
        generation = self.fleet.arm_imu.generation
        self.fleet.tick()  # The watchdog expires selection; status itself is strictly read-only.
        before = list(self.arm.calls)
        status = self.fleet.imu({'action': 'status'})
        self.assertFalse(status['enabled'])
        self.assertNotEqual(status['generation'], generation)
        self.assertEqual(self.arm.calls, before)
        with self.assertRaises(Refused):
            self.sample(held)
        self.assertEqual(self.arm.calls[-2:], [('release', {}), ('disable', {})])

    def test_stop_fault_and_link_loss_require_explicit_new_enable(self):
        for reason in ('stop', 'fault', 'link'):
            with self.subTest(reason=reason):
                arm = FixtureArm()
                fleet = Fleet(Tracker(), [arm])
                fleet.imu_control('arm', True)
                held = fleet.imu({'robot': 'arm', 'action': 'engage'})
                if reason == 'stop':
                    fleet.stop('arm')
                elif reason == 'fault':
                    fleet.hear(arm, {'imu': {'state': 'fault', 'problem': 'motor fault'}})
                else:
                    arm.connected = False
                fleet.tick()
                self.assertFalse(fleet.imu({'action': 'status'})['enabled'])
                arm.connected, arm.problem = True, ''
                arm.finish_return()
                self.assertFalse(fleet.imu({'action': 'status'})['enabled'])
                with self.assertRaises(Refused):
                    fleet.imu({'robot': 'arm', 'action': 'sample', 'session': held['session'],
                               'token': held['token'], 'yaw_deg': 0, 'pitch_deg': 0, 'age_ms': 0})

    def test_transport_epoch_closes_stop_between_admission_and_enable_write(self):
        def before(action):
            if action == 'enable':
                self.arm.before = None
                self.fleet.press_stop()
                self.fleet.release()
        self.arm.before = before
        with self.assertRaises(Refused):
            self.enable()
        self.assertNotIn('enable', [action for action, _ in self.arm.calls])
        self.assertFalse(self.fleet.imu({'action': 'status'})['enabled'])

    def test_late_sample_is_refused_and_disable_invalidates_before_waiting_for_rpc(self):
        self.enable()
        held = self.engage()
        entered, finish = threading.Event(), threading.Event()
        def before(action):
            if action == 'sample':
                entered.set()
                if not finish.wait(2):
                    raise OSError('fixture sample wait timed out')
        self.arm.before = before
        sample_thread, sampled = self.spawn(lambda: self.sample(held))
        self.assertTrue(entered.wait(2))
        disable_thread, disabled = self.spawn(lambda: self.fleet.imu_control('arm', False))
        try:
            with self.fleet.changed:
                self.assertTrue(self.fleet.changed.wait_for(lambda: self.fleet.arm_imu.target is None, 2))
            self.assertFalse(self.fleet.imu({'action': 'status'})['enabled'])
        finally:
            finish.set()
        sample_thread.join(2)
        disable_thread.join(2)
        self.assertFalse(sample_thread.is_alive())
        self.assertFalse(disable_thread.is_alive())
        self.assertIsInstance(sampled[0], Refused)
        self.assertIsInstance(disabled[0], dict)
        self.assertEqual(self.arm.calls[-1], ('disable', {}))
        self.assertNotIn('sample', [action for action, _ in self.arm.calls])

    def test_reports_remain_unblocked_during_acknowledged_rpc(self):
        reported = threading.Event()
        def before(action):
            if action == 'enable':
                thread, _ = self.spawn(lambda: (self.fleet.get_state(), reported.set()))
                self.assertTrue(reported.wait(2))
                thread.join(2)
        self.arm.before = before
        self.enable()

    def test_late_rpc_ack_never_fabricates_sample_acceptance(self):
        self.enable()
        held = self.engage()
        def before(action):
            if action == 'sample':
                self.clock.now += .51
        self.arm.before = before
        with self.assertRaises(Refused):
            self.sample(held)
        self.assertFalse(self.fleet.imu({'action': 'status'})['enabled'])
        self.assertEqual(self.arm.calls[-2:], [('release', {}), ('disable', {})])

    def test_duplicate_pending_enable_never_recaptures_or_selects_another_arm(self):
        entered, finish = threading.Event(), threading.Event()
        def before(action):
            if action == 'enable':
                entered.set()
                if not finish.wait(2):
                    raise OSError('fixture enable wait timed out')
        self.arm.before = before
        thread, outcome = self.spawn(self.enable)
        try:
            self.assertTrue(entered.wait(2))
            self.assertFalse(self.fleet.imu({'action': 'status'})['enabled'])
            with self.assertRaises(Refused):
                self.enable()
            with self.assertRaises(Refused):
                self.enable('second')
        finally:
            finish.set()
        thread.join(2)
        self.assertFalse(thread.is_alive())
        self.assertIsInstance(outcome[0], dict)
        self.assertEqual(self.arm.calls, [('enable', {})])
        self.assertEqual(self.other.calls, [])

    def test_release_during_pending_sample_never_returns_a_fresh_held_receipt(self):
        self.enable()
        held = self.engage()
        entered, finish = threading.Event(), threading.Event()
        def before(action):
            if action == 'sample':
                entered.set()
                if not finish.wait(2):
                    raise OSError('fixture sample wait timed out')
        self.arm.before = before
        sample_thread, sampled = self.spawn(lambda: self.sample(held))
        self.assertTrue(entered.wait(2))
        release_thread, released = self.spawn(
            lambda: self.fleet.imu({'robot': 'arm', 'action': 'release', 'session': held['session']}))
        try:
            with self.fleet.changed:
                self.assertTrue(self.fleet.changed.wait_for(lambda: self.fleet.arm_imu.session is None, 2))
        finally:
            finish.set()
        sample_thread.join(2)
        release_thread.join(2)
        self.assertFalse(sample_thread.is_alive())
        self.assertFalse(release_thread.is_alive())
        self.assertIsInstance(sampled[0], Refused)
        self.assertIsInstance(released[0], Refused)
        self.assertFalse(self.fleet.imu({'action': 'status'})['enabled'])
        self.assertEqual(self.arm.calls[-1], ('disable', {}))


if __name__ == '__main__':
    unittest.main()
