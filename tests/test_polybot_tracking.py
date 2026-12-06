"""Run the shipped tracker loop against deterministic camera, UDP and PWM devices."""
import importlib
import sys
import types
import unittest
from collections import deque
from contextlib import ExitStack
from unittest.mock import Mock, patch

from robomap.devices.polybot_tracker import stick_control, stick_motion


class DatagramSocket:
    def __init__(self):
        self.incoming = deque()
        self.replies = []

    def setblocking(self, _value):
        pass

    def bind(self, _address):
        pass

    def recvfrom(self, _size):
        if not self.incoming:
            raise BlockingIOError
        return self.incoming.popleft(), ('127.0.0.1', 12345)

    def sendto(self, packet, _peer):
        self.replies.append(packet)

    def close(self):
        pass


class Eyes:
    def __init__(self, _port):
        self.commands = []
        self.poses = []

    def command(self, command):
        self.commands.append(command)

    def pose(self, *pose):
        self.poses.append(pose)

    def close(self):
        pass


class Voice:
    def __init__(self):
        self.command_state = {'phase': 'idle', 'session_id': 0}
        self.prompt_requested = False
        self.error = None
        self.keywords = deque()
        self.listening = False
        self.feedback = 0

    def start(self):
        pass

    def close(self):
        pass

    def update(self, enabled, _now=None):
        self.listening = enabled

    def take(self):
        return self.keywords.popleft() if self.keywords else None

    def request_prompt(self, action):
        if action == 'start' and self.command_state['phase'] == 'idle':
            self.command_state = {'phase': 'dictating', 'session_id': self.command_state['session_id'] + 1}
            return True
        if action == 'finish' and self.command_state['phase'] == 'dictating':
            self.command_state = {**self.command_state, 'phase': 'submitting'}
            return True
        if action == 'cancel' and self.command_state['phase'] in ('dictating', 'draining'):
            self.command_state = {**self.command_state, 'phase': 'idle'}
            return True
        return False

    def finish_feedback(self):
        self.feedback += 1
        self.command_state = {**self.command_state, 'phase': 'idle'}


class CommandEyes:
    def __init__(self, *_args):
        self.ready_to_connect = True
        self.failed_device = None
        self.visible_key = (0, 'idle')
        self.visible_at = None
        self.error = None
        self.requests = []

    def start(self):
        pass

    def close(self):
        pass

    def update(self, _eyes, phase, session):
        self.requests.append((session, phase))
        self.visible_key = (session, phase)
        self.visible_at = 0.0


class Audio:
    """Deterministic playback transport; the shipped worker has separate race tests."""
    def __init__(self, harness):
        self.harness = harness
        self.plays = []
        self.cancelled = []
        self.playing = self.last = self.error = None
        self.until = self.guard_until = float("-inf")

    def start(self):
        pass

    def play(self, emotion):
        self.plays.append(emotion)
        if self.error:
            return 0.
        self.playing = emotion
        self.until = self.harness.now + .35
        self.guard_until = self.until + .3
        return .35

    def cancel(self):
        if self.playing and self.harness.now < self.until:
            self.cancelled.append(self.playing)
            self.guard_until = self.harness.now + .3
        self.playing = None

    def close(self):
        self.cancel()

    @property
    def busy(self):
        return self.harness.now < self.guard_until

    def status(self):
        if self.playing and self.harness.now >= self.until:
            self.last, self.playing = self.playing, None
        return {"playing": self.playing, "last": self.last, "error": self.error}


class TrackerHarness:
    """Actual main, authenticated receiver, and guarded owner; no worker threads."""
    def __init__(self, *, position=(1500, 900), home=(1500, 900), voice=False,
                 face=True, interval=.07, argv=(), tracking=False, audio=False):
        self.now = 100.0
        self.interval = interval
        self.position = list(position)
        self.home = home
        self.tracking = tracking
        self.socket = DatagramSocket()
        self.motion = None
        self.eyes = Eyes(None)
        self.voice = Voice()
        self.command_eyes = CommandEyes()
        self.audio = Audio(self)
        self.status = []
        self.writes = []
        self.actions = []
        self.sequence = 0
        self.challenge = b'\0' * 8
        self.held = False
        self.steps = 0
        self.callback_errors = []
        self.on_step = lambda _h: None
        self.camera_calls = 0
        self.inference_calls = 0
        self.model_loads = 0
        self.camera_controls = []
        self.camera_control_error = None
        self.face = face
        self.argv = ['tracker', *(['--voice-emotions'] if voice else []),
                     *(['--emotion-audio'] if audio else []), *argv]
        self.stack = ExitStack()

    def __enter__(self):
        np = types.SimpleNamespace(array=lambda values, **_kw: values, uint8=int,
                                   expand_dims=lambda image, **_kw: image)
        cv2 = types.SimpleNamespace(createCLAHE=lambda **_kw: None)
        pose = types.SimpleNamespace(gaze_x=7, gaze_y=-2, upper_lid=9, lower_lid=5,
                                     lid_tilt=0, pupil=15)
        names = ('curious', 'delighted', 'surprised', 'love', 'sleepy', 'angry',
                 'sad', 'excited', 'nod', 'shake', 'scan', 'search')
        animation = types.SimpleNamespace(
            TIMELINES={name: ((0.,), (.7,)) for name in names},
            AMBIENT_NAMES=names[:-4], STICK_MOTIONS={},
            sample=lambda *_args: (100, -80, pose))
        harness = self

        class Detector:
            NPU_CORE_0 = 0
            NPU_CORE_1 = 1

            def load_rknn(self, _path):
                harness.model_loads += 1
                return 0

            def init_runtime(self, **_kw):
                return 0

            def inference(self, **_kw):
                harness.inference_calls += 1
                return []

            def release(self):
                pass

        fake_modules = {
            'numpy': np, 'cv2': cv2, 'rknnlite': types.ModuleType('rknnlite'),
            'rknnlite.api': types.SimpleNamespace(RKNNLite=Detector),
            'post_processing': types.SimpleNamespace(face_detection=types.SimpleNamespace(
                post_process_retinaface=lambda *_a, **_kw: ([object()] if self.face else None, None))),
            'character_animation': animation,
            'dualeye': types.SimpleNamespace(Device=lambda _port: self.eyes, find_port=lambda: 'test'),
            'stick_motion': stick_motion, 'stick_control': stick_control,
            'voice_emotions': types.SimpleNamespace(VoiceEmotionWorker=lambda: self.voice),
            'command_eye': types.SimpleNamespace(CommandEyeWorker=lambda *_a: self.command_eyes),
            'emotion_audio': types.SimpleNamespace(EmotionAudio=lambda **_kw: self.audio),
        }
        self.stack.enter_context(patch.dict(sys.modules, fake_modules))
        # Import a fresh runtime without leaking the Pi-specific sys.path setup.
        module_name = 'robomap.devices.polybot_tracker.face_tracker'
        self.stack.enter_context(patch.dict(sys.modules))
        sys.modules.pop(module_name, None)
        with patch.object(sys, 'path', list(sys.path)):
            self.tracker = importlib.import_module(module_name)
        self.stack.enter_context(patch.object(sys, 'argv', self.argv))
        self.stack.enter_context(patch.object(self.tracker.signal, 'signal'))
        self.stack.enter_context(patch.object(self.tracker.subprocess, 'check_output',
                                              return_value=f'{self.home[0]} {self.home[1]}'.encode()))
        self.stack.enter_context(patch.object(self.tracker.subprocess, 'run', side_effect=self.camera_control))
        self.stack.enter_context(patch.object(self.tracker, 'STICK_KEY', Mock(
            exists=lambda: True, read_text=lambda **_kw: '12' * 32)))
        self.stack.enter_context(patch.object(self.tracker, 'TRANSPORT_HOLD', Mock(exists=lambda: self.held)))
        self.stack.enter_context(patch.object(self.tracker, 'channel_path', side_effect=lambda path: path))
        self.stack.enter_context(patch.object(self.tracker, 'pulse_us', side_effect=lambda path:
            self.position[0 if path == self.tracker.PAN_CONTROLLER else 1]))
        self.stack.enter_context(patch.object(self.tracker, 'set_pulse', side_effect=self.write))
        self.stack.enter_context(patch.object(self.tracker, 'eye_override_color', return_value=None))
        self.stack.enter_context(patch.object(self.tracker, 'snapshot', side_effect=self.camera))
        self.stack.enter_context(patch.object(self.tracker, 'enhance_detection_frame',
                                              side_effect=lambda frame: (frame, 100., False)))
        self.stack.enter_context(patch.object(self.tracker, 'letterbox', return_value=(object(), 1., (0, 0))))
        self.stack.enter_context(patch.object(self.tracker, 'choose_target',
                                              return_value=([1., 2., 3., 4., .9], (.9, .7))))
        self.stack.enter_context(patch.object(self.tracker, 'load_yolo_helpers',
                                              side_effect=AssertionError('unexpected YOLO cutaway')))
        self.stack.enter_context(patch.object(self.tracker, 'update_status', side_effect=self.publish))
        self.stack.enter_context(patch.object(stick_control.socket, 'socket', return_value=self.socket))
        self.stack.enter_context(patch.object(stick_motion.StickMotion, 'start',
                                              lambda motion: self.start_motion(motion)))
        self.stack.enter_context(patch.object(self.tracker.time, 'monotonic', side_effect=lambda: self.now))
        self.stack.enter_context(patch.object(self.tracker.time, 'sleep', side_effect=self.sleep))
        return self

    def __exit__(self, *args):
        return self.stack.__exit__(*args)

    def start_motion(self, motion):
        self.motion = motion
        motion._tick()
        if not self.tracking:
            # Disabled scenarios use the real operator command before camera access.
            self.connect()
            self.action(17)

    def camera(self):
        self.camera_calls += 1
        return types.SimpleNamespace(shape=(480, 640, 3))

    def camera_control(self, command, **_kw):
        if self.camera_control_error:
            raise self.camera_control_error
        self.camera_controls.append(command[-1])

    def write(self, path, pulse):
        axis = 0 if path == self.tracker.PAN_CONTROLLER else 1
        self.writes.append((self.now, axis, self.position[axis], pulse))
        self.position[axis] = pulse

    def publish(self, **status):
        self.status.append(status)
        if status.get('running'):
            self.steps += 1
            try:
                self.on_step(self)
            except Exception as error:
                # main catches runtime faults; assertions in a scenario must
                # instead escape to unittest, not masquerade as tracker faults.
                self.callback_errors.append(error)
            if self.steps >= self.limit:
                self.tracker.stopping = True

    def sleep(self, _delay):
        self.now += self.interval
        if self.motion is not None:
            self.motion._tick()

    def send(self, operation, action=0, x=0, y=0):
        self.sequence += 1
        if self.socket.replies:
            self.challenge = stick_control._PACKET.unpack(self.socket.replies[-1][:-16])[2]
        body = stick_control._PACKET.pack(
            b'POL1', self.sequence.to_bytes(8, 'big'),
            b'\0' * 8 if operation == stick_control._HELLO else self.challenge,
            operation, x, y, action)
        self.socket.incoming.append(body + self.motion._control._tag(body))
        self.motion._tick()
        if operation == stick_control._ACTION:
            self.actions.append(action)

    def action(self, code):
        self.send(stick_control._ACTION, action=code)

    def connect(self):
        # Discovery cannot replace a live reserved challenge, including boot disable.
        if self.now >= self.motion._control._challenge_until:
            self.send(stick_control._HELLO)

    def arm(self, x=1000, y=-1000):
        self.send(stick_control._IDLE)
        self.send(stick_control._ARM)
        self.send(stick_control._AIM, x=x, y=y)

    def run(self, steps, on_step=None):
        self.limit = steps
        if on_step:
            self.on_step = on_step
        self.tracker.stopping = False
        result = self.tracker.main()
        if self.callback_errors:
            raise self.callback_errors[0]
        return result

    @property
    def frames(self):
        return [state for state in self.status if state.get('running') and 'error' not in state]


class TrackerModeTest(unittest.TestCase):
    def assert_mode_status(self, h):
        for state in h.status:
            self.assertIs(type(state['face_tracking_enabled']), bool)
            self.assertEqual((state['idle_pan_us'], state['idle_tilt_us']), h.home)
            self.assertIsInstance(state['pan_us'], int)
            self.assertIsInstance(state['tilt_us'], int)

    def test_startup_tracks_faces_without_an_enable_command(self):
        with TrackerHarness(tracking=True) as h:
            self.assertEqual(h.run(6), 0)
            self.assertTrue(all(state['face_tracking_enabled'] for state in h.status))
            self.assertTrue(any(state['locked'] for state in h.frames))
            self.assertGreater(h.camera_calls, 0)
            self.assertTrue(any(old != new for _, _, old, new in h.writes))

    def test_disabled_loop_parks_at_calibration_without_camera_inference_or_wandering(self):
        with TrackerHarness(position=(1600, 650), interval=30.,
                            argv=('--expression-min', '0', '--expression-max', '0',
                                  '--cutaway-min', '0', '--cutaway-max', '0')) as h:
            self.assertEqual(h.run(100), 0)
            self.assertEqual(h.position, [1500, 900])
            self.assertEqual((h.camera_calls, h.inference_calls, h.model_loads), (0, 0, 0))
            self.assertTrue(all(not state['locked'] and not state['expression']
                                and not state['cutaway_active'] for state in h.frames))
            self.assertEqual(len({pose[1:] for pose in h.eyes.poses}), 1)
            self.assertEqual(h.eyes.poses[-1][1:3], (0, 0))
            self.assertNotIn('LOCK 1', h.eyes.commands)
            self.assertNotIn('PLAY greet', h.eyes.commands)
            self.assertTrue(all(abs(old - new) <= 27 for _, _, old, new in h.writes))
            self.assert_mode_status(h)

    def test_parking_uses_reported_calibration_not_a_compiled_default(self):
        with TrackerHarness(position=(1600, 650), home=(1475, 925)) as h:
            self.assertEqual(h.run(100), 0)
            self.assertEqual(h.position, [1475, 925])
            self.assert_mode_status(h)

    def test_enable_tracks_then_disable_clears_face_and_stays_forward(self):
        def step(h):
            if h.steps == 1:
                h.connect()
                h.action(16)
            elif h.steps == 6:
                h.action(17)
        with TrackerHarness() as h:
            self.assertEqual(h.run(80, step), 0)
            self.assertTrue(any(state['locked'] and state['face_tracking_enabled'] for state in h.frames))
            self.assertGreater(h.camera_calls, 0)
            self.assertEqual(h.camera_calls, h.inference_calls)
            self.assertEqual(h.camera_calls, 5)
            self.assertTrue(all(not state['locked'] and not state['face_tracking_enabled']
                                for state in h.frames[6:]))
            self.assertEqual(h.position, [1500, 900])
            self.assert_mode_status(h)

    def test_camera_is_sensitive_only_while_face_tracking_is_on(self):
        def step(h):
            if h.steps == 1:
                h.connect()
                h.action(16)
            elif h.steps == 6:
                h.action(17)
        with TrackerHarness() as h:
            self.assertEqual(h.run(20, step), 0)
            self.assertEqual(h.camera_controls, [
                '--set-ctrl=gain=50,brightness=12,backlight_compensation=2',
                '--set-ctrl=gain=0,brightness=0,backlight_compensation=1',
                '--set-ctrl=gain=50,brightness=12,backlight_compensation=2',
                '--set-ctrl=gain=0,brightness=0,backlight_compensation=1'])

    def test_missing_camera_control_tool_does_not_stop_mode_changes(self):
        def step(h):
            if h.steps == 1:
                h.connect()
                h.action(16)
            elif h.steps == 6:
                h.action(17)
        with TrackerHarness() as h:
            h.camera_control_error = FileNotFoundError('v4l2-ctl')
            self.assertEqual(h.run(80, step), 0)
            self.assertTrue(any(state['locked'] and state['face_tracking_enabled'] for state in h.frames))
            self.assertFalse(h.frames[-1]['face_tracking_enabled'])
            self.assertEqual(h.position, [1500, 900])

    def test_disable_during_inference_invalidates_same_frame_and_manual_centering(self):
        def step(h):
            if h.steps == 1:
                h.connect()
                h.action(16)
            elif h.steps == 2:
                h.arm()
                self.assertTrue(h.motion.snapshot().centering)
        with TrackerHarness() as h:
            def camera():
                frame = h.camera()
                if h.camera_calls == 2:
                    h.action(17)
                return frame
            with patch.object(h.tracker, 'snapshot', side_effect=camera):
                self.assertEqual(h.run(60, step), 0)
            disabled_frame = h.frames[2]
            self.assertFalse(disabled_frame['face_tracking_enabled'])
            self.assertFalse(disabled_frame['stick_manual'])
            self.assertFalse(disabled_frame['stick_centering'])
            self.assertFalse(disabled_frame['locked'])
            self.assertEqual(disabled_frame['face_count'], 0)
            self.assertIsNone(disabled_frame['error_x'])
            self.assertIsNone(disabled_frame['target_box'])
            self.assertEqual((disabled_frame['pan_us'], disabled_frame['tilt_us']), (1500, 900))
            self.assertEqual(h.camera_calls, 2)
            self.assertEqual(h.position, [1500, 900])

    def test_release_resume_and_deadman_return_forward_without_enabling(self):
        for release in ('release', 'resume', 'deadman'):
            with self.subTest(release=release), TrackerHarness() as h:
                def step(h):
                    if h.steps == 1:
                        h.connect()
                        h.arm()
                    elif 2 <= h.steps < 15:
                        h.send(stick_control._AIM, x=1000, y=-1000)
                    elif h.steps == 15:
                        if release == 'release':
                            h.send(stick_control._IDLE)
                        elif release == 'resume':
                            h.action(15)
                self.assertEqual(h.run(90, step), 0)
                self.assertTrue(any(state['stick_manual'] for state in h.frames))
                self.assertTrue(any(state['pan_us'] > 1500 for state in h.frames))
                self.assertEqual(h.position, [1500, 900])
                self.assertFalse(any(state['face_tracking_enabled'] for state in h.status))
                self.assertEqual(h.camera_calls, 0)

    def test_enable_is_busy_during_manual_but_disable_preempts_active_aim(self):
        def step(h):
            if h.steps == 1:
                h.connect()
                h.arm()
            elif h.steps == 2:
                h.action(16)
                result = stick_control._PACKET.unpack(h.socket.replies[-1][:-16])[3]
                self.assertEqual(result, stick_control._BUSY)
            elif h.steps == 3:
                h.action(17)
                self.assertFalse(h.motion.snapshot().manual)
        with TrackerHarness() as h:
            self.assertEqual(h.run(60, step), 0)
            self.assertTrue(any(state['pan_us'] > 1500 for state in h.frames))
            self.assertEqual(h.position, [1500, 900])
            self.assertEqual(h.camera_calls, 0)
            self.assertTrue(all(not state['stick_manual'] for state in h.frames[3:]))

    def test_disable_preempts_centering_and_rejects_stale_aim(self):
        def step(h):
            if h.steps == 1:
                h.connect()
                h.arm()
            elif h.steps == 2:
                self.assertTrue(h.motion.snapshot().centering)
                h.action(17)
            elif h.steps == 3:
                self.assertFalse(h.motion.snapshot().manual)
                h.send(stick_control._AIM, x=1000, y=-1000)
                result = stick_control._PACKET.unpack(h.socket.replies[-1][:-16])[3]
                self.assertEqual(result, stick_control._RELEASE_REQUIRED)
        with TrackerHarness(position=(1700, 700)) as h:
            self.assertEqual(h.run(90, step), 0)
            self.assertEqual(h.position, [1500, 900])
            self.assertFalse(any(state['stick_manual'] for state in h.frames[2:]))
            self.assertEqual(h.camera_calls, 0)

    def test_disable_cancels_explicit_gesture_and_old_return_but_allows_new_override(self):
        def step(h):
            if h.steps == 1:
                h.connect()
                h.action(9)
            elif h.steps == 5:
                h.action(17)
            elif h.steps == 45:
                self.assertEqual(h.position, [1500, 900])
                h.connect()  # A later explicit command needs a fresh authenticated session.
                h.action(10)
        with TrackerHarness() as h:
            self.assertEqual(h.run(100, step), 0)
            self.assertTrue(any(state['expression_source'] == 'stick' for state in h.frames[:5]))
            self.assertTrue(all(state['expression'] is None for state in h.frames[5:44]))
            self.assertTrue(any(state['expression'] == 'shake' for state in h.frames[45:]))
            self.assertEqual(h.position, [1500, 900])
            self.assertEqual(h.camera_calls, 0)

    def test_disabled_explicit_prompt_works_but_disable_suppresses_delayed_feedback(self):
        def step(h):
            if h.steps == 1:
                h.connect()
                h.action(12)
            elif h.steps == 5:
                h.action(17)
            elif h.steps == 6:
                h.voice.command_state = {'phase': 'submitting', 'session_id': 1}
            elif h.steps == 12:
                h.voice.command_state = {'phase': 'ack', 'session_id': 1}
            elif h.steps == 45:
                self.assertEqual(h.position, [1500, 900])
                h.connect()
                h.action(12)
            elif h.steps == 49:
                h.action(14)
        with TrackerHarness(voice=True) as h:
            h.voice.keywords.append({'emotion': 'curious', 'utterance_id': 'old'})
            self.assertEqual(h.run(100, step), 0)
            self.assertTrue(any(state['command_phase'] == 'dictating' for state in h.frames[:5]))
            self.assertTrue(all(state['command_phase'] == 'idle' for state in h.frames[5:44]))
            self.assertTrue(any(state['command_phase'] == 'dictating' for state in h.frames[45:49]))
            self.assertEqual(h.voice.feedback, 1)
            self.assertFalse(any(state['expression_source'] == 'voice' for state in h.frames))
            self.assertEqual(h.position, [1500, 900])
            self.assertEqual(h.camera_calls, 0)
            self.assert_mode_status(h)

    def test_new_prompt_after_disabled_pending_prompt_expiry_is_not_suppressed(self):
        def step(h):
            if h.steps == 1:
                h.connect()
                h.voice.prompt_requested = True
                h.action(17)
            elif h.steps == 3:
                h.voice.prompt_requested = False
                h.action(12)
            elif h.steps == 7:
                h.action(14)
        with TrackerHarness(voice=True) as h:
            self.assertEqual(h.run(60, step), 0)
            self.assertTrue(any(state['command_phase'] == 'dictating' for state in h.frames[3:7]))
            self.assertEqual(h.position, [1500, 900])
            self.assertEqual(h.camera_calls, 0)

    def test_interlock_prevents_parking_and_all_other_pwm_writes(self):
        def step(h):
            if h.steps == 1:
                h.held = True
                h.motion._tick()
        with TrackerHarness(position=(1800, 600)) as h:
            self.assertEqual(h.run(5, step), 0)
            self.assertEqual(len(h.writes), 2)
            self.assertNotEqual(h.position, [1500, 900])
            self.assert_mode_status(h)

    def test_startup_interlock_reports_actual_calibration_without_starting_motion(self):
        with TrackerHarness(position=(1700, 700), home=(1490, 910)) as h:
            h.held = True
            self.assertEqual(h.run(1), 0)
            self.assertIsNone(h.motion)
            self.assertEqual(h.writes, [])
            self.assertEqual(h.camera_calls, 0)
            self.assertTrue(h.status[-1]['transport_inhibited'])
            self.assert_mode_status(h)

    def test_error_and_shutdown_publish_actual_mode_home_and_position(self):
        with TrackerHarness(argv=('--once',)) as h:
            with patch.object(h.tracker, 'eye_override_color', side_effect=RuntimeError('test fault')):
                self.assertEqual(h.run(1), 1)
            self.assertTrue(any(state.get('error') == 'test fault' for state in h.status))
            self.assertFalse(h.status[-1]['running'])
            self.assert_mode_status(h)

    def test_process_restart_restores_tracking_after_an_explicit_disable(self):
        def step(h):
            if h.steps == 1:
                h.connect()
                h.action(17)
        with TrackerHarness(tracking=True) as h:
            self.assertEqual(h.run(3, step), 0)
            self.assertFalse(h.status[-1]['face_tracking_enabled'])
        with TrackerHarness(tracking=True) as restarted:
            self.assertEqual(restarted.run(3), 0)
            self.assertGreater(restarted.camera_calls, 0)
            self.assertTrue(all(state['face_tracking_enabled'] for state in restarted.status))
            self.assertTrue(any(state['locked'] for state in restarted.frames))


if __name__ == '__main__':
    unittest.main()
