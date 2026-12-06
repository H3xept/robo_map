"""Cached WAV and subprocess ownership tests; never invoke paplay or real audio."""
import io
import os
from pathlib import Path
import subprocess
import tempfile
import threading
import time
import types
import unittest
import wave
from unittest.mock import patch

from robomap.devices.polybot_tracker import emotion_audio as audio


def wav_bytes(frames=2400, *, channels=1, width=2, rate=24000):
    output = io.BytesIO()
    with wave.open(output, 'wb') as target:
        target.setnchannels(channels)
        target.setsampwidth(width)
        target.setframerate(rate)
        # Nonzero samples also prove that actual cached content reaches the pipe.
        target.writeframes(b'\x20' * (frames * channels * width))
    return output.getvalue()


class Clock:
    def __init__(self):
        self.now = 100.0

    def __call__(self):
        return self.now


class PipePlayer:
    """A controllable paplay stand-in using real, nonblocking OS pipe input."""

    def __init__(self, *, code=0, automatic=False, stderr=b'', ignore_term=False):
        read_fd, write_fd = os.pipe()
        self._input = read_fd
        os.set_blocking(read_fd, False)
        self.stdin = os.fdopen(write_fd, 'wb', buffering=0)
        error_read, error_write = os.pipe()
        self.stderr = os.fdopen(error_read, 'rb', buffering=0)
        os.write(error_write, stderr)
        os.close(error_write)
        self.data = bytearray()
        self.code = code
        self.automatic = automatic
        self.ignore_term = ignore_term
        self.returncode = None
        self.received = threading.Event()
        self.input_closed = threading.Event()
        self.reaped = threading.Event()
        self.finished = threading.Event()
        self.terminated = threading.Event()
        self.killed = threading.Event()
        self._lock = threading.Lock()

    def poll(self):
        with self._lock:
            if self._input is not None:
                while True:
                    try:
                        data = os.read(self._input, 4096)
                    except BlockingIOError:
                        break
                    if not data:
                        os.close(self._input)
                        self._input = None
                        self.input_closed.set()
                        break
                    self.data.extend(data)
                    self.received.set()
            if self.returncode is None and self.input_closed.is_set():
                if self.automatic or self.finished.is_set():
                    self.returncode = self.code
            return self.returncode

    def terminate(self):
        self.terminated.set()
        self.poll()
        if not self.ignore_term and self.returncode is None:
            self.returncode = -15

    def kill(self):
        self.killed.set()
        self.returncode = -9

    def wait(self, timeout):
        if self.poll() is None:
            # A non-exiting child deterministically exercises the kill fallback.
            raise subprocess.TimeoutExpired('paplay', timeout)
        self.reaped.set()
        return self.returncode

    def dispose(self):
        self.stdin.close()
        self.stderr.close()
        with self._lock:
            if self._input is not None:
                os.close(self._input)
                self._input = None


class EmotionAudioTest(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.bank = Path(temporary.name)
        self.clock = Clock()
        self.children = []
        self.calls = []
        self.factory = lambda: PipePlayer()
        for emotion in audio.EMOTIONS:
            for variant in range(audio.VARIANTS):
                (self.bank / audio.filename(emotion, variant)).write_bytes(
                    wav_bytes(2400 + 1200 * variant))
        popen_patch = patch.object(audio.subprocess, 'Popen', side_effect=self.spawn)
        self.popen = popen_patch.start()
        self.addCleanup(popen_patch.stop)
        self.addCleanup(self.dispose_children)

    def spawn(self, argv, **kwargs):
        self.calls.append((list(argv), kwargs))
        child = self.factory()
        self.children.append(child)
        return child

    def dispose_children(self):
        for child in self.children:
            child.dispose()

    def player(self, **kwargs):
        player = audio.EmotionAudio(self.bank, clock=self.clock, **kwargs)
        self.addCleanup(player.close)
        player.start()
        return player

    def eventually(self, condition):
        deadline = time.monotonic() + 2
        while not condition():
            if time.monotonic() >= deadline:
                self.fail('worker did not reach the expected observable state')
            threading.Event().wait(0.002)

    def completed(self, player, emotion):
        self.eventually(lambda: player.status()['last'] == emotion)
        self.eventually(lambda: player._active is None)

    def test_real_cached_wav_duration_variants_and_explicit_route(self):
        self.factory = lambda: PipePlayer(automatic=True)
        player = self.player(sink='fixed JBL sink', server='unix:/tmp/pulse-socket', volume=0.25)
        original = (self.bank / audio.filename('curious', 0)).read_bytes()
        # No runtime file opens, synthesis or TOCTOU against a replaced asset.
        (self.bank / audio.filename('curious', 0)).write_bytes(b'not a WAV anymore')
        self.assertAlmostEqual(player.play('curious'), 0.1)
        self.completed(player, 'curious')
        self.assertEqual(bytes(self.children[0].data), original)
        with wave.open(io.BytesIO(self.children[0].data), 'rb') as recording:
            self.assertEqual(recording.getnframes(), 2400)
            self.assertEqual(recording.getframerate(), 24000)
        self.assertTrue(self.children[0].reaped.is_set())
        argv, kwargs = self.calls[0]
        self.assertEqual(argv, ['paplay', '--latency-msec=80', '--volume=16384',
                                '--device=fixed JBL sink', '--server=unix:/tmp/pulse-socket'])
        self.assertEqual(kwargs['env']['PULSE_SERVER'], 'unix:/tmp/pulse-socket')
        self.assertNotIn('shell', kwargs)
        self.assertEqual(kwargs['stdin'], subprocess.PIPE)
        self.assertEqual(kwargs['stdout'], subprocess.DEVNULL)
        self.assertAlmostEqual(player.play('curious'), 0.15)
        self.eventually(lambda: len(self.children) == 2 and self.children[1].reaped.is_set())
        self.eventually(lambda: player._active is None)
        self.assertEqual(bytes(self.children[1].data), wav_bytes(3600))
        self.assertAlmostEqual(player.play('curious'), 0.1)
        self.eventually(lambda: len(self.children) == 3 and self.children[2].reaped.is_set())
        self.eventually(lambda: player._active is None)
        self.assertTrue(player.busy)
        self.clock.now += 0.301
        self.assertFalse(player.busy)
        self.assertIsNone(player.status()['error'])

    def test_before_start_after_close_and_unknown_emotion_are_suppressed(self):
        player = audio.EmotionAudio(self.bank, clock=self.clock)
        self.addCleanup(player.close)
        self.assertEqual(player.play('sad'), 0)
        self.assertIn('not started', player.status()['error'])
        player.start()
        player.start()
        self.assertEqual(player.play('../sad'), 0)
        self.assertIn('Unknown emotion', player.status()['error'])
        self.assertEqual(player.play(['sad']), 0)
        player.close()
        player.close()
        player.start()
        self.assertEqual(player.play('sad'), 0)
        self.assertIn('closed', player.status()['error'])
        self.assertEqual(self.children, [])

    def test_invalid_and_missing_assets_are_visible_without_spawn(self):
        cases = [b'not WAV', wav_bytes(channels=2), wav_bytes(width=1),
                 wav_bytes(rate=8000), wav_bytes(frames=0), wav_bytes(frames=84001),
                 wav_bytes()[:-1], b'x' * (24000 * 7 + 4097), None]
        for contents in cases:
            with self.subTest(contents='missing' if contents is None else len(contents)):
                path = self.bank / audio.filename('sad', 0)
                if contents is None:
                    path.unlink()
                else:
                    path.write_bytes(contents)
                player = self.player()
                self.assertIn('sad-0.wav', player.status()['error'])
                self.assertEqual(player.play('sad'), 0)
                self.assertIn('sad-0.wav', player.status()['error'])
                self.assertIsNone(player.status()['last'])
                player.close()
        self.assertEqual(self.children, [])

    def test_cancel_wins_delayed_launch_without_delivering_any_wav(self):
        entered, release = threading.Event(), threading.Event()
        self.addCleanup(release.set)
        original_spawn = self.spawn

        def delayed_spawn(*args, **kwargs):
            entered.set()
            if not release.wait(2):
                raise OSError('test launch barrier expired')
            return original_spawn(*args, **kwargs)

        self.popen.side_effect = delayed_spawn
        player = self.player()
        self.assertGreater(player.play('love'), 0)
        self.assertTrue(entered.wait(2))
        player.cancel()  # Returns while Popen is still blocked.
        self.assertIsNone(player.status()['playing'])
        self.assertIsNone(player.status()['last'])
        self.assertTrue(player.busy)
        release.set()
        self.eventually(lambda: bool(self.children) and self.children[0].reaped.is_set())
        self.eventually(lambda: player._active is None)
        self.assertEqual(self.children[0].data, b'')
        self.assertTrue(self.children[0].terminated.is_set())
        self.clock.now += 0.301
        self.assertFalse(player.busy)
        self.assertIsNone(player.status()['last'])

    def test_cancel_stops_current_child_and_keeps_acoustic_guard(self):
        player = self.player()
        self.assertGreater(player.play('angry'), 0)
        self.eventually(lambda: bool(self.children) and self.children[0].received.is_set())
        self.assertEqual(player.status()['playing'], 'angry')
        self.assertIsNone(player.status()['last'])
        player.cancel()
        self.assertIsNone(player.status()['playing'])
        self.eventually(lambda: self.children[0].reaped.is_set() and player._active is None)
        self.assertTrue(self.children[0].terminated.is_set())
        self.assertTrue(player.busy)
        self.clock.now += 0.299
        self.assertTrue(player.busy)
        self.clock.now += 0.002
        self.assertFalse(player.busy)
        self.assertIsNone(player.status()['last'])
        self.assertIsNone(player.status()['error'])

    def test_newest_request_replaces_intermediate_pending_sound(self):
        player = self.player()
        entered, release = threading.Event(), threading.Event()
        self.addCleanup(release.set)
        cleanup = player._cleanup

        def delayed_cleanup(process):
            if process is self.children[0]:
                entered.set()
                release.wait(2)
            return cleanup(process)

        with patch.object(player, '_cleanup', side_effect=delayed_cleanup):
            player.play('angry')
            self.eventually(lambda: bool(self.children) and self.children[0].received.is_set())
            self.assertGreater(player.play('sad'), 0)
            self.assertTrue(entered.wait(2))
            self.assertGreater(player.play('excited'), 0)
            release.set()
            self.eventually(lambda: len(self.children) == 2 and self.children[1].received.is_set())
            self.assertEqual(player.status()['playing'], 'excited')
            self.assertTrue(self.children[0].reaped.is_set())
            self.assertEqual(len(self.calls), 2)
            player.cancel()
            self.eventually(lambda: player._active is None)
        self.assertIsNone(player.status()['last'])

    def test_stale_pending_request_is_refused_before_any_spawn(self):
        player = self.player()
        entered, release = threading.Event(), threading.Event()
        self.addCleanup(release.set)
        perform = player._perform

        def delayed_perform(request):
            entered.set()
            release.wait(2)
            perform(request)

        with patch.object(player, '_perform', side_effect=delayed_perform):
            self.assertGreater(player.play('sleepy'), 0)
            self.assertTrue(entered.wait(2))
            self.clock.now += 0.251
            release.set()
            self.eventually(lambda: 'expired' in (player.status()['error'] or ''))
            self.eventually(lambda: player._active is None)
        self.assertEqual(self.children, [])
        self.assertIsNone(player.status()['last'])

    def test_launch_itself_must_not_make_a_request_stale(self):
        entered, release = threading.Event(), threading.Event()
        self.addCleanup(release.set)
        original_spawn = self.spawn

        def delayed_spawn(*args, **kwargs):
            entered.set()
            release.wait(2)
            return original_spawn(*args, **kwargs)

        self.popen.side_effect = delayed_spawn
        player = self.player()
        player.play('surprised')
        self.assertTrue(entered.wait(2))
        self.clock.now += 0.251
        release.set()
        self.eventually(lambda: 'expired' in (player.status()['error'] or ''))
        self.assertEqual(self.children[0].data, b'')
        self.assertTrue(self.children[0].reaped.is_set())
        self.assertIsNone(player.status()['last'])

    def test_exactly_250_ms_old_is_still_admitted(self):
        self.factory = lambda: PipePlayer(automatic=True)
        player = self.player()
        entered, release = threading.Event(), threading.Event()
        self.addCleanup(release.set)
        perform = player._perform

        def delayed_perform(request):
            entered.set()
            release.wait(2)
            perform(request)

        with patch.object(player, '_perform', side_effect=delayed_perform):
            player.play('delighted')
            self.assertTrue(entered.wait(2))
            self.clock.now += 0.250
            release.set()
            self.completed(player, 'delighted')
        self.assertTrue(self.children[0].data)

    def test_failed_output_is_bounded_visible_and_never_retried(self):
        self.factory = lambda: PipePlayer(code=1, automatic=True,
                                          stderr=b'JBL disconnected: ' + b'x' * 1800)
        player = self.player()
        self.assertGreater(player.play('sad'), 0)
        self.eventually(lambda: 'paplay exited with status 1' in (player.status()['error'] or ''))
        self.eventually(lambda: player._active is None)
        self.assertIn('JBL disconnected', player.status()['error'])
        self.assertLessEqual(len(player.status()['error']), 1024)
        self.assertIsNone(player.status()['last'])
        self.assertIsNone(player.status()['playing'])
        self.clock.now += 30
        self.assertFalse(player.busy)
        player.start()  # Repeated start never replays a failed request.
        self.assertEqual(len(self.calls), 1)

    def test_missing_paplay_does_not_escape_play_or_retry(self):
        self.popen.side_effect = FileNotFoundError('paplay is not installed')
        player = self.player()
        self.assertGreater(player.play('curious'), 0)
        self.eventually(lambda: 'paplay is not installed' in (player.status()['error'] or ''))
        self.eventually(lambda: player._active is None)
        self.assertIsNone(player.status()['last'])
        self.assertEqual(self.popen.call_count, 1)
        self.clock.now += 10
        self.assertFalse(player.busy)
        self.assertEqual(self.popen.call_count, 1)

    def test_zero_exit_before_consuming_audio_is_not_success(self):
        child = PipePlayer()
        child.returncode = 0
        self.factory = lambda: child
        player = self.player()
        player.play('excited')
        self.eventually(lambda: 'complete WAV' in (player.status()['error'] or ''))
        self.assertIsNone(player.status()['last'])
        self.assertEqual(child.data, b'')

    def test_timeout_kills_and_reaps_a_child_which_ignores_termination(self):
        operational_clock = Clock()
        self.factory = lambda: PipePlayer(ignore_term=True)
        player = self.player()
        with patch.object(audio, 'time', types.SimpleNamespace(monotonic=operational_clock)):
            player.play('angry')
            self.eventually(lambda: bool(self.children) and self.children[0].received.is_set())
            operational_clock.now += 10
            self.eventually(lambda: player.status()['error'] == 'paplay timed out')
            self.eventually(lambda: player._active is None)
        self.assertTrue(self.children[0].terminated.is_set())
        self.assertTrue(self.children[0].killed.is_set())
        self.assertTrue(self.children[0].reaped.is_set())
        self.assertIsNone(player.status()['last'])

    def test_close_during_launch_is_bounded_and_late_child_remains_silent(self):
        entered, release = threading.Event(), threading.Event()
        self.addCleanup(release.set)
        original_spawn = self.spawn

        def delayed_spawn(*args, **kwargs):
            entered.set()
            release.wait(2)
            return original_spawn(*args, **kwargs)

        self.popen.side_effect = delayed_spawn
        player = self.player()
        player.play('love')
        self.assertTrue(entered.wait(2))
        closer = threading.Thread(target=player.close)
        closer.start()
        closer.join(timeout=1.5)
        self.assertFalse(closer.is_alive())
        self.assertIn('shutdown', player.status()['error'])
        release.set()
        self.eventually(lambda: bool(self.children) and self.children[0].reaped.is_set())
        self.eventually(lambda: player._active is None)
        self.assertEqual(self.children[0].data, b'')
        self.assertEqual(player.play('love'), 0)
        self.assertIsNone(player.status()['last'])

    def test_volume_bounds_and_silent_route_volume(self):
        for value in (-0.01, 1.01, float('nan'), float('inf')):
            with self.subTest(volume=value), self.assertRaises(ValueError):
                audio.EmotionAudio(self.bank, volume=value)
        self.factory = lambda: PipePlayer(automatic=True)
        player = self.player(volume=0)
        player.play('sleepy')
        self.completed(player, 'sleepy')
        self.assertIn('--volume=0', self.calls[0][0])


if __name__ == '__main__':
    unittest.main()
