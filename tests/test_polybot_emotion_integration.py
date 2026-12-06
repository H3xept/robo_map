"""Run the real tracker/control loop across emotion and audio ownership changes."""
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from robomap.devices.polybot_sidecar import EMOTIONS, safe_status
from tests.test_polybot_tracking import TrackerHarness


class EmotionPairingTest(unittest.TestCase):
    def test_each_accepted_emotion_gets_one_corresponding_voice_not_one_per_frame(self):
        for action, emotion in enumerate(EMOTIONS, 1):
            with self.subTest(emotion=emotion), TrackerHarness(audio=True) as h:
                def step(h):
                    if h.steps == 1:
                        h.connect()
                        h.action(action)
                self.assertEqual(h.run(25, step), 0)
                self.assertEqual(h.audio.plays, [emotion])
                self.assertTrue(any(s.get('emotion_audio_playing') == emotion for s in h.frames))
                self.assertTrue(any(s.get('expression') == emotion for s in h.frames))

    def test_ambient_emotion_uses_its_voice(self):
        with TrackerHarness(audio=True, tracking=True, face=False,
                            argv=('--expression-name', 'love', '--expression-min', '0',
                                  '--expression-max', '0', '--exit-after-expression')) as h:
            self.assertEqual(h.run(40), 0)
            self.assertEqual(h.audio.plays, ['love'])
            self.assertTrue(any(s['expression_source'] == 'ambient' for s in h.frames))

    def test_non_emotion_gestures_do_not_invent_a_whistle(self):
        for action in (9, 10, 11):
            with self.subTest(action=action), TrackerHarness(audio=True) as h:
                def step(h):
                    if h.steps == 1:
                        h.connect()
                        h.action(action)
                self.assertEqual(h.run(20, step), 0)
                self.assertEqual(h.audio.plays, [])
                self.assertTrue(any(s['expression_source'] == 'stick' for s in h.frames))

    def test_explicit_prompt_stops_sound_without_turning_off_dictation(self):
        def step(h):
            if h.steps == 1:
                h.connect()
                h.action(7)
            elif h.steps == 3:
                h.action(12)
            if h.frames[-1].get('command_phase') == 'dictating':
                self.assertIsNone(h.audio.status()['playing'])
                self.assertTrue(h.voice.listening)
        with TrackerHarness(audio=True, voice=True) as h:
            self.assertEqual(h.run(15, step), 0)
            self.assertEqual(h.audio.plays, ['sad'])
            self.assertIn('sad', h.audio.cancelled)
            self.assertTrue(any(s['command_phase'] == 'dictating' for s in h.frames))

    def test_tracking_disable_and_resume_cancel_in_progress_sound(self):
        for action in (15, 17):
            with self.subTest(action=action), TrackerHarness(audio=True) as h:
                def step(h):
                    if h.steps == 1:
                        h.connect()
                        h.action(1)
                    elif h.steps == 3:
                        h.action(action)
                self.assertEqual(h.run(20, step), 0)
                self.assertEqual(h.audio.plays, ['curious'])
                self.assertIn('curious', h.audio.cancelled)
                self.assertTrue(all(s.get('emotion_audio_playing') is None for s in h.frames[3:]))

    def test_manual_takeover_cancels_an_ambient_voice(self):
        armed = False
        def step(h):
            nonlocal armed
            if h.audio.status()['playing'] == 'love' and not armed:
                h.connect()
                h.arm()
                armed = True
        with TrackerHarness(audio=True, tracking=True, face=False,
                            argv=('--expression-name', 'love', '--expression-min', '0',
                                  '--expression-max', '0')) as h:
            self.assertEqual(h.run(8, step), 0)
            self.assertEqual(h.audio.plays, ['love'])
            self.assertIn('love', h.audio.cancelled)
            self.assertTrue(any(s['stick_manual'] for s in h.frames))

    def test_delayed_speaker_keywords_are_ignored_but_later_human_keywords_work(self):
        def step(h):
            if h.steps == 1:
                h.connect()
                h.action(1)
            elif h.steps == 25:
                h.voice.keywords.append({'emotion': 'angry', 'utterance_id': 'speaker-echo',
                                         'captured_at': 1100.2})
            elif h.steps == 40:
                h.voice.keywords.append({'emotion': 'love', 'utterance_id': 'human',
                                         'captured_at': h.now + 1000})
        with TrackerHarness(audio=True, voice=True, tracking=True) as h:
            with patch.object(h.tracker.time, 'time', side_effect=lambda: h.now + 1000):
                self.assertEqual(h.run(70, step), 0)
            self.assertEqual(h.audio.plays, ['curious', 'love'])
            self.assertTrue(any(s['last_voice_utterance_id'] == 'human' for s in h.frames))

    def test_missing_audio_does_not_fail_or_replace_the_visual_performance(self):
        def step(h):
            if h.steps == 1:
                h.connect()
                h.action(2)
        with TrackerHarness(audio=True) as h:
            h.audio.error = 'JBL sink unavailable'
            self.assertEqual(h.run(20, step), 0)
            self.assertTrue(any(s['expression'] == 'delighted' for s in h.frames))
            self.assertTrue(any(s['emotion_audio_error'] == 'JBL sink unavailable' for s in h.frames))
            self.assertFalse(any(s.get('emotion_audio_playing') for s in h.frames))

    def test_dry_run_and_transport_interlock_emit_no_audio(self):
        with TrackerHarness(audio=True, argv=('--dry-run',)) as h:
            self.assertEqual(h.run(3), 0)
            self.assertEqual(h.audio.plays, [])
            self.assertEqual(h.writes, [])
        with TrackerHarness(audio=True) as h:
            h.held = True
            self.assertEqual(h.run(1), 0)
            self.assertEqual(h.audio.plays, [])
            self.assertEqual(h.writes, [])


class AudioReadbackTest(unittest.TestCase):
    def test_public_readback_exposes_sound_state_without_forwarding_raw_error_details(self):
        with tempfile.TemporaryDirectory() as temporary:
            path = Path(temporary) / 'status.json'
            path.write_text(json.dumps({'updated_at': 100, 'emotion_audio_enabled': True,
                                       'emotion_audio_playing': 'sad', 'emotion_audio_last': 'love',
                                       'emotion_audio_error': 'private server/socket details'}))
            state = safe_status(path, now=100)
            self.assertTrue(state['emotion_audio_enabled'])
            self.assertEqual(state['emotion_audio_playing'], 'sad')
            self.assertEqual(state['emotion_audio_last'], 'love')
            self.assertFalse(state['emotion_audio_ok'])
            self.assertNotIn('private server/socket details', json.dumps(state))


if __name__ == '__main__':
    unittest.main()
