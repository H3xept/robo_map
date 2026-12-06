"""Consumer-side WAV, acoustic-phrase and offline bank regressions (no playback)."""

import hashlib
import io
import math
from pathlib import Path
import struct
import subprocess
import sys
import tempfile
import unittest
import wave

from robomap.devices.polybot_tracker import emotion_whistles as whistles


def decode(data):
    with wave.open(io.BytesIO(data), 'rb') as wav:
        params = wav.getparams()
        frames = wav.readframes(wav.getnframes())
    return params, struct.unpack(f'<{len(frames) // 2}h', frames)


def rms(samples):
    return math.sqrt(sum(value * value for value in samples) / len(samples)) / 32768


def phrases(samples, rate):
    """Find audible syllables from 10 ms RMS blocks, not composer note data."""
    hop = rate // 100
    result = []
    start = None
    for offset in range(0, len(samples), hop):
        active = rms(samples[offset:offset + hop]) > 0.007
        if active and start is None:
            start = offset
        elif not active and start is not None:
            result.append((start, offset))
            start = None
    if start is not None:
        result.append((start, len(samples)))
    return result


def pitch(samples, rate):
    """Zero-crossing pitch estimate for these near-sinusoidal whistle voices."""
    crossings = sum(a <= 0 < b for a, b in zip(samples, samples[1:]))
    return crossings * rate / (len(samples) - 1)


class WhistleWaveformTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.clips = {
            (emotion, variant): whistles.render(emotion, variant)
            for emotion in whistles.EMOTIONS
            for variant in range(whistles.VARIANTS)
        }
        cls.decoded = {key: decode(data) for key, data in cls.clips.items()}

    def test_every_clip_is_playable_comfortable_pcm_with_clean_boundaries(self):
        for key, (params, samples) in self.decoded.items():
            with self.subTest(clip=key):
                self.assertEqual(params.nchannels, 1)
                self.assertEqual(params.sampwidth, 2)
                self.assertEqual(params.framerate, 24000)
                self.assertEqual(params.comptype, 'NONE')
                self.assertEqual(params.nframes, len(samples))
                duration = len(samples) / params.framerate
                self.assertGreaterEqual(duration, 0.9)
                self.assertLessEqual(duration, 2.8)
                peak = max(abs(value) for value in samples) / 32768
                self.assertGreater(peak, 0.10)
                self.assertLess(peak, 0.45)
                self.assertGreater(rms(samples), 0.025)
                self.assertLess(rms(samples), 0.16)
                self.assertLess(abs(sum(samples) / len(samples)) / 32768, 0.0015)
                self.assertEqual(set(samples[:480]), {0})
                self.assertEqual(set(samples[-960:]), {0})
                # Reject square-wave edges and accidental full-scale clicks.
                self.assertLess(max(abs(b - a) for a, b in zip(samples, samples[1:])),
                                0.30 * 32768)

    def test_variants_are_distinct_and_render_is_deterministic(self):
        self.assertEqual(len({hashlib.sha256(data).digest() for data in self.clips.values()}), 16)
        self.assertEqual(whistles.render('curious'), self.clips['curious', 0])
        self.assertEqual(whistles.render('sad', 1), self.clips['sad', 1])

    def test_emotional_rhythm_is_not_one_transposed_or_slowed_beep(self):
        for variant in range(2):
            with self.subTest(variant=variant):
                counts = {}
                for emotion in whistles.EMOTIONS:
                    params, samples = self.decoded[emotion, variant]
                    counts[emotion] = len(phrases(samples, params.framerate))
                self.assertEqual(counts['sad'], 3)
                self.assertEqual(counts['sleepy'], 4)
                self.assertEqual(counts['love'], 4)
                self.assertGreaterEqual(counts['delighted'], 7)
                self.assertGreaterEqual(counts['excited'], 11)
                self.assertGreater(counts['excited'], counts['delighted'])
                # Excitement must come from density, not a volume jump.
                excited = rms(self.decoded['excited', variant][1])
                delighted = rms(self.decoded['delighted', variant][1])
                self.assertLess(excited, delighted * 1.25)
                self.assertGreater(excited, delighted * 0.75)
                self.assertLess(rms(self.decoded['sad', variant][1]), delighted)
                self.assertLess(rms(self.decoded['sleepy', variant][1]), delighted)

    def test_sadness_falls_in_audible_register_and_loses_energy(self):
        for variant in range(2):
            params, samples = self.decoded['sad', variant]
            syllables = phrases(samples, params.framerate)
            frequencies = []
            energies = []
            for start, end in syllables:
                body = samples[start:end]
                frequencies.append(pitch(body, params.framerate))
                energies.append(rms(body))
                self.assertGreaterEqual(frequencies[-1], 450)
                self.assertLessEqual(frequencies[-1], 850)
                width = params.framerate // 10
                self.assertGreater(pitch(samples[start:start + width], params.framerate),
                                   pitch(samples[end - width:end], params.framerate))
            with self.subTest(variant=variant):
                self.assertGreater(frequencies[0], frequencies[1])
                self.assertGreater(frequencies[1], frequencies[2])
                self.assertGreater(energies[0], energies[1])
                self.assertGreater(energies[1], energies[2])
                self.assertGreater(syllables[1][0] - syllables[0][1], 0.25 * params.framerate)

    def test_curious_listens_then_curls_up_and_sleepy_trails_off(self):
        for variant in range(2):
            with self.subTest(variant=variant):
                params, samples = self.decoded['curious', variant]
                syllables = phrases(samples, params.framerate)
                gaps = [b[0] - a[1] for a, b in zip(syllables, syllables[1:])]
                self.assertGreater(max(gaps), 0.18 * params.framerate)
                start, end = syllables[-1]
                width = params.framerate // 10
                low = pitch(samples[start:start + width], params.framerate)
                high = pitch(samples[end - width:end], params.framerate)
                self.assertGreater(high, low * 1.15)
                params, samples = self.decoded['sleepy', variant]
                syllables = phrases(samples, params.framerate)
                gaps = [b[0] - a[1] for a, b in zip(syllables, syllables[1:])]
                self.assertLess(gaps[0], gaps[1])
                self.assertLess(gaps[1], gaps[2])
                first = samples[slice(*syllables[0])]
                last = samples[slice(*syllables[-1])]
                self.assertLess(rms(last), rms(first) * 0.60)
                self.assertLess(pitch(last, params.framerate), pitch(first, params.framerate) * 0.80)

    def test_surprise_is_one_scoop_and_hold_then_a_small_reply(self):
        for variant in range(2):
            with self.subTest(variant=variant):
                params, samples = self.decoded['surprised', variant]
                syllables = phrases(samples, params.framerate)
                # The gasp and held high note join perceptually; not a chirp run.
                self.assertLessEqual(len(syllables), 3)
                self.assertGreater(syllables[-1][0] - syllables[-2][1], 0.20 * params.framerate)
                width = params.framerate // 20
                start = syllables[0][0]
                low = pitch(samples[start:start + width], params.framerate)
                high = pitch(samples[start + 2 * width:start + 3 * width], params.framerate)
                self.assertGreater(high, low * 1.4)

    def test_love_answers_in_thirds_while_anger_insists_low_and_curt(self):
        for variant in range(2):
            with self.subTest(variant=variant):
                params, samples = self.decoded['love', variant]
                syllables = phrases(samples, params.framerate)
                frequencies = [pitch(samples[start:end], params.framerate)
                               for start, end in syllables]
                for a, b in ((0, 1), (2, 3)):
                    self.assertGreater(frequencies[b] / frequencies[a], 1.18)
                    self.assertLess(frequencies[b] / frequencies[a], 1.36)
                pair_gap = syllables[1][0] - syllables[0][1]
                response_gap = syllables[2][0] - syllables[1][1]
                self.assertGreater(response_gap, pair_gap * 1.8)
                params, samples = self.decoded['angry', variant]
                syllables = phrases(samples, params.framerate)
                self.assertGreaterEqual(len(syllables), 5)
                for start, end in syllables:
                    self.assertLess((end - start) / params.framerate, 0.28)
                    frequency = pitch(samples[start:end], params.framerate)
                    self.assertGreater(frequency, 600)
                    self.assertLess(frequency, 900)
                angry_peak = max(abs(value) for value in samples)
                happy_peak = max(abs(value) for value in self.decoded['delighted', variant][1])
                self.assertLess(angry_peak, happy_peak * 1.10)

    def test_invalid_names_and_variants_cannot_become_paths(self):
        for emotion in ('../sad', '/tmp/sad', 'Sad', '', 'nod', None, 0):
            for operation in (whistles.filename, whistles.render):
                with self.subTest(emotion=emotion, operation=operation.__name__):
                    with self.assertRaises(ValueError):
                        operation(emotion, 0)
        for variant in (-1, 2, 1.0, '1', True, None):
            for operation in (whistles.filename, whistles.render):
                with self.subTest(variant=variant, operation=operation.__name__):
                    with self.assertRaises(ValueError):
                        operation('sad', variant)

    def test_bank_writes_all_real_clips_without_touching_other_files(self):
        with tempfile.TemporaryDirectory() as directory:
            destination = Path(directory) / 'nested' / 'whistles'
            destination.mkdir(parents=True)
            unrelated = destination / 'keep.txt'
            unrelated.write_text('leave me alone')
            # An old cached clip must be replaced, not treated as valid by name.
            (destination / 'sad-0.wav').write_bytes(b'not a WAV')
            whistles.write_bank(destination)
            self.assertEqual(unrelated.read_text(), 'leave me alone')
            expected = {whistles.filename(*key) for key in self.clips}
            self.assertEqual({path.name for path in destination.glob('*.wav')}, expected)
            for key, data in self.clips.items():
                self.assertEqual((destination / whistles.filename(*key)).read_bytes(), data)

    def test_standalone_cli_renders_a_bank_without_package_imports(self):
        with tempfile.TemporaryDirectory() as directory:
            result = subprocess.run(
                [sys.executable, str(Path(whistles.__file__).resolve()), '--render', directory],
                cwd=directory, capture_output=True, timeout=60, check=False,
            )
            self.assertEqual(result.returncode, 0, result.stderr.decode(errors='replace'))
            for key, expected in self.clips.items():
                self.assertEqual((Path(directory) / whistles.filename(*key)).read_bytes(), expected)


if __name__ == '__main__':
    unittest.main()
