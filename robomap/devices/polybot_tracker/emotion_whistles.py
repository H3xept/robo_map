"""Original, gently voiced Polybot motifs; render once, never in the tracker loop.

Pitches are Hz, timings seconds, and gains linear amplitudes (not normalized per
clip). Each row is a little performance, not a tempo/pitch preset of one melody.
Only the standard library is needed, including on the installed robot.
"""

import argparse
import io
import math
from pathlib import Path
import random
import struct
import wave
from dataclasses import dataclass


EMOTIONS = ('curious', 'delighted', 'surprised', 'love', 'sleepy', 'angry', 'sad', 'excited')
VARIANTS = 2
SAMPLE_RATE = 24000
BANK_PATH = Path('/usr/local/share/robomap-polybot/whistles')


@dataclass(frozen=True)
class _Note:
    start: float
    duration: float
    pitches: tuple[float, ...]
    gain: float = 0.27
    voice: str = 'bird'
    wobble: float = 0.004


# A rounded fundamental carries every voice. Second/third harmonics, modest FM
# index, filtered breath, attack and release distinguish beak from robot throat.
# No high-frequency noise bed, hard square waves, or per-file loudness boost.
_VOICES = {
    'bird': (0.055, 0.0, 0.025, 0.008, 0.014, 0.035),
    'bleep': (0.12, 0.025, 0.035, 0.003, 0.012, 0.035),
    'warm': (0.09, 0.018, 0.015, 0.012, 0.026, 0.065),
    'breath': (0.035, 0.0, 0.015, 0.035, 0.030, 0.075),
    'grumble': (0.12, 0.025, 0.22, 0.008, 0.012, 0.032),
}

# Deliberate silences are part of the phrases. The alternate preserves emotional
# identity but changes the response/ornament, rather than just changing volume.
_MOTIFS = {
    # Tentative low invitation, a listening gap, then an upward question mark.
    'curious': (
        (_Note(0.00, 0.19, (980, 1100), 0.24, 'bleep'),
         _Note(0.39, 0.16, (1470, 1648)),
         _Note(0.81, 0.39, (1480, 1568, 2093), 0.26)),
        (_Note(0.00, 0.16, (1100, 1235), 0.24, 'bleep'),
         _Note(0.23, 0.12, (1568, 1480), 0.24),
         _Note(0.62, 0.18, (1397, 1568), 0.25),
         _Note(0.92, 0.38, (1568, 1661, 2217), 0.26)),
    ),
    # Major-pentatonic bounces, evenly separated: pleased, with a settled trill.
    'delighted': (
        (_Note(0.00, 0.15, (1047, 1175), 0.26, 'bleep'),
         _Note(0.23, 0.16, (1319, 1397)),
         _Note(0.47, 0.16, (1568, 1661)),
         _Note(0.71, 0.18, (1760, 1865)),
         _Note(0.97, 0.22, (2093, 2217, 2093)),
         _Note(1.27, 0.075, (2349, 2217), 0.23),
         _Note(1.38, 0.075, (2093, 2217), 0.23),
         _Note(1.49, 0.19, (2093, 1960), 0.25)),
        (_Note(0.00, 0.17, (1175, 1319), 0.26, 'bleep'),
         _Note(0.25, 0.15, (1568, 1661)),
         _Note(0.48, 0.17, (1319, 1568)),
         _Note(0.73, 0.18, (1760, 1865)),
         _Note(0.99, 0.23, (2093, 2349, 2217)),
         _Note(1.30, 0.075, (2349, 2489), 0.23),
         _Note(1.41, 0.075, (2217, 2093), 0.23),
         _Note(1.52, 0.20, (2093, 1960), 0.25)),
    ),
    # A single inhaled scoop, wide-eyed held wobble, then a tiny "oh?" reply.
    'surprised': (
        (_Note(0.00, 0.15, (740, 1319, 2349), 0.26, 'bleep'),
         _Note(0.16, 0.34, (2349, 2489, 2349), 0.25, wobble=0.014),
         _Note(0.77, 0.20, (1568, 1760, 1865), 0.23)),
        (_Note(0.00, 0.17, (830, 1480, 2489), 0.26, 'bleep'),
         _Note(0.18, 0.36, (2489, 2637, 2349), 0.25, wobble=0.015),
         _Note(0.85, 0.22, (1760, 1661, 1976), 0.23)),
    ),
    # Soft consonant thirds in two affectionate pairs, answered after a breath.
    'love': (
        (_Note(0.00, 0.30, (932, 988, 980), 0.23, 'warm'),
         _Note(0.39, 0.33, (1175, 1245, 1175), 0.23, 'warm', 0.008),
         _Note(1.02, 0.31, (1047, 1109, 1047), 0.22, 'warm'),
         _Note(1.43, 0.44, (1319, 1397, 1245), 0.22, wobble=0.009)),
        (_Note(0.00, 0.33, (988, 1047, 1030), 0.23, 'warm'),
         _Note(0.43, 0.35, (1245, 1319, 1245), 0.23, 'warm', 0.008),
         _Note(1.10, 0.30, (1109, 1175, 1109), 0.22, 'warm'),
         _Note(1.51, 0.45, (1397, 1480, 1319), 0.22, wobble=0.009)),
    ),
    # A lower yawn arches then sinks; gaps grow as the final syllables fade.
    'sleepy': (
        (_Note(0.00, 0.65, (780, 930, 650), 0.20, 'breath', 0.003),
         _Note(0.89, 0.30, (700, 610), 0.17, 'warm'),
         _Note(1.55, 0.19, (610, 550), 0.13, 'breath'),
         _Note(2.20, 0.13, (560, 510), 0.095, 'breath')),
        (_Note(0.00, 0.69, (830, 988, 680), 0.20, 'breath', 0.003),
         _Note(0.96, 0.29, (740, 650), 0.17, 'warm'),
         _Note(1.65, 0.18, (650, 580), 0.13, 'breath'),
         _Note(2.32, 0.12, (587, 523), 0.095, 'breath')),
    ),
    # Close-spaced, low/mid insistence: a rough throat, never a louder alarm.
    'angry': (
        (_Note(0.00, 0.15, (740, 698), 0.25, 'grumble', 0.002),
         _Note(0.22, 0.15, (740, 698), 0.25, 'grumble', 0.002),
         _Note(0.44, 0.15, (784, 740), 0.25, 'grumble', 0.002),
         _Note(0.78, 0.18, (830, 740), 0.25, 'grumble', 0.002),
         _Note(1.03, 0.26, (740, 622), 0.24, 'grumble', 0.003)),
        (_Note(0.00, 0.14, (784, 740), 0.25, 'grumble', 0.002),
         _Note(0.21, 0.14, (784, 740), 0.25, 'grumble', 0.002),
         _Note(0.42, 0.17, (830, 784), 0.25, 'grumble', 0.002),
         _Note(0.82, 0.14, (784, 740), 0.25, 'grumble', 0.002),
         _Note(1.03, 0.14, (784, 740), 0.25, 'grumble', 0.002),
         _Note(1.24, 0.25, (740, 659), 0.24, 'grumble', 0.003)),
    ),
    # Sparse falling minor inflections, an unsteady catch, then resignation.
    # 460–830 Hz remains audible on a small speaker; this is not slowed joy.
    'sad': (
        (_Note(0.00, 0.57, (784, 740, 622), 0.21, 'warm', 0.009),
         _Note(0.88, 0.51, (659, 670, 523), 0.18, 'breath', 0.013),
         _Note(1.82, 0.37, (554, 510, 466), 0.14, 'warm', 0.010)),
        (_Note(0.00, 0.61, (830, 784, 659), 0.21, 'warm', 0.010),
         _Note(0.95, 0.49, (698, 711, 554), 0.18, 'breath', 0.014),
         _Note(1.91, 0.39, (587, 530, 494), 0.14, 'warm', 0.011)),
    ),
    # Restless, denser runs and octave hops; excitement is rhythm, not gain.
    'excited': (
        (_Note(0.00, 0.10, (1047, 1175), 0.26, 'bleep'),
         _Note(0.14, 0.10, (1319, 1480)),
         _Note(0.28, 0.10, (1568, 1760)),
         _Note(0.42, 0.12, (2093, 2349)),
         _Note(0.64, 0.10, (1175, 1319), 0.26, 'bleep'),
         _Note(0.78, 0.10, (2349, 2489)),
         _Note(0.92, 0.10, (1319, 1480)),
         _Note(1.06, 0.10, (2637, 2794)),
         _Note(1.27, 0.09, (1760, 1865)),
         _Note(1.40, 0.09, (2093, 2217)),
         _Note(1.53, 0.09, (2349, 2489)),
         _Note(1.66, 0.22, (2637, 2794, 2349), 0.26)),
        (_Note(0.00, 0.09, (1175, 1319), 0.26, 'bleep'),
         _Note(0.13, 0.09, (1480, 1568)),
         _Note(0.26, 0.09, (1760, 1976)),
         _Note(0.39, 0.11, (2349, 2637)),
         _Note(0.60, 0.09, (1319, 1397), 0.26, 'bleep'),
         _Note(0.73, 0.09, (2637, 2794)),
         _Note(0.86, 0.09, (1480, 1568)),
         _Note(0.99, 0.09, (2794, 2637)),
         _Note(1.19, 0.09, (1568, 1760)),
         _Note(1.32, 0.09, (1976, 2093)),
         _Note(1.45, 0.09, (2349, 2489)),
         _Note(1.58, 0.09, (2637, 2794)),
         _Note(1.71, 0.22, (2489, 2794, 2349), 0.26)),
    ),
}


def filename(emotion: str, variant: int) -> str:
    """Return a bank basename, rejecting unknown emotions and non-integer IDs."""
    if emotion not in EMOTIONS:
        raise ValueError(f'Unknown emotion: {emotion!r}')
    if type(variant) is not int or not 0 <= variant < VARIANTS:
        raise ValueError(f'Invalid whistle variant: {variant!r}')
    return f'{emotion}-{variant}.wav'


def render(emotion: str, variant: int = 0) -> bytes:
    """Produce a complete deterministic mono, little-endian PCM16 WAV clip."""
    filename(emotion, variant)
    notes = _MOTIFS[emotion][variant]
    lead = 0.035
    length = math.ceil((lead + max(n.start + n.duration for n in notes) + 0.09) * SAMPLE_RATE)
    samples = [0.0] * length
    # Stable across processes and independent of global RNG/hash state.
    noise = random.Random(317 + EMOTIONS.index(emotion) * VARIANTS + variant)
    tau = math.tau
    for note in notes:
        second, third, fm, breath, attack, release = _VOICES[note.voice]
        start = round((lead + note.start) * SAMPLE_RATE)
        count = round(note.duration * SAMPLE_RATE)
        phase = 0.0
        air = 0.0
        segments = len(note.pitches) - 1
        for i in range(count):
            progress = i / (count - 1)
            position = progress * segments
            segment = min(int(position), segments - 1)
            fraction = position - segment
            curve = fraction * fraction * (3.0 - 2.0 * fraction)
            hz = note.pitches[segment] + (note.pitches[segment + 1] - note.pitches[segment]) * curve
            time = i / SAMPLE_RATE
            # A small living warble fades in, never the sweeping modulation of
            # a siren. FM only roughens the throat beneath the clear pitch.
            hz *= 1.0 + note.wobble * min(1.0, time / 0.08) * math.sin(tau * 5.3 * time)
            phase += tau * hz / SAMPLE_RATE
            air += 0.16 * (noise.uniform(-1.0, 1.0) - air)
            signal = (math.sin(phase + fm * math.sin(phase * 1.49))
                      + second * math.sin(2.0 * phase)
                      + third * math.sin(3.0 * phase) + breath * air)
            attack_pos = min(1.0, time / attack)
            release_pos = min(1.0, (count - 1 - i) / (SAMPLE_RATE * release))
            envelope = (0.5 - 0.5 * math.cos(math.pi * attack_pos)) * (
                0.5 - 0.5 * math.cos(math.pi * release_pos))
            samples[start + i] += note.gain * envelope * (1.0 - 0.18 * progress) * signal

    # Fixed headroom, not a limiter: malformed future motifs fail visibly rather
    # than becoming clipped WAVs or unexpectedly normalized quiet expressions.
    if max(abs(sample) for sample in samples) >= 0.75:
        raise ValueError('Whistle motif exceeds safe synthesis headroom')
    pcm = bytearray(length * 2)
    for i, sample in enumerate(samples):
        struct.pack_into('<h', pcm, i * 2, round(sample * 32767))
    output = io.BytesIO()
    with wave.open(output, 'wb') as wav:
        wav.setnchannels(1)
        wav.setsampwidth(2)
        wav.setframerate(SAMPLE_RATE)
        wav.writeframes(pcm)
    return output.getvalue()


def write_bank(destination: Path) -> None:
    """Create or refresh the sixteen cached WAVs without playing any audio."""
    destination = Path(destination)
    destination.mkdir(parents=True, exist_ok=True)
    for emotion in EMOTIONS:
        for variant in range(VARIANTS):
            (destination / filename(emotion, variant)).write_bytes(render(emotion, variant))


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--render', required=True, type=Path, metavar='DIRECTORY',
                        help='write all sixteen WAV clips; never plays audio')
    args = parser.parse_args()
    write_bank(args.render)


if __name__ == '__main__':
    main()
