"""One latest-only paplay owner; cached WAV input stays silent until admission commits.

``last`` is the last successfully completed emotion, not a claim of audibility.
Only start() reads assets. Playback never synthesizes or opens a microphone.
"""
import io
import math
import os
from pathlib import Path
import selectors
import subprocess
import threading
import time
import wave
from dataclasses import dataclass

if __package__:
    from .emotion_whistles import BANK_PATH, EMOTIONS, SAMPLE_RATE, VARIANTS, filename
else:
    from emotion_whistles import BANK_PATH, EMOTIONS, SAMPLE_RATE, VARIANTS, filename


_MAX_AGE = 0.250
_TAIL = 0.300
_MAX_DURATION = 3.5
_ERROR_LIMIT = 1024
_STOP_WAIT = 0.150


@dataclass(frozen=True)
class _Clip:
    data: bytes
    duration: float


@dataclass(frozen=True)
class _Request:
    generation: int
    emotion: str
    clip: _Clip
    created: float


def _load_clip(path):
    # Bound both memory use and parsing; retain validated bytes against file replacement.
    maximum = int(SAMPLE_RATE * 2 * _MAX_DURATION) + 4096
    with path.open('rb') as source:
        data = source.read(maximum + 1)
    if len(data) > maximum:
        raise ValueError('WAV exceeds the cached clip size limit')
    with wave.open(io.BytesIO(data), 'rb') as source:
        frames = source.getnframes()
        if (source.getnchannels() != 1 or source.getsampwidth() != 2
                or source.getframerate() != SAMPLE_RATE or source.getcomptype() != 'NONE'):
            raise ValueError(f'expected mono PCM16 WAV at {SAMPLE_RATE} Hz')
        if not 0 < frames <= int(SAMPLE_RATE * _MAX_DURATION):
            raise ValueError('WAV duration must be positive and at most 3.5 seconds')
        if len(source.readframes(frames + 1)) != frames * 2:
            raise ValueError('truncated WAV sample data')
    return _Clip(data, frames / SAMPLE_RATE)


class EmotionAudio:
    """Nonblocking admission with one worker, one child, and no reconnect replay."""

    def __init__(self, bank_dir=BANK_PATH, *, sink=None, server=None, volume=1.0,
                 clock=time.monotonic):
        volume = float(volume)
        if not math.isfinite(volume) or not 0 <= volume <= 1:
            raise ValueError('emotion audio volume must be between 0 and 1')
        self._bank_dir = Path(bank_dir)
        self._clock = clock
        self._argv = ['paplay', '--latency-msec=80', f'--volume={round(volume * 65536)}']
        if sink is not None:
            self._argv.append(f'--device={sink}')
        if server is not None:
            self._argv.append(f'--server={server}')
        self._env = os.environ.copy()
        if server is not None:
            self._env['PULSE_SERVER'] = str(server)
        self._lock = threading.Lock()
        self._wake = threading.Event()
        self._thread = None
        self._starting = False
        self._started = False
        self._closed = False
        self._clips = {}
        self._asset_errors = {}
        self._variants = dict.fromkeys(EMOTIONS, 0)
        self._generation = 0
        self._pending = None
        self._active = None
        self._process = None
        self._playing = None
        self._last = None
        self._error = None
        self._tail_until = float('-inf')

    def start(self) -> None:
        with self._lock:
            if self._started or self._starting or self._closed:
                return
            self._starting = True
        clips, errors = {}, {}
        for emotion in EMOTIONS:
            for variant in range(VARIANTS):
                name = filename(emotion, variant)
                try:
                    clips[emotion, variant] = _load_clip(self._bank_dir / name)
                except (OSError, ValueError, EOFError, wave.Error) as exc:
                    errors[emotion, variant] = f'{name}: {exc}'[:_ERROR_LIMIT]
        with self._lock:
            self._starting = False
            if self._closed:
                return
            self._clips, self._asset_errors = clips, errors
            if errors:
                self._error = ('Unavailable emotion WAVs: ' + '; '.join(errors.values()))[:_ERROR_LIMIT]
            self._thread = threading.Thread(target=self._run, name='polybot-emotion-audio', daemon=True)
            try:
                self._thread.start()
            except RuntimeError as exc:
                self._error = f'Cannot start emotion audio worker: {exc}'[:_ERROR_LIMIT]
                self._thread = None
                return
            self._started = True

    def play(self, emotion: str) -> float:
        with self._lock:
            self._invalidate()
            duration = 0.0
            if self._closed:
                self._error = 'Emotion audio is closed'
            elif not self._started:
                self._error = 'Emotion audio is not started'
            elif emotion not in EMOTIONS:
                self._error = f'Unknown emotion: {emotion!r}'[:_ERROR_LIMIT]
            else:
                variant = self._variants[emotion]
                clip = self._clips.get((emotion, variant))
                if clip is None:
                    self._error = ('Unavailable emotion WAV: '
                                   + self._asset_errors[emotion, variant])[:_ERROR_LIMIT]
                else:
                    self._variants[emotion] = (variant + 1) % VARIANTS
                    self._pending = _Request(self._generation, emotion, clip, self._clock())
                    duration = clip.duration
            process = self._process
            self._wake.set()
        self._terminate(process)
        return duration

    def _invalidate(self):
        # Called with the state lock, also held for each nonblocking input write.
        self._generation += 1
        self._pending = None
        self._playing = None
        if self._active is not None:
            self._tail_until = max(self._tail_until, self._clock() + _TAIL)

    def cancel(self) -> None:
        with self._lock:
            self._invalidate()
            process = self._process
            self._wake.set()
        self._terminate(process)

    def close(self) -> None:
        with self._lock:
            self._closed = True
            self._invalidate()
            process, thread = self._process, self._thread
            self._wake.set()
        self._terminate(process)
        if thread is not None and thread is not threading.current_thread():
            thread.join(timeout=0.750)
            if thread.is_alive():
                # A delayed OS spawn still returns into generation-checked cleanup.
                with self._lock:
                    self._error = 'Emotion audio shutdown did not finish within 750 ms'

    @property
    def busy(self) -> bool:
        with self._lock:
            return (self._pending is not None or self._active is not None
                    or self._clock() < self._tail_until)

    def status(self) -> dict:
        with self._lock:
            return {'playing': self._playing, 'last': self._last, 'error': self._error}

    @staticmethod
    def _terminate(process):
        if process is not None:
            try:
                process.terminate()
            except OSError:
                pass  # Already exited; the worker still reaps it.

    def _current(self, request):
        return not self._closed and request.generation == self._generation

    def _run(self):
        while True:
            with self._lock:
                if self._closed:
                    return
                request = self._pending
                if request is not None:
                    self._pending = None
                    self._active = request
                else:
                    self._wake.clear()
            if request is None:
                self._wake.wait()
                continue
            self._perform(request)

    def _perform(self, request):
        process, success, error = None, False, None
        stderr = bytearray()
        try:
            with self._lock:
                current = self._current(request)
                stale = self._clock() - request.created > _MAX_AGE
            if not current:
                return
            if stale:
                error = 'Emotion audio request expired before playback (250 ms limit)'
                return
            # No filename: paplay receives the already validated WAV on stdin. If
            # cancel wins a Popen race, the new child receives no audio whatsoever.
            process = subprocess.Popen(self._argv, stdin=subprocess.PIPE, stdout=subprocess.DEVNULL,
                                       stderr=subprocess.PIPE, bufsize=0, env=self._env,
                                       close_fds=True)
            os.set_blocking(process.stdin.fileno(), False)
            os.set_blocking(process.stderr.fileno(), False)
            with self._lock:
                self._process = process
            success, error = self._stream(request, process, stderr)
        except (OSError, ValueError, subprocess.SubprocessError) as exc:
            error = f'Cannot play emotion audio: {exc}'[:_ERROR_LIMIT]
        finally:
            clean = self._cleanup(process)
            if process is not None:
                self._read_stderr(process, stderr)
                process.stdin.close()
                process.stderr.close()
            if error and stderr:
                error = f'{error}: {stderr.decode("utf-8", "replace").strip()}'[:_ERROR_LIMIT]
            with self._lock:
                if self._process is process:
                    self._process = None
                self._active = None
                self._tail_until = max(self._tail_until, self._clock() + _TAIL)
                if not clean:
                    self._closed = True
                    self._pending = None
                    self._error = 'paplay did not exit after termination and kill; playback disabled'
                elif self._current(request):
                    self._playing = None
                    if error:
                        self._error = error
                    elif success:
                        self._last = request.emotion
                        self._error = None

    def _stream(self, request, process, stderr):
        position = 0
        deadline = time.monotonic() + request.clip.duration + 1.0
        with selectors.DefaultSelector() as selector:
            selector.register(process.stdin, selectors.EVENT_WRITE)
            selector.register(process.stderr, selectors.EVENT_READ)
            while True:
                with self._lock:
                    if not self._current(request):
                        return False, None
                    if position == 0 and self._clock() - request.created > _MAX_AGE:
                        return False, 'Emotion audio request expired before playback (250 ms limit)'
                code = process.poll()
                if code is not None:
                    if code != 0:
                        return False, f'paplay exited with status {code}'
                    if position != len(request.clip.data):
                        return False, 'paplay exited before accepting the complete WAV'
                    return True, None
                if time.monotonic() >= deadline:
                    return False, 'paplay timed out'
                for key, _events in selector.select(timeout=0.020):
                    if key.fileobj is process.stderr:
                        if not self._read_stderr(process, stderr):
                            selector.unregister(process.stderr)
                    else:
                        with self._lock:
                            if not self._current(request):
                                return False, None
                            if position == 0 and self._clock() - request.created > _MAX_AGE:
                                return False, 'Emotion audio request expired before playback (250 ms limit)'
                            try:
                                count = os.write(process.stdin.fileno(),
                                                 memoryview(request.clip.data)[position:position + 4096])
                            except BlockingIOError:
                                continue
                            except BrokenPipeError:
                                return False, 'paplay closed its audio input'
                            position += count
                            self._playing = request.emotion
                        if position == len(request.clip.data):
                            selector.unregister(process.stdin)
                            process.stdin.close()

    @staticmethod
    def _read_stderr(process, stderr):
        try:
            data = os.read(process.stderr.fileno(), 4096)
        except (BlockingIOError, ValueError):
            return True
        if data:
            stderr.extend(data[:max(0, _ERROR_LIMIT - len(stderr))])
        return bool(data)

    def _cleanup(self, process):
        if process is None:
            return True
        self._terminate(process)
        try:
            process.wait(timeout=_STOP_WAIT)
            return True
        except subprocess.TimeoutExpired:
            try:
                process.kill()
            except OSError:
                pass
            try:
                process.wait(timeout=_STOP_WAIT)
                return True
            except subprocess.TimeoutExpired:
                return False
