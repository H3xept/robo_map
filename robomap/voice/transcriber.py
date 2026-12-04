"""Speech to text with Parakeet. Runs on the Mac (Apple silicon) in a Python that has parakeet-mlx and ffmpeg.

  uv run --no-project --python 3.12 --with parakeet-mlx==0.8.0 python -m robomap.voice.transcriber

The station starts this program when station.toml has a [voice] section (robomap/station/voice.py). The program
loads the model once, then answers one audio at a time over standard input and output, with the messages of
robomap/wire.py:
  first    {"ready": true, "model": "<Hugging Face name>"}    when the model is loaded
  request  {"audio": <byte count>}, followed by the audio bytes: WAV, WebM, Ogg, MP4, or another format of ffmpeg
  answer   {"text": "<what the person said>", "seconds": <time of the transcription>}, or {"error": "<reason>"}
It opens no network port and ends when its standard input closes.
"""
import os
import sys

PROTOCOL = os.fdopen(os.dup(1), "wb")   # answers go to the real standard output
os.dup2(2, 1)                            # the libraries print to standard output: send those lines to standard error

import argparse
import tempfile
import time

import mlx.core as mx
from parakeet_mlx import from_pretrained
from parakeet_mlx.audio import get_logmel

from robomap import wire

MODEL = "mlx-community/parakeet-tdt-0.6b-v3"


def reason(error: Exception) -> str:
    """The last line of an error: ffmpeg puts the cause there, after its version banner."""
    lines = [line.strip() for line in str(error).splitlines() if line.strip()]
    return lines[-1] if lines else type(error).__name__


def main() -> None:
    parser = argparse.ArgumentParser(prog="python -m robomap.voice.transcriber", description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--model", default=MODEL, help="Hugging Face name or folder of a Parakeet MLX model")
    args = parser.parse_args()
    model = from_pretrained(args.model)
    model.generate(get_logmel(mx.zeros(model.preprocessor_config.sample_rate), model.preprocessor_config))
    wire.write_message(PROTOCOL, {"ready": True, "model": args.model})   # after one warm-up: the first audio is fast too
    requests = sys.stdin.buffer
    while (header := wire.read_message(requests)) is not None:
        audio = wire.read_exact(requests, header["audio"])
        if audio is None:
            return
        started = time.monotonic()
        with tempfile.NamedTemporaryFile(prefix="station-speech-") as file:   # ffmpeg reads a file: an MP4 needs seeking
            file.write(audio)
            file.flush()
            try:
                answer = {"text": model.transcribe(file.name).text.strip(),
                          "seconds": round(time.monotonic() - started, 2)}
            except (RuntimeError, ValueError) as error:       # ffmpeg cannot read the audio, or the audio is too short
                answer = {"error": reason(error)}
        wire.write_message(PROTOCOL, answer)


if __name__ == "__main__":
    main()
