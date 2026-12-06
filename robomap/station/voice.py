"""Voice commands: a person speaks, Parakeet writes the text, and the text goes to the OpenClaw agent.

The dashboard records the speech and sends it to POST /api/speech (server.py). Then:
  1. The speech service turns the audio into text. It is robomap/voice/transcriber.py, a child process on this Mac:
     Parakeet needs packages that the station does not have. It loads the model once, at the start of the station.
  2. When the whole text is a stop word ("stop", "halt" or "freeze"; "Stop, stop!" too), the station stops every robot itself. A
     sentence with a stop word, such as "sing Don't Stop Believing", is not a stop. A stop does not wait for the
     agent, and works when the agent is down.
  3. The text goes to the agent as the message "Voice: <text>", through the conversation of the station with the
     agent (chat.py). The station attaches the state of the station to the message (the answer of the tool
     get_state), so the agent starts the command with its first model call. The agent handles the message as a
     chat message of the person (agent/AGENTS.md), and the dashboard chat shows the message and the answer.
"""
import json
import re
import shlex
import subprocess
import threading
from collections import deque

from robomap import wire
from robomap.station import settings as config
from robomap.station.ssh import finish, show_lines

# The whole text is stop words with punctuation only: "Stop!" and "Stop, stop!" stop, "Halt the arm." does not. The
# same words as the stop rule of agent/AGENTS.md.
STOP_WORD = re.compile(r"\W*(?:(?:stop|halt|freeze)\W*)+", re.IGNORECASE)
NO_TOKEN = ("The station has no OPENCLAW_GATEWAY_TOKEN, so it cannot give the text to the agent. "
            "Start the station with agent/start.sh.")
STATE_NOTE = "\n\nThe state of the station now, as fleet__get_state returns it:\n"


class SpeechError(Exception):
    """The speech service gave no text. The text of the exception says why."""


class Transcriber:
    """The speech service: one process, one audio at a time. It starts again at the next audio after a crash."""

    def __init__(self, voice: config.Voice):
        self.command = [*shlex.split(voice.python), "-m", "robomap.voice.transcriber", "--model", voice.model]
        self.lock = threading.Lock()        # one audio at a time; held while the process starts
        self.process: subprocess.Popen | None = None
        self.log: threading.Thread | None = None        # prints the standard error of the process
        self.recent: deque = deque(maxlen=30)

    def start(self) -> None:
        """Start the process if it does not run, and wait until it loaded the model. The first start downloads it."""
        with self.lock:
            self.running()

    def transcribe(self, audio: bytes) -> str:
        with self.lock:
            process = self.running()
            try:
                wire.write_message(process.stdin, {"audio": len(audio)}, audio)
                answer = wire.read_message(process.stdout)
            except OSError:
                answer = None
            if answer is None:
                self.end(5)
                raise SpeechError(f"the speech service ended: {self.last_line()}")
            if "error" in answer:
                raise SpeechError(f"the speech service cannot read the audio: {answer['error']}")
            return answer["text"]

    def stop_and_check(self) -> str:
        self.end(10)
        return "voice: the speech service has ended"

    # ---- inside: call these with self.lock held ----------------------------------------------------------------

    def running(self) -> subprocess.Popen:
        if self.process and self.process.poll() is None:
            return self.process
        self.end(0)                         # a process that ended between two audios
        try:
            self.process = subprocess.Popen(self.command, cwd=config.ROOT, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                            stderr=subprocess.PIPE, start_new_session=True)
        except OSError as error:
            raise SpeechError(f"cannot start the speech service {self.command[0]!r}: {error}") from None
        self.log = threading.Thread(target=self.show_log, args=(self.process.stderr,), daemon=True)
        self.log.start()
        hello = wire.read_message(self.process.stdout)
        if not hello or not hello.get("ready"):
            self.end(5)
            raise SpeechError(f"the speech service did not start: {self.last_line()}")
        return self.process

    def end(self, seconds: float) -> None:
        """End the process (it ends when its standard input closes), and wait for its last log lines."""
        if self.process is None:
            return
        finish(self.process, seconds)
        self.process.stdout.close()
        self.log.join(2)
        self.process = None

    def show_log(self, stream) -> None:
        with stream:
            show_lines(stream, "voice", bool, self.recent)

    def last_line(self) -> str:
        return self.recent[-1] if self.recent else "it wrote no message"


class Voice:
    """Turns the speech of a person into a command: STOP at once when the text is one stop word, then the agent."""

    def __init__(self, transcriber, fleet, tell):
        self.transcriber = transcriber      # transcribe(audio) -> text
        self.fleet = fleet
        self.tell = tell                    # tell(text, watch=..., attach=...) gives the agent one message later. None: no Gateway

    def command(self, audio: bytes) -> dict:
        """What the station heard and did. With "error", the agent did not get the text. With "command", the agent got
        it: the number of the voice command whose outcome the voice stick can ask for (feedback.py). Raises SpeechError."""
        text = " ".join(self.transcriber.transcribe(audio).split())
        if not text:
            return {"text": "", "stopped": False, "sent": False}
        self.fleet.journal.add("voice", text=text)
        stopped = bool(STOP_WORD.fullmatch(text))
        if stopped:
            self.fleet.stop("all")
        heard, message = {"text": text, "stopped": stopped}, f"Voice: {text}"
        if self.tell is None:
            self.fleet.journal.add("wake", text=message, error=NO_TOKEN)
            return {**heard, "sent": False, "error": NO_TOKEN}
        watch = self.fleet.feedback.queue()
        self.tell(message, watch=watch, attach=self.state)
        return {**heard, "sent": True, "command": watch.number}

    def state(self) -> str:
        """The state of the station as text for the agent. The chat reads it when it sends the message, not when
        the person spoke: an earlier message that the agent still answers can change the state."""
        return STATE_NOTE + json.dumps(self.fleet.get_state(), separators=(",", ":"))
