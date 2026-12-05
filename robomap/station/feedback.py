"""The outcome of a voice command for the voice stick: the station tools that the agent called for the command, and
whether the station accepted or refused each one.

The wake hook gives the text to the agent and does not return the answer of the agent (voice.py), so the station
watches the tool calls of the agent instead (Fleet.call). A tool call belongs to the newest voice command when it
starts while the command listens: up to FIRST_S after the station opened the command, up to IDLE_S after the end of
the last tool call of the agent for it, and while such a call runs. A new voice command, or a message of the dashboard
chat, ends the listening at once. get_state and wait only keep the command listening. Each other tool call is a step
of the command. A step that starts a task (wave, graph, goto, follow, walk) follows the task to its end (Fleet.end).

The stick asks for the outcome of its command in each post to POST /api/stick ("command": the number that the answer
of POST /api/speech gave it). The answer has these keys:
  command         the number of the newest voice command; another number than the one the stick asked for means that
                  a newer command (or a station restart) replaced it: the stick stops asking
  outcome         waiting (no step yet), none (the agent called no command tool), accepted, done, refused, failed
                  or stopped
  outcome_text    one line per step for people, for example "wave arm: refused: arm is busy with task 3 ..."
  outcome_final   true when the outcome cannot change any more: the command stopped listening and no step runs
"""
import math
import threading
from dataclasses import dataclass

FIRST_S = 30.0       # the agent reads the state and calls its first tool within this time
IDLE_S = 15.0        # the agent calls its next tool within this time after the last one
MAX_TEXT = 600       # characters of outcome_text; the screen of the stick shows less
QUIET_TOOLS = ("get_state", "wait")
DETAILS = ("mode", "action", "gesture", "enabled")    # the argument that names what a tool does, after the robot
RUNNING = ("pending", "running")


@dataclass
class Step:
    label: str                    # "wave arm", "emotion polybot delighted"
    state: str = "pending"        # the station works on the call; then accepted, refused, running (a task), done,
    note: str = ""                # failed, stopped or replaced. note: the reason of a refusal or a failure
    task: int | None = None


@dataclass
class Call:
    """One tool call of the agent that belongs to a command. Fleet.call gives it back to Feedback.end."""
    command: int
    step: Step | None             # None for get_state and wait


def label_of(name: str, arguments) -> str:
    arguments = arguments if isinstance(arguments, dict) else {}
    words = [name, *([str(arguments["robot"])] if "robot" in arguments else [])]
    for key in DETAILS:
        if key in arguments:
            value = arguments[key]
            words.append(("on" if value else "off") if isinstance(value, bool) else str(value))
    return " ".join(words)


class Feedback:
    def __init__(self, clock):
        self.clock = clock                    # seconds
        self.lock = threading.Lock()          # guards everything below
        self.command = 0                      # the number of the newest voice command; 0: none yet
        self.steps: list[Step] = []
        self.until = -math.inf                # a tool call that starts before this time belongs to the command
        self.busy = 0                         # tool calls of the command that run now
        self.closed = True

    def open(self) -> int:
        """Start listening for the tool calls of a new voice command. Returns its number."""
        with self.lock:
            self.command += 1
            self.steps, self.until, self.busy, self.closed = [], self.clock() + FIRST_S, 0, False
            return self.command

    def close(self) -> None:
        """Stop listening: later tool calls of the agent do not belong to the newest voice command."""
        with self.lock:
            self.closed = True

    def begin(self, name: str, arguments) -> Call | None:
        """A tool call of the agent starts. Returns the call when it belongs to the newest voice command."""
        with self.lock:
            if not self.listening():
                return None
            self.busy += 1
            step = None if name in QUIET_TOOLS else Step(label_of(name, arguments))
            if step:
                self.steps.append(step)
            return Call(self.command, step)

    def end(self, call: Call | None, task=None, refusal: str | None = None) -> None:
        """The call of `begin` ended: accepted (with the Task that it started, if any), or refused for `refusal`."""
        if call is None:
            return
        with self.lock:
            if call.command != self.command:
                return
            self.busy -= 1
            self.until = max(self.until, self.clock() + IDLE_S)
            step = call.step
            if step is None:
                return
            if refusal is not None:
                step.state, step.note = "refused", refusal
            elif task is None:
                step.state = "accepted"
            else:                             # the task may have ended already: then its state is final
                step.task, step.state, step.note = task.id, task.state, task.note

    def task_ended(self, task: int, state: str, note: str) -> None:
        """A task of a robot ended: done, failed, stopped or replaced."""
        with self.lock:
            for step in self.steps:
                if step.task == task:
                    step.state, step.note = state, note

    def report(self, asked) -> dict:
        """The answer for a stick that asks for the outcome of command `asked` (0: it asks for none). ValueError names
        a wrong number."""
        if isinstance(asked, bool) or not isinstance(asked, int) or asked < 0:
            raise ValueError("command must be a whole number from 0")
        if not asked:
            return {}
        with self.lock:
            if asked != self.command:
                return {"command": self.command}
            listening = self.listening()
            return {"command": asked, "outcome": self.summary(listening), "outcome_text": self.text(listening),
                    "outcome_final": not listening and not any(step.state in RUNNING for step in self.steps)}

    # ---- inside: call these with self.lock held ----------------------------------------------------------------

    def listening(self) -> bool:
        return not self.closed and (self.busy > 0 or self.clock() < self.until)

    def summary(self, listening: bool) -> str:
        states = {step.state for step in self.steps}
        if not states:
            return "waiting" if listening else "none"
        for bad in ("refused", "failed"):
            if bad in states:
                return bad
        if states & {"stopped", "replaced"}:
            return "stopped"
        return "done" if states == {"done"} else "accepted"

    def text(self, listening: bool) -> str:
        if not self.steps:
            return ("The agent has the text." if listening else
                    "The agent started no robot command. Its answer is in the chat.")
        lines = []
        for step in self.steps:
            shown = {"pending": "in progress"}.get(step.state, step.state)
            lines.append(f"{step.label}: {shown}" + (f": {step.note}" if step.note else ""))
        text = "\n".join(lines)
        return text if len(text) <= MAX_TEXT else text[:MAX_TEXT - 3] + "..."
