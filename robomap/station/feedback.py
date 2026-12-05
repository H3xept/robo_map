"""The outcome of a voice command for the voice stick: the station tools that the agent called for the command, and
whether the station accepted or refused each one.

The station gives a voice command to the agent as one chat message, after the message that the agent answers now
(chat.py). The agent answers one message at a time, so each tool call of the agent between the start and the end of
that message belongs to the voice command (Fleet.call). get_state and wait are no steps. Each other tool call is a
step: accepted, or refused with the reason of the station. A step that starts a task (wave, graph, goto, follow,
walk) follows the task to its end (Fleet.end).

The stick asks for the outcome of its command in each post to POST /api/stick ("command": the number that the answer
of POST /api/speech gave it). The answer has these keys:
  command         the number of the newest voice command; another number than the one the stick asked for means that
                  a newer command (or a station restart) replaced it: the stick stops asking
  outcome         waiting (no step yet), answered (the agent answered and called no command tool), unanswered (the
                  agent gave no answer), accepted, done, refused, failed or stopped
  outcome_text    one line per step for people, for example "wave arm: refused: arm is busy with task 3 ...", or the
                  answer of the agent when it called no command tool
  outcome_final   true when the outcome cannot change any more: the agent answered and no step runs
"""
import threading
from dataclasses import dataclass

MAX_TEXT = 600       # characters of outcome_text; the screen of the stick shows less
QUIET_TOOLS = ("get_state", "wait")
DETAILS = ("mode", "action", "gesture", "enabled")    # the argument that names what a tool does, after the robot
RUNNING = ("pending", "running")
WAITING = {"queued": "The agent answers an earlier message first.", "working": "The agent works on it."}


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


@dataclass
class Watch:
    """The turn of the agent for one voice command. chat.py calls started and ended."""
    feedback: "Feedback"
    number: int

    def started(self) -> None:
        self.feedback.started(self.number)

    def ended(self, answer: str | None, refusal: str | None) -> None:
        self.feedback.ended(self.number, answer, refusal)


def label_of(name: str, arguments) -> str:
    arguments = arguments if isinstance(arguments, dict) else {}
    words = [name, *([str(arguments["robot"])] if "robot" in arguments else [])]
    for key in DETAILS:
        if key in arguments:
            value = arguments[key]
            words.append(("on" if value else "off") if isinstance(value, bool) else str(value))
    return " ".join(words)


class Feedback:
    def __init__(self):
        self.lock = threading.Lock()          # guards everything below
        self.command = 0                      # the number of the newest voice command; 0: none yet
        self.phase = "queued"                 # of that command: queued, working, answered or unanswered
        self.answer = ""                      # the answer of the agent, or why it gave none
        self.steps: list[Step] = []

    def queue(self) -> Watch:
        """A new voice command waits for the agent. Its turn replaces the outcome of the command before it."""
        with self.lock:
            self.command += 1
            self.phase, self.answer, self.steps = "queued", "", []
            return Watch(self, self.command)

    def started(self, command: int) -> None:
        with self.lock:
            if command == self.command:
                self.phase = "working"

    def ended(self, command: int, answer: str | None, refusal: str | None) -> None:
        with self.lock:
            if command == self.command:
                self.phase = "unanswered" if refusal is not None else "answered"
                self.answer = refusal if refusal is not None else answer or ""

    def begin(self, name: str, arguments) -> Call | None:
        """A tool call of the agent starts. Returns the call when it belongs to the newest voice command."""
        with self.lock:
            if self.phase != "working":
                return None
            step = None if name in QUIET_TOOLS else Step(label_of(name, arguments))
            if step:
                self.steps.append(step)
            return Call(self.command, step)

    def end(self, call: Call | None, task=None, refusal: str | None = None) -> None:
        """The call of `begin` ended: accepted (with the Task that it started, if any), or refused for `refusal`."""
        if call is None or call.step is None:
            return
        with self.lock:
            if call.command != self.command:
                return
            step = call.step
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
            return {"command": asked, "outcome": self.summary(), "outcome_text": self.text(),
                    "outcome_final": self.phase not in WAITING and not any(step.state in RUNNING for step in self.steps)}

    # ---- inside: call these with self.lock held ----------------------------------------------------------------

    def summary(self) -> str:
        states = {step.state for step in self.steps}
        if not states:
            return "waiting" if self.phase in WAITING else self.phase
        for bad in ("refused", "failed"):
            if bad in states:
                return bad
        if states & {"stopped", "replaced"}:
            return "stopped"
        return "done" if states == {"done"} else "accepted"

    def text(self) -> str:
        if not self.steps:
            if self.phase in WAITING:
                text = WAITING[self.phase]
            elif self.phase == "unanswered":
                text = f"The agent did not answer: {self.answer}"
            else:
                text = self.answer or "The agent gave no answer."
        else:
            lines = []
            for step in self.steps:
                shown = {"pending": "in progress"}.get(step.state, step.state)
                lines.append(f"{step.label}: {shown}" + (f": {step.note}" if step.note else ""))
            text = "\n".join(lines)
        return text if len(text) <= MAX_TEXT else text[:MAX_TEXT - 3] + "..."
