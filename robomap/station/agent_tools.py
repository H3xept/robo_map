"""The state of the robots and the people, and the tools that the OpenClaw agent calls.

The agent reaches the tools at POST /mcp (server.py). The dashboard reads the same state at GET /api/state.
STOP on the dashboard goes to the fleet directly, not to the agent. The fleet writes each tool call, each button
press, each command to a robot and each end of a task to the journal (journal.py).
"""
import json
import math
import queue
import threading
import time
import urllib.request
from dataclasses import dataclass

from robomap.station.arm import MAX_WAVES, Arm
from robomap.station.journal import Journal
from robomap.station.tracker import Tracker

TICK_S = 0.1
MAX_WAIT_S = 45
STOP_PRESSED = ("A person pressed STOP on the dashboard. No robot may move until that person presses Release "
                "on the dashboard. Tell the person; do not try again by yourself.")


class Refused(Exception):
    """The station does not do what the tool call asks. The text goes to the agent."""


def number(value, name: str) -> float:
    try:
        result = float(value)
    except (TypeError, ValueError):
        raise Refused(f"{name} must be a number, not {value!r}") from None
    if not math.isfinite(result):
        raise Refused(f"{name} must be a finite number")
    return result


@dataclass
class Task:
    id: int
    robot: str
    kind: str                     # wave
    target: str                   # for people: "3 times"
    state: str = "running"        # then done, stopped, replaced or failed
    awaited: int = 0              # number of wait calls that watch this task now
    note: str = ""                # why the task failed

    def public(self) -> dict:
        shown = {"id": self.id, "robot": self.robot, "kind": self.kind, "target": self.target, "state": self.state}
        return {**shown, "note": self.note} if self.note else shown


class Fleet:
    def __init__(self, tracker: Tracker, robots: list, wake=None, journal: Journal | None = None):
        self.changed = threading.Condition()      # guards everything below; notified when a task ends
        self.tracker = tracker
        self.robots = {robot.name: robot for robot in robots}
        self.wake = wake                          # function(text) that tells the agent, or None
        self.tasks: dict[int, Task] = {}          # every task of this run
        self.latest: dict[str, Task] = {}         # robot name -> its newest task
        self.stop_pressed = False
        self.journal = journal or Journal(tracker.clock)

    # ---- the tools of the agent --------------------------------------------------------------------------------

    def specs(self) -> list:
        specs = [
            {"name": "get_state",
             "description": "Read the state of every robot (link, task, and position when the robot carries a "
                            "camera), of every person who carries a camera (position in plan metres, nearest "
                            "place, age of the position), of every camera (ready, loading or lost) and the list "
                            "of named places. Call this before you answer a question about the robots or the people.",
             "inputSchema": {"type": "object", "properties": {}, "additionalProperties": False}}]
        if self.robots:
            specs += [
                {"name": "stop",
                 "description": "Stop one robot, or all robots. The robots stand still and their tasks end.",
                 "inputSchema": {"type": "object", "required": ["robot"], "additionalProperties": False, "properties": {
                     "robot": {"type": "string", "enum": [*self.robots, "all"]}}}},
                {"name": "wait",
                 "description": f"Wait until the given tasks end, {MAX_WAIT_S} seconds at most. Use it after you "
                                "started a task, then tell the person the result.",
                 "inputSchema": {"type": "object", "required": ["tasks", "seconds"], "additionalProperties": False,
                                 "properties": {
                     "tasks": {"type": "array", "items": {"type": "integer"}, "minItems": 1},
                     "seconds": {"type": "number", "minimum": 0, "maximum": MAX_WAIT_S}}}}]
        arms = [name for name, robot in self.robots.items() if "wave" in robot.can]
        if arms:
            specs.append({
                "name": "wave",
                "description": "Make the robot arm wave: it plays the wave that a person recorded, goes back to its "
                               "rest pose, then its motors switch off. Returns a task number and the time of the wave "
                               "in seconds. Then call wait with that task, and tell the person the result.",
                "inputSchema": {"type": "object", "required": ["robot"], "additionalProperties": False,
                                "properties": {
                    "robot": {"type": "string", "enum": arms},
                    "times": {"type": "integer", "minimum": 1, "maximum": MAX_WAVES,
                              "description": "How many times to play the wave. 1 when the person gives no number."}}}})
        return specs

    def call(self, name: str, arguments: dict):
        self.journal.add("tool", tool=name, arguments=arguments)
        try:
            return self.dispatch(name, arguments)
        except Refused as refusal:
            self.journal.add("refused", tool=name, reason=str(refusal))
            raise

    def dispatch(self, name: str, arguments: dict):
        spec = next((spec for spec in self.specs() if spec["name"] == name), None)
        if spec is None:
            raise Refused(f"unknown tool {name!r}")
        schema = spec["inputSchema"]
        unknown = set(arguments) - set(schema["properties"])
        missing = set(schema.get("required", [])) - set(arguments)
        if unknown or missing:
            raise Refused(f"{name}: " + "; ".join(text for text in (
                f"unknown arguments {sorted(unknown)}" if unknown else "",
                f"missing arguments {sorted(missing)}" if missing else "") if text))
        return getattr(self, name)(**arguments)

    def get_state(self) -> dict:
        with self.changed:
            positions = self.tracker.positions()
            venue = self.tracker.venue
            places = venue["places"] if venue else []
            carried = {robot.camera for robot in self.robots.values() if robot.camera}
            return {"stop_pressed": self.stop_pressed,
                    "robots": [self.describe(robot, positions, places) for robot in self.robots.values()],
                    "people": [{"name": name, "kind": "person", "pose": pose_of(position),
                                "nearest_place": near(places, position)}
                               for name, position in positions.items() if name not in carried],
                    "cameras": self.tracker.camera_states(),
                    "places": places}

    def stop(self, robot: str) -> dict:
        with self.changed:
            for name in self.robots if robot == "all" else [self.robot(robot).name]:
                self.end(name, "stopped")
        return self.get_state()

    def wave(self, robot: str, times=1) -> dict:
        with self.changed:
            arm = self.robot(robot)
            if "wave" not in arm.can:
                raise Refused(f"{robot} cannot do wave")
            if number(times, "times") not in range(1, MAX_WAVES + 1):
                raise Refused(f"times must be a whole number from 1 to {MAX_WAVES}")
            running = self.latest.get(robot)
            if running and running.state == "running":
                raise Refused(f"{robot} waves already (task {running.id}). Wait for that task, or stop it.")
            if arm.problem:
                raise Refused(arm.problem)
            task = self.start(robot, "wave", f"{int(times)} times")
            self.journal.add("command", robot=robot, command="wave", detail=task.target, task=task.id)
            return {"task": task.id, "seconds": arm.wave(int(times))}

    def wait(self, tasks: list, seconds) -> dict:
        with self.changed:
            unknown = [ident for ident in tasks if ident not in self.tasks]
            if unknown:
                raise Refused(f"unknown task numbers {unknown}")
            chosen = [self.tasks[ident] for ident in tasks]
            for task in chosen:
                task.awaited += 1
            all_ended = self.changed.wait_for(lambda: all(task.state != "running" for task in chosen),
                                              min(number(seconds, "seconds"), MAX_WAIT_S))
            for task in chosen:
                task.awaited -= 1
            return {"all_ended": all_ended, "tasks": [task.public() for task in chosen]}

    # ---- the STOP button of the dashboard ----------------------------------------------------------------------

    def press_stop(self) -> None:
        with self.changed:
            self.journal.add("button", button="stop")
            self.stop_pressed = True
            for name in self.robots:
                self.end(name, "stopped")

    def release(self) -> None:
        with self.changed:
            self.journal.add("button", button="release")
            self.stop_pressed = False

    # ---- the robot arm -----------------------------------------------------------------------------------------

    def hear(self, arm: Arm, report: dict) -> None:
        """Take one report of the arm program."""
        with self.changed:
            ended = arm.hear(report)
            if ended:
                self.end(arm.name, *ended)

    # ---- inside: call these with self.changed held -------------------------------------------------------------

    def robot(self, name: str):
        if name not in self.robots:
            if name in self.tracker.cameras:
                raise Refused(f"{name} is a person with a camera. The station cannot command a person.")
            raise Refused(f"unknown robot {name!r}. Robots: {', '.join(self.robots)}")
        return self.robots[name]

    def start(self, robot: str, kind: str, target: str) -> Task:
        if kind not in self.robot(robot).can:
            raise Refused(f"{robot} cannot do {kind}")
        if self.stop_pressed:
            raise Refused(STOP_PRESSED)
        if self.robots[robot].link() == "lost":
            raise Refused(f"the station has no link to {robot} now")
        self.end(robot, "replaced")
        task = Task(len(self.tasks) + 1, robot, kind, target)
        self.tasks[task.id] = self.latest[robot] = task
        return task

    def end(self, robot: str, state: str, note: str = "") -> None:
        task = self.latest.get(robot)
        if task is None or task.state != "running":
            if state == "stopped":
                self.halt(robot, "")              # STOP reaches the robot also when the station knows no running task
            return
        task.state, task.note = state, note
        if state in ("stopped", "replaced"):
            self.halt(robot, f"task {task.id}")
        else:
            self.robots[robot].halt()             # the task is over already: the station only makes sure
        self.journal.add("task", robot=robot, task=task.id, command=task.kind, target=task.target, state=state, note=note)
        self.changed.notify_all()
        if state == "failed" and not task.awaited and self.wake:
            text = (f"Station: {robot} did not finish task {task.id} ({task.kind} {task.target}): {note} "
                    "Tell the person in one short sentence.")
            self.journal.add("wake", text=text)
            self.wake(text)

    def halt(self, robot: str, detail: str) -> None:
        """Send stop to a robot. The journal shows it only for a robot that takes commands: a read-only robot gets nothing."""
        self.robots[robot].halt()
        if self.robots[robot].can:
            self.journal.add("command", robot=robot, command="stop", detail=detail)

    def describe(self, robot, positions: dict, places: list) -> dict:
        task = self.latest.get(robot.name)
        position = positions.get(robot.camera) if robot.camera else None
        shown = {"robot": robot.name, "kind": robot.kind, "can": robot.can, "camera": robot.camera or None,
                 **robot.describe(), "pose": position and pose_of(position), "task": task and task.public()}
        if position:
            shown["nearest_place"] = near(places, position)
        return shown

    def run(self) -> None:
        while True:
            time.sleep(TICK_S)
            with self.changed:
                for name, robot in self.robots.items():
                    task = self.latest.get(name)
                    if task and task.state == "running" and robot.link() == "lost":
                        self.end(name, "failed", f"The station lost the link to {name}.")
                    robot.tick()


def pose_of(position: dict) -> dict:
    return {"x": round(position["x"], 2), "y": round(position["y"], 2), "heading_deg": round(position["heading_deg"]),
            "age_s": position["age_s"], "old": position["old"], "source": "camera"}


def near(places: list, position: dict) -> dict | None:
    """The named place nearest to a position, with the distance in metres."""
    if not places:
        return None
    place = min(places, key=lambda place: math.dist((place["x"], place["y"]), (position["x"], position["y"])))
    return {"name": place["name"],
            "distance_m": round(math.dist((place["x"], place["y"]), (position["x"], position["y"])), 1)}


def wake(gateway: str, token: str, text: str) -> None:
    """Give the agent one message through the wake hook of the OpenClaw Gateway. Raises OSError when the Gateway
    does not take it. The agent reads the message in its main session: the session of the web chat."""
    body = json.dumps({"text": text, "mode": "now", "agentId": "main"}).encode()
    request = urllib.request.Request(f"{gateway}/hooks/wake", body, {
        "Authorization": f"Bearer {token}", "Content-Type": "application/json"})
    urllib.request.urlopen(request, timeout=20).close()


def wake_sender(gateway: str, token: str):
    """Returns a function that gives the agent one message later, from a thread, so that the caller does not wait."""
    texts: queue.Queue = queue.Queue()

    def send() -> None:
        while True:
            try:
                wake(gateway, token, texts.get())
            except OSError as error:
                print(f"[station] the Gateway did not take the report for the agent: {error}", flush=True)

    threading.Thread(target=send, daemon=True).start()
    return texts.put
