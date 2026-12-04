#!/usr/bin/env python3
"""Fleet hub of the claw controller: the state of all robots, the tools of the agent, and the map page.

  python3 claw/hub.py                    three simulated robots, map page at http://127.0.0.1:8790/
  python3 claw/hub.py --walk-speed 1     faster dots for a test
  python3 claw/hub.py --arm root@192.168.116.102     also the robot arm, through its computer

The OpenClaw agent calls the tools at http://host.docker.internal:8790/mcp (Model Context Protocol over HTTP).
STOP on the map page goes to the hub, not to the agent. When a robot arrives and no tool call waits for it,
the hub tells the agent through the Gateway (needs CLAW_HOOK_TOKEN). The hub reads the position of each camera
from the live map (m1/tools/live.py) and shows its carrier as a person. With --arm, the hub starts
claw/arm_sidecar.py on the computer of the robot arm over ssh; that program moves the motors.
Plan: docs/claw-controller.html. Python standard library only.
"""
import argparse
import json
import math
import os
import queue
import shlex
import subprocess
import threading
import time
import urllib.request
from dataclasses import dataclass
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlparse

CLAW = Path(__file__).resolve().parent
M1 = CLAW.parent / "m1"
TICK_S = 0.1          # the hub steers 10 times per second
ARRIVE_M = 0.3        # a go-to task ends inside this distance from the target
MAX_WALK_S = 10
MAX_WAIT_S = 45
OLD_POSE_S = 5.0      # a camera position older than this is marked as old
LIVE_MAP_PERIOD_S = 0.5
ARM_SILENT_S = 3.0    # the link to the arm is lost after this time without a report
ARM_RETRY_S = 5.0
MAX_WAVES = 5
ARM_JOINTS = {1: "base", 2: "shoulder", 3: "elbow", 4: "wrist 1", 5: "wrist 2", 6: "wrist 3", 7: "gripper"}
POSTURES = ["two legs", "four legs"]
SIMULATED = [("robot 1", "point 5"), ("robot 2", "point 8"), ("robot 3", "point 2")]   # name, start place
MCP_VERSIONS = ["2025-11-25", "2025-06-18", "2025-03-26", "2024-11-05"]
STOP_PRESSED = ("A person pressed STOP on the map page. No robot may move until that person presses Release "
                "on the map page. Tell the person; do not try again by yourself.")


class Refused(Exception):
    """The hub does not do what the tool call asks. The text goes to the agent."""


def say(text: str) -> None:
    print(f"hub: {text}", flush=True)


def number(value, name: str) -> float:
    try:
        result = float(value)
    except (TypeError, ValueError):
        raise Refused(f"{name} must be a number, not {value!r}") from None
    if not math.isfinite(result):
        raise Refused(f"{name} must be a finite number")
    return result


def wrap(degrees: float) -> float:
    return (degrees + 180) % 360 - 180


def clamp(value: float, limit: float) -> float:
    return max(-limit, min(limit, value))


class SimRobot:
    """A dot that obeys speed commands as a robot does. It knows no walls."""
    kind = "simulated"
    can = ["walk", "goto", "posture"]

    def __init__(self, name: str, x: float, y: float, walk_speed: float):
        self.name, self.x, self.y, self.heading_deg = name, x, y, 0.0
        self.limits = {"forward": walk_speed, "sideways": walk_speed / 2, "turn": 45.0}    # m/s, m/s, degrees/s
        self.speeds = (0.0, 0.0, 0.0)
        self.posture = POSTURES[0]

    def drive(self, forward: float, sideways: float, turn: float) -> tuple:
        """Set the speeds: forward and to the left in m/s, turn to the left in degrees/s. Returns the cut values."""
        self.speeds = (clamp(forward, self.limits["forward"]), clamp(sideways, self.limits["sideways"]),
                       clamp(turn, self.limits["turn"]))
        return self.speeds

    def tick(self, seconds: float) -> None:
        forward, sideways, turn = self.speeds
        heading = math.radians(self.heading_deg)
        self.x += (forward * math.cos(heading) - sideways * math.sin(heading)) * seconds
        self.y += (forward * math.sin(heading) + sideways * math.cos(heading)) * seconds
        self.heading_deg = wrap(self.heading_deg + turn * seconds)

    def pose(self) -> dict:
        return {"x": round(self.x, 2), "y": round(self.y, 2), "heading_deg": round(self.heading_deg),
                "age_s": 0.0, "source": "simulated"}

    def link(self) -> str:
        return "ok"

    def halt(self) -> None:
        self.drive(0.0, 0.0, 0.0)

    def describe(self) -> dict:
        return {"link": "ok", "pose": self.pose(), "posture": self.posture, "upright": True}


class Arm:
    """The reBot Arm B601-DM. It stands in one place. claw/arm_sidecar.py on its computer moves the motors."""
    kind = "arm"
    can = ["wave"]

    def __init__(self, name: str, host: str, joint: int, swing_deg: float, speed_deg_s: float):
        self.name, self.host = name, host
        self.joint, self.swing_deg, self.speed_deg_s = joint, swing_deg, speed_deg_s
        self.pipe = None                          # file number for commands to the arm program; None = no link
        self.joints = []                          # the newest report of the arm program
        self.problem = "The hub did not reach the computer of the arm yet."
        self.heard = -math.inf                    # time of the newest report on the monotonic clock
        self.pinged = 0.0

    def send(self, **command) -> None:
        if self.pipe is None:
            return
        try:
            os.write(self.pipe, (json.dumps(command) + "\n").encode())
        except OSError:
            pass      # a full or closed link: the arm program ends a wave by itself after 2 s of silence

    def wave(self, times: int) -> float:
        """Start a wave. Returns its time in seconds."""
        self.send(do="wave", joint=self.joint, swing_deg=self.swing_deg, speed_deg_s=self.speed_deg_s, times=times)
        return round(times * 2 * math.pi * self.swing_deg / self.speed_deg_s + 1, 1)

    def link(self) -> str:
        return "ok" if time.monotonic() - self.heard < ARM_SILENT_S else "lost"

    def halt(self) -> None:
        self.send(do="stop")

    def tick(self, seconds: float) -> None:
        now = time.monotonic()
        if now - self.pinged >= 0.5:              # the arm program must hear the hub 2 times per second
            self.pinged = now
            self.send(do="ping")

    def describe(self) -> dict:
        lost = self.link() == "lost"
        return {"link": "lost" if lost else "ok", "pose": None,
                "problem": self.problem or ("The hub has no link to the computer of the arm." if lost else None),
                "joints": [{**joint, "name": ARM_JOINTS[joint["joint"]]} for joint in self.joints]}


@dataclass
class Person:
    """The carrier of a camera that the live map locates. The hub cannot command a person."""
    name: str                     # the camera name of the live map
    x: float
    y: float
    heading_deg: float            # direction of the camera on the floor plan
    seen: float                   # time of the picture on the monotonic clock


@dataclass
class Task:
    id: int
    robot: str
    kind: str                     # goto, walk, posture
    target: str                   # for people: "point 3", "walk 3 s", "four legs"
    goal: tuple | None = None     # goto: x, y
    until: float = 0.0            # walk: end time on the monotonic clock
    state: str = "running"        # then arrived (goto), done (walk, posture, wave), stopped, replaced or failed
    awaited: int = 0              # number of wait calls that watch this task now
    note: str = ""                # why the task failed

    def public(self) -> dict:
        shown = {"id": self.id, "robot": self.robot, "kind": self.kind, "target": self.target, "state": self.state}
        if self.note:
            shown["note"] = self.note
        return {**shown, "goal": [round(value, 2) for value in self.goal]} if self.goal else shown


class Hub:
    def __init__(self, robots: list, places: dict, fence: tuple, wake=None):
        self.changed = threading.Condition()      # guards everything below; notified when a task ends
        self.robots = {robot.name: robot for robot in robots}
        self.people = {}                          # camera name -> Person, from the live map
        self.live_map = {"link": "lost", "status": "The live map did not answer yet."}
        self.places = places                      # name -> (x, y) in plan metres
        self.fence = fence                        # x0, y0, x1, y1 in plan metres
        self.wake = wake                          # function(text) that tells the agent, or None
        self.tasks = {}                           # id -> Task, every task of this run
        self.latest = {}                          # robot name -> its newest Task
        self.stop_pressed = False

    # ---- the tools of the agent --------------------------------------------------------------------------------

    def specs(self) -> list:
        robot = {"type": "string", "enum": list(self.robots), "description": "Exact robot name."}
        specs = [
            {"name": "get_state",
             "description": "Read the state of every robot (position in plan metres, nearest place, posture, task), "
                            "of every person who carries a camera (position, nearest place, age of the position) "
                            "and the list of named places. Call this before you answer a question about the "
                            "robots or the people.",
             "inputSchema": {"type": "object", "properties": {}, "additionalProperties": False}},
            {"name": "goto",
             "description": "Send one robot to a named place, or to x and y in plan metres. Returns a task number "
                            "at once; the robot walks in the background and the walk can take minutes. Give "
                            "either place, or x and y. A new task for a robot replaces its running task.",
             "inputSchema": {"type": "object", "required": ["robot"], "additionalProperties": False, "properties": {
                 "robot": robot,
                 "place": {"type": "string", "enum": list(self.places), "description": "Exact place name."},
                 "x": {"type": "number"}, "y": {"type": "number"}}}},
            {"name": "walk",
             "description": f"Make one robot walk with fixed speeds for some seconds ({MAX_WALK_S} at most), then "
                            "stand. The hub cuts each speed to the limit of the robot and returns the speeds that "
                            "it uses. Returns a task number at once.",
             "inputSchema": {"type": "object", "required": ["robot", "seconds"], "additionalProperties": False,
                             "properties": {
                 "robot": robot,
                 "forward_m_s": {"type": "number", "description": "Metres per second. Negative = backward."},
                 "sideways_m_s": {"type": "number", "description": "Metres per second to the left. Negative = right."},
                 "turn_deg_s": {"type": "number", "description": "Degrees per second to the left. Negative = right."},
                 "seconds": {"type": "number", "minimum": 0, "maximum": MAX_WALK_S}}}},
            {"name": "posture",
             "description": "Make one robot stand on two legs or on four legs. The robot stops its task first.",
             "inputSchema": {"type": "object", "required": ["robot", "posture"], "additionalProperties": False,
                             "properties": {"robot": robot, "posture": {"type": "string", "enum": POSTURES}}}},
            {"name": "stop",
             "description": "Stop one robot, or all robots. The robots stand still and their tasks end.",
             "inputSchema": {"type": "object", "required": ["robot"], "additionalProperties": False, "properties": {
                 "robot": {"type": "string", "enum": [*self.robots, "all"]}}}},
            {"name": "wait",
             "description": f"Wait until the given tasks end, {MAX_WAIT_S} seconds at most. Use it when a later step "
                            "depends on a task, or for a short task. Do not use it for a long walk: answer the "
                            "person at once, and the hub tells you when the robot arrives.",
             "inputSchema": {"type": "object", "required": ["tasks", "seconds"], "additionalProperties": False,
                             "properties": {
                 "tasks": {"type": "array", "items": {"type": "integer"}, "minItems": 1},
                 "seconds": {"type": "number", "minimum": 0, "maximum": MAX_WAIT_S}}}},
        ]
        arms = [name for name, robot in self.robots.items() if "wave" in robot.can]
        if arms:
            specs.append({
                "name": "wave",
                "description": "Make the robot arm wave: its gripper swings left and right, then the motor "
                               "switches off. Returns a task number and the time of the wave in seconds. "
                               "Then call wait with that task, and tell the person the result.",
                "inputSchema": {"type": "object", "required": ["robot"], "additionalProperties": False,
                                "properties": {
                    "robot": {"type": "string", "enum": arms},
                    "times": {"type": "integer", "minimum": 1, "maximum": MAX_WAVES,
                              "description": "Number of swings. 3 when the person gives no number."}}}})
        return specs

    def call(self, name: str, arguments: dict):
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
            return {"stop_pressed": self.stop_pressed,
                    "robots": [self.describe(robot) for robot in self.robots.values()],
                    "people": [self.describe_person(person) for person in self.people.values()],
                    "live_map": self.live_map,
                    "places": [{"name": name, "x": round(x, 2), "y": round(y, 2)}
                               for name, (x, y) in self.places.items()]}

    def goto(self, robot: str, place: str | None = None, x=None, y=None) -> dict:
        with self.changed:
            if (place is None) == (x is None and y is None) or (x is None) != (y is None):
                raise Refused("goto needs either place, or x and y")
            if place is not None:
                if place not in self.places:
                    raise Refused(f"unknown place {place!r}. Places: {', '.join(self.places)}")
                goal, target = self.places[place], place
            else:
                goal = (number(x, "x"), number(y, "y"))
                target = f"x {goal[0]:.1f}, y {goal[1]:.1f}"
            x0, y0, x1, y1 = self.fence
            if not (x0 <= goal[0] <= x1 and y0 <= goal[1] <= y1):
                raise Refused(f"the target {target} is outside the floor plan "
                              f"(x {x0:.1f} to {x1:.1f}, y {y0:.1f} to {y1:.1f})")
            return {"task": self.start(robot, "goto", target, goal=goal).id}

    def walk(self, robot: str, seconds, forward_m_s=0.0, sideways_m_s=0.0, turn_deg_s=0.0) -> dict:
        with self.changed:
            seconds = max(0.0, min(number(seconds, "seconds"), MAX_WALK_S))
            speeds = (number(forward_m_s, "forward_m_s"), number(sideways_m_s, "sideways_m_s"),
                      number(turn_deg_s, "turn_deg_s"))
            task = self.start(robot, "walk", f"walk {seconds:g} s", until=time.monotonic() + seconds)
            forward, sideways, turn = self.robots[robot].drive(*speeds)
            return {"task": task.id, "forward_m_s": forward, "sideways_m_s": sideways, "turn_deg_s": turn,
                    "seconds": seconds}

    def posture(self, robot: str, posture: str) -> dict:
        with self.changed:
            if posture not in POSTURES:
                raise Refused(f"unknown posture {posture!r}. Postures: {', '.join(POSTURES)}")
            task = self.start(robot, "posture", posture)
            self.robots[robot].posture = posture
            self.end(robot, "done")
            return {"task": task.id}

    def stop(self, robot: str) -> dict:
        with self.changed:
            for name in self.robots if robot == "all" else [self.robot(robot).name]:
                self.end(name, "stopped")
        return self.get_state()

    def wave(self, robot: str, times=3) -> dict:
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

    # ---- the STOP button of the map page -----------------------------------------------------------------------

    def press_stop(self) -> None:
        with self.changed:
            self.stop_pressed = True
            for name in self.robots:
                self.end(name, "stopped")

    def release(self) -> None:
        with self.changed:
            self.stop_pressed = False

    # ---- the robot arm -----------------------------------------------------------------------------------------

    def hear(self, arm: Arm, report: dict) -> None:
        """Take one report of the arm program."""
        with self.changed:
            arm.heard = time.monotonic()
            if "joints" in report:
                arm.joints, arm.problem = report["joints"], ""
            if "problem" in report:
                arm.problem = report["problem"]
            ended = report.get("wave", "started")
            if ended != "started":
                self.end(arm.name, ended if ended in ("done", "stopped") else "failed", report.get("why", ""))

    # ---- the live map ------------------------------------------------------------------------------------------

    def see(self, snapshot: dict | None) -> None:
        """Take the newest valid position of each camera from the state of the live map. None = no answer."""
        with self.changed:
            if snapshot is None:
                self.live_map = {"link": "lost", "status": "The live map does not answer."}
                return
            self.live_map = {"link": "ok", "status": snapshot["message"]}
            now = time.monotonic()
            for answer in snapshot["answers"]:        # the live map sends them oldest first
                if answer["fix"]:
                    self.people[answer["camera"]] = Person(
                        answer["camera"], answer["x"], answer["y"], answer["heading_deg"],
                        now - (snapshot["now"] - answer["taken"]) / 1000)

    # ---- inside: call these with self.changed held -------------------------------------------------------------

    def robot(self, name: str):
        if name in self.people:
            raise Refused(f"{name} is a person with a camera. The hub cannot command a person.")
        if name not in self.robots:
            raise Refused(f"unknown robot {name!r}. Robots: {', '.join(self.robots)}")
        return self.robots[name]

    def start(self, robot: str, kind: str, target: str, **fields) -> Task:
        if kind not in self.robot(robot).can:
            raise Refused(f"{robot} cannot do {kind}")
        if self.stop_pressed:
            raise Refused(STOP_PRESSED)
        if self.robots[robot].link() == "lost":
            raise Refused(f"the hub has no link to {robot} now")
        self.end(robot, "replaced")
        task = Task(len(self.tasks) + 1, robot, kind, target, **fields)
        self.tasks[task.id] = self.latest[robot] = task
        return task

    def end(self, robot: str, state: str, note: str = "") -> None:
        task = self.latest.get(robot)
        if task is None or task.state != "running":
            return
        task.state, task.note = state, note
        self.robots[robot].halt()
        self.changed.notify_all()
        if task.awaited or not self.wake:
            return
        if state == "arrived":
            self.wake(f"Fleet hub: {robot} arrived at {task.target} (task {task.id}). "
                      "Tell the person in one short sentence.")
        elif state == "failed":
            self.wake(f"Fleet hub: {robot} did not finish task {task.id} ({task.kind} {task.target}): {note} "
                      "Tell the person in one short sentence.")

    def steer(self, robot, task: Task) -> None:
        """One step of a go-to task: turn to the target, then walk; slow down in the last metre."""
        dx, dy = task.goal[0] - robot.x, task.goal[1] - robot.y
        distance = math.hypot(dx, dy)
        if distance < ARRIVE_M:
            self.end(robot.name, "arrived")
            return
        error = wrap(math.degrees(math.atan2(dy, dx)) - robot.heading_deg)
        robot.drive(distance if abs(error) < 30 else 0.0, 0.0, 2.0 * error)

    def near(self, x: float, y: float) -> dict:
        name = min(self.places, key=lambda name: math.dist(self.places[name], (x, y)))
        return {"name": name, "distance_m": round(math.dist(self.places[name], (x, y)), 1)}

    def describe(self, robot) -> dict:
        task = self.latest.get(robot.name)
        shown = {"robot": robot.name, "kind": robot.kind, "can": robot.can, **robot.describe(),
                 "task": task and task.public()}
        if shown["pose"]:
            shown["nearest_place"] = self.near(robot.x, robot.y)
        return shown

    def describe_person(self, person: Person) -> dict:
        age = time.monotonic() - person.seen
        return {"name": person.name, "kind": "person", "can": [],
                "pose": {"x": round(person.x, 2), "y": round(person.y, 2), "heading_deg": round(person.heading_deg),
                         "age_s": round(age, 1), "old": age > OLD_POSE_S, "source": "camera"},
                "nearest_place": self.near(person.x, person.y)}

    def run(self) -> None:
        then = time.monotonic()
        while True:
            time.sleep(TICK_S)
            now = time.monotonic()
            with self.changed:
                for name, robot in self.robots.items():
                    task = self.latest.get(name)
                    if task and task.state == "running":
                        if robot.link() == "lost":
                            self.end(name, "failed", f"The hub lost the link to {name}.")
                        elif task.kind == "goto":
                            self.steer(robot, task)
                        elif task.kind == "walk" and now >= task.until:
                            self.end(name, "done")
                    robot.tick(now - then)
            then = now


def wake_sender(gateway: str, token: str):
    """Returns a function that tells the agent one sentence, through the wake hook of the OpenClaw Gateway."""
    texts = queue.Queue()

    def send() -> None:
        while True:
            body = json.dumps({"text": texts.get(), "mode": "now", "agentId": "main"}).encode()
            request = urllib.request.Request(f"{gateway}/hooks/wake", body, {
                "Authorization": f"Bearer {token}", "Content-Type": "application/json"})
            try:
                urllib.request.urlopen(request, timeout=20).close()
            except OSError as error:
                say(f"the Gateway did not take the arrival report: {error}")

    threading.Thread(target=send, daemon=True).start()
    return texts.put


def watch_live_map(hub: Hub, address: str) -> None:
    """Reads the state of the live map again and again, and gives it to the hub."""
    while True:
        try:
            with urllib.request.urlopen(f"{address}/api/state", timeout=2) as response:
                snapshot = json.load(response)
        except (OSError, ValueError):
            snapshot = None
        hub.see(snapshot)
        time.sleep(LIVE_MAP_PERIOD_S)


def watch_arm(hub: Hub, arm: Arm) -> None:
    """Keeps the arm program running on the computer of the arm, over ssh, and gives its reports to the hub."""
    program = (CLAW / "arm_sidecar.py").read_text()
    while True:
        ssh = subprocess.Popen(
            ["ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=5", "-o", "ServerAliveInterval=1",
             "-o", "ServerAliveCountMax=3", arm.host, "exec python3 -u -c " + shlex.quote(program)],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        os.set_blocking(ssh.stdin.fileno(), False)        # a full link must not block the hub
        with hub.changed:
            arm.pipe = ssh.stdin.fileno()
        for line in ssh.stdout:
            try:
                report = json.loads(line)
            except ValueError:
                report = None
            if isinstance(report, dict):
                hub.hear(arm, report)
            else:                     # an error text of ssh or of Python
                with hub.changed:
                    arm.problem = f"The computer of the arm says: {line.decode(errors='replace').strip()}"
        with hub.changed:
            arm.pipe = None           # before the file closes: its number can go to another file
        ssh.stdin.close()
        ssh.wait()
        time.sleep(ARM_RETRY_S)


def load_venue() -> tuple:
    """Returns the named places, the fence and the map of the page, from the files of the live map."""
    floor = json.loads((M1 / "out" / "floor.json").read_text())
    flat = json.loads((M1 / floor["plan"]["file"]).read_text())["walls"]
    walls = {tuple(round(value, 2) for value in flat[i:i + 4]) for i in range(0, len(flat), 4)}
    walls = sorted(wall for wall in walls if wall[:2] != wall[2:])
    xs = [x for wall in walls for x in wall[0::2]]
    ys = [y for wall in walls for y in wall[1::2]]
    places = {f"point {stop['point']}": tuple(stop["xy"]) for stop in floor["stops"]}
    return places, (min(xs), min(ys), max(xs), max(ys)), walls


class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"
    hub: Hub
    hosts: set
    venue: bytes

    def log_message(self, *args) -> None:
        pass

    def reply(self, status: int, body=b"", kind: str = "application/json") -> None:
        if not isinstance(body, bytes):
            body = json.dumps(body).encode()
        self.send_response(status)
        self.send_header("Content-Type", kind)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def foreign(self) -> bool:
        """A web page of another site must not reach the hub through a host name that points to this Mac."""
        if self.headers.get("Host") in self.hosts:
            return False
        self.reply(403, {"error": "open the hub by its own address"})
        return True

    def do_GET(self) -> None:
        if self.foreign():
            return
        path = urlparse(self.path).path
        if path == "/":
            self.reply(200, (CLAW / "fleet_page.html").read_bytes(), "text/html; charset=utf-8")
        elif path == "/api/state":
            self.reply(200, self.hub.get_state())
        elif path == "/api/map":
            self.reply(200, self.venue)
        else:
            self.reply(405 if path == "/mcp" else 404, {"error": "not here"})

    def do_POST(self) -> None:
        if self.foreign():
            return
        body = self.rfile.read(int(self.headers.get("Content-Length") or 0))
        if self.headers.get_content_type() != "application/json":    # a form of another site cannot send this type
            self.reply(415, {"error": "send application/json"})
            return
        path = urlparse(self.path).path
        if path == "/api/stop":
            self.hub.press_stop()
            self.reply(200, self.hub.get_state())
        elif path == "/api/release":
            self.hub.release()
            self.reply(200, self.hub.get_state())
        elif path == "/mcp":
            self.rpc(json.loads(body))
        else:
            self.reply(404, {"error": "not here"})

    def rpc(self, message: dict) -> None:
        """Model Context Protocol, streamable HTTP: one JSON-RPC request in, one JSON answer out."""
        method, ident = message.get("method"), message.get("id")
        if ident is None:                 # a notification needs no answer
            self.reply(202)
            return
        if method == "initialize":
            asked = message["params"].get("protocolVersion")
            result = {"protocolVersion": asked if asked in MCP_VERSIONS else MCP_VERSIONS[0],
                      "capabilities": {"tools": {}}, "serverInfo": {"name": "fleet", "version": "1"}}
        elif method == "ping":
            result = {}
        elif method == "tools/list":
            result = {"tools": self.hub.specs()}
        elif method == "tools/call":
            params = message["params"]
            try:
                answer, refused = self.hub.call(params["name"], params.get("arguments") or {}), False
            except Refused as refusal:
                answer, refused = {"error": str(refusal)}, True
            result = {"content": [{"type": "text", "text": json.dumps(answer)}], "isError": refused}
        else:
            self.reply(200, {"jsonrpc": "2.0", "id": ident,
                             "error": {"code": -32601, "message": f"unknown method {method}"}})
            return
        self.reply(200, {"jsonrpc": "2.0", "id": ident, "result": result})


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--port", type=int, default=8790, help="port of the hub on this Mac")
    parser.add_argument("--walk-speed", type=float, default=0.2, help="top speed of a simulated robot in m/s")
    parser.add_argument("--gateway", default="http://127.0.0.1:18789", help="address of the OpenClaw Gateway")
    parser.add_argument("--live-map", default="http://127.0.0.1:8780", help="address of the live map on this Mac")
    parser.add_argument("--arm", metavar="USER@HOST", help="ssh address of the computer of the robot arm; "
                                                           "without it the hub has no arm")
    parser.add_argument("--wave-joint", type=int, default=5, help="number of the arm joint that waves")
    parser.add_argument("--wave-swing", type=float, default=20.0, help="degrees to each side in a wave")
    parser.add_argument("--wave-speed", type=float, default=30.0, help="top speed of a wave in degrees per second")
    args = parser.parse_args()

    places, fence, walls = load_venue()
    token = os.environ.get("CLAW_HOOK_TOKEN")
    robots = [SimRobot(name, *places[start], args.walk_speed) for name, start in SIMULATED]
    arm = Arm("arm", args.arm, args.wave_joint, args.wave_swing, args.wave_speed) if args.arm else None
    hub = Hub(robots + ([arm] if arm else []), places, fence, wake_sender(args.gateway, token) if token else None)
    threading.Thread(target=hub.run, daemon=True).start()
    threading.Thread(target=watch_live_map, args=(hub, args.live_map), daemon=True).start()
    if arm:
        threading.Thread(target=watch_arm, args=(hub, arm), daemon=True).start()

    Handler.hub = hub
    Handler.hosts = {f"{host}:{args.port}" for host in ("127.0.0.1", "localhost", "host.docker.internal")}
    Handler.venue = json.dumps({"walls": walls, "fence": fence}).encode()
    server = ThreadingHTTPServer(("127.0.0.1", args.port), Handler)
    server.daemon_threads = True
    say(f"map page and STOP: http://127.0.0.1:{args.port}/")
    say(f"tools for the agent: http://host.docker.internal:{args.port}/mcp")
    say("arrival reports go to the agent" if token else "CLAW_HOOK_TOKEN is not set: no arrival reports to the agent")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        say("stopped")


if __name__ == "__main__":
    main()
