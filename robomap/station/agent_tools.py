"""The state of the robots and the people, and the tools that the OpenClaw agent calls.

The agent reaches the tools at POST /mcp (server.py). The dashboard reads the same state at GET /api/state.
STOP on the dashboard goes to the fleet directly, not to the agent. The dashboard also adds and removes
simulated robots (sim.py), and sends them goto and follow through the same tools. It also switches a configured
robot between the robot itself and its simulator (simulated/). The fleet writes each tool call, each button press,
each switch, each command to a robot and each end of a task to the journal (journal.py).
"""
import itertools
import json
import math
import random
import threading
import time
from collections.abc import Callable
from dataclasses import dataclass

from robomap.station import feedback, gorino, lamp_control, settings, sim, stick_imu
from robomap.station.arm import MAX_WAVES, Linked
from robomap.station.graph import FUNCTIONS
from robomap.station.journal import Journal
from robomap.station.tracker import Tracker
from robomap.station.lampos import COLOURS as LAMP_COLOURS, GESTURES as LAMP_GESTURES

TICK_S = 0.1
IMU_TICK_S = 0.02            # the IMU mode loop looks for a new stick reading this often
MAX_WAIT_S = 45
STOP_PRESSED = ("A person pressed STOP on the dashboard. No new station control may start until that person "
                "presses Release STOP. Polybot returns to its selected tracking mode; this is not emergency motor-off. "
                "Tell the person; do not try again by yourself.")
EMOTIONS = ("curious", "delighted", "surprised", "love", "sleepy", "angry", "sad", "excited")
GIMBAL_ACTIONS = ("aim", "release", "resume", "nod", "shake", "scan")
GESTURES = ("nod", "shake", "scan")
PROMPT_ACTIONS = ("start", "finish", "cancel")
TASK_TOOLS = ("wave", "graph", "goto", "follow", "walk")   # the tools that start a task and return its number
IMU_ON = ("IMU mode steers the gimbal of {robot}: the voice stick aims it. Turn IMU mode off first (imu_mode with "
          "enabled false, gimbal release or resume, or STOP).")
IMU_ON_LAMP = ("IMU mode holds the body of {robot}: the voice stick aims its head. Turn IMU mode off first (imu_mode "
               "with enabled false, or STOP).")
LAMP_MOVING = "{robot} plays a lamp_move; wait for the answer of that call first."
LAMP_MOVE_ENDS = {"finished": "The lamp made the move and is back at its standing pose.",
                  "cut_short": "The move ended early, and the lamp went back to its own pose.",
                  "dropped": "The lamp did not play the move."}
# Expressions: an emotion (6.8 to 7.8 s on the tracker) or a nod, shake or scan (2.5 to 5.2 s). One at a time.
EXPRESSION_QUEUE_S = 50     # a call waits this long for the expressions before it; MCP gives up on a call at 60 s
EXPRESSION_START_S = 0.6    # the state of the robot names a new expression within this time
EXPRESSION_MAX_S = 12.0     # the longest expression, and the delay of the state
EXPRESSION_POLL_S = 0.05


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
    kind: str                     # wave, graph, goto or follow
    target: str                   # for people: "3 times", "point 3", "4 points to point 7"
    state: str = "running"        # then done, stopped, replaced or failed
    awaited: int = 0              # number of wait calls that watch this task now
    note: str = ""                # why the task failed

    def public(self) -> dict:
        shown = {"id": self.id, "robot": self.robot, "kind": self.kind, "target": self.target, "state": self.state}
        return {**shown, "note": self.note} if self.note else shown


@dataclass
class Switch:
    """A configured robot that runs on the robot itself or on its simulator (robomap/station/simulated/)."""
    make: Callable[[bool], object]          # make(simulated): a new adapter of the robot, with no thread yet
    serve: Callable[[object], None]         # serve(adapter): start the threads that link the adapter to its far end


class Fleet:
    def __init__(self, tracker: Tracker, robots: list, wake=None, journal: Journal | None = None,
                 monotonic=time.monotonic, switches: dict[str, Switch] | None = None):
        self.changed = threading.Condition()      # guards everything below; notified when a task ends
        self.tracker = tracker
        self.robots = {robot.name: robot for robot in robots}
        self.wake = wake                          # function(text) that tells the agent, or None
        self.tasks: dict[int, Task] = {}          # every task of this run
        self.latest: dict[str, Task] = {}         # robot name -> its newest task
        self.stop_pressed = False
        self.journal = journal or Journal(tracker.clock)
        self.monotonic = monotonic                # the clock of the simulated robots, in seconds
        self.floors: dict[float, sim.Floor] = {}  # the free floor for each distance that a robot keeps from the walls
        self.rng = random.Random()
        self.stick = stick_imu.StickImu(monotonic)    # IMU mode: the voice stick steers one robot (Polybot or lamp)
        self.feedback = feedback.Feedback()           # the outcome of the newest voice command, for the voice stick
        self.lines: dict[str, list] = {}          # robot name -> the expression calls that wait, the first first
        self.playing: dict[str, list] = {}        # robot name -> [name, start time, seen in the state] of its expression
        self.lamp_moves: set[str] = set()         # the lamps that play a lamp_move now
        self.switches = switches or {}            # robot name -> its Switch, for the robots that have a simulator

    # ---- the tools of the agent --------------------------------------------------------------------------------

    def specs(self) -> list:
        # The agent may read the list once, so it is the same before and after a person adds a simulated robot.
        robot = {"type": "string", "description": "Exact robot name, as get_state lists it."}
        point = {"type": "object", "additionalProperties": False, "properties": {
            "place": {"type": "string", "description": "Exact place name, as get_state lists it."},
            "x": {"type": "number", "description": "Plan metres."}, "y": {"type": "number", "description": "Plan metres."}}}
        specs = [
            {"name": "get_state",
             "description": "Read the state of every robot (link, task, and position when the robot carries a "
                            "camera or is simulated), of every person who carries a camera (position in plan metres, "
                            "nearest place, age of the position), of every camera (ready, loading or lost) and the "
                            "list of named places. A robot with simulated true runs on a simulator of the station, not on the real "
                            "robot: say so when you tell a person what it did. Call this before you answer a question about "
                            "the robots or the people.",
             "inputSchema": {"type": "object", "properties": {}, "additionalProperties": False}},
            {"name": "stop",
             "description": "Stop one robot, or all robots, and end its station tasks. Polybot releases station "
                            "control and cancels dictation, returning to the selected tracking mode, not emergency motor-off.",
             "inputSchema": {"type": "object", "required": ["robot"], "additionalProperties": False, "properties": {
                 "robot": {"type": "string", "description": "Exact robot name, as get_state lists it, or all."}}}},
            {"name": "wait",
             "description": f"Wait until the given tasks end, {MAX_WAIT_S} seconds at most. Use it after you "
                            "started a task for a chat message, then tell the person the result. Do not use it for "
                            "a Voice: message.",
             "inputSchema": {"type": "object", "required": ["tasks"], "additionalProperties": False,
                             "properties": {
                 "tasks": {"type": "array", "items": {"type": "integer"}, "minItems": 1},
                 "seconds": {"type": "number", "minimum": 0, "maximum": MAX_WAIT_S,
                             "description": f"{MAX_WAIT_S} when you give no number."}}}},
            {"name": "goto",
             "description": "Send a robot that lists goto in `can` to one point: a named place, or x and y in plan "
                            "metres. The robot finds its own way around the walls. Give either place, or x and y. "
                            "Returns a task number, the length of the way in metres and the time in seconds. A new "
                            "task replaces the running task of the robot.",
             "inputSchema": {"type": "object", "required": ["robot"], "additionalProperties": False,
                             "properties": {"robot": robot, **point["properties"]}}},
            {"name": "follow",
             "description": "Make a robot that lists follow in `can` walk a trajectory: it goes through the points "
                            "in the given order, and finds its own way around the walls between them. Each point "
                            "is a named place, or x and y in plan metres. Returns a task number, the length of the "
                            "way in metres and the time in seconds. A new task replaces the running task of the robot.",
             "inputSchema": {"type": "object", "required": ["robot", "points"], "additionalProperties": False,
                             "properties": {"robot": robot, "points": {"type": "array", "items": point, "minItems": 1,
                                                                       "maxItems": sim.MAX_POINTS}}}}]
        specs.extend([
            {"name": "emotion",
             "description": "Ask a robot that lists emotion in can for an expression; it plays for about 7 s. "
                            "Expressions play one at a time: while an expression that the station started still "
                            "plays, the call waits until it ends (up to 50 s). To play several, call emotion once "
                            "per expression, one after the other. In IMU mode, an expression pauses the stick until "
                            "it ends. Returns actual tracker acceptance, not proof that physical movement completed.",
             "inputSchema": {"type": "object", "required": ["robot", "mode"], "additionalProperties": False,
                             "properties": {"robot": robot, "mode": {"type": "string", "enum": list(EMOTIONS)}}}},
            {"name": "gimbal",
             "description": "Control a robot that lists gimbal in can. Aim is a bounded, dead-man hold using "
                            "normalized integer pan/tilt. Release and resume return to the selected tracking mode "
                            "(face tracking by default), not motor-off, and are allowed during STOP. Nod, shake and "
                            "scan are one-shot gestures that wait in line with the emotions, as emotion explains. "
                            "Returns tracker acceptance, not physical completion. Read get_state for status.",
             "inputSchema": {"type": "object", "required": ["robot", "action"], "additionalProperties": False,
                             "properties": {
                 "robot": robot, "action": {"type": "string", "enum": list(GIMBAL_ACTIONS)},
                 "pan": {"type": "integer", "minimum": -1000, "maximum": 1000, "default": 0},
                 "tilt": {"type": "integer", "minimum": -1000, "maximum": 1000, "default": 0},
                 "seconds": {"type": "number", "minimum": 0.1, "maximum": 10, "default": 0.25}}}},
            {"name": "prompt",
             "description": "Control existing onboard microphone dictation on a robot that lists prompt in can: "
                            "start records, finish accepts/submits the recording, cancel discards it. Finish does "
                            "not mean that the agent task completed. Cancel is allowed during STOP. Read get_state "
                            "for read-only phase/status; never send arbitrary agent text with this tool.",
             "inputSchema": {"type": "object", "required": ["robot", "action"], "additionalProperties": False,
                             "properties": {"robot": robot, "action": {"type": "string", "enum": list(PROMPT_ACTIONS)}}}},
            {"name": "face_tracking",
             "description": "Select Polybot's onboard tracking mode explicitly. True enables the full behavioral "
                            "loop; false preempts overrides and returns to calibrated static forward idle, and is "
                            "allowed during STOP. Starts enabled after every tracker restart. Release/resume/STOP "
                            "preserve the selected mode. Requires an upgraded tracker. Returns actual tracker acceptance, not "
                            "physical parking completion; read fresh get_state for actual mode and idle pulse targets.",
             "inputSchema": {"type": "object", "required": ["robot", "enabled"], "additionalProperties": False,
                             "properties": {"robot": robot, "enabled": {"type": "boolean"}}}},
            {"name": "imu_mode",
             "description": "Turn IMU mode of a robot that lists imu_mode in can on or off; one robot at a time. While "
                            "it is on, the voice stick (StickS3) steers that robot with its motion sensor. A stick that "
                            "lies flat, screen up, aims forward; the robot turns as the stick turns, from the turn of "
                            "the stick when IMU mode starts, and tilts as the front end of the stick tilts. Off is "
                            "allowed during STOP; STOP ends it. Polybot: the stick aims the gimbal; it stays on until "
                            "imu_mode with enabled false, gimbal release or resume, face_tracking false or STOP. While "
                            "it is on, gimbal aims are refused; an emotion, nod, shake or scan pauses the stick until it "
                            "ends; the tracker may answer busy to prompts. A silent stick aims nothing: the head returns "
                            "to its selected mode until the stick sends again. Lamp: the stick aims the head through a "
                            "paired body lease, at most 10 degrees yaw and 5 degrees pitch around its live pose, 4 "
                            "degrees per second. lamp_gesture and lamp_move are refused while it is on. A silent stick "
                            "releases the lease and the lamp returns to its own life until the stick sends again. A "
                            "lamp refusal or a lost lease turns IMU mode off. Read get_state for imu_mode: the stick "
                            "(live or silent) and the last aim.",
             "inputSchema": {"type": "object", "required": ["robot", "enabled"], "additionalProperties": False,
                             "properties": {"robot": robot, "enabled": {"type": "boolean"}}}}
        ])
        walkers = {name: robot for name, robot in self.robots.items() if "walk" in robot.can}
        if walkers:
            fastest = max(robot.speed_m_s for robot in walkers.values())
            turn = max(math.degrees(robot.turn_rad_s) for robot in walkers.values())
            specs.append({
                "name": "walk",
                "description": "Make a robot that walks on two legs walk at one speed for some seconds: forward or "
                               "back, and a turn to the left or to the right. Then the robot stands. Use it for "
                               "a short move that a person asks for, such as two steps forward or a quarter turn. "
                               "Use goto for a point of the floor plan. The robot must be in a walk run: get_state "
                               "shows run standing or walking. Only a person starts and ends the walk run, on "
                               "the dashboard. Returns a task number and the time in seconds. A new task "
                               "replaces the running task of the robot.",
                "inputSchema": {"type": "object", "required": ["robot", "seconds"], "additionalProperties": False,
                                "properties": {
                    "robot": {"type": "string", "enum": list(walkers)},
                    "forward_m_s": {"type": "number", "minimum": -fastest, "maximum": fastest, "default": 0,
                                    "description": "Metres per second; negative walks back."},
                    "turn_deg_s": {"type": "number", "minimum": -turn, "maximum": turn, "default": 0,
                                   "description": "Degrees per second; positive turns to the left."},
                    "seconds": {"type": "number", "minimum": 0.5, "maximum": gorino.WALK_MAX_S}}}})
            specs.append({
                "name": "walk_straight",
                "description": "Make a robot that walks on two legs walk straight ahead for some metres, in the "
                               "direction it faces now, at its normal speed; negative metres walk back. The station "
                               "holds the heading with the position of the camera, so the robot does not drift to a "
                               "side; without a current position it walks without that correction. Then the robot "
                               "stands. Needs a walk run, as walk. Returns a task number, the time in seconds and the "
                               "speed. A new task replaces the running task of the robot.",
                "inputSchema": {"type": "object", "required": ["robot", "metres"], "additionalProperties": False,
                                "properties": {
                    "robot": {"type": "string", "enum": list(walkers)},
                    "metres": {"type": "number", "minimum": -gorino.STRAIGHT_MAX_M, "maximum": gorino.STRAIGHT_MAX_M,
                               "description": "Metres to walk; negative walks back. At least 0.1 either way."}}}})
            specs.append({
                "name": "walk_circle",
                "description": "Make a robot that walks on two legs walk in a circle: it starts where it stands, "
                               "walks forward and turns all the time, and ends where it started, facing the same way. "
                               "The robot takes its speed only in steps, so it walks the nearest radius that it can; "
                               "the answer gives that radius. The station holds the turn with the position of the "
                               "camera, so the circle closes. Then the robot stands. Needs a walk run, as walk. "
                               f"Returns a task number, the time in seconds and the radius. The longest walk is "
                               f"{gorino.COURSE_MAX_S:g} s. A new task replaces the running task of the robot.",
                "inputSchema": {"type": "object", "required": ["robot", "radius_m"], "additionalProperties": False,
                                "properties": {
                    "robot": {"type": "string", "enum": list(walkers)},
                    "radius_m": {"type": "number", "minimum": gorino.RADIUS_M[0], "maximum": gorino.RADIUS_M[1]},
                    "direction": {"type": "string", "enum": ["left", "right"], "default": "left",
                                  "description": "left: the circle turns to the left (counterclockwise from above)."},
                    "laps": {"type": "number", "minimum": 0.25, "maximum": gorino.LAPS_MAX, "default": 1,
                             "description": "How many circles; 0.5 is a half circle."}}}})
        lamps = [name for name, target in self.robots.items() if target.kind == "lampos"]
        if lamps:
            lamp_robot = {"type": "string", "enum": lamps}
            for name, description, required, properties in (
                ("lamp_gesture", "Request a lamp gesture at skill priority. Acceptance is not completion; "
                 "read body/gesture in get_state. STOP cannot cancel an accepted bridge gesture.",
                 ["gesture"], {"gesture": {"type": "string", "enum": list(LAMP_GESTURES)}}),
                ("lamp_light", "Borrow this station's lamp ring at skill priority for a bounded time, or release "
                 "only this claim. Never changes the person's light setting. Read light/drawn for actual display.",
                 ["action"], {"action": {"type": "string", "enum": ["set", "release"]},
                              "colour": {"type": "string", "enum": list(LAMP_COLOURS), "default": "warm"},
                              "level": {"type": "integer", "minimum": 1, "maximum": 5, "default": 3},
                              "seconds": {"type": "number", "minimum": .1, "maximum": 30, "default": 5}}),
                ("lamp_say", "Ask the lamp to speak exact text. Reports voice/say outcome, not just acceptance. "
                 "A timeout is unknown: do not resend; bridge STOP cannot cancel accepted speech.",
                 ["text"], {"text": {"type": "string", "maxLength": 900}}),
            ):
                specs.append({"name": name, "description": description,
                              "inputSchema": {"type": "object", "required": ["robot", *required],
                                              "additionalProperties": False,
                                              "properties": {"robot": lamp_robot, **properties}}})
            movers = [name for name in lamps if "lamp_move" in self.robots[name].can]
            if movers:
                span = lamp_control.MOVE_SPAN
                specs.append({
                    "name": "lamp_move",
                    "description": "Move the lamp: it turns its base and tilts its head through the poses in order, "
                                   "holds each pose hold_s seconds, then goes back to its standing pose. Use it when a "
                                   "person asks the lamp to look somewhere, turn, look up or down, or move. Each pose "
                                   "is in degrees from the standing pose: positive yaw_deg turns to the lamp's own "
                                   "right, positive pitch_deg looks up. When a person says left or right and does "
                                   "not say whose, use the lamp's own left or right. The lamp cannot stay turned: "
                                   "every move ends at the standing pose. One move lasts 1.5 to 10 s; the call waits "
                                   "until it ends, and returns how it ended: finished, cut_short or dropped. Refused "
                                   "during STOP and while IMU mode is on; STOP ends a move at once.",
                    "inputSchema": {"type": "object", "required": ["robot", "poses"], "additionalProperties": False,
                                    "properties": {
                        "robot": {"type": "string", "enum": movers},
                        "poses": {"type": "array", "minItems": 1, "maxItems": lamp_control.MOVE_POSES, "items": {
                            "type": "object", "additionalProperties": False, "properties": {
                                "yaw_deg": {"type": "number", "minimum": -span["yaw"], "maximum": span["yaw"],
                                            "default": 0,
                                            "description": "Degrees; positive turns to the lamp's own right."},
                                "pitch_deg": {"type": "number", "minimum": -span["pitch"], "maximum": span["pitch"],
                                              "default": 0, "description": "Degrees; positive looks up."}}}},
                        "hold_s": {"type": "number", "minimum": 0, "maximum": lamp_control.MOVE_HOLD_S, "default": 0.5,
                                   "description": "How long the lamp holds each pose."}}}})
        arms = [name for name, robot in self.robots.items() if "wave" in robot.can]
        if arms:
            specs.append({
                "name": "wave",
                "description": "Make the robot arm wave: it plays the wave that a person recorded, goes back to its "
                               "rest pose, then its motors switch off. Returns a task number and the time of the wave "
                               "in seconds. For a chat message, then call wait with that task, and tell the person the result.",
                "inputSchema": {"type": "object", "required": ["robot"], "additionalProperties": False,
                                "properties": {
                    "robot": {"type": "string", "enum": arms},
                    "times": {"type": "integer", "minimum": 1, "maximum": MAX_WAVES,
                              "description": "How many times to play the wave. 1 when the person gives no number."}}}})
        drawers = {name: robot for name, robot in self.robots.items() if "graph" in robot.can}
        if drawers:
            board = next(iter(drawers.values())).board
            specs.append({
                "name": "graph",
                "description": "Make the robot arm draw the graph of a function y = f(x) in the air with the tip of its "
                               f"gripper, on a vertical board {board.width_m * 100:.0f} cm wide and "
                               f"{board.height_m * 100:.0f} cm high in front of the arm. For a person who faces the arm, "
                               "x grows to the right and y grows up. The curve fills the board unless you give y_min and "
                               "y_max. The arm goes to the start of the curve, draws it once, goes back to its rest pose, "
                               "then its motors switch off. Returns a task number, the time in seconds and the y range "
                               "of the board. For a chat message, then call wait with that task, and tell the person the "
                               "result.",
                "inputSchema": {"type": "object", "required": ["robot", "function", "x_min", "x_max"],
                                "additionalProperties": False, "properties": {
                    "robot": {"type": "string", "enum": list(drawers)},
                    "function": {"type": "string", "description":
                                 "f(x) as a Python expression of x, for example x**2, 0.5*x**3 - x, sin(x), exp(-x**2), "
                                 "sqrt(x), abs(x), 1/(1 + x**2). It may use x, numbers, pi, e, + - * / ** and the "
                                 f"functions {', '.join(FUNCTIONS)}. Write every * : 2*x, not 2x."},
                    "x_min": {"type": "number", "description": "Left end of the x range."},
                    "x_max": {"type": "number", "description": "Right end of the x range."},
                    "y_min": {"type": "number", "description": "Bottom of the board. Give y_min and y_max together, "
                                                               "or leave both out."},
                    "y_max": {"type": "number", "description": "Top of the board."}}}})
        return specs

    def call(self, name: str, arguments: dict, by: str = "agent"):
        """One tool call. `by` is the sender: the agent, or the dashboard."""
        self.journal.add("tool", tool=name, arguments=arguments, by=by)
        heard = self.feedback.begin(name, arguments) if by == "agent" else None
        try:
            answer = self.dispatch(name, arguments)
        except Refused as refusal:
            self.journal.add("refused", tool=name, reason=str(refusal), by=by)
            self.feedback.end(heard, refusal=str(refusal))
            raise
        except Exception:
            self.feedback.end(heard, refusal="the station failed on this call")
            raise
        self.feedback.end(heard, self.tasks[answer["task"]] if name in TASK_TOOLS else None)
        if by == "agent" and name != "stop" and isinstance(answer, dict) and arguments.get("robot") in self.robots:
            # The agent reads the result of its command here, and needs no get_state call (one more model call) for it.
            answer = {**answer, "robot_state": self.state_of(arguments["robot"])}
        return answer

    def dispatch(self, name: str, arguments: dict):
        if not isinstance(arguments, dict):
            raise Refused(f"{name}: arguments must be an object")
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

    def state_of(self, robot: str) -> dict:
        """The state of one robot, as get_state lists it."""
        with self.changed:
            venue = self.tracker.venue
            return self.describe(self.robots[robot], self.tracker.positions(), venue["places"] if venue else [])

    def wave(self, robot: str, times=1) -> dict:
        with self.changed:
            arm = self.ready(robot, "wave")
            if number(times, "times") not in range(1, MAX_WAVES + 1):
                raise Refused(f"times must be a whole number from 1 to {MAX_WAVES}")
            task = self.start(robot, "wave", f"{int(times)} times")
            self.journal.add("command", robot=robot, command="wave", detail=task.target, task=task.id)
            return {"task": task.id, "seconds": arm.wave(int(times))}

    def graph(self, robot: str, function: str, x_min, x_max, y_min=None, y_max=None) -> dict:
        with self.changed:
            arm = self.ready(robot, "graph")
        y_range = [None if y is None else number(y, name) for y, name in ((y_min, "y_min"), (y_max, "y_max"))]
        try:                                      # the inverse kinematics take a moment: outside the lock
            drawing = arm.plan(function, number(x_min, "x_min"), number(x_max, "x_max"), *y_range)
        except ValueError as why:
            raise Refused(str(why)) from None
        with self.changed:
            arm = self.ready(robot, "graph")
            try:
                seconds = arm.check(drawing)
            except ValueError as why:
                raise Refused(f"the arm cannot draw y = {drawing.function}: {why}") from None
            task = self.start(robot, "graph", drawing.label)
            arm.draw(drawing)
            self.journal.add("command", robot=robot, command="graph", detail=task.target, task=task.id)
            low, high = drawing.y_range
            return {"task": task.id, "seconds": seconds, "function": drawing.function,
                    "y_range": [float(f"{low:.4g}"), float(f"{high:.4g}")]}

    def goto(self, robot: str, place: str | None = None, x=None, y=None) -> dict:
        with self.changed:
            return self.move(robot, "goto", [{"place": place, "x": x, "y": y}])

    def follow(self, robot: str, points: list) -> dict:
        with self.changed:
            if not isinstance(points, list) or not 1 <= len(points) <= sim.MAX_POINTS:
                raise Refused(f"points must be a list of 1 to {sim.MAX_POINTS} points")
            for item in points:
                if not isinstance(item, dict) or set(item) - {"place", "x", "y"}:
                    raise Refused('each point must be {"place": name} or {"x": metres, "y": metres}')
            return self.move(robot, "follow", points)

    def walk(self, robot: str, seconds, forward_m_s=0, turn_deg_s=0) -> dict:
        forward, turn, time_s = number(forward_m_s, "forward_m_s"), number(turn_deg_s, "turn_deg_s"), number(seconds, "seconds")
        with self.changed:
            target = self.robot(robot)
            if "walk" not in target.can:
                raise Refused(f"{robot} cannot do walk")
            fastest, fastest_turn = target.speed_m_s, math.degrees(target.turn_rad_s)
            if abs(forward) > fastest or abs(turn) > fastest_turn + 1e-9 or not 0.5 <= time_s <= gorino.WALK_MAX_S:
                raise Refused(f"forward_m_s must be from {-fastest:g} to {fastest:g}, turn_deg_s from {-fastest_turn:g} "
                              f"to {fastest_turn:g}, and seconds from 0.5 to {gorino.WALK_MAX_S:g}")
            if not forward and not turn:
                raise Refused("give forward_m_s, turn_deg_s or both. To make the robot stand, use stop.")
            reason = target.refusal()
            if reason:
                raise Refused(reason)
            label = ", ".join(text for text in (forward and f"{forward:g} m/s", turn and f"turn {turn:g} deg/s",
                                                f"{time_s:g} s") if text)
            task = self.start(robot, "walk", label)
            target.walk(forward, math.radians(turn), time_s)
            self.journal.add("command", robot=robot, command="walk", detail=label, task=task.id)
            return {"task": task.id, "seconds": math.ceil(time_s) + 2}

    def drive(self, robot: str, forward, turn) -> None:
        """Walk a robot by hand from the dashboard. forward is 1 (forward), -1 (back) or 0; turn is 1 (left), -1
        (right) or 0. The robot walks at the speed and the turn rate of its settings for gorino.HAND_LEASE_S: the
        dashboard renews it while a key is down, so a closed page stops the robot. 0 and 0 make the robot stand."""
        if any(type(value) is not int or value not in (-1, 0, 1) for value in (forward, turn)):
            raise Refused("forward and turn must each be -1, 0 or 1")
        with self.changed:
            if not forward and not turn:              # the release of the keys: also after the walk run ended
                target = self.robot(robot)
                if "walk" in target.can and target.by_hand():
                    self.end(robot, "done")
                return
            target = self.walker(robot)
            if not target.by_hand():
                task = self.start(robot, "walk", "by hand")
                self.journal.add("command", robot=robot, command="walk", detail="by hand", task=task.id)
            target.hand(forward * target.speed_m_s, turn * target.turn_rad_s)

    def walk_straight(self, robot: str, metres) -> dict:
        distance = number(metres, "metres")
        with self.changed:
            target = self.walker(robot)
            if not 0.1 <= abs(distance) <= gorino.STRAIGHT_MAX_M:
                raise Refused(f"metres must be from 0.1 to {gorino.STRAIGHT_MAX_M:g}, or from "
                              f"-{gorino.STRAIGHT_MAX_M:g} to -0.1 to walk back")
            plan = target.straight(distance)
            return self.course(robot, target, plan, f"straight {distance:g} m", forward_m_s=plan.forward_m_s)

    def walk_circle(self, robot: str, radius_m, direction="left", laps=1) -> dict:
        radius, count = number(radius_m, "radius_m"), number(laps, "laps")
        with self.changed:
            target = self.walker(robot)
            if direction not in ("left", "right"):
                raise Refused("direction must be left or right")
            if not gorino.RADIUS_M[0] <= radius <= gorino.RADIUS_M[1] or not 0.25 <= count <= gorino.LAPS_MAX:
                raise Refused(f"radius_m must be from {gorino.RADIUS_M[0]:g} to {gorino.RADIUS_M[1]:g}, and laps from "
                              f"0.25 to {gorino.LAPS_MAX:g}")
            plan = target.circle(radius, count if direction == "left" else -count)
            walked = round(plan.forward_m_s / abs(plan.yaw_rad_s), 2)
            label = f"circle {walked:g} m {direction}, {count:g} lap{'' if count == 1 else 's'}"
            return self.course(robot, target, plan, label, radius_m=walked, forward_m_s=plan.forward_m_s,
                               turn_deg_s=round(math.degrees(plan.yaw_rad_s), 1))

    def walker(self, robot: str):
        """The robot of a straight or circle walk, when it can take one now. Call it with the lock."""
        target = self.robot(robot)
        if "walk" not in target.can:
            raise Refused(f"{robot} cannot do walk")
        reason = target.refusal()
        if reason:
            raise Refused(reason)
        return target

    def course(self, robot: str, target, plan, label: str, **shown) -> dict:
        """Start a straight or circle walk. Call it with the lock."""
        if plan.seconds > gorino.COURSE_MAX_S:
            raise Refused(f"this walk takes {plan.seconds:.0f} s at the speed of {robot}, and the longest is "
                          f"{gorino.COURSE_MAX_S:g} s: ask for less")
        task = self.start(robot, "walk", label)
        target.go(plan)
        self.journal.add("command", robot=robot, command="walk", detail=label, task=task.id)
        return {"task": task.id, "seconds": math.ceil(plan.seconds) + 2, **shown}

    def emotion(self, robot: str, mode: str) -> dict:
        if not isinstance(mode, str) or mode not in EMOTIONS:
            raise Refused(f"mode must be one of {', '.join(EMOTIONS)}")
        return self.express(robot, "emotion", mode, mode=mode)

    def gimbal(self, robot: str, action: str, pan=0, tilt=0, seconds=0.25) -> dict:
        if not isinstance(action, str) or action not in GIMBAL_ACTIONS:
            raise Refused(f"action must be one of {', '.join(GIMBAL_ACTIONS)}")
        for name, value in (("pan", pan), ("tilt", tilt)):
            if type(value) is not int or not -1000 <= value <= 1000:
                raise Refused(f"{name} must be an integer from -1000 to 1000")
        if (isinstance(seconds, bool) or not isinstance(seconds, (int, float))
                or not 0.1 <= seconds <= 10 or not math.isfinite(seconds)):
            raise Refused("seconds must be a finite number from 0.1 to 10")
        if action in GESTURES:
            return self.express(robot, "gimbal", action, action=action, pan=pan, tilt=tilt, seconds=seconds)
        return self.polybot_command(robot, "gimbal", action=action, pan=pan, tilt=tilt, seconds=seconds)

    def prompt(self, robot: str, action: str) -> dict:
        if not isinstance(action, str) or action not in PROMPT_ACTIONS:
            raise Refused(f"action must be one of {', '.join(PROMPT_ACTIONS)}")
        return self.polybot_command(robot, "prompt", action=action)

    def face_tracking(self, robot: str, enabled: bool) -> dict:
        if type(enabled) is not bool:
            raise Refused("enabled must be true or false")
        return self.polybot_command(robot, "face_tracking", enabled=enabled)

    def imu_mode(self, robot: str, enabled: bool) -> dict:
        if type(enabled) is not bool:
            raise Refused("enabled must be true or false")
        with self.changed:
            target = self.imu_target(robot)
            lamp = target.kind == "lampos"
            if enabled:
                self.check_imu(target)
                if not lamp:              # the lamp (re)connects its paired link below, outside the lock
                    return self.imu_on(target)
            elif not self.end_imu(robot, "imu_mode off"):
                return {"imu_mode": False, "meaning": "IMU mode was off already; no command sent."}
            elif lamp:
                return {"imu_mode": False, "meaning": "IMU mode is off. The station releases its lease on the lamp "
                                                      "body; the lamp returns to its own pose and life."}
        if enabled:
            # The lamp: its paired control link connects before the stick may aim. It takes no lease and sends no motion.
            try:
                target.control.start()
            except RuntimeError as error:
                raise Refused(str(error)) from None
            with self.changed:
                try:
                    self.check_imu(target)
                except Refused:
                    target.control.halt()
                    raise
                return self.imu_on(target)
        # A fresh safe release ends the last aim now, not when its hold runs out.
        try:
            release = self.polybot_command(robot, "gimbal", action="release")
        except Refused as refusal:
            return {"imu_mode": False, "release": {"error": str(refusal)},
                    "meaning": f"IMU mode is off. The last aim ends by itself within {stick_imu.HOLD_S} s."}
        return {"imu_mode": False, "release": release}

    def check_imu(self, target) -> None:
        """Raises Refused when IMU mode cannot start on `target` now. Call with self.changed held."""
        if self.stop_pressed:
            raise Refused(STOP_PRESSED)
        if target.kind != "lampos":       # the lamp aims through its own paired link, not the bridge
            if target.link() != "ok":
                raise Refused(f"the station has no link to {target.name} now: {target.problem or 'unavailable'}")
            if target.problem:
                raise Refused(target.problem)
        if self.stick.robot not in (None, target.name):
            raise Refused(f"IMU mode steers {self.stick.robot}; turn it off there first")
        if target.name in self.lamp_moves:
            raise Refused(LAMP_MOVING.format(robot=target.name))

    def imu_on(self, target) -> dict:
        """Turn IMU mode on for `target`, when it is not on already. Call with self.changed held."""
        lamp = target.kind == "lampos"
        if self.stick.robot is None:
            self.stick.start(target.name, lamp_control.SAMPLE_S if lamp else stick_imu.AIM_S)
            self.journal.add("command", robot=target.name, command="imu_mode", detail="on")
        meaning = ("The station aims the lamp head from each new reading of the voice stick, at most "
                   f"{lamp_control.SPAN['yaw']:g} degrees yaw and {lamp_control.SPAN['pitch']:g} degrees pitch "
                   "around its live pose." if lamp
                   else "The station aims the gimbal from each new reading of the voice stick.")
        return {"imu_mode": True, **self.stick.describe(target.name),
                "meaning": meaning + " The direction of the stick at its first reading is the centre."}

    def express(self, robot: str, kind: str, name: str, **arguments) -> dict:
        """Start an expression (an emotion, or a gimbal nod, shake or scan) when the one before it ended. A new
        expression cuts the playing one short on the tracker, so the calls wait in line. In IMU mode, the tracker
        refuses an expression while an aim holds: the station pauses the aims and releases the gimbal first, and
        imu_tick resumes the aims when the expression ends."""
        turn = object()
        with self.changed:
            target = self.polybot(robot, kind)
            line = self.lines.setdefault(robot, [])
            line.append(turn)
        paused = False
        try:
            with self.changed:
                deadline = self.monotonic() + EXPRESSION_QUEUE_S
                while not (self.stop_pressed or (line[0] is turn and self.expression_over(robot))):
                    if self.monotonic() >= deadline:
                        raise Refused(f"{robot} still plays the expressions asked before this one; ask again when "
                                      "they end")
                    self.changed.wait(EXPRESSION_POLL_S)
                paused = self.stick.robot == robot and not self.stop_pressed
                if paused:
                    self.stick.pause()
                    self.journal.add("command", robot=robot, command="imu_mode", detail=f"paused for {name}")
            if paused:
                try:
                    target.command("gimbal", action="release")
                except (OSError, ValueError) as refusal:
                    raise Refused(str(refusal)) from None
            answer = self.polybot_command(robot, kind, **arguments)
            with self.changed:
                self.playing[robot] = [name, self.monotonic(), False]
                paused = False             # imu_tick resumes the aims when the expression ends
            return answer
        finally:
            with self.changed:
                line.remove(turn)
                if paused and self.stick.robot == robot:
                    self.stick.resume()
                self.changed.notify_all()

    def polybot_command(self, robot: str, kind: str, **arguments) -> dict:
        safe = ((kind == "gimbal" and arguments["action"] in ("release", "resume"))
                or (kind == "prompt" and arguments["action"] == "cancel")
                or (kind == "face_tracking" and arguments["enabled"] is False))
        with self.changed:
            target = self.polybot(robot, kind)
            if self.stick.robot == robot:
                if safe and kind != "prompt":
                    self.end_imu(robot, "face_tracking off" if kind == "face_tracking" else f"gimbal {arguments['action']}")
                elif kind == "gimbal" and arguments["action"] == "aim":
                    raise Refused(IMU_ON.format(robot=robot))
            if self.stop_pressed and not safe:
                raise Refused(STOP_PRESSED)
            if target.link() != "ok":
                raise Refused(f"the station has no link to {robot} now: {target.problem or 'unavailable'}")
            if target.problem and not safe:
                raise Refused(target.problem)
            epoch = target.command_epoch
        # The SDK checks the captured epoch atomically before sending: STOP in the gap cannot rearm an old call.
        # Neither a reply nor transport I/O may wait while the fleet condition is held.
        try:
            answer = target.command(kind, expected_epoch=epoch, **arguments)
        except (OSError, ValueError) as refusal:
            raise Refused(str(refusal)) from None
        self.journal.add("command", robot=robot, command=kind, detail=json.dumps(arguments), acceptance=answer)
        return answer

    def lamp_gesture(self, robot: str, gesture: str) -> dict:
        if gesture not in LAMP_GESTURES:
            raise Refused("gesture must name one of the listed lamp gestures")
        return self.lamp_command(robot, "lamp_gesture", gesture=gesture)

    def lamp_light(self, robot: str, action: str, colour="warm", level=3, seconds=5) -> dict:
        if action not in ("set", "release"):
            raise Refused("action must be set or release")
        if (colour not in LAMP_COLOURS or type(level) is not int or not 1 <= level <= 5
                or type(seconds) not in (int, float) or not math.isfinite(seconds) or not .1 <= seconds <= 30):
            raise Refused("light needs a listed colour, integer level 1–5 and finite seconds .1–30")
        return self.lamp_command(robot, "lamp_light", action=action, colour=colour, level=level, seconds=seconds)

    def lamp_say(self, robot: str, text: str) -> dict:
        if (not isinstance(text, str) or not text.strip() or len(text.encode("utf-8")) > 900
                or any(ord(c) < 32 or 127 <= ord(c) <= 159 for c in text)):
            raise Refused("text must be nonblank, at most 900 UTF-8 bytes and without control characters")
        return self.lamp_command(robot, "lamp_say", text=text)

    def lamp_move(self, robot: str, poses: list, hold_s=0.5) -> dict:
        """Play poses on the lamp as one move through its paired control link, and wait for the end."""
        if not isinstance(poses, list) or not 1 <= len(poses) <= lamp_control.MOVE_POSES:
            raise Refused(f"poses must be a list of 1 to {lamp_control.MOVE_POSES} poses")
        degrees = []
        for at, pose in enumerate(poses, 1):
            if not isinstance(pose, dict) or not set(pose) <= {"yaw_deg", "pitch_deg"}:
                raise Refused(f"pose {at} must be an object with yaw_deg and pitch_deg only")
            turn = {}
            for key, axis in (("yaw_deg", "yaw"), ("pitch_deg", "pitch")):
                value, span = pose.get(key, 0), lamp_control.MOVE_SPAN[axis]
                if (isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value)
                        or abs(value) > span):
                    raise Refused(f"pose {at}: {key} must be a number from {-span:g} to {span:g}")
                turn[axis] = float(value)
            degrees.append(turn)
        if (isinstance(hold_s, bool) or not isinstance(hold_s, (int, float)) or not math.isfinite(hold_s)
                or not 0 <= hold_s <= lamp_control.MOVE_HOLD_S):
            raise Refused(f"hold_s must be a number from 0 to {lamp_control.MOVE_HOLD_S:g}")
        with self.changed:
            target = self.robot(robot)
            if target.kind != "lampos" or "lamp_move" not in target.can:
                hint = ": set [lamp] control = true and pair the lamp (docs/runbook.md)" if target.kind == "lampos" else ""
                raise Refused(f"{robot} cannot do lamp_move{hint}")
            if self.stop_pressed:
                raise Refused(STOP_PRESSED)
            if self.stick.robot == robot:
                raise Refused(IMU_ON_LAMP.format(robot=robot))
            if robot in self.lamp_moves:
                raise Refused(LAMP_MOVING.format(robot=robot))
            self.lamp_moves.add(robot)
            epoch = target.control.epoch
        # The move plays outside the fleet lock: STOP changes the epoch and sends the lamp's stop op (Lamp.halt).
        try:
            ended = target.control.move(degrees, round(hold_s * 1000), epoch=epoch)
        except ValueError as error:
            raise Refused(f"the lamp cannot make this move, nothing was sent: {error}") from None
        except RuntimeError as error:
            raise Refused(str(error)) from None
        finally:
            with self.changed:
                self.lamp_moves.discard(robot)
        self.journal.add("command", robot=robot, command="lamp_move", detail=json.dumps(poses), acceptance=ended)
        return {**ended, "meaning": LAMP_MOVE_ENDS.get(ended["how"], "The lamp ended the move.")}

    def lamp_command(self, robot: str, kind: str, **arguments) -> dict:
        with self.changed:
            target = self.robot(robot)
            if target.kind != "lampos" or kind not in target.can:
                raise Refused(f"{robot} cannot do {kind}")
            if self.stop_pressed and not (kind == "lamp_light" and arguments["action"] == "release"):
                raise Refused(STOP_PRESSED)
            if kind == "lamp_gesture" and self.stick.robot == robot:
                raise Refused(IMU_ON_LAMP.format(robot=robot))
            if kind == "lamp_gesture" and robot in self.lamp_moves:
                raise Refused(LAMP_MOVING.format(robot=robot))
            epoch = target.command_epoch
        try:
            return target.command(kind, expected_epoch=epoch, **arguments)
        except Exception as error:
            # The optional SDK's errors are unavailable when the extra isn't installed.
            # Never retry a transport error: this request may already have reached the lamp.
            raise Refused(str(error)) from None

    def wait(self, tasks: list, seconds=MAX_WAIT_S) -> dict:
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

    def hear(self, arm: Linked, report: dict) -> None:
        """Take one report of an arm program. An arm that a switch replaced reports nothing more."""
        with self.changed:
            if self.robots.get(arm.name) is not arm:
                return
            ended = arm.hear(report)
            if ended:
                self.end(arm.name, *ended)

    # ---- the walk run of a robot that walks on two legs (gorino.py): the buttons of the dashboard --------------

    def walk_run(self, robot: str, action: str) -> None:
        """Start the walk run of a robot: it stands in the walk. Or end it: the robot switches its motors off."""
        with self.changed:
            target = self.robot(robot)
            if target.kind != "gorino":
                raise Refused(f"{robot} has no walk run")
            if action == "start":
                if self.stop_pressed:
                    raise Refused(STOP_PRESSED)
                if target.link() != "ok":
                    raise Refused(f"the station has no link to {robot} now: {target.problem or 'unavailable'}")
                if target.fault:
                    raise Refused(target.fault)
                if target.state != "off":
                    raise Refused(f"the walk run of {robot} is {target.state} already")
                target.start_run()
            elif action == "end":
                self.end(robot, "stopped")
                target.end_run()
            else:
                raise Refused("action must be start or end")
            self.journal.add("command", robot=robot, command="walk run", detail=action)

    # ---- the simulated robots of the dashboard -----------------------------------------------------------------

    def add_sim(self) -> str:
        """Put a new simulated robot on a random point of the free floor. Returns its name."""
        with self.changed:
            floor = self.floor_now()
            if sum(robot.kind == "sim" for robot in self.robots.values()) >= sim.MAX_SIMS:
                raise Refused(f"the station has {sim.MAX_SIMS} simulated robots already: remove one first")
            name = next(name for name in (f"sim-{k}" for k in itertools.count(1))
                        if name not in self.robots and name not in self.tracker.cameras)
            try:
                x, y = floor.random_point(self.rng)
            except sim.Unreachable as why:
                raise Refused(str(why)) from None
            self.robots[name] = sim.SimRobot(
                name, floor, x, y, publish=lambda answer: self.tracker.record(answer, self.tracker.clock()),
                frozen=lambda: self.stop_pressed, clock=self.monotonic, rng=self.rng)
            self.journal.add("sim", action="add", robot=name, x=round(x, 2), y=round(y, 2))
            return name

    def remove_sim(self, name: str) -> None:
        with self.changed:
            if self.robot(name).kind != "sim":
                raise Refused(f"{name} is not a simulated robot: the dashboard removes only those")
            task = self.latest.get(name)
            if task and task.state == "running":
                self.end(name, "stopped")
            del self.robots[name]
            self.latest.pop(name, None)
            self.tracker.drop(name)
            self.journal.add("sim", action="remove", robot=name)

    # ---- the switch of the dashboard: the robot itself or its simulator -----------------------------------------

    def simulate(self, robot: str, simulated: bool) -> None:
        """Link a robot to its simulator (simulated) or to the robot itself. The running task of the robot stops.
        The station makes a new adapter and starts its threads; it closes the old adapter in another thread, because
        a close can take seconds (the walk run of a robot that walks waits for the end of the run)."""
        with self.changed:
            old = self.robot(robot)
            switch = self.switches.get(robot)
            if switch is None:
                raise Refused(f"{robot} has no simulator")
            if old.simulated == simulated:
                return
            if old.kind == "gorino" and old.state != "off":
                raise Refused(f"the walk run of {robot} is {old.state}: end the walk run first")
            if robot in self.lamp_moves:
                raise Refused(LAMP_MOVING.format(robot=robot))
            self.end(robot, "stopped")
            self.playing.pop(robot, None)
            try:
                new = switch.make(simulated)
            except (OSError, ValueError, settings.SettingsError) as error:
                raise Refused(f"the station cannot link to {'the simulator of ' if simulated else ''}{robot}: {error}") from None
            self.robots[robot] = new
            switch.serve(new)
            self.journal.add("simulate", robot=robot, simulated=simulated)
            self.changed.notify_all()
        threading.Thread(target=old.close, daemon=True).start()

    # ---- IMU mode: the voice stick steers the gimbal of a Polybot or the head of the lamp (stick_imu.py) --------

    def stick_reading(self, message: dict) -> dict:
        """Take one reading of the voice stick (POST /api/stick). Returns the answer for the stick, with the outcome
        of the voice command that the stick asks for (feedback.py). ValueError names a wrong message."""
        yaw, pitch, zero = stick_imu.reading_of(message)
        outcome = self.feedback.report(message.get("command", 0))
        with self.changed:
            return {**self.stick.read(yaw, pitch, zero), **outcome}

    def imu_tick(self) -> None:
        """Send one aim from the newest stick reading, when IMU mode is on and an aim is due."""
        with self.changed:
            robot = self.stick.robot
            if self.stick.paused and not self.lines.get(robot) and self.expression_over(robot):
                self.stick.resume()
            due = self.stick.due()
            if due is None:
                return
            session, name, pan, tilt = due
            target = self.robots[name]
            lamp = target.kind == "lampos"
            if lamp:
                epoch = target.control.epoch
            elif target.link() != "ok" or target.problem:   # as polybot_command: no automatic retry over a problem
                self.stick.aimed(session, None, target.problem or f"the station has no link to {name} now")
                return
            else:
                epoch = target.command_epoch
        if lamp:
            # STOP or imu_mode off after this point changes the epoch of the lamp link, and the aim is refused.
            try:
                target.control.aim(pan, tilt, epoch=epoch)
            except RuntimeError as failure:     # the lamp link ended (lamp_control.py): never aim through a new one
                with self.changed:
                    if session == self.stick.session:
                        self.end_imu(name, str(failure))
                return
        else:
            # As in polybot_command: STOP or a safe exit after this point changes the epoch, and the SDK refuses the aim.
            try:
                target.command("gimbal", expected_epoch=epoch, action="aim", pan=pan, tilt=tilt, seconds=stick_imu.HOLD_S)
            except (OSError, ValueError) as refusal:
                with self.changed:
                    self.stick.aimed(session, None, str(refusal) or "aim refused")
                return
        with self.changed:
            self.stick.aimed(session, (pan, tilt))

    def run_imu(self) -> None:
        while True:
            time.sleep(IMU_TICK_S)
            self.imu_tick()

    # ---- inside: call these with self.changed held -------------------------------------------------------------

    def ready(self, robot: str, kind: str):
        """The arm, when it can start a task of this kind now. Raises Refused."""
        arm = self.robot(robot)
        if kind not in arm.can:
            raise Refused(f"{robot} cannot do {kind}")
        running = self.latest.get(robot)
        if running and running.state == "running":
            raise Refused(f"{robot} is busy with task {running.id} ({running.kind} {running.target}). Wait for that "
                          "task, or stop it.")
        if arm.problem:
            raise Refused(arm.problem)
        return arm

    def robot(self, name: str):
        if name not in self.robots:
            if name in self.tracker.cameras:
                raise Refused(f"{name} is a person with a camera. The station cannot command a person.")
            raise Refused(f"unknown robot {name!r}. Robots: {', '.join(self.robots) or 'none'}")
        return self.robots[name]

    def imu_target(self, robot: str):
        """The robot `robot`, when it lists imu_mode in can. Raises Refused."""
        if not isinstance(robot, str):
            raise Refused("robot must be an exact robot name")
        target = self.robot(robot)
        if "imu_mode" not in target.can:
            hint = (": set [lamp] control = true, set [inbox] token and pair the lamp (docs/runbook.md)"
                    if target.kind == "lampos" else "")
            raise Refused(f"{robot} cannot do imu_mode{hint}")
        return target

    def polybot(self, robot: str, kind: str):
        """The Polybot `robot`, when it lists `kind` in can. Raises Refused."""
        if not isinstance(robot, str):
            raise Refused("robot must be an exact robot name")
        target = self.robot(robot)
        if target.kind != "polybot" or kind not in target.can:
            raise Refused(f"{robot} cannot do {kind}")
        return target

    def expression_over(self, robot: str) -> bool:
        """True when no expression that the station started plays on `robot`. The state of the robot names the
        playing expression: the expression is over when the state stops naming it, when the state has not named it
        within EXPRESSION_START_S, or after EXPRESSION_MAX_S."""
        playing = self.playing.get(robot)
        if playing is None:
            return True
        name, started, seen = playing
        age = self.monotonic() - started
        if self.robots[robot].describe().get("expression") == name:
            playing[2] = True
            over = age >= EXPRESSION_MAX_S
        else:
            over = seen or age >= EXPRESSION_START_S
        if over:
            del self.playing[robot]
        return over

    def end_imu(self, robot: str, why: str) -> bool:
        """Turn IMU mode of `robot` off. True when it was on. The lamp releases its body lease and disconnects."""
        ended = self.stick.stop(robot)
        if ended:
            if self.robots[robot].kind == "lampos":
                self.robots[robot].control.halt()
            self.journal.add("command", robot=robot, command="imu_mode", detail=f"off: {why}")
        return ended

    def floor_now(self, clearance_m: float = sim.RADIUS_M) -> sim.Floor:
        """The free floor for a robot that keeps `clearance_m` from the walls."""
        if self.tracker.venue is None:
            raise Refused("the floor plan is not loaded yet: the first locator still loads the map")
        if clearance_m not in self.floors:
            self.floors[clearance_m] = sim.Floor(self.tracker.venue, clearance_m)
        return self.floors[clearance_m]

    def move(self, robot: str, kind: str, items: list) -> dict:
        """Plan the way through the points of a goto or a follow, then start the task."""
        mover = self.robot(robot)
        if kind not in mover.can:
            raise Refused(f"{robot} cannot do {kind}")
        floor, places = self.floor_now(mover.clearance_m), self.tracker.venue["places"]
        try:
            start = here = mover.where()
        except sim.Unreachable as why:
            raise Refused(str(why)) from None
        route, labels = [], []
        for item in items:
            goal, label = point_of(item, places)
            try:
                route += floor.route(here, goal)
            except sim.Unreachable as why:
                raise Refused(f"{robot} cannot reach {label}: {why}") from None
            here = route[-1]
            labels.append(label)
        target = labels[0] if kind == "goto" else f"{len(labels)} point{'s' if len(labels) > 1 else ''} to {labels[-1]}"
        task = self.start(robot, kind, target)
        mover.drive(route)
        self.journal.add("command", robot=robot, command=kind, detail=target, task=task.id)
        metres = sim.length_of(start, route)
        return {"task": task.id, "metres": round(metres, 1), "seconds": mover.duration(metres)}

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
        self.feedback.task_ended(task.id, state, note)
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
        self.end_imu(robot, "stop")
        self.robots[robot].halt()
        if self.robots[robot].can:
            self.journal.add("command", robot=robot, command="stop", detail=detail)

    def describe(self, robot, positions: dict, places: list) -> dict:
        task = self.latest.get(robot.name)
        position = positions.get(robot.camera) if robot.camera else None
        shown = {"robot": robot.name, "kind": robot.kind, "can": robot.can, "camera": robot.camera or None,
                 "simulated": robot.simulated, "switchable": robot.name in self.switches,
                 **robot.describe(), "pose": position and pose_of(position), "task": task and task.public()}
        if position:
            shown["nearest_place"] = near(places, position)
        if "imu_mode" in robot.can:
            shown["imu_mode"] = self.stick.describe(robot.name)
        return shown

    def tick(self) -> None:
        """One step of every robot: a lost link fails the running task; a robot may report the end of its task."""
        with self.changed:
            for name, robot in self.robots.items():
                task = self.latest.get(name)
                if task and task.state == "running" and robot.link() == "lost":
                    self.end(name, "failed", f"The station lost the link to {name}.")
                ended = robot.tick()
                if ended:
                    self.end(name, *ended)

    def run(self) -> None:
        while True:
            time.sleep(TICK_S)
            self.tick()


def point_of(item: dict, places: list) -> tuple[tuple[float, float], str]:
    """The point of {"place": name} or {"x": metres, "y": metres}, and its name for people."""
    place, x, y = item.get("place"), item.get("x"), item.get("y")
    if (place is None) == (x is None and y is None) or (x is None) != (y is None):
        raise Refused("give a point as place, or as x and y")
    if place is not None:
        named = next((p for p in places if p["name"] == place), None)
        if named is None:
            raise Refused(f"unknown place {place!r}. Places: {', '.join(p['name'] for p in places) or 'none'}")
        return (named["x"], named["y"]), place
    goal = (number(x, "x"), number(y, "y"))
    return goal, f"x {goal[0]:.1f}, y {goal[1]:.1f}"


def pose_of(position: dict) -> dict:
    return {"x": round(position["x"], 2), "y": round(position["y"], 2), "heading_deg": round(position["heading_deg"]),
            "age_s": position["age_s"], "old": position["old"], "source": position["source"]}


def near(places: list, position: dict) -> dict | None:
    """The named place nearest to a position, with the distance in metres."""
    if not places:
        return None
    place = min(places, key=lambda place: math.dist((place["x"], place["y"]), (position["x"], position["y"])))
    return {"name": place["name"],
            "distance_m": round(math.dist((place["x"], place["y"]), (position["x"], position["y"])), 1)}
