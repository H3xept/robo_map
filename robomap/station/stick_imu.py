"""IMU mode: the voice stick (M5Stack StickS3) steers one robot with its motion sensor (IMU): the gimbal of a
Polybot, or the head of the lamp (lamp_control.py).

A command turns IMU mode on for one robot: the tool imu_mode of the agent or the dashboard (agent_tools.py). From
then on, the fleet turns each new reading of the stick into an aim, until a command turns IMU mode off. These
commands turn it off: imu_mode with enabled false, STOP (the button, the stop tool or a stop word), and for a
Polybot also gimbal release or resume, and face_tracking with enabled false. A lamp refusal turns it off too.

The stick (devices/stick_voice) posts its orientation to the inbox of the station, POST /api/stick, 10 times per
second while IMU mode is on and once per second while it is off. The answer tells the stick whether IMU mode is on.
  yaw_deg    the turn of the stick about the vertical since it started, counter-clockwise seen from above
  pitch_deg  the elevation of the front end of the stick (the top of its screen): 0 when the stick lies flat,
             positive when the front end points up
  zero       true once after the stick starts and after each press of its side button (B): the turn of this
             reading is the new centre of the pan
The first reading after IMU mode turns on is the centre too. The pan is the turn away from the centre; the tilt is
the elevation itself. So a stick that lies flat, screen up, with its front end toward the centre aims forward.

Each aim is a normalized aim (pan, tilt), each -1000 to 1000. For a Polybot it is a gimbal aim that holds for
HOLD_S; the lamp turns it into degrees around its live pose (lamp_control.py). A stick that goes silent for FRESH_S
aims nothing more, so the last aim ends: Polybot returns to its selected tracking mode, and the lamp releases its
body lease. IMU mode stays on: the next reading aims again. An expression of a Polybot (an emotion, a nod, a shake
or a scan) pauses the aims until it ends (agent_tools.py).
"""
import math

# Pan + is right and tilt + is down, as on the gimbal pad of the dashboard. A turn of the stick to the right by
# PAN_FULL_DEG aims at pan 1000; the front end up by TILT_FULL_DEG aims at tilt -1000.
PAN_FULL_DEG = 40.0
TILT_FULL_DEG = 30.0
AIM_S = 0.1                 # one Polybot aim per this time
HOLD_S = 0.5                # each aim holds this long: the dead-man of the Polybot helper (devices/polybot_sidecar.py)
FRESH_S = 0.6               # an older reading aims nothing; a venue WiFi delays some readings of the stick 0.5 s
RETRY_S = 0.2               # after a refused or unknown aim, the next aim waits this long
MAX_YAW_DEG = 1e6


def aim_of(yaw_deg: float, pitch_deg: float, zero_yaw_deg: float) -> tuple[int, int]:
    """The normalized gimbal aim (pan, tilt), each -1000 to 1000, of a stick reading. The pan is relative to the
    centre; the tilt is absolute: a flat stick aims at tilt 0."""
    pan = -(yaw_deg - zero_yaw_deg) / PAN_FULL_DEG * 1000   # yaw is counter-clockwise: a turn to the right is negative
    tilt = -pitch_deg / TILT_FULL_DEG * 1000
    return tuple(max(-1000, min(1000, round(value))) for value in (pan, tilt))


def reading_of(message: dict) -> tuple[float, float, bool]:
    """(yaw_deg, pitch_deg, zero) of the body of POST /api/stick. ValueError names the mistake. The optional key
    "command" asks for the outcome of a voice command (feedback.py)."""
    if set(message) - {"yaw_deg", "pitch_deg", "zero", "command"} or not {"yaw_deg", "pitch_deg"} <= set(message):
        raise ValueError('send {"yaw_deg": number, "pitch_deg": number, "zero": true or false, "command": number}')
    yaw, pitch, zero = message["yaw_deg"], message["pitch_deg"], message.get("zero", False)
    if any(isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value)
           for value in (yaw, pitch)):
        raise ValueError("yaw_deg and pitch_deg must be finite numbers")
    if abs(yaw) > MAX_YAW_DEG or not -90 <= pitch <= 90:
        raise ValueError(f"yaw_deg must be -{MAX_YAW_DEG:g} to {MAX_YAW_DEG:g}, and pitch_deg -90 to 90")
    if type(zero) is not bool:
        raise ValueError("zero must be true or false")
    return float(yaw), float(pitch), zero


class StickImu:
    """The robot that the stick steers, the newest reading of the stick and the centre of the pan. The fleet holds
    its lock around every call."""

    def __init__(self, clock):
        self.clock = clock                  # seconds
        self.robot: str | None = None       # the robot in IMU mode; None: IMU mode is off
        self.reading: tuple[float, float, float] | None = None     # (time, yaw_deg, pitch_deg), the newest
        self.zero: float | None = None      # the yaw_deg of pan 0
        self.aim: tuple[int, int] | None = None                     # the last aim that the tracker accepted
        self.problem = ""                   # why the last aim failed; empty after an accepted aim
        self.next_at = -math.inf            # the time of the next aim
        self.every = AIM_S                  # the time from one aim to the next, for the robot in IMU mode
        self.session = 0                    # counts each start, stop and pause: the outcome of an older aim is stale
        self.paused = False                 # an expression plays: no aims until it ends

    def start(self, robot: str, every: float = AIM_S) -> None:
        self.robot, self.zero, self.aim, self.problem, self.next_at = robot, None, None, "", -math.inf
        self.every = every
        self.paused = False
        self.session += 1

    def stop(self, robot: str) -> bool:
        """Turn IMU mode off when it steers `robot`. True when it was on."""
        if robot != self.robot:
            return False
        self.robot = None
        self.paused = False
        self.session += 1
        return True

    def pause(self) -> None:
        """Send no aims until resume: an expression plays."""
        self.paused = True
        self.session += 1

    def resume(self) -> None:
        self.paused = False
        self.next_at = -math.inf

    def read(self, yaw_deg: float, pitch_deg: float, zero: bool) -> dict:
        """Take one reading of the stick. Returns the answer for the stick."""
        self.reading = (self.clock(), yaw_deg, pitch_deg)
        if self.robot is None:
            return {"imu_mode": False}
        if zero or self.zero is None:
            self.zero = yaw_deg
        pan, tilt = aim_of(yaw_deg, pitch_deg, self.zero)
        return {"imu_mode": True, "robot": self.robot, "pan": pan, "tilt": tilt}

    def due(self) -> tuple[int, str, int, int] | None:
        """(session, robot, pan, tilt) of the aim to send now, or None: IMU mode is off or paused, the reading is
        old, or it is too early."""
        now = self.clock()
        if (self.robot is None or self.paused or self.reading is None or self.zero is None
                or now < self.next_at):
            return None
        taken, yaw, pitch = self.reading
        if now - taken > FRESH_S:
            return None
        self.next_at = now + self.every
        return (self.session, self.robot, *aim_of(yaw, pitch, self.zero))

    def aimed(self, session: int, aim: tuple[int, int] | None, problem: str = "") -> None:
        """The outcome of an aim of `due`: accepted (aim), or refused or unknown (problem)."""
        if session != self.session:
            return
        self.aim, self.problem = aim, problem
        if problem:
            self.next_at = self.clock() + RETRY_S

    def describe(self, robot: str) -> dict | None:
        """The IMU mode of `robot` for the state: None when it is off."""
        if self.robot != robot:
            return None
        age = None if self.reading is None else round(self.clock() - self.reading[0], 2)
        return {"stick": "live" if age is not None and age <= FRESH_S else "silent", "stick_age_s": age,
                "aim": None if self.aim is None else {"pan": self.aim[0], "tilt": self.aim[1]},
                "paused": self.paused, "problem": self.problem or None}
