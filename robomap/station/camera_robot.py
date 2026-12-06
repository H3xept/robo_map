"""A robot that carries a camera and takes no command from the station: a [[robot]] of station.toml.

The position of the robot is the position of its camera. The station has no other link to this robot, so its link
is its camera: the link is ok while the locator of the camera answers for new pictures.

A simulated camera robot needs no camera: a simulated robot of sim.py walks at random on the free floor and gives
the positions of the camera, and the tracker drops the answers of the real locator of that camera.
"""
import random
import time

from robomap.station import settings, sim
from robomap.station.tracker import Tracker

SILENT_MS = 5_000     # the link is lost after this time without an answer for a picture of the camera


class CameraRobot:
    kind = "camera"
    can: list[str] = []                           # the station reads only

    def __init__(self, config: settings.Robot, tracker: Tracker, clock=time.monotonic, rng: random.Random | None = None):
        self.name, self.camera, self.tracker = config.name, config.camera, tracker
        self.simulated = config.simulated
        self.clock, self.rng = clock, rng or random.Random()
        self.walker: sim.SimRobot | None = None   # the simulator, once the floor plan is known
        if self.simulated:
            tracker.simulate(self.camera, True)

    def problem(self) -> str | None:
        if self.simulated and self.walker is None:
            return "The simulator waits for the floor plan: the first locator still loads the map."
        state = self.tracker.camera_state(self.camera)
        if state is None:
            return f"The station has no camera {self.camera}."
        if state["state"] != "ready":
            return f"Camera {self.camera} is {state['state']}: {state['message']}"
        age = self.tracker.answer_age_ms(self.camera)
        if age is None or age > SILENT_MS:
            return f"No answer for a picture of camera {self.camera} in the last {SILENT_MS // 1000} s."
        return None

    def link(self) -> str:
        return "lost" if self.problem() else "ok"

    def halt(self) -> None:
        pass                                      # the station starts no motion of this robot

    def close(self) -> None:
        if self.simulated:
            self.tracker.simulate(self.camera, False)

    def tick(self) -> None:
        """A simulated camera robot walks one step, once the floor plan is known."""
        if not self.simulated:
            return
        if self.walker is None and self.tracker.venue is not None:
            floor = sim.Floor(self.tracker.venue)
            try:
                x, y = floor.random_point(self.rng)
            except sim.Unreachable:
                return
            self.walker = sim.SimRobot(self.camera, floor, x, y, lambda answer: self.tracker.record(answer, self.tracker.clock()),
                                       frozen=lambda: False, clock=self.clock, rng=self.rng)
        if self.walker:
            self.walker.tick()

    def describe(self) -> dict:
        problem = self.problem()
        return {"link": "lost" if problem else "ok", "problem": problem}
