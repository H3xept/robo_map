"""A robot that carries a camera and takes no command from the station: a [[robot]] of station.toml.

The position of the robot is the position of its camera. The station has no other link to this robot, so its link
is its camera: the link is ok while the locator of the camera answers for new pictures.
"""
from robomap.station import settings
from robomap.station.tracker import Tracker

SILENT_MS = 5_000     # the link is lost after this time without an answer for a picture of the camera


class CameraRobot:
    kind = "camera"
    can: list[str] = []                           # the station reads only

    def __init__(self, config: settings.Robot, tracker: Tracker):
        self.name, self.camera, self.tracker = config.name, config.camera, tracker

    def problem(self) -> str | None:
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
        pass

    def tick(self) -> None:
        pass

    def describe(self) -> dict:
        problem = self.problem()
        return {"link": "lost" if problem else "ok", "problem": problem}
