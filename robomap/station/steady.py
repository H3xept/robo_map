"""Steady positions: one filtered position per camera from its camera fixes, for every camera.

The locator answers each picture alone. Most fixes of a camera that stands lie within 0.3 m of each other, but now
and then one fix lies 2 to 10 m away and the next fix is back: the pose of a few false matches. Measured on the live
maixcam on 2026-12-06: 71 fixes in 90 s, and 14 steps of more than 1.5 m from one fix to the next.

A Kalman filter with a constant speed takes each fix:

  state     x, y (plan metres) and the speed along x and y (m/s). x and y do not change each other in this model,
            so the filter runs one position and one speed per axis.
  predict   the position moves at the speed; the speed changes by ACCEL_NOISE.
  fix       a fix moves the position to the fix, the more so the more inliers the fix has. The filter refuses a fix
            that is further from the prediction than its uncertainty allows (Mahalanobis distance, 99.9 %).
  restart   two refused fixes in a row that lie within AGREE_M of each other start the filter again at the newer one:
            then the camera really moved. A fix more than GAP_MS after the last taken fix also starts again.

The heading of a taken fix is the heading of the locator: its noise is about 1°, and a false pose is refused by its
position.

The noise values are tuned on two recordings: the 90 s of the live maixcam above (the steps of more than 1.5 m fall
from 14 to 5), and a walk of 10 minutes (data/sessions/20261205-061142), where the filter refuses 1 fix of 471 and the
steady path stays within 0.1 m of the fixes on average.

Python standard library only. Times are station milliseconds.
"""
import math
from typing import NamedTuple

GATE = 13.8            # chi-square at 99.9 % for 2 measured values: a fix further away is refused
FIX_M = 0.25           # standard deviation of a fix with REFERENCE_INLIERS inliers, metres
REFERENCE_INLIERS = 100  # a fix with n inliers has the standard deviation FIX_M * sqrt(REFERENCE_INLIERS / n)
ACCEL_NOISE = 0.25     # change of the speed, m/s² (white acceleration)
START_SPEED = 1.0      # standard deviation of the speed when the filter starts, m/s
AGREE_M = 1.0          # two refused fixes in a row this close to each other start the filter again
GAP_MS = 5_000         # a fix this long after the last taken fix starts the filter again


class Steady(NamedTuple):
    """What the filter made of one fix. `refused`: the fix did not fit; x, y and heading_deg are then those of the
    last taken fix."""
    x: float
    y: float
    heading_deg: float | None
    refused: bool


class Axis:
    """Position p and speed v on one axis, with their covariance [[pp, pv], [pv, vv]]."""
    __slots__ = ("p", "v", "pp", "pv", "vv")

    def __init__(self, p: float, variance: float):
        self.p, self.v, self.pp, self.pv, self.vv = p, 0.0, variance, 0.0, START_SPEED ** 2

    def predicted(self, seconds: float) -> tuple[float, float, float, float, float]:
        """The state after `seconds`: p, v, pp, pv, vv."""
        t, q = seconds, ACCEL_NOISE ** 2
        pp = self.pp + 2 * t * self.pv + t * t * self.vv + q * t ** 3 / 3
        pv = self.pv + t * self.vv + q * t * t / 2
        return self.p + t * self.v, self.v, pp, pv, self.vv + q * t


class SteadyFilter:
    """The steady position of one camera. The tracker calls fix() for each camera fix, in the order of the pictures."""

    def __init__(self):
        self.axes: tuple[Axis, Axis] | None = None
        self.t: int | None = None                       # time of the picture of the last taken fix
        self.heading: float | None = None
        self.refused: tuple[float, float] | None = None  # the last fix, when the filter refused it

    def fix(self, t: int, x: float, y: float, heading_deg: float | None, inliers: int) -> Steady:
        variance = FIX_M ** 2 * REFERENCE_INLIERS / max(inliers, 1)
        if self.axes is None or t - self.t > GAP_MS:
            return self.start(t, x, y, heading_deg, variance)
        if t <= self.t:                                  # a picture older than the last taken fix: nothing to learn
            return Steady(self.axes[0].p, self.axes[1].p, self.heading, True)
        seconds = (t - self.t) / 1000
        predicted = [axis.predicted(seconds) for axis in self.axes]
        distance = sum((z - p) ** 2 / (pp + variance) for z, (p, _, pp, _, _) in zip((x, y), predicted))
        if distance > GATE:
            if self.refused is not None and math.dist(self.refused, (x, y)) <= AGREE_M:
                return self.start(t, x, y, heading_deg, variance)
            self.refused = (x, y)
            return Steady(self.axes[0].p, self.axes[1].p, self.heading, True)
        for axis, z, (p, v, pp, pv, vv) in zip(self.axes, (x, y), predicted):
            spread = pp + variance
            gain_p, gain_v = pp / spread, pv / spread
            innovation = z - p
            axis.p, axis.v = p + gain_p * innovation, v + gain_v * innovation
            axis.pp, axis.pv, axis.vv = (1 - gain_p) * pp, (1 - gain_p) * pv, vv - gain_v * pv
        self.t, self.heading, self.refused = t, heading_deg, None
        return Steady(self.axes[0].p, self.axes[1].p, heading_deg, False)

    def start(self, t: int, x: float, y: float, heading_deg: float | None, variance: float) -> Steady:
        self.axes = (Axis(x, variance), Axis(y, variance))
        self.t, self.heading, self.refused = t, heading_deg, None
        return Steady(x, y, heading_deg, False)
