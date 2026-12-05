"""Fuses the IMU of a worn MaixCAM2 with the positions from its pictures: one Kalman filter per camera.

The picture positions come about once per second. Most are good to some centimetres, but a false match can put a
position metres away, and a picture without enough features gives no position at all. The board counts the steps of
its wearer and sums the turn rate around gravity (robomap/devices/maixcam_snapshot.py). Each snapshot carries the
totals since the app started, at its frame, in the header X-Odometry:

  run,steps,yaw_deg,sx,sy
  run       a name for one start of the app (1 to 16 letters and digits); a new run starts every total at 0
  steps     the steps so far
  yaw_deg   the turn of the board around gravity so far, counter-clockwise seen from above; it does not wrap
  sx, sy    the sum of one unit vector per step, towards yaw_deg at that step: the walked path in steps, board axes

The filter keeps five numbers: the position x, y of the wearer (plan metres), the angle from the board axes to the
plan axes (heading = angle + yaw_deg), the step length, and the gyroscope bias around gravity. Between two pictures
the wearer moves by step length x (sx, sy change), turned by the angle. A picture fix then corrects the position and
the angle; the filter learns the step length and the bias from the fixes that follow.

So the filter:
  - smooths the positions of pictures with few inliers, and the heading;
  - refuses a picture fix that lies too far from where the steps put the wearer (a false match); three refused fixes
    in a row that agree with each other and with the steps between them start the filter again from them;
  - gives a position from the steps alone for a picture without a fix, for up to 10 s after the last fix.

The station uses the standard library only, so the matrices are lists.
"""
import math
from typing import NamedTuple

STEP_M = 0.7                # the step length at the start; the filter learns the step length of the wearer
STEP_SD_M = 0.15            # how sure that start value is (1 standard deviation)
STEP_RANGE_M = (0.3, 1.1)   # a learned step length stays in this range
STEP_NOISE_M = 0.15         # position noise per step: steps differ in length and direction
DRIFT_M = 0.3               # position noise per square root second: motion without counted steps (shuffles, turns)
TURN_NOISE_DEG = 0.5        # heading noise per square root second
BIAS_SD_DEG = 3.0           # gyroscope bias at the start, degrees per second (1 standard deviation)
BIAS_NOISE_DEG = 0.05       # bias change per square root second
HEADING_SD_DEG = 5.0        # noise of the heading of a picture fix
GATE = 13.8                 # chi-square, 2 degrees of freedom, 99.9 %: a picture fix further away is refused
HEADING_GATE = 10.8         # chi-square, 1 degree of freedom, 99.9 %: the heading of a fix is not used
REJOIN = 3                  # this many refused fixes in a row that agree start the filter again from the newest
REJOIN_M = 1.5              # refused fixes agree when the steps between them explain them within this distance
DEAD_RECKONING_MS = 10_000  # after the last picture fix, the steps alone give a position this long,
DEAD_RECKONING_SD_M = 1.5   # and while the position is this sure (1 standard deviation)
FORGET_MS = 30_000          # after this long without a picture fix, the next fix starts the filter again
RUN = set("abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789")


class Odometry(NamedTuple):
    """The X-Odometry header of one snapshot."""
    run: str
    steps: int
    yaw_deg: float
    sx: float
    sy: float


def odometry_of(text: str) -> Odometry:
    """The odometry of an X-Odometry header. ValueError says what is wrong."""
    parts = text.split(",")
    try:
        if len(parts) != 5 or not 1 <= len(parts[0]) <= 16 or not set(parts[0]) <= RUN:
            raise ValueError
        odometry = Odometry(parts[0], int(parts[1]), *(float(part) for part in parts[2:]))
    except ValueError:
        raise ValueError(f"X-Odometry must be run,steps,yaw_deg,sx,sy, not {text!r}") from None
    if odometry.steps < 0 or not all(map(math.isfinite, odometry[2:])) \
            or math.hypot(odometry.sx, odometry.sy) > odometry.steps + 0.01:
        raise ValueError(f"X-Odometry: steps must be 0 or more, and (sx, sy) at most `steps` long, not {text!r}")
    return odometry


def fix_sd_m(inliers: int) -> float:
    """The noise of a picture position (1 standard deviation, metres). Measured on walk B: positions with fewer than
    60 inliers scatter by up to 0.8 m, positions with more than 120 by some centimetres."""
    return 0.15 + 12 / max(inliers, 1)


def wrap(angle: float) -> float:
    """An angle in radians, from -pi to pi."""
    return (angle + math.pi) % (2 * math.pi) - math.pi


class Fusion:
    """The filter of one camera. The link of the camera calls fuse() with each answer of its locator, in order."""

    def __init__(self):
        self.state: list[float] | None = None    # x, y, angle (rad), step length (m), gyroscope bias (rad/s)
        self.cov: list[list[float]] = []
        self.odometry: Odometry | None = None    # at the picture of the state
        self.taken = 0                           # time of that picture, station milliseconds
        self.last_fix = 0                        # time of the picture of the last fix that the filter used
        self.refused: list[tuple[dict, Odometry]] = []   # picture fixes refused in a row
        self.step_m = STEP_M                     # learned; a new start of the filter keeps it

    def fuse(self, answer: dict, taken: int, odometry: Odometry | None) -> dict:
        """The answer with the fused pose. `taken` is the time of its picture, `odometry` the X-Odometry of its
        snapshot. Without odometry the answer stays as the locator gave it."""
        if odometry is None:
            self.state = None
            return answer
        answer["odometry"] = list(odometry)
        seen = {key: answer.get(key) for key in ("fix", "x", "y", "heading_deg")}
        if self.state is not None and self.odometry.run == odometry.run and taken - self.last_fix <= FORGET_MS:
            self.predict(odometry, taken)
        else:
            self.state, self.refused = None, []
        note = None
        if seen["fix"]:
            if self.state is None:
                self.start(seen, answer["inliers"], odometry)
            else:
                note = self.correct(seen, answer["inliers"], odometry)
            if note is None:
                self.last_fix = taken
        if self.state is None:
            return answer
        self.odometry, self.taken = odometry, taken
        self.step_m = self.state[3]
        used = seen["fix"] and note is None
        sd = self.sd_m()
        if note:
            answer["refused_fix"] = note
        if not used and (taken - self.last_fix > DEAD_RECKONING_MS or sd > DEAD_RECKONING_SD_M):
            if note:                    # the filter refused the fix and cannot give a position: no fix
                answer["fix"] = False
            return answer
        heading = math.degrees(wrap(self.state[2] + math.radians(odometry.yaw_deg)))
        answer.update(fix=True, x=round(self.state[0], 3), y=round(self.state[1], 3), heading_deg=round(heading, 1),
                      source="fused" if used else "imu", sigma_m=round(sd, 2), step_m=round(self.state[3], 2),
                      visual=seen)
        return answer

    # ---- the filter ---------------------------------------------------------------------------------------------

    def start(self, seen: dict, inliers: int, odometry: Odometry) -> None:
        sd, angle = fix_sd_m(inliers), math.radians(seen["heading_deg"] - odometry.yaw_deg)
        self.state = [seen["x"], seen["y"], wrap(angle), self.step_m, 0.0]
        variances = [sd * sd, sd * sd, math.radians(HEADING_SD_DEG) ** 2, STEP_SD_M ** 2,
                     math.radians(BIAS_SD_DEG) ** 2]
        self.cov = [[variances[i] if i == j else 0.0 for j in range(5)] for i in range(5)]
        self.refused = []

    def predict(self, odometry: Odometry, taken: int) -> None:
        """Move the state from its picture to the picture of `odometry`."""
        dt = max(0, taken - self.taken) / 1000
        steps = max(0, odometry.steps - self.odometry.steps)
        x, y, angle, step, bias = self.state
        ux, uy = self.walked(angle, odometry)
        # the yaw of the board grows by the bias each second, so the angle from the board to the plan shrinks by it
        self.state = [x + step * ux, y + step * uy, wrap(angle - bias * dt), step, bias]
        jacobian = [[1.0, 0.0, -step * uy, ux, 0.0],
                    [0.0, 1.0, step * ux, uy, 0.0],
                    [0.0, 0.0, 1.0, 0.0, -dt],
                    [0.0, 0.0, 0.0, 1.0, 0.0],
                    [0.0, 0.0, 0.0, 0.0, 1.0]]
        moved = STEP_NOISE_M ** 2 * steps + DRIFT_M ** 2 * dt
        noise = [moved, moved, math.radians(TURN_NOISE_DEG) ** 2 * dt, 0.0, math.radians(BIAS_NOISE_DEG) ** 2 * dt]
        cov = multiply(multiply(jacobian, self.cov), transpose(jacobian))
        for i in range(5):
            cov[i][i] += noise[i]
        self.cov = cov

    def walked(self, angle: float, odometry: Odometry, since: Odometry | None = None) -> tuple[float, float]:
        """The steps from `since` (default: the state) to `odometry`, in plan axes, in steps."""
        since = since or self.odometry
        dx, dy = odometry.sx - since.sx, odometry.sy - since.sy
        return math.cos(angle) * dx - math.sin(angle) * dy, math.sin(angle) * dx + math.cos(angle) * dy

    def correct(self, seen: dict, inliers: int, odometry: Odometry) -> str | None:
        """Use a picture fix. A text says why the filter refused it."""
        variance = fix_sd_m(inliers) ** 2
        rx, ry = seen["x"] - self.state[0], seen["y"] - self.state[1]
        a, b, d = self.cov[0][0] + variance, self.cov[0][1], self.cov[1][1] + variance
        distance = (d * rx * rx - 2 * b * rx * ry + a * ry * ry) / (a * d - b * b)     # Mahalanobis, squared
        if distance > GATE:
            self.refused.append((seen, odometry))
            if not self.rejoin():
                return (f"the picture fix lies {math.hypot(rx, ry):.1f} m from where the steps put the wearer "
                        f"(±{self.sd_m():.1f} m)")
            seen, odometry = self.refused[-1]
            self.start(seen, inliers, odometry)
            return None
        self.refused = []
        self.update(0, rx, variance)
        self.update(1, seen["y"] - self.state[1], variance)
        turn = wrap(math.radians(seen["heading_deg"] - odometry.yaw_deg) - self.state[2])
        heading_variance = math.radians(HEADING_SD_DEG) ** 2
        if turn * turn / (self.cov[2][2] + heading_variance) <= HEADING_GATE:
            self.update(2, turn, heading_variance)
            self.state[2] = wrap(self.state[2])
        self.state[3] = min(max(self.state[3], STEP_RANGE_M[0]), STEP_RANGE_M[1])
        return None

    def rejoin(self) -> bool:
        """True when the last REJOIN refused fixes agree with each other: each one where the one before it and the
        steps between them put the wearer. Then the filter was wrong, not the pictures."""
        if len(self.refused) < REJOIN:
            return False
        recent = self.refused[-REJOIN:]
        for (before, then), (after, now) in zip(recent, recent[1:]):
            ux, uy = self.walked(math.radians(before["heading_deg"] - then.yaw_deg), now, then)
            if math.hypot(before["x"] + self.state[3] * ux - after["x"],
                          before["y"] + self.state[3] * uy - after["y"]) > REJOIN_M:
                return False
        return True

    def update(self, index: int, residual: float, variance: float) -> None:
        """A Kalman update with one measurement of state number `index`."""
        total = self.cov[index][index] + variance
        gain = [self.cov[i][index] / total for i in range(5)]
        row = self.cov[index][:]
        for i in range(5):
            self.state[i] += gain[i] * residual
            for j in range(5):
                self.cov[i][j] -= gain[i] * row[j]
        for i in range(5):              # keep the covariance symmetric against rounding
            for j in range(i):
                self.cov[i][j] = self.cov[j][i] = (self.cov[i][j] + self.cov[j][i]) / 2

    def sd_m(self) -> float:
        """The position uncertainty: 1 standard deviation along its worst direction, metres."""
        a, b, d = self.cov[0][0], self.cov[0][1], self.cov[1][1]
        return math.sqrt((a + d) / 2 + math.sqrt(((a - d) / 2) ** 2 + b * b))


def multiply(a: list[list[float]], b: list[list[float]]) -> list[list[float]]:
    return [[sum(a[i][k] * b[k][j] for k in range(len(b))) for j in range(len(b[0]))] for i in range(len(a))]


def transpose(a: list[list[float]]) -> list[list[float]]:
    return [list(row) for row in zip(*a)]
