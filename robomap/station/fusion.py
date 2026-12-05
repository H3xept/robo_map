"""IMU fusion: one path per camera from its camera fixes and the motion sensor (IMU) of its board.

The camera gives a fix about once per second, about one second late, and now and then a wrong one. The IMU of the
board (devices/maixcam_snapshot.py, header X-Motion) gives 10 samples per second: the turn about the vertical (yaw)
and how much the board shakes. An extended Kalman filter joins both:

  state     x and y (plan metres), heading, speed along the heading (m/s), and the bias of the gyroscope (its turn
            rate when the board does not turn)
  predict   each IMU sample turns the heading by its yaw less the bias, and moves the position along the heading at
            the speed
  still     a sample with almost no shake and almost no turn says that the body stands: the speed is 0, and the
            gyroscope reads its bias
  fix       a camera fix corrects x, y and the heading. The filter refuses a fix that is further from the path than
            its uncertainty allows (Mahalanobis distance, 99.9 %): a false match of the locator. After 3 refused fixes
            in a row, the path starts again at the newest fix: then the path was wrong, not the camera.

A fix comes about 1 s after its picture, and the IMU samples of that second came already. The filter keeps the
samples and states of the last 10 s. It goes back to the state at the time of the picture, takes the fix, and runs
the later samples again. So each fix rewrites the path from the time of its picture on.

The path ends 5 s after the last fix that the filter took, because the speed of a body without a fix is a guess. A
camera without IMU samples has no fused path. The noise values below are first guesses, not tuned on a recorded walk.

Python standard library only. Times are station milliseconds.
"""
import math
from typing import NamedTuple

HISTORY_MS = 10_000          # samples and states kept for a late fix
COAST_MS = 5_000             # the path ends this long after the last fix that the filter took
REFUSALS_TO_RESTART = 3      # refused fixes in a row after which the path starts again at the newest fix
GATE = {2: 13.8, 3: 16.3}    # chi-square at 99.9 % for 2 and 3 measured values: a fix further away is refused

FIX_XY_M = 0.35              # standard deviation of a camera fix: position
FIX_HEADING_RAD = math.radians(8.0)                 # and heading
GYRO_NOISE = math.radians(1.0)                      # heading noise with the gyroscope, rad per √s
BLIND_NOISE = math.radians(30.0)                    # heading noise without an IMU sample, rad per √s
SPEED_NOISE = 0.6            # change of the speed, m/s per √s
SLIP_NOISE = 0.1             # sideways motion that the model does not have, m per √s
BIAS_NOISE = math.radians(0.05)                     # drift of the gyroscope bias, rad/s per √s
START_SPEED = 1.0            # standard deviation of the speed at the start of a path, m/s
START_BIAS = math.radians(2.0)                      # and of the bias of a gyroscope that the filter has not seen yet
STILL_SHAKE = 0.05           # m/s²: a sample with less shake, and a turn rate below STILL_TURN, is a body that stands
STILL_TURN = math.radians(3.0)                      # rad/s, after the bias
STILL_SPEED = 0.05           # standard deviation of the speed 0 of a body that stands, m/s
STILL_BIAS = math.radians(2.0)                      # standard deviation of one still sample as a reading of the bias

X, Y, HEADING, SPEED, BIAS = range(5)


class Correction(NamedTuple):
    """What a fix changed. `start`: the path from this time on is `points`; None when the fix changed nothing.
    `refused`: the filter refused the fix."""
    start: int | None
    points: list[dict]
    refused: bool


class Entry:
    """One time of the path: an IMU sample, or the time of a fix (shake None), and the state after it."""
    __slots__ = ("t", "yaw", "shake", "state", "cov")

    def __init__(self, t: int, yaw: float, shake: float | None, state: list | None = None, cov: list | None = None):
        self.t, self.yaw, self.shake, self.state, self.cov = t, yaw, shake, state, cov


class Fusion:
    """The fused path of one camera. The tracker calls motion() for each batch of IMU samples, and fix() for each
    camera fix."""

    def __init__(self):
        self.history: list[Entry] = []       # oldest first; at most HISTORY_MS, and at least the newest entry
        self.bias = (0.0, START_BIAS ** 2)   # the newest bias estimate and its variance; a new path keeps it
        self.fixed_at: int | None = None     # the time of the last fix that the filter took
        self.last_fix: int | None = None     # the time of the last fix that came
        self.refusals = 0                    # refused fixes in a row

    def motion(self, samples: list[tuple[int, float, float]]) -> list[dict]:
        """Take IMU samples (time, yaw_deg, shake), oldest first. Returns the new points of the path."""
        points = []
        for t, yaw, shake in samples:
            if self.history and t <= self.history[-1].t:
                continue                     # a sample that came already
            entry = Entry(t, yaw, shake)
            if self.history:
                self.advance(self.history[-1], entry)
            self.history.append(entry)
            if entry.state:
                points.append(point(entry))
        self.prune()
        return points

    def fix(self, t: int, x: float, y: float, heading_deg: float | None) -> Correction | None:
        """Take a camera fix of the picture at time t. None when the filter cannot use it: no IMU sample yet, or a
        picture older than the last fix or than the kept samples."""
        if not self.history or (self.last_fix is not None and t <= self.last_fix):
            return None
        k = next((i for i in range(len(self.history) - 1, -1, -1) if self.history[i].t <= t), -1)
        base = self.history[k] if k >= 0 else None
        if base is None and self.history[0].state is not None:
            return None                      # the samples of that time are gone
        self.last_fix = t
        index, z, noise = [X, Y], [x, y], [FIX_XY_M ** 2, FIX_XY_M ** 2]
        if heading_deg is not None:
            index, z, noise = index + [HEADING], z + [math.radians(heading_deg)], noise + [FIX_HEADING_RAD ** 2]
        later = self.history[k + 1] if k + 1 < len(self.history) else None
        if base is None:
            yaw = later.yaw
        elif later is None:
            yaw = base.yaw                   # no sample after the picture yet: the turn since the last sample is unknown
        else:
            yaw = base.yaw + (later.yaw - base.yaw) * (t - base.t) / (later.t - base.t)

        taken = None
        if base is not None and base.state is not None:
            state, cov = predict(base.state, base.cov, (t - base.t) / 1000, math.radians(yaw - base.yaw))
            taken = update(state, cov, index, z, noise, GATE[len(index)])
            if taken is None:
                self.refusals += 1
                if self.refusals < REFUSALS_TO_RESTART:
                    return Correction(None, [], True)
        self.refusals = 0
        self.fixed_at = t
        state, cov = taken or self.begin(x, y, heading_deg)
        entries = [Entry(t, yaw, None, state, cov)] + self.history[k + 1:]
        self.history[k + 1:] = entries
        for before, entry in zip(entries, entries[1:]):
            self.advance(before, entry)
        self.prune()
        return Correction(t, [point(entry) for entry in entries if entry.state], False)

    # ---- inside -------------------------------------------------------------------------------------------------

    def begin(self, x: float, y: float, heading_deg: float | None) -> tuple[list, list]:
        """The state of a new path at a fix: standing, with the bias that the filter knows."""
        bias, bias_var = self.bias
        heading, heading_var = (math.radians(heading_deg), FIX_HEADING_RAD ** 2) if heading_deg is not None \
            else (0.0, math.pi ** 2)
        return [x, y, heading, 0.0, bias], diagonal([FIX_XY_M ** 2, FIX_XY_M ** 2, heading_var, START_SPEED ** 2,
                                                     bias_var])

    def advance(self, before: Entry, entry: Entry) -> None:
        """The state after the IMU sample `entry`, from the state of the entry before it."""
        if before.state is None or self.fixed_at is None or entry.t - self.fixed_at > COAST_MS:
            entry.state = entry.cov = None
            return
        seconds = (entry.t - before.t) / 1000
        turn = math.radians(entry.yaw - before.yaw)
        state, cov = predict(before.state, before.cov, seconds, turn)
        if entry.shake is not None and entry.shake < STILL_SHAKE and abs(turn / seconds - state[BIAS]) < STILL_TURN:
            state, cov = update(state, cov, [SPEED, BIAS], [0.0, turn / seconds], [STILL_SPEED ** 2, STILL_BIAS ** 2])
        entry.state, entry.cov = state, cov
        self.bias = (state[BIAS], cov[BIAS][BIAS])

    def prune(self) -> None:
        limit = self.history[-1].t - HISTORY_MS
        drop = next((i for i, entry in enumerate(self.history) if entry.t >= limit), len(self.history) - 1)
        del self.history[:drop]


def point(entry: Entry) -> dict:
    x, y, heading = entry.state[X], entry.state[Y], entry.state[HEADING]
    return {"t": entry.t, "x": round(x, 3), "y": round(y, 3), "heading_deg": round(math.degrees(heading), 1)}


def wrap(angle: float) -> float:
    """An angle in radians, from -pi to pi."""
    return (angle + math.pi) % (2 * math.pi) - math.pi


def diagonal(values: list[float]) -> list[list[float]]:
    return [[value if i == j else 0.0 for j in range(len(values))] for i, value in enumerate(values)]


def inverse(matrix: list[list[float]]) -> list[list[float]]:
    """The inverse of a small matrix that has one (Gauss-Jordan with the largest pivot)."""
    n = len(matrix)
    rows = [row[:] + [float(i == j) for j in range(n)] for i, row in enumerate(matrix)]
    for col in range(n):
        pivot = max(range(col, n), key=lambda r: abs(rows[r][col]))
        rows[col], rows[pivot] = rows[pivot], rows[col]
        top = rows[col][col]
        rows[col] = [value / top for value in rows[col]]
        for r in range(n):
            if r != col and rows[r][col]:
                factor = rows[r][col]
                rows[r] = [value - factor * other for value, other in zip(rows[r], rows[col])]
    return [row[n:] for row in rows]


def predict(state: list, cov: list, seconds: float, turn: float | None) -> tuple[list, list]:
    """The state after `seconds`, when the gyroscope turned by `turn` radians (None: no IMU sample)."""
    x, y, heading, speed, bias = state
    gyro = turn is not None
    change = turn - bias * seconds if gyro else 0.0
    middle = heading + change / 2
    c, s = math.cos(middle), math.sin(middle)
    moved = [x + speed * c * seconds, y + speed * s * seconds, wrap(heading + change), speed, bias]
    jacobian = diagonal([1.0] * 5)
    jacobian[X][HEADING], jacobian[X][SPEED] = -speed * s * seconds, c * seconds
    jacobian[Y][HEADING], jacobian[Y][SPEED] = speed * c * seconds, s * seconds
    if gyro:
        jacobian[X][BIAS] = speed * s * seconds * seconds / 2
        jacobian[Y][BIAS] = -speed * c * seconds * seconds / 2
        jacobian[HEADING][BIAS] = -seconds
    noise = [SLIP_NOISE ** 2, SLIP_NOISE ** 2, (GYRO_NOISE if gyro else BLIND_NOISE) ** 2, SPEED_NOISE ** 2,
             BIAS_NOISE ** 2]
    spread = [[sum(jacobian[i][k] * cov[k][j] for k in range(5)) for j in range(5)] for i in range(5)]
    new = [[sum(spread[i][k] * jacobian[j][k] for k in range(5)) + (noise[i] * seconds if i == j else 0.0)
            for j in range(5)] for i in range(5)]
    return moved, new


def update(state: list, cov: list, index: list[int], measured: list[float], noise: list[float],
           gate: float | None = None) -> tuple[list, list] | None:
    """The state after a measurement of the state values `index`, with variances `noise`. None when the
    measurement is further than `gate` (squared Mahalanobis distance) from the state."""
    m = len(index)
    innovation = [measured[i] - state[k] for i, k in enumerate(index)]
    innovation = [wrap(value) if k == HEADING else value for value, k in zip(innovation, index)]
    spread = inverse([[cov[a][b] + (noise[i] if i == j else 0.0) for j, b in enumerate(index)]
                      for i, a in enumerate(index)])
    if gate is not None:
        distance = sum(innovation[i] * spread[i][j] * innovation[j] for i in range(m) for j in range(m))
        if distance > gate:
            return None
    gain = [[sum(cov[r][index[k]] * spread[k][j] for k in range(m)) for j in range(m)] for r in range(5)]
    new_state = [state[r] + sum(gain[r][j] * innovation[j] for j in range(m)) for r in range(5)]
    new_state[HEADING] = wrap(new_state[HEADING])
    new = [[cov[r][c] - sum(gain[r][j] * cov[index[j]][c] for j in range(m)) for c in range(5)] for r in range(5)]
    return new_state, [[(new[r][c] + new[c][r]) / 2 for c in range(5)] for r in range(5)]
