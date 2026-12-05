"""Graphs of functions y = f(x) that the robot arm draws in the air with the tip of its gripper.

The OpenClaw agent turns what the person says ("x squared from minus two to two") into a formula of x ("x**2") and
calls the graph tool (agent_tools.py). This module turns the formula into a path for the arm program:
  1. formula() reads the formula. It knows numbers, x, pi, e, + - * / ** (also ^ for **) and the functions in
     FUNCTIONS. No other Python runs.
  2. plan() samples y = f(x) on the x range and scales the curve to fill the board: a vertical rectangle in front of
     the arm (Board). x grows to the left of the arm, which is to the right of a person who faces the arm. y grows up.
  3. timed() moves the tip along the curve at TIP_M_S at most, with a soft start and end, and slower in turns.
  4. reach() finds the angles of J1 to J4 for each step, with the gripper level. J5 and J6 stay at 0.
  5. When a joint needs more than SHARE of its speed or acceleration limit in arm_sidecar.py, the whole drawing
     slows down.
The arm program checks the path again (arm_sidecar.traced) before a motor moves, with the same model of the arm.

See a plan without the arm:  python3 -m robomap.station.graph "x**2" -2 2
"""
import argparse
import ast
import math
import operator
import re
from dataclasses import dataclass

from robomap.devices import arm_sidecar as sidecar
from robomap.station import settings

HZ = sidecar.HZ
SAMPLES = 1001                # points of the curve on the x range
TIP_M_S = 0.10                # top speed of the tip along the curve
TIP_M_S2 = 0.25               # top acceleration of the tip, along the curve and in turns
SHARE = 0.5                   # a drawing uses at most this share of the speed and acceleration limits of each joint
MARGIN_DEG = 5.0              # and stays this far inside the angle limits
MAX_S = 30.0                  # the longest drawing, without the way to the board and back
MAX_TEXT = 200
SEED_DEG = (0.0, -65.0, -60.0, -10.0)    # J1 to J4 near the middle of the default board: the first solution starts here
REST = dict.fromkeys(range(1, 8), 0.0)   # the folded rest pose of the arm, radians
IK_STEPS = 50

FUNCTIONS = {"sin": math.sin, "cos": math.cos, "tan": math.tan, "asin": math.asin, "acos": math.acos,
             "atan": math.atan, "sinh": math.sinh, "cosh": math.cosh, "tanh": math.tanh, "exp": math.exp,
             "log": math.log, "ln": math.log, "log10": math.log10, "log2": math.log2, "sqrt": math.sqrt,
             "abs": abs, "floor": math.floor, "ceil": math.ceil}
CONSTANTS = {"pi": math.pi, "e": math.e, "tau": math.tau}
OPERATORS = {ast.Add: operator.add, ast.Sub: operator.sub, ast.Mult: operator.mul, ast.Div: operator.truediv,
             ast.Mod: operator.mod, ast.Pow: operator.pow}
PREFIX = re.compile(r"^\s*(?:y|f\s*\(\s*x\s*\))\s*=(?!=)")     # "y = ..." and "f(x) = ..." are the formula after "="
KNOWN = f"x, numbers, pi, e, + - * / ** and the functions {', '.join(FUNCTIONS)}"
SYMBOLS = str.maketrans({"²": "**2", "³": "**3", "^": "**", "×": "*", "·": "*", "÷": "/", "−": "-", "π": "pi"})


class NoValue(Exception):
    """f(x) has no real value at this x."""


@dataclass(frozen=True)
class Board:
    """The vertical rectangle where the arm draws, in metres, in the frame of the foot of the arm (arm_sidecar.CHAIN)."""
    forward_m: float          # its distance in front of the axis of J1
    up_m: float               # the height of its centre above the foot of the arm
    width_m: float
    height_m: float
    left_m: float = 0.0       # its centre to the left of the axis of J1, for a person who faces the arm

    @classmethod
    def of(cls, config: settings.Arm) -> "Board":
        return cls(config.board_forward_m, config.board_up_m, config.board_width_m, config.board_height_m,
                   config.board_left_m)

    def point(self, u: float, v: float) -> tuple:
        """The point at u (0 = left end for a person who faces the arm, 1 = right end) and v (0 = bottom, 1 = top).
        The left of that person is the right of the arm: y < 0 in the frame of the arm."""
        return self.forward_m, (u - 0.5) * self.width_m - self.left_m, self.up_m + (v - 0.5) * self.height_m


@dataclass
class Drawing:
    function: str             # the formula as the station read it
    label: str                # for people: "y = x**2, x from -2 to 2"
    y_range: tuple
    frames: list              # J1 to J6 in degrees, HZ per second: the "draw" command of the arm program
    seconds: float            # the time of the path, without the way to the board and back
    tip_m_s: float            # the top speed of the tip


def formula(text) -> tuple:
    """The function f(x) of a formula such as "x**2", "y = sin(x)" or "x^3 - x", and the formula as read.
    Raises ValueError with the reason."""
    if not isinstance(text, str) or not text.strip():
        raise ValueError("function must be a formula of x, for example x**2")
    if len(text) > MAX_TEXT:
        raise ValueError(f"the formula is longer than {MAX_TEXT} characters")
    source = PREFIX.sub("", text, count=1).strip().translate(SYMBOLS)    # x^3 - x is x**3 - x, as in mathematics
    try:
        tree = ast.parse(source, mode="eval").body
    except SyntaxError:
        raise ValueError(f"{text!r} is not a formula of x. Write it as Python, for example 3*x**2 - 1, sin(x) "
                         "or exp(-x**2)") from None
    allowed(tree, text)
    return (lambda x: value(tree, x)), source


def allowed(node, text: str) -> None:
    """Raises ValueError when the formula has more than numbers, x, the constants, the operators and the functions."""
    if isinstance(node, ast.Constant) and type(node.value) in (int, float):
        return
    if isinstance(node, ast.Name):
        if node.id != "x" and node.id not in CONSTANTS:
            raise ValueError(f"{text!r} has the unknown name {node.id!r}. A formula may use {KNOWN}")
        return
    if isinstance(node, ast.UnaryOp) and isinstance(node.op, (ast.UAdd, ast.USub)):
        return allowed(node.operand, text)
    if isinstance(node, ast.BinOp) and type(node.op) in OPERATORS:
        allowed(node.left, text)
        return allowed(node.right, text)
    if isinstance(node, ast.Call) and isinstance(node.func, ast.Name) and node.func.id in FUNCTIONS:
        if len(node.args) != 1 or node.keywords:
            raise ValueError(f"{node.func.id} takes one value, as in {node.func.id}(x)")
        return allowed(node.args[0], text)
    raise ValueError(f"{text!r} has {ast.unparse(node)!r}, which is not part of a formula. A formula may use {KNOWN}")


def value(node, x: float) -> float:
    """The value of the checked formula at x. Raises NoValue."""
    try:
        if isinstance(node, ast.Constant):
            result = float(node.value)
        elif isinstance(node, ast.Name):
            result = x if node.id == "x" else CONSTANTS[node.id]
        elif isinstance(node, ast.UnaryOp):
            result = value(node.operand, x) * (-1 if isinstance(node.op, ast.USub) else 1)
        elif isinstance(node, ast.BinOp):
            result = OPERATORS[type(node.op)](value(node.left, x), value(node.right, x))
        else:
            result = FUNCTIONS[node.func.id](value(node.args[0], x))
    except (ArithmeticError, ValueError):     # division by zero, overflow, math domain error
        raise NoValue from None
    if isinstance(result, complex) or not math.isfinite(result):      # (-8) ** (1/3) is complex in Python
        raise NoValue
    return float(result)


def plan(board: Board, function, x_min: float, x_max: float, y_min: float | None = None,
         y_max: float | None = None) -> Drawing:
    """The drawing of y = function(x) on the board for x from x_min to x_max. Without y_min and y_max the curve fills
    the board. Raises ValueError with the reason."""
    f, source = formula(function)
    if not (x_min < x_max and math.isfinite(x_max - x_min)):
        raise ValueError("x_min must be smaller than x_max")
    if (y_min is None) != (y_max is None):
        raise ValueError("give both y_min and y_max, or neither")
    if y_min is not None and not (y_min < y_max and math.isfinite(y_max - y_min)):
        raise ValueError("y_min must be smaller than y_max")
    xs = [x_min + (x_max - x_min) * k / (SAMPLES - 1) for k in range(SAMPLES)]
    ys = []
    for x in xs:
        try:
            ys.append(f(x))
        except NoValue:
            raise ValueError(f"y = {source} has no value at x = {x:.3g}. Choose an x range where it has one") from None
    if y_min is None:
        y_min, y_max = min(ys), max(ys)
        if not math.isfinite(y_max - y_min):
            raise ValueError(f"y = {source} goes from {y_min:.3g} to {y_max:.3g}: too far to draw")
        if y_max - y_min < 1e-9 * max(1.0, abs(y_min)):     # a flat line goes through the middle of the board
            y_min, y_max = y_min - 1, y_max + 1
    else:
        outside = next((x for x, y in zip(xs, ys) if not y_min <= y <= y_max), None)
        if outside is not None:
            raise ValueError(f"y = {source} leaves y {y_min:g} to {y_max:g} at x = {outside:.3g}. Give a wider y range, "
                             "or leave it out")
    points = [board.point((x - x_min) / (x_max - x_min), (y - y_min) / (y_max - y_min)) for x, y in zip(xs, ys)]
    top, push = TIP_M_S, TIP_M_S2
    for _ in range(5):
        tips = timed(points, top, push)
        if (len(tips) - 1) / HZ > MAX_S:
            length = sum(math.dist(a, b) for a, b in zip(points, points[1:]))
            raise ValueError(f"the curve is {length:.1f} m long on the board, and the arm draws it in more than "
                             f"{MAX_S:g} s. Choose a shorter x range")
        frames = [[round(math.degrees(angle), 2) for angle in angles] for angles in path(tips)]
        over = max(load(joint, [math.radians(row[joint - 1]) for row in frames]) for joint in (1, 2, 3, 4))
        if over <= 1:
            label = f"y = {source}, x from {x_min:g} to {x_max:g}"
            return Drawing(source, label, (y_min, y_max), frames, (len(frames) - 1) / HZ, top)
        top, push = top / (over * 1.05), push / (over * 1.05) ** 2      # slower by a factor: speeds / f, accelerations / f²
    raise ValueError(f"y = {source} turns the joints of the arm too fast, even when the arm draws it slowly")


def load(joint: int, column: list) -> float:
    """How much of SHARE of its speed and acceleration limits a joint needs: more than 1 is too much."""
    speed, push = sidecar.extremes(column)
    return max(speed / math.radians(SHARE * sidecar.TOP_DEG_S[joint]),
               math.sqrt(push / math.radians(SHARE * sidecar.TOP_DEG_S2[joint])))


def timed(points: list, top: float, push: float) -> list:
    """The tip, one point per step, along the line through `points`: at most `top` m/s and `push` m/s², along the line
    and in its turns. It starts and ends still."""
    lengths = [math.dist(a, b) for a, b in zip(points, points[1:])]
    speeds = [top] * len(points)
    speeds[0] = speeds[-1] = 0.0
    for i in range(1, len(points) - 1):
        u = [b - a for a, b in zip(points[i - 1], points[i])]
        w = [b - a for a, b in zip(points[i], points[i + 1])]
        cross = math.dist((0, 0, 0), (u[1] * w[2] - u[2] * w[1], u[2] * w[0] - u[0] * w[2], u[0] * w[1] - u[1] * w[0]))
        bend = math.atan2(cross, sum(a * b for a, b in zip(u, w))) / ((lengths[i - 1] + lengths[i]) / 2)
        if bend > 0:
            speeds[i] = min(top, math.sqrt(push / bend))
    for i in range(1, len(points)):
        speeds[i] = min(speeds[i], math.sqrt(speeds[i - 1] ** 2 + 2 * push * lengths[i - 1]))
    for i in range(len(points) - 2, -1, -1):
        speeds[i] = min(speeds[i], math.sqrt(speeds[i + 1] ** 2 + 2 * push * lengths[i]))
    times = [0.0]
    for i, length in enumerate(lengths):
        times.append(times[-1] + 2 * length / (speeds[i] + speeds[i + 1]))
    steps = math.ceil(times[-1] * HZ - 1e-9)
    tips, i = [], 0
    for k in range(steps + 1):
        t = min(k / HZ, times[-1])
        while i < len(lengths) - 1 and times[i + 1] < t:
            i += 1
        share = (t - times[i]) / (times[i + 1] - times[i])
        tips.append(tuple(a + (b - a) * share for a, b in zip(points[i], points[i + 1])))
    return tips


def path(tips: list) -> list:
    """J1 to J6 (radians) for each point of the tip. Raises ValueError when the arm cannot reach a point."""
    angles, rows = [math.radians(value) for value in SEED_DEG], []
    for tip in tips:
        angles = reach(tip, angles)
        rows.append(angles + [0.0, 0.0])
    return rows


def miss(angles: list, tip: tuple) -> list:
    """How far the tip is from `tip` (metres), and how far the gripper points up or down, for J1 to J4."""
    points, direction = sidecar.pose(angles + [0.0, 0.0])
    return [a - b for a, b in zip(points[-1], tip)] + [direction[2]]


def reach(tip: tuple, guess: list) -> list:
    """J1 to J4 (radians) that put the tip at `tip` with the gripper level, J5 and J6 at 0. Newton steps from `guess`.
    Raises ValueError when no solution stays MARGIN_DEG inside the angle limits."""
    angles = list(guess)
    for _ in range(IK_STEPS):
        error = miss(angles, tip)
        if max(map(abs, error)) < 1e-7:
            break
        columns = []
        for j in range(4):
            moved = angles[:]
            moved[j] += 1e-6
            columns.append([(a - b) / 1e-6 for a, b in zip(miss(moved, tip), error)])
        step = solve([[columns[j][i] for j in range(4)] for i in range(4)], [-e for e in error])
        angles = [a + s for a, s in zip(angles, step)]
    else:
        raise ValueError(f"the arm cannot reach {where(tip)}")
    for joint, angle in zip((1, 2, 3, 4), angles):
        low, high = sidecar.LIMITS_DEG[joint]
        if not low + MARGIN_DEG <= math.degrees(angle) <= high - MARGIN_DEG:
            raise ValueError(f"the arm reaches {where(tip)} only with J{joint} at {math.degrees(angle):.0f} degrees, "
                             f"outside {low + MARGIN_DEG:g} to {high - MARGIN_DEG:g}")
    return angles


def where(tip: tuple) -> str:
    return f"the point {tip[0] * 100:.0f} cm to the front, {tip[1] * 100:.0f} cm to the left and {tip[2] * 100:.0f} cm up"


def solve(matrix: list, right: list) -> list:
    """x of matrix · x = right, by Gauss elimination. A singular matrix (the arm stretched out) raises ValueError."""
    n = len(right)
    rows = [row[:] + [right[i]] for i, row in enumerate(matrix)]
    for c in range(n):
        pivot = max(range(c, n), key=lambda r: abs(rows[r][c]))
        if abs(rows[pivot][c]) < 1e-12:
            raise ValueError("the arm cannot reach the board: it would be stretched out")
        rows[c], rows[pivot] = rows[pivot], rows[c]
        for r in range(n):
            if r != c:
                factor = rows[r][c] / rows[c][c]
                rows[r] = [a - factor * b for a, b in zip(rows[r], rows[c])]
    return [rows[i][n] / rows[i][i] for i in range(n)]


def check_board(board: Board) -> None:
    """Raises ValueError when the arm cannot reach each corner and the centre of the board with the gripper level, or
    when the arm would come lower than arm_sidecar.FLOOR_M there."""
    if board.width_m <= 0 or board.height_m <= 0:
        raise ValueError("the width and the height of the board must be more than 0")
    seed = [math.radians(value) for value in SEED_DEG]
    for u, v in ((0.5, 0.5), (0, 0), (0, 1), (1, 0), (1, 1)):
        angles = reach(board.point(u, v), seed)
        low = min(point[2] for point in sidecar.pose(angles + [0.0, 0.0])[0][2:])
        if low < sidecar.FLOOR_M:
            raise ValueError(f"at {where(board.point(u, v))} the arm comes to {low * 100:.0f} cm above its foot; "
                             f"the arm program keeps it {sidecar.FLOOR_M * 100:g} cm above")


def main() -> None:
    parser = argparse.ArgumentParser(description="Plan the graph of y = f(x) that the robot arm draws, without the arm. "
                                                 "The board is the one of [arm] in station.toml.")
    parser.add_argument("function", help='a formula of x, for example "x**2"')
    parser.add_argument("x_min", type=float)
    parser.add_argument("x_max", type=float)
    parser.add_argument("--y-range", type=float, nargs=2, metavar=("Y_MIN", "Y_MAX"))
    args = parser.parse_args()
    try:
        board = Board.of(settings.load(None).arm or settings.Arm(host=""))
        check_board(board)
        drawing = plan(board, args.function, args.x_min, args.x_max, *(args.y_range or (None, None)))
        _, whole = sidecar.traced(REST, {"hz": HZ, "frames": drawing.frames})
    except (ValueError, sidecar.Refusal, settings.SettingsError) as error:
        parser.exit(1, f"{error}\n")
    low, high = drawing.y_range
    print(f"{drawing.label}, y from {low:.3g} to {high:.3g}")
    print(f"The path takes {drawing.seconds:.1f} s, with the tip at {drawing.tip_m_s * 100:.0f} cm/s at most. "
          f"From the rest pose and back: {len(whole) / HZ:.1f} s.")
    print("joint   from    to  top deg/s (limit)  top deg/s² (limit)")
    for joint in sidecar.JOINTS:
        column = [row[joint - 1] for row in drawing.frames]
        speed, push = sidecar.extremes([math.radians(angle) for angle in column])
        print(f"J{joint}    {min(column):5.0f} {max(column):5.0f}  {math.degrees(speed):9.0f} ({sidecar.TOP_DEG_S[joint]:4.0f})"
              f"  {math.degrees(push):10.0f} ({sidecar.TOP_DEG_S2[joint]:4.0f})")


if __name__ == "__main__":
    main()
