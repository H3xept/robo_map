"""Simulated robots: dots that walk on the floor plan like a robot, for a station without a walking robot.

A person adds one on the dashboard. The robot walks from one random point of the free floor to the next. It
takes two commands: goto (one setpoint) and follow (a trajectory: points in order). It finds its way around the
walls of the floor plan on a grid. After a command, it stands still HOLD_S seconds, then walks at random again.

The robot gives its position to the tracker as an answer with "source": "sim", under its own name. So the map,
the trail, the 3D view and the agent see it as they see the position of a camera.
"""
import heapq
import math
import random
from array import array
from collections import deque

CELL_M = 0.15            # the grid of the free floor
RADIUS_M = 0.2           # a cell this near to a wall is not free: the robot keeps this distance
SNAP_M = 1.5             # a target inside a wall moves to the nearest free floor within this distance
SPEED_M_S = 0.7
TURN_DEG_S = 120.0
FACE_DEG = 30.0          # the robot turns on the spot until it faces its next point within this angle
HOLD_S = 15.0            # after a task, the robot stands still this long, then walks at random again
PAUSE_S = (1.0, 4.0)     # the pause between two random walks
WANDER_M = (3.0, 15.0)   # the straight distance of one random walk
PUBLISH_S = 0.25         # the position goes to the tracker this often while the robot moves
STILL_PUBLISH_S = 1.0    # and this often while it stands still, so that the position never gets old
MAX_SIMS = 6
MAX_POINTS = 20          # points of one trajectory


class Unreachable(Exception):
    """The robot cannot get to a point. The text says why."""


def wrap(degrees: float) -> float:
    return (degrees + 180) % 360 - 180


class Floor:
    """The free floor of the venue on a grid: no wall within `radius` metres. Cells that connect form one part; a
    robot reaches every cell of its own part and no cell of another part."""

    def __init__(self, venue: dict, radius: float = RADIUS_M):
        self.x0, self.y0, x1, y1 = venue["bounds"]
        self.x1, self.y1 = x1, y1
        self.nx = max(1, math.ceil((x1 - self.x0) / CELL_M))
        self.ny = max(1, math.ceil((y1 - self.y0) / CELL_M))
        self.blocked = bytearray(self.nx * self.ny)
        reach = math.ceil(radius / CELL_M)
        around = [(di, dj) for di in range(-reach, reach + 1) for dj in range(-reach, reach + 1)
                  if (di * di + dj * dj) * CELL_M * CELL_M <= radius * radius]
        hit = set()
        for ax, ay, bx, by in venue["walls"]:
            steps = max(1, math.ceil(math.hypot(bx - ax, by - ay) / (CELL_M / 2)))
            for k in range(steps + 1):
                hit.add(self.grid(ax + (bx - ax) * k / steps, ay + (by - ay) * k / steps))
        for i, j in hit:
            for di, dj in around:
                if 0 <= i + di < self.nx and 0 <= j + dj < self.ny:
                    self.blocked[(j + dj) * self.nx + i + di] = 1
        self.part = self.parts()
        sizes: dict[int, int] = {}
        for label in self.part:
            if label >= 0:
                sizes[label] = sizes.get(label, 0) + 1
        self.largest = max(sizes, key=sizes.get) if sizes else -1
        span = math.ceil(SNAP_M / CELL_M)
        self.snaps = sorted(((di, dj) for di in range(-span, span + 1) for dj in range(-span, span + 1)
                             if (di * di + dj * dj) * CELL_M * CELL_M <= SNAP_M * SNAP_M),
                            key=lambda d: d[0] * d[0] + d[1] * d[1])

    # ---- cells --------------------------------------------------------------------------------------------------

    def grid(self, x: float, y: float) -> tuple[int, int]:
        return math.floor((x - self.x0) / CELL_M), math.floor((y - self.y0) / CELL_M)

    def cell(self, x: float, y: float) -> int | None:
        """The cell of a point, or None outside the floor plan."""
        i, j = self.grid(x, y)
        return j * self.nx + i if 0 <= i < self.nx and 0 <= j < self.ny else None

    def centre(self, cell: int) -> tuple[float, float]:
        return self.x0 + (cell % self.nx + 0.5) * CELL_M, self.y0 + (cell // self.nx + 0.5) * CELL_M

    def free(self, cell: int | None) -> bool:
        return cell is not None and not self.blocked[cell]

    def parts(self) -> array:
        part = array("i", [-1]) * (self.nx * self.ny)
        label = 0
        for seed in range(len(part)):
            if self.blocked[seed] or part[seed] >= 0:
                continue
            part[seed] = label
            todo = deque([seed])
            while todo:
                cell = todo.popleft()
                for near in self.neighbours4(cell):
                    if not self.blocked[near] and part[near] < 0:
                        part[near] = label
                        todo.append(near)
            label += 1
        return part

    def neighbours4(self, cell: int):
        i, j = cell % self.nx, cell // self.nx
        if i > 0:
            yield cell - 1
        if i < self.nx - 1:
            yield cell + 1
        if j > 0:
            yield cell - self.nx
        if j < self.ny - 1:
            yield cell + self.nx

    def free_near(self, x: float, y: float) -> int | None:
        """The free cell nearest to a point, within SNAP_M; None when there is none."""
        i, j = self.grid(x, y)
        for di, dj in self.snaps:
            a, b = i + di, j + dj
            if 0 <= a < self.nx and 0 <= b < self.ny and not self.blocked[b * self.nx + a]:
                return b * self.nx + a
        return None

    def visible(self, a: tuple[float, float], b: tuple[float, float]) -> bool:
        """True when the straight line from a to b crosses only free cells."""
        steps = max(1, math.ceil(math.dist(a, b) / (CELL_M / 2)))
        return all(self.free(self.cell(a[0] + (b[0] - a[0]) * k / steps, a[1] + (b[1] - a[1]) * k / steps))
                   for k in range(steps + 1))

    # ---- points to go to ----------------------------------------------------------------------------------------

    def random_point(self, rng: random.Random) -> tuple[float, float]:
        """A random point of the largest part of the free floor: a place to put a new robot."""
        cells = [cell for cell, label in enumerate(self.part) if label == self.largest]
        if not cells:
            raise Unreachable("the floor plan has no free floor")
        return self.centre(rng.choice(cells))

    def random_goal(self, x: float, y: float, rng: random.Random) -> tuple[float, float] | None:
        """A random point that the robot at x, y can reach, WANDER_M away if the robot's part is that large."""
        start = self.free_near(x, y)
        if start is None:
            return None
        label, best = self.part[start], None
        for _ in range(60):
            cell = rng.randrange(len(self.part))
            if self.part[cell] != label:
                continue
            best = self.centre(cell)
            if WANDER_M[0] <= math.dist(best, (x, y)) <= WANDER_M[1]:
                break
        return best

    def route(self, start: tuple[float, float], goal: tuple[float, float]) -> list[tuple[float, float]]:
        """The points from start to goal around the walls, without start. The last point is the goal itself, or
        the nearest free floor when the goal lies in a wall. Raises Unreachable."""
        if not (self.x0 <= goal[0] <= self.x1 and self.y0 <= goal[1] <= self.y1):
            raise Unreachable(f"it is outside the floor plan (x {self.x0:.1f} to {self.x1:.1f}, "
                              f"y {self.y0:.1f} to {self.y1:.1f})")
        last = self.cell(*goal)
        target = last if self.free(last) else self.free_near(*goal)
        if target is None:
            raise Unreachable(f"it is inside a wall, and no free floor is within {SNAP_M:g} m")
        begin = self.cell(*start)
        if not self.free(begin):
            begin = self.free_near(*start)
            if begin is None:
                raise Unreachable("the robot stands inside a wall")
        if self.part[begin] != self.part[target]:
            raise Unreachable("walls close it off from the robot")
        cells = self.search(begin, target)
        points = [start, *(self.centre(cell) for cell in cells[1:-1]), goal if target == last else self.centre(target)]
        if begin != self.cell(*start):                      # out of the wall first, the straight way
            points.insert(1, self.centre(begin))
        return self.shortcut(points)

    def search(self, begin: int, target: int) -> list[int]:
        """A* on the grid, 8 neighbours, no corner cut. Both cells lie in the same part, so a path exists."""
        nx, blocked = self.nx, self.blocked
        ti, tj = target % nx, target // nx
        cost = {begin: 0.0}
        came = {begin: -1}
        todo = [(0.0, begin)]
        diagonal = math.sqrt(2)
        while todo:
            _, cell = heapq.heappop(todo)
            if cell == target:
                break
            i, j = cell % nx, cell // nx
            here = cost[cell]
            for di, dj in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)):
                a, b = i + di, j + dj
                if not (0 <= a < nx and 0 <= b < self.ny):
                    continue
                near = b * nx + a
                if blocked[near] or (di and dj and (blocked[j * nx + a] or blocked[b * nx + i])):
                    continue
                step = here + (diagonal if di and dj else 1.0)
                if step < cost.get(near, math.inf):
                    cost[near], came[near] = step, cell
                    heapq.heappush(todo, (step + math.hypot(a - ti, b - tj), near))
        cells = [target]
        while came[cells[-1]] >= 0:
            cells.append(came[cells[-1]])
        return cells[::-1]

    def shortcut(self, points: list) -> list[tuple[float, float]]:
        """Drop each point that the robot does not need: it goes straight to the farthest point that it sees."""
        kept, here = [], 0
        while here < len(points) - 1:
            far = here + 1
            while far + 1 < len(points) and self.visible(points[here], points[far + 1]):
                far += 1
            kept.append(points[far])
            here = far
        return kept


class SimRobot:
    """A simulated robot. It turns on the spot to face its next point, then walks straight to it."""
    kind = "sim"
    simulated = True
    clearance_m = RADIUS_M                         # a way of this robot stays this far from the walls
    can = ["goto", "follow"]
    problem = None

    def __init__(self, name: str, floor: Floor, x: float, y: float, publish, frozen, clock, rng: random.Random):
        self.name = self.camera = name             # the tracker keeps the position under the name of the robot
        self.floor, self.x, self.y = floor, x, y
        self.heading_deg = rng.uniform(-180, 180)
        self.publish = publish                     # function(answer) that gives one position to the tracker
        self.frozen = frozen                       # function() that is True while STOP is pressed
        self.clock, self.rng = clock, rng
        self.path: list[tuple[float, float]] = []  # the points ahead, in order
        self.mode = "hold"                         # wander (a random walk), task (a command) or hold (stands)
        self.then = clock()
        self.hold_until = self.then + rng.uniform(*PAUSE_S)
        self.published = -math.inf

    def link(self) -> str:
        return "ok"

    def where(self) -> tuple[float, float]:
        """The position from which a task starts."""
        return self.x, self.y

    def duration(self, metres: float) -> int:
        """About how many seconds the robot needs for a way."""
        return math.ceil(metres / SPEED_M_S) + 2

    def drive(self, route: list[tuple[float, float]]) -> None:
        """Walk the route of a task."""
        self.path, self.mode = list(route), "task"

    def halt(self) -> None:
        self.path, self.mode, self.hold_until = [], "hold", self.clock() + HOLD_S

    def close(self) -> None:
        pass

    def tick(self) -> tuple[str, str] | None:
        """One step of the simulation. Returns ("done", "") when the robot reaches the end of its task."""
        now = self.clock()
        seconds, self.then = min(now - self.then, 1.0), now
        ended = None
        if self.path:
            self.step(seconds)
            if not self.path:
                if self.mode == "task":
                    self.halt()
                    ended = ("done", "")
                else:
                    self.mode, self.hold_until = "hold", now + self.rng.uniform(*PAUSE_S)
        elif self.mode == "hold" and now >= self.hold_until and not self.frozen():
            goal = self.floor.random_goal(self.x, self.y, self.rng)
            try:
                self.path = self.floor.route((self.x, self.y), goal) if goal else []
            except Unreachable:
                self.path = []
            self.mode = "wander" if self.path else "hold"
            self.hold_until = now + self.rng.uniform(*PAUSE_S)     # without a route: try again after a pause
        if now - self.published >= (PUBLISH_S if self.path else STILL_PUBLISH_S):
            self.published = now
            self.publish({"camera": self.name, "fix": True, "x": round(self.x, 3), "y": round(self.y, 3),
                          "heading_deg": round(self.heading_deg, 1), "source": "sim"})
        return ended

    def step(self, seconds: float) -> None:
        tx, ty = self.path[0]
        dx, dy = tx - self.x, ty - self.y
        distance = math.hypot(dx, dy)
        if distance < 1e-6:
            self.path.pop(0)
            return
        error = wrap(math.degrees(math.atan2(dy, dx)) - self.heading_deg)
        turn = max(-TURN_DEG_S * seconds, min(TURN_DEG_S * seconds, error))
        self.heading_deg = wrap(self.heading_deg + turn)
        if abs(error - turn) > FACE_DEG:
            return
        walked = SPEED_M_S * seconds
        if walked >= distance:
            self.x, self.y = tx, ty
            self.path.pop(0)
        else:
            self.x, self.y = self.x + dx / distance * walked, self.y + dy / distance * walked

    def describe(self) -> dict:
        shown = {"link": "ok", "problem": None, "motion": {"task": "task", "wander": "random walk"}.get(self.mode, "still")}
        if self.mode == "task":
            shown["route"] = [[round(x, 2), round(y, 2)] for x, y in self.path]
        elif self.mode == "hold" and not self.frozen():
            shown["walks_again_s"] = round(max(0.0, self.hold_until - self.clock()))
        return shown


def length_of(start: tuple[float, float], route: list[tuple[float, float]]) -> float:
    return sum(math.dist(a, b) for a, b in zip([start, *route], route))
