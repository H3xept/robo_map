import dataclasses
import math
import unittest

from robomap.devices import arm_sidecar as sidecar
from robomap.station import graph, settings

BOARD = graph.Board.of(settings.Arm(host="nobody@nowhere"))


def column(drawing: graph.Drawing, joint: int) -> list:
    return [math.radians(row[joint - 1]) for row in drawing.frames]


class FormulaTest(unittest.TestCase):
    def test_a_formula_reads_as_in_mathematics(self):
        at_3 = {"x**2": 9.0, "x^2": 9.0, "x²": 9.0, "y = x^3 - x": 24.0, "f(x) = 2*sin(pi*x/6)": 2.0, "abs(-x) + e**0": 4.0}
        for text, expected in at_3.items():
            with self.subTest(text):
                f, _ = graph.formula(text)
                self.assertAlmostEqual(f(3.0), expected)

    def test_a_formula_runs_no_other_python(self):
        for text in ("__import__('os').system('true')", "x.real", "(lambda: 1)()", "[x]", "x if x else 1",
                     "open('f')", "y", "2x"):
            with self.subTest(text), self.assertRaises(ValueError):
                graph.formula(text)


class PlanTest(unittest.TestCase):
    def test_the_tip_draws_the_curve_on_the_board_with_the_gripper_level(self):
        # the default board, and a board moved 3 cm to the left of a person who faces the arm
        for board in (BOARD, dataclasses.replace(BOARD, left_m=0.03)):
            with self.subTest(board):
                drawing = graph.plan(board, "x**2", -2, 2)
                self.assertEqual(drawing.y_range, (0.0, 4.0))
                tips = []
                for row in drawing.frames:
                    points, pointing = sidecar.pose([math.radians(angle) for angle in row])
                    tips.append(points[-1])
                    forward, left, up = points[-1]
                    x = -2 + 4 * ((left + board.left_m) / board.width_m + 0.5)
                    self.assertAlmostEqual(forward, board.forward_m, delta=0.001)
                    self.assertAlmostEqual(up, board.up_m + (x ** 2 / 4 - 0.5) * board.height_m, delta=0.001)
                    self.assertAlmostEqual(pointing[2], 0.0, delta=0.001)
                # x = -2 is the left end for a person who faces the arm: the right side of the arm, y < 0
                self.assertAlmostEqual(tips[0][1], -board.width_m / 2 - board.left_m, delta=0.001)
                self.assertAlmostEqual(tips[-1][1], board.width_m / 2 - board.left_m, delta=0.001)

    def test_every_drawing_stays_inside_half_the_limits_and_passes_the_arm_program(self):
        for function, x_min, x_max in (("x**2", -2, 2), ("abs(x)", -1, 1), ("sin(x)", -6.28, 6.28), ("floor(x)", -2, 2.5)):
            with self.subTest(function):
                drawing = graph.plan(BOARD, function, x_min, x_max)
                sidecar.traced(graph.REST, {"hz": sidecar.HZ, "frames": drawing.frames})    # raises Refusal
                for joint in sidecar.JOINTS:
                    speed, push = sidecar.extremes(column(drawing, joint))
                    self.assertLessEqual(math.degrees(speed), graph.SHARE * sidecar.TOP_DEG_S[joint])
                    self.assertLessEqual(math.degrees(push), graph.SHARE * sidecar.TOP_DEG_S2[joint])

    def test_a_corner_slows_the_tip_down(self):
        drawing = graph.plan(BOARD, "abs(x)", -1, 1)
        tips = [sidecar.pose([math.radians(angle) for angle in row])[0][-1] for row in drawing.frames]
        speeds = [math.dist(a, b) * sidecar.HZ for a, b in zip(tips, tips[1:])]
        corner = min(range(len(tips)), key=lambda k: abs(tips[k][1]))       # the tip at x = 0
        self.assertLess(speeds[corner], 0.2 * max(speeds))

    def test_a_curve_without_a_value_or_outside_the_y_range_is_refused(self):
        with self.assertRaisesRegex(ValueError, "no value at x = 0"):
            graph.plan(BOARD, "1/x", -1, 1)
        with self.assertRaisesRegex(ValueError, "no value at x = -1"):
            graph.plan(BOARD, "sqrt(x)", -1, 1)
        with self.assertRaisesRegex(ValueError, "leaves y 0 to 3"):
            graph.plan(BOARD, "x**2", -2, 2, 0, 3)

    def test_a_board_out_of_reach_or_too_low_is_refused(self):
        for board in (graph.Board(0.9, 0.42, 0.30, 0.20), graph.Board(0.40, 0.04, 0.30, 0.06)):
            with self.subTest(board), self.assertRaises(ValueError):
                graph.check_board(board)


if __name__ == "__main__":
    unittest.main()
