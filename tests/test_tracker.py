import io
import unittest

from robomap import wire
from robomap.station.tracker import Reply, Tracker, UnknownCamera


class Clock:
    def __init__(self):
        self.now = 1_000_000

    def __call__(self) -> int:
        return self.now


def answer(camera: str, x: float | None, fix: bool = True) -> dict:
    return {"camera": camera, "fix": fix, "x": x, "y": 2.0 if x is not None else None,
            "heading_deg": 90.0 if x is not None else None, "inliers": 80 if fix else 3}


class TrackerTest(unittest.TestCase):
    def setUp(self):
        self.clock = Clock()
        self.tracker = Tracker(self.clock)
        self.tracker.add_camera("a")
        self.tracker.add_camera("b")

    def test_newer_picture_replaces_the_waiting_one(self):
        first, second = Reply(), Reply()
        self.tracker.submit("a", b"old", first)
        self.clock.now += 400
        self.tracker.submit("a", b"new", second)
        self.assertEqual(first.answer, {"camera": "a", "dropped": True})
        self.assertEqual(self.tracker.take("a"), (b"new", self.clock.now, second, None))
        self.assertNotIn("a", self.tracker.waiting)

    def test_snapshot_keeps_its_capture_time_and_gravity(self):
        self.tracker.submit("a", b"snapshot", age_ms=300, gravity=[0.0, 1.0, 0.0])
        picture = self.tracker.take("a")
        self.assertEqual((picture.taken, picture.gravity), (self.clock.now - 300, [0.0, 1.0, 0.0]))

    def test_each_camera_keeps_its_own_picture(self):
        self.tracker.submit("a", b"picture a")
        self.tracker.submit("b", b"picture b")
        self.assertEqual(self.tracker.take("b")[0], b"picture b")
        self.assertEqual(self.tracker.take("a")[0], b"picture a")

    def test_picture_of_an_unknown_camera_is_refused(self):
        with self.assertRaises(UnknownCamera):
            self.tracker.submit("nobody", b"picture")

    def test_position_is_old_after_five_seconds(self):
        self.tracker.record(answer("a", 1.0), taken=self.clock.now)
        self.clock.now += 4_900
        self.assertFalse(self.tracker.positions()["a"]["old"])
        self.clock.now += 200
        position = self.tracker.positions()["a"]
        self.assertTrue(position["old"])
        self.assertEqual(position["age_s"], 5.1)

    def test_answer_without_a_fix_does_not_move_the_position(self):
        self.tracker.record(answer("a", 1.0), taken=self.clock.now)
        self.tracker.record(answer("a", 9.0, fix=False), taken=self.clock.now)
        self.assertEqual(self.tracker.positions()["a"]["x"], 1.0)

    def test_a_far_single_fix_is_refused_and_does_not_move_the_position(self):
        for x in (1.0, 1.1, 0.9, 1.0):
            self.clock.now += 1000
            self.tracker.record(answer("a", x), taken=self.clock.now)
        self.clock.now += 1000
        spike = self.tracker.record(answer("a", 7.0), taken=self.clock.now)
        self.assertTrue(spike["refused"])
        self.assertNotIn("steady", spike)
        self.assertAlmostEqual(self.tracker.positions()["a"]["x"], 1.0, delta=0.1)

    def test_a_fix_off_the_floor_is_refused_also_after_a_long_gap(self):
        self.tracker.set_venue({"bounds": [0.0, 0.0, 48.0, 35.0]})
        self.tracker.record(answer("a", 1.0), taken=self.clock.now)
        self.clock.now += 6_000                                 # long enough that the steady filter starts again
        far = answer("a", 28.6)
        far["y"] = 65.0                                         # 30 m beyond the walls
        self.assertTrue(self.tracker.record(far, taken=self.clock.now)["refused"])
        self.assertEqual(self.tracker.positions()["a"]["x"], 1.0)
        edge = answer("a", 48.5)                                # within the 1 m margin of the walls
        self.assertNotIn("refused", self.tracker.record(edge, taken=self.clock.now))

    def test_snapshot_keeps_sixty_seconds_and_the_newest_fix_of_each_camera(self):
        self.tracker.record(answer("a", 1.0), taken=self.clock.now)       # seq 1: the only fix of camera a
        self.tracker.record(answer("b", 5.0), taken=self.clock.now)       # seq 2: older than a later fix of b
        self.clock.now += 61_000
        self.tracker.record(answer("b", 6.0), taken=self.clock.now)       # seq 3
        self.assertEqual([a["seq"] for a in self.tracker.snapshot()["answers"]], [1, 3])

    def test_listener_gets_the_snapshot_then_each_answer(self):
        self.tracker.record(answer("a", 1.0), taken=self.clock.now)
        inbox = self.tracker.listen()
        self.tracker.record(answer("a", 2.0), taken=self.clock.now)
        snapshot, event = inbox.get_nowait(), inbox.get_nowait()
        self.assertEqual((snapshot["type"], [a["x"] for a in snapshot["answers"]]), ("snapshot", [1.0]))
        self.assertEqual((event["type"], event["x"], event["seq"]), ("answer", 2.0, 2))

    def test_stop_ends_a_waiting_take_and_tells_the_sender(self):
        reply = Reply()
        self.tracker.submit("a", b"picture", reply)
        self.tracker.stop()
        self.assertIn("error", reply.answer)
        self.assertIsNone(self.tracker.take("a"))


class WireTest(unittest.TestCase):
    def test_request_round_trip(self):
        stream = io.BytesIO()
        wire.write_message(stream, {"camera": "a", "jpeg": 4}, b"\xff\xd8\xff\xd9")
        wire.write_message(stream, {"camera": "b", "jpeg": 2}, b"ab")
        stream.seek(0)
        self.assertEqual(wire.read_request(stream), ({"camera": "a", "jpeg": 4}, b"\xff\xd8\xff\xd9"))
        self.assertEqual(wire.read_request(stream), ({"camera": "b", "jpeg": 2}, b"ab"))
        self.assertIsNone(wire.read_request(stream))

    def test_cut_stream_gives_no_request(self):
        stream = io.BytesIO()
        wire.write_message(stream, {"camera": "a", "jpeg": 10}, b"short")
        stream.seek(0)
        self.assertIsNone(wire.read_request(stream))


if __name__ == "__main__":
    unittest.main()
