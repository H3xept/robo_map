import json
import re
import socket
import tempfile
import threading
import time
import unittest
import urllib.error
import urllib.request
from pathlib import Path

from robomap.station import acceptance, recording, settings
from robomap.station.agent_tools import STOP_PRESSED, Fleet, Refused
from robomap.station.arm import Arm
from robomap.station.server import serve
from robomap.station.shoulder import Shoulder
from robomap.station.tracker import Tracker

VENUE = {"walls": [[0, 0, 10, 0]], "stops": [], "floor": {}, "notes": [], "bounds": [0, 0, 10, 0],
         "places": [{"name": "point 1", "x": 0.0, "y": 0.0}, {"name": "point 2", "x": 10.0, "y": 0.0}]}


def fix(camera: str, x: float, y: float) -> dict:
    return {"camera": camera, "fix": True, "x": x, "y": y, "heading_deg": 45.0, "inliers": 90}


def free_port() -> int:
    with socket.socket() as probe:
        probe.bind(("127.0.0.1", 0))
        return probe.getsockname()[1]


def call(port: int, path: str, body: bytes | None = None, headers: dict | None = None) -> tuple[int, dict]:
    request = urllib.request.Request(f"http://127.0.0.1:{port}{path}", data=body, headers=headers or {})
    try:
        with urllib.request.urlopen(request, timeout=5) as response:
            return response.status, json.loads(response.read() or b"{}")
    except urllib.error.HTTPError as error:
        with error:
            return error.code, json.loads(error.read() or b"{}")


class FleetTest(unittest.TestCase):
    def setUp(self):
        self.tracker = Tracker()
        for name in ("carried", "worn"):
            self.tracker.add_camera(name)
        self.tracker.set_venue(VENUE)
        self.arm = Arm(settings.Arm(host="nobody@nowhere"))
        self.shoulder = Shoulder(settings.Shoulder(host="nobody@nowhere", camera="worn"))
        self.fleet = Fleet(self.tracker, [self.arm, self.shoulder])

    def test_camera_of_a_robot_is_the_position_of_that_robot_not_a_person(self):
        now = self.tracker.clock()
        self.tracker.record(fix("carried", 1.0, 0.0), taken=now)
        self.tracker.record(fix("worn", 9.0, 0.0), taken=now)
        state = self.fleet.get_state()
        self.assertEqual([person["name"] for person in state["people"]], ["carried"])
        self.assertEqual(state["people"][0]["nearest_place"], {"name": "point 1", "distance_m": 1.0})
        robots = {robot["robot"]: robot for robot in state["robots"]}
        self.assertEqual((robots["shoulder"]["pose"]["x"], robots["shoulder"]["nearest_place"]["name"]), (9.0, "point 2"))
        self.assertIsNone(robots["arm"]["pose"])

    def test_wave_is_refused_without_a_link_to_the_arm(self):
        with self.assertRaises(Refused) as refusal:
            self.fleet.call("wave", {"robot": "arm"})
        self.assertIn("did not reach the computer of the arm", str(refusal.exception))

    def test_stop_button_ends_the_wave_and_blocks_the_next_one(self):
        self.arm.hear({"joints": []})                       # the arm program reported: the link is up
        task = self.fleet.call("wave", {"robot": "arm", "times": 2})["task"]
        self.fleet.press_stop()
        self.assertEqual(self.fleet.call("wait", {"tasks": [task], "seconds": 0})["tasks"][0]["state"], "stopped")
        with self.assertRaises(Refused) as refusal:
            self.fleet.call("wave", {"robot": "arm"})
        self.assertEqual(str(refusal.exception), STOP_PRESSED)
        self.fleet.release()
        self.assertIn("task", self.fleet.call("wave", {"robot": "arm"}))

    def test_a_person_and_a_read_only_robot_take_no_command(self):
        with self.assertRaises(Refused) as refusal:
            self.fleet.call("wave", {"robot": "carried"})
        self.assertIn("cannot command a person", str(refusal.exception))
        with self.assertRaises(Refused):
            self.fleet.call("wave", {"robot": "shoulder"})
        with self.assertRaises(Refused):
            self.fleet.call("wave", {"robot": "arm", "speed": 9})


class ServerTest(unittest.TestCase):
    TOKEN = "secret-token"
    JPEG = {"Content-Type": "image/jpeg"}

    def setUp(self):
        self.tracker = Tracker()
        self.tracker.add_camera("cam")
        self.port, self.inbox = free_port(), free_port()
        self.servers = serve(self.tracker, Fleet(self.tracker, []), "live", self.port, ("127.0.0.1", self.inbox, self.TOKEN))

    def tearDown(self):
        self.tracker.stop()
        for server in self.servers:
            server.shutdown()
            server.server_close()

    def test_inbox_takes_a_picture_only_with_the_token(self):
        self.assertEqual(call(self.inbox, "/api/picture?camera=cam", b"jpeg", self.JPEG)[0], 401)
        wrong = {**self.JPEG, "Authorization": "Bearer other"}
        self.assertEqual(call(self.inbox, "/api/picture?camera=cam", b"jpeg", wrong)[0], 401)
        self.assertNotIn("cam", self.tracker.waiting)
        right = {**self.JPEG, "Authorization": f"Bearer {self.TOKEN}"}
        self.assertEqual(call(self.inbox, "/api/picture?camera=cam", b"jpeg", right)[0], 202)
        self.assertEqual(self.tracker.waiting["cam"][0], b"jpeg")

    def test_inbox_refuses_an_unknown_camera_and_everything_but_pictures(self):
        right = {**self.JPEG, "Authorization": f"Bearer {self.TOKEN}"}
        self.assertEqual(call(self.inbox, "/api/picture?camera=../etc", b"jpeg", right)[0], 404)
        self.assertEqual(call(self.inbox, "/api/state")[0], 404)
        json_type = {"Content-Type": "application/json", "Authorization": f"Bearer {self.TOKEN}"}
        self.assertEqual(call(self.inbox, "/api/stop", b"{}", json_type)[0], 404)
        self.assertEqual(call(self.inbox, "/mcp", b"{}", json_type)[0], 404)

    def test_loopback_refuses_a_foreign_host_and_a_form_post(self):
        self.assertEqual(call(self.port, "/api/state", headers={"Host": "evil.example"})[0], 403)
        form = {"Content-Type": "text/plain"}
        self.assertEqual(call(self.port, "/api/stop", b"{}", form)[0], 415)
        self.assertEqual(call(self.port, "/api/picture?camera=cam", b"jpeg", form)[0], 415)

    def test_picture_with_wait_returns_the_answer_of_the_locator(self):
        def locator() -> None:
            jpeg, taken, reply = self.tracker.take("cam")
            reply.set(self.tracker.record(fix("cam", float(len(jpeg)), 2.0), taken))

        threading.Thread(target=locator, daemon=True).start()
        status, answer = call(self.port, "/api/picture?camera=cam&wait=1", b"12345", self.JPEG)
        self.assertEqual((status, answer["x"], answer["seq"]), (200, 5.0, 1))

    def test_venue_is_not_there_until_a_locator_loaded_the_map(self):
        self.assertEqual(call(self.port, "/api/venue")[0], 503)
        self.tracker.set_venue(VENUE)
        self.assertEqual(call(self.port, "/api/venue"), (200, VENUE))

    def test_agent_reads_the_state_through_mcp(self):
        self.tracker.set_venue(VENUE)
        self.tracker.record(fix("cam", 9.0, 0.0), taken=self.tracker.clock())
        request = {"jsonrpc": "2.0", "id": 7, "method": "tools/call", "params": {"name": "get_state", "arguments": {}}}
        status, answer = call(self.port, "/mcp", json.dumps(request).encode(), {"Content-Type": "application/json"})
        state = json.loads(answer["result"]["content"][0]["text"])
        self.assertEqual((status, answer["id"], answer["result"]["isError"]), (200, 7, False))
        self.assertEqual(state["people"][0]["nearest_place"], {"name": "point 2", "distance_m": 1.0})
        self.assertEqual(state["cameras"], [{"name": "cam", "state": "loading", "message": ""}])


class RecordingTest(unittest.TestCase):
    def test_playback_gives_the_recorded_positions_with_their_delays(self):
        live = Tracker()
        live.add_camera("a")
        live.add_camera("b")
        with tempfile.TemporaryDirectory() as folder:
            recorder = recording.Recorder(Path(folder) / "session")
            for k in range(6):
                camera = "ab"[k % 2]
                result = fix(camera, float(k), -float(k)) if k != 3 else {**fix(camera, 0, 0), "fix": False, "x": None, "y": None}
                recorder.add(live.record(result, taken=live.clock() - 700), b"jpeg")
                time.sleep(0.002)
            recorder.close(VENUE)
            self.assertEqual((Path(folder) / "session" / "a" / "000001.jpg").read_bytes(), b"jpeg")
            venue, answers = recording.load(Path(folder) / "session")

        played = Tracker()
        inbox = played.listen()
        recording.play(played, answers, speed=1000)
        events = [inbox.get_nowait() for _ in range(inbox.qsize())][1:]      # without the snapshot
        self.assertEqual(venue, VENUE)
        self.assertEqual([(e["camera"], e["fix"], e["x"], e["y"]) for e in events],
                         [(a["camera"], a["fix"], a["x"], a["y"]) for a in answers])
        self.assertTrue(all(abs((e["done"] - e["taken"]) - 700) <= 5 for e in events))

    def test_folder_without_a_session_is_refused(self):
        with tempfile.TemporaryDirectory() as folder, self.assertRaises(ValueError):
            recording.load(Path(folder))


class SettingsTest(unittest.TestCase):
    def test_devices_of_the_example_file(self):
        example = (settings.ROOT / "station.example.toml").read_text()
        loaded = settings.parse(example)
        self.assertEqual([(camera.name, camera.kind) for camera in loaded.cameras], [("maixcam", "maixcam-usb")])
        self.assertIsNone(loaded.arm)
        self.assertIsNone(loaded.voice)
        everything = settings.parse(re.sub(r"(?m)^# (?=\[|\w+ = )", "", example))    # every commented section switched on
        self.assertEqual([camera.name for camera in everything.push_cameras], ["maixcam-wifi", "shoulder-camera"])
        self.assertEqual((everything.shoulder.camera, everything.arm.host), ("shoulder-camera", "root@192.168.116.102"))
        self.assertEqual(everything.voice, settings.Voice())     # the example shows the defaults

    def test_mistakes_are_named(self):
        cases = {
            '[[camera]]\nname = "a"\nkind = "push"': "token",
            '[[camera]]\nname = "a"\nkind = "usb"': "kind must be one of",
            '[[camera]]\nname = "a b"\nkind = "maixcam-usb"': "letters, digits",
            '[halo]\nhots = "x"': "hots",
            '[shoulder]\nhost = "pi"\ncamera = "none"': "not the name of a [[camera]]",
            '[arm]\nname = "arm"': "host",
            '[station]\nport = "8780"': "port must be of type int",
            '[voice]\npython = ""': "must name the command",
            '[voice]\npython = "uv \'run"': "not a command",
        }
        for text, expected in cases.items():
            with self.subTest(text=text), self.assertRaises(settings.SettingsError) as error:
                settings.parse(text)
            self.assertIn(expected, str(error.exception))


class JudgeTest(unittest.TestCase):
    def rows(self, offset: float) -> list:
        return [(Path(f"{k:05d}.jpg"), {**fix("replay", float(k) + offset, 0.0), "matches": 200, "searched": 40,
                                        "seconds": 0.9, "taken": 1000 * k, "done": 1000 * k + 1100}) for k in range(20)]

    def test_live_positions_must_agree_with_the_batch_positions(self):
        batch = {f"{k:05d}.jpg": (float(k), 0.0) for k in range(20)}
        self.assertTrue(acceptance.judge(self.rows(0.1), batch)[0][0].startswith("Test 1 PASS"))
        self.assertTrue(acceptance.judge(self.rows(0.5), batch)[0][0].startswith("Test 1 FAIL"))
        self.assertTrue(acceptance.judge(self.rows(0.1), batch)[0][1].startswith("Test 2 PASS"))


if __name__ == "__main__":
    unittest.main()
