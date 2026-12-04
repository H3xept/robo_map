import http.client
import json
import re
import socket
import tempfile
import threading
import time
import unittest
import urllib.error
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

from robomap.station import acceptance, recording, settings
from robomap.station.agent_tools import STOP_PRESSED, Fleet, Refused
from robomap.station.arm import Arm
from robomap.station.chat import Chat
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

    def test_journal_shows_the_command_received_then_the_commands_sent_to_the_robots(self):
        self.arm.hear({"joints": []})
        self.fleet.call("wave", {"robot": "arm", "times": 2})
        self.fleet.press_stop()                             # the shoulder takes no command: no stop goes to it
        shown = [(e["kind"], e.get("tool") or e.get("button") or e.get("robot"), e.get("command"), e.get("detail"),
                  e.get("state")) for e in self.fleet.journal.events()]
        self.assertEqual(shown, [("tool", "wave", None, None, None),
                                 ("command", "arm", "wave", "2 times", None),
                                 ("button", "stop", None, None, None),
                                 ("command", "arm", "stop", "task 1", None),
                                 ("task", "arm", "wave", None, "stopped")])

    def test_journal_shows_why_a_tool_call_was_refused(self):
        with self.assertRaises(Refused):
            self.fleet.call("wave", {"robot": "shoulder"})
        tool, refused = self.fleet.journal.events()
        self.assertEqual((tool["kind"], tool["arguments"]), ("tool", {"robot": "shoulder"}))
        self.assertEqual((refused["kind"], refused["reason"]), ("refused", "shoulder cannot do wave"))
        self.assertFalse(any(e["kind"] == "command" for e in self.fleet.journal.events()))


class ServerTest(unittest.TestCase):
    TOKEN = "secret-token"
    JPEG = {"Content-Type": "image/jpeg"}

    def setUp(self):
        self.tracker = Tracker()
        self.tracker.add_camera("cam")
        self.port, self.inbox = free_port(), free_port()
        self.fleet = Fleet(self.tracker, [])
        self.servers = serve(self.tracker, self.fleet, Chat("http://127.0.0.1:9", None, self.fleet.journal), "live",
                             self.port, ("127.0.0.1", self.inbox, self.TOKEN))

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

    def test_event_stream_with_log_sends_the_log_then_each_new_event(self):
        self.fleet.press_stop()
        connection = http.client.HTTPConnection("127.0.0.1", self.port, timeout=5)
        connection.request("GET", "/api/events?log=1")
        stream = connection.getresponse()

        def next_event() -> dict:
            line = stream.readline()
            while not line.startswith(b"data: "):
                line = stream.readline()
            return json.loads(line[6:])

        try:
            self.assertEqual(next_event()["type"], "snapshot")
            log = next_event()
            self.assertEqual((log["type"], [e["button"] for e in log["events"]]), ("log", ["stop"]))
            self.fleet.release()
            logged = next_event()
            self.assertEqual((logged["type"], logged["event"]["button"], logged["event"]["seq"]), ("logged", "release", 2))
        finally:
            connection.close()

    def test_chat_is_off_without_the_gateway_token(self):
        self.assertFalse(call(self.port, "/api/state")[1]["chat"])
        status, answer = call(self.port, "/api/chat", b'{"text": "wave"}', {"Content-Type": "application/json"})
        self.assertEqual(status, 503)
        self.assertIn("agent/start.sh", answer["error"])
        self.assertEqual(self.fleet.journal.events(), [])


class FakeGateway(BaseHTTPRequestHandler):
    """The chat completions endpoint of the OpenClaw Gateway, as the station uses it."""
    protocol_version = "HTTP/1.1"
    requests: list
    status = 200
    release: threading.Event

    def log_message(self, *args) -> None:
        pass

    def do_POST(self) -> None:
        body = json.loads(self.rfile.read(int(self.headers["Content-Length"])))
        self.requests.append((self.path, self.headers["Authorization"], self.headers["x-openclaw-session-key"], body))
        self.release.wait(5)
        if self.status == 200:
            text = json.dumps({"choices": [{"message": {"role": "assistant",
                                                        "content": f"you said: {body['messages'][-1]['content']}"}}]})
        else:
            text = json.dumps({"error": {"message": "Method Not Allowed", "type": "invalid_request_error"}})
        data = text.encode()
        self.send_response(self.status)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)


class ChatTest(unittest.TestCase):
    JSON = {"Content-Type": "application/json"}

    def setUp(self):
        self.release = threading.Event()
        self.release.set()
        self.handler = type("Gateway", (FakeGateway,), {"requests": [], "release": self.release})
        self.gateway = ThreadingHTTPServer(("127.0.0.1", 0), self.handler)
        threading.Thread(target=self.gateway.serve_forever, daemon=True).start()
        self.tracker = Tracker()
        self.fleet = Fleet(self.tracker, [])
        self.chat = Chat(f"http://127.0.0.1:{self.gateway.server_port}", "gateway-token", self.fleet.journal)
        self.port = free_port()
        self.servers = serve(self.tracker, self.fleet, self.chat, "live", self.port)

    def tearDown(self):
        self.release.set()
        self.tracker.stop()
        for server in [*self.servers, self.gateway]:
            server.shutdown()
            server.server_close()

    def said(self, count: int = 0) -> list:
        """The messages and answers of the journal, after waiting until it has `count` of them."""
        deadline = time.monotonic() + 5
        while True:
            said = [(e["who"], e.get("via"), e["text"]) for e in self.fleet.journal.events() if e["kind"] == "said"]
            if len(said) >= count or time.monotonic() > deadline:
                return said
            time.sleep(0.01)

    def handler_requests(self, count: int) -> list:
        """The requests that reached the Gateway, after waiting until there are `count` of them and 0.1 s more."""
        deadline = time.monotonic() + 5
        while len(self.handler.requests) < count and time.monotonic() < deadline:
            time.sleep(0.01)
        time.sleep(0.1)
        return self.handler.requests

    def test_messages_go_to_the_main_session_and_both_sides_are_logged(self):
        self.assertTrue(call(self.port, "/api/state")[1]["chat"])
        for k, text in enumerate(("where is everyone?", "wave")):
            self.assertEqual(call(self.port, "/api/chat", json.dumps({"text": text}).encode(), self.JSON),
                             (202, {"queued": True}))
            self.said(2 * k + 2)
        self.assertEqual([request[:3] for request in self.handler.requests],
                         [("/v1/chat/completions", "Bearer gateway-token", "agent:main:main")] * 2)
        self.assertEqual({request[3]["model"] for request in self.handler.requests}, {"openclaw/main"})
        self.assertEqual(self.said(), [("person", None, "where is everyone?"), ("agent", None, "you said: where is everyone?"),
                                       ("person", None, "wave"), ("agent", None, "you said: wave")])

    def test_voice_commands_and_reports_wait_for_the_answer_before_them(self):
        self.release.clear()
        call(self.port, "/api/chat", b'{"text": "wave"}', self.JSON)
        self.chat.voice("stop the arm")
        self.chat.report("Station: arm did not finish task 1.")
        self.assertEqual(len(self.handler_requests(1)), 1)
        self.release.set()
        self.assertEqual(self.said(6), [
            ("person", None, "wave"), ("person", "voice", "stop the arm"), ("station", "report", "Station: arm did not finish task 1."),
            ("agent", None, "you said: wave"), ("agent", None, "you said: Voice: stop the arm"),
            ("agent", None, "you said: Station: arm did not finish task 1.")])

    def test_a_refusal_of_the_gateway_reaches_the_log(self):
        self.handler.status = 405
        self.assertEqual(call(self.port, "/api/chat", b'{"text": "wave"}', self.JSON)[0], 202)
        (_, _, wave), (who, via, error) = self.said(2)
        self.assertEqual((wave, who, via), ("wave", "station", None))
        self.assertIn("405: Method Not Allowed", error)
        self.assertIn("agent/start.sh", error)

    def test_a_second_typed_message_is_refused_while_the_agent_answers_the_first(self):
        self.release.clear()
        self.assertEqual(call(self.port, "/api/chat", b'{"text": "wave"}', self.JSON)[0], 202)
        self.assertEqual(call(self.port, "/api/chat", b'{"text": "stop"}', self.JSON)[0], 409)
        self.release.set()
        self.assertEqual(self.said(2), [("person", None, "wave"), ("agent", None, "you said: wave")])
        self.assertEqual(call(self.port, "/api/chat", b'{"text": "stop"}', self.JSON)[0], 202)

    def test_an_empty_message_is_refused_and_not_logged(self):
        for body in (b'{"text": "  "}', b'{"words": "wave"}', b"not json", b'["wave"]'):
            with self.subTest(body=body):
                self.assertEqual(call(self.port, "/api/chat", body, self.JSON)[0], 400)
        self.assertEqual((self.handler.requests, self.said()), ([], []))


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
