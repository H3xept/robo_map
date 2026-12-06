import http.client
import json
import os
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

from robomap.devices import arm_sidecar as sidecar
from robomap.station import acceptance, recording, settings
from robomap.station.agent_tools import STOP_PRESSED, Fleet, Refused
from robomap.station.arm import Arm
from robomap.station.camera_robot import SILENT_MS, CameraRobot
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

    def test_a_command_answers_the_agent_with_the_state_of_its_robot_after_the_command(self):
        self.arm.hear({"joints": []})                       # the arm program reported: the link is up
        answer = self.fleet.call("wave", {"robot": "arm"})
        self.assertEqual(answer["robot_state"]["robot"], "arm")
        self.assertEqual(answer["robot_state"]["task"], {**self.fleet.tasks[answer["task"]].public(), "state": "running"})

    def test_wait_without_seconds_returns_when_the_task_ended(self):
        self.arm.hear({"joints": []})
        task = self.fleet.call("wave", {"robot": "arm"})["task"]
        self.fleet.call("stop", {"robot": "arm"})
        answer = self.fleet.call("wait", {"tasks": [task]})
        self.assertEqual((answer["all_ended"], answer["tasks"][0]["state"]), (True, "stopped"))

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

    def joints_report(self) -> dict:
        """A report of the arm program: every motor off, the arm in its folded rest pose."""
        return {"joints": [{"joint": joint, "state": "disabled", "angle_deg": 0.0, "motor_c": 30} for joint in range(1, 8)]}

    def link(self) -> list:
        """Give the arm a pipe as its link to the arm program. Returns the lines that the arm program would read."""
        read_end, write_end = os.pipe()
        os.set_blocking(write_end, False)
        self.arm.pipe, lines = write_end, []

        def read() -> None:
            with os.fdopen(read_end, "rb") as pipe:
                lines.extend(json.loads(line) for line in pipe)

        reader = threading.Thread(target=read)
        reader.start()
        self.addCleanup(reader.join)
        self.addCleanup(os.close, write_end)
        return lines

    def test_graph_sends_the_arm_program_a_path_that_it_accepts(self):
        self.arm.hear(self.joints_report())
        lines = self.link()
        answer = self.fleet.call("graph", {"robot": "arm", "function": "x^2", "x_min": -2, "x_max": 2})
        self.assertEqual((answer["function"], answer["y_range"]), ("x**2", [0.0, 4.0]))
        self.arm.pipe = None
        self.doCleanups()
        command = lines[0]
        self.assertEqual(command["do"], "draw")
        _, plan = sidecar.traced(dict.fromkeys(range(1, 8), 0.0), command)
        self.assertAlmostEqual(answer["seconds"], len(plan) / sidecar.HZ + 1, delta=0.1)
        task = self.fleet.call("wait", {"tasks": [answer["task"]], "seconds": 0})["tasks"][0]
        self.assertEqual((task["kind"], task["target"], task["state"]), ("graph", "y = x**2, x from -2 to 2", "running"))
        with self.assertRaises(Refused) as refusal:
            self.fleet.call("wave", {"robot": "arm"})
        self.assertIn("busy with task", str(refusal.exception))

    def test_graph_of_a_function_without_a_value_is_refused_with_the_reason(self):
        self.arm.hear(self.joints_report())
        with self.assertRaises(Refused) as refusal:
            self.fleet.call("graph", {"robot": "arm", "function": "1/x", "x_min": -1, "x_max": 1})
        self.assertIn("no value at x = 0", str(refusal.exception))
        self.assertFalse(any(e["kind"] == "command" for e in self.fleet.journal.events()))

    def test_a_command_larger_than_the_pipe_buffer_reaches_the_arm_program_whole(self):
        lines = self.link()
        frames = [[round(0.01 * k, 2)] * 6 for k in range(5000)]          # about 200 kB
        self.arm.send(do="draw", hz=50, frames=frames)
        self.arm.pipe = None
        self.doCleanups()
        self.assertEqual(lines, [{"do": "draw", "hz": 50, "frames": frames}])

    def test_journal_shows_why_a_tool_call_was_refused(self):
        with self.assertRaises(Refused):
            self.fleet.call("wave", {"robot": "shoulder"})
        tool, refused = self.fleet.journal.events()
        self.assertEqual((tool["kind"], tool["arguments"]), ("tool", {"robot": "shoulder"}))
        self.assertEqual((refused["kind"], refused["reason"]), ("refused", "shoulder cannot do wave"))
        self.assertFalse(any(e["kind"] == "command" for e in self.fleet.journal.events()))


class CameraRobotTest(unittest.TestCase):
    def setUp(self):
        self.now = [1_000_000]
        self.tracker = Tracker(clock=lambda: self.now[0])
        self.tracker.add_camera("body", "ready")
        self.tracker.set_venue(VENUE)
        self.fleet = Fleet(self.tracker, [CameraRobot(settings.Robot(name="body", camera="body"), self.tracker)])

    def robot(self) -> dict:
        return self.fleet.get_state()["robots"][0]

    def test_the_camera_shows_as_the_robot_with_its_position_not_as_a_person(self):
        self.tracker.record(fix("body", 9.0, 0.0), taken=self.now[0])
        state = self.fleet.get_state()
        self.assertEqual(state["people"], [])
        robot = state["robots"][0]
        self.assertEqual((robot["kind"], robot["link"], robot["problem"], robot["can"]), ("camera", "ok", None, []))
        self.assertEqual((robot["pose"]["x"], robot["nearest_place"]["name"]), (9.0, "point 2"))

    def test_link_is_lost_when_the_locator_stops_answering_for_the_camera(self):
        self.assertEqual(self.robot()["link"], "lost")                  # no answer yet
        self.tracker.record({"camera": "body", "fix": False}, taken=self.now[0])
        self.assertEqual(self.robot()["link"], "ok")                    # an answer without a fix is a link too
        self.now[0] += SILENT_MS + 1
        robot = self.robot()
        self.assertEqual(robot["link"], "lost")
        self.assertIn("No answer for a picture of camera body", robot["problem"])
        self.tracker.set_camera("body", "lost", "the locator ended")
        self.assertEqual(self.robot()["problem"], "Camera body is lost: the locator ended")

    def test_the_agent_cannot_command_a_camera_robot(self):
        with self.assertRaises(Refused) as refusal:
            self.fleet.call("wave", {"robot": "body"})
        self.assertIn("unknown tool", str(refusal.exception))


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

    def test_inbox_keeps_the_capture_time_and_gravity_of_a_snapshot(self):
        snapshot = {**self.JPEG, "Authorization": f"Bearer {self.TOKEN}", "X-Snapshot-Age-Ms": "250",
                    "X-Gravity": "0,-3,4"}
        before = self.tracker.clock()
        self.assertEqual(call(self.inbox, "/api/picture?camera=cam", b"jpeg", snapshot)[0], 202)
        picture = self.tracker.waiting["cam"]
        self.assertTrue(before - 250 <= picture.taken <= self.tracker.clock() - 250)
        self.assertEqual(picture.gravity, [0.0, -0.6, 0.8])

    def test_inbox_dates_a_snapshot_at_the_arrival_of_its_headers(self):
        # a slow WiFi delivers the body seconds after the headers, and the board measured the ages before both
        now, read = [1_000_000], threading.Event()

        def clock() -> int:
            value = now[0]
            read.set()
            return value

        self.tracker.clock = clock
        with socket.create_connection(("127.0.0.1", self.inbox), timeout=5) as board:
            board.sendall(f"POST /api/picture?camera=cam HTTP/1.1\r\nHost: station\r\nContent-Type: image/jpeg\r\n"
                          f"Authorization: Bearer {self.TOKEN}\r\nX-Snapshot-Age-Ms: 250\r\n"
                          f"X-Motion: 300,10,0.3;100,10,0.3\r\nContent-Length: 4\r\n\r\n".encode())
            self.assertTrue(read.wait(5))               # the inbox has the headers
            now[0] += 3_000
            board.sendall(b"jpeg")
            self.assertIn(b" 202 ", board.recv(200))
        self.assertEqual(self.tracker.waiting["cam"].taken, 1_000_000 - 250)
        self.tracker.record(fix("cam", 3.0, 4.0), taken=1_000_000 - 200)       # a fix between the two samples
        self.assertEqual([p["t"] for p in self.tracker.snapshot()["fused"]["cam"]["points"]], [999_800, 999_900])

    def test_inbox_refuses_a_wrong_snapshot_header(self):
        right = {**self.JPEG, "Authorization": f"Bearer {self.TOKEN}"}
        for header, value in [("X-Snapshot-Age-Ms", "-5"), ("X-Snapshot-Age-Ms", "999999"),
                              ("X-Snapshot-Age-Ms", "soon"), ("X-Gravity", "0,0,0"), ("X-Gravity", "1,2"),
                              ("X-Motion", "100,5"), ("X-Motion", "100,5,0.1;-3,6,0.1"), ("X-Motion", "100,nan,0.1"),
                              ("X-Motion", "100,5,-1")]:
            with self.subTest(header=header, value=value):
                status, body = call(self.inbox, "/api/picture?camera=cam", b"jpeg", {**right, header: value})
                self.assertEqual(status, 400)
                self.assertIn(header, body["error"])
        self.assertNotIn("cam", self.tracker.waiting)

    def test_inbox_gives_the_imu_samples_of_a_snapshot_to_the_fused_path(self):
        snapshot = {**self.JPEG, "Authorization": f"Bearer {self.TOKEN}", "X-Motion": "300,10,0.3;200,10,0.3;100,10,0.3"}
        self.assertEqual(call(self.inbox, "/api/picture?camera=cam", b"jpeg", snapshot)[0], 202)
        self.tracker.record(fix("cam", 3.0, 4.0), taken=self.tracker.clock() - 250)   # a fix between the samples
        path = self.tracker.snapshot()["fused"]["cam"]
        self.assertEqual(len(path["points"]), 3)       # the fix, then the samples 200 and 100 ms old
        self.assertEqual((path["points"][0]["x"], path["points"][0]["y"]), (3.0, 4.0))
        self.assertEqual(path["refused"], [])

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
            jpeg, taken, reply, _ = self.tracker.take("cam")
            reply.set(self.tracker.record(fix("cam", float(len(jpeg)), 2.0), taken))

        threading.Thread(target=locator, daemon=True).start()
        status, answer = call(self.port, "/api/picture?camera=cam&wait=1", b"12345", self.JPEG)
        self.assertEqual((status, answer["x"], answer["seq"]), (200, 5.0, 1))

    def test_feed_gives_the_newest_picture_after_the_locator_took_it(self):
        self.tracker.add_camera("other")
        events = self.tracker.listen()
        events.get_nowait()                                                 # the snapshot
        right = {**self.JPEG, "Authorization": f"Bearer {self.TOKEN}"}
        call(self.inbox, "/api/picture?camera=cam", b"first", right)
        call(self.inbox, "/api/picture?camera=cam", b"second", {**right, "X-Snapshot-Age-Ms": "300"})
        taken = self.tracker.take("cam").taken                              # the locator has it: the feed keeps it

        with urllib.request.urlopen(f"http://127.0.0.1:{self.port}/api/frame?camera=cam", timeout=5) as response:
            frame = (response.read(), response.headers["Content-Type"], response.headers["X-Frame-N"],
                     int(response.headers["X-Frame-Taken"]))
        self.assertEqual(frame, (b"second", "image/jpeg", "2", taken))
        sent = [events.get_nowait() for _ in range(events.qsize())]
        self.assertEqual([(e["type"], e["camera"], e["n"]) for e in sent], [("frame", "cam", 1), ("frame", "cam", 2)])
        self.assertEqual(sent[1]["taken"], taken)
        self.assertNotIn("jpeg", sent[1])                                   # the stream carries no pictures
        self.assertEqual(self.tracker.snapshot()["frames"], {"cam": {"n": 2, "taken": taken}})

        status, answer = call(self.port, "/api/frame?camera=other")
        self.assertEqual(status, 404)
        self.assertIn("no picture yet", answer["error"])
        status, answer = call(self.port, "/api/frame?camera=nobody")
        self.assertEqual(status, 404)
        self.assertIn("no camera with the name", answer["error"])
        self.assertEqual(call(self.inbox, "/api/frame?camera=cam")[0], 404)  # the network port gives no pictures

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

    def test_dashboard_adds_a_simulated_robot_and_sends_it_to_a_point(self):
        json_post = {"Content-Type": "application/json"}
        self.assertEqual(call(self.port, "/api/sim/add", b"{}", json_post)[0], 409)     # no floor plan yet
        room = {**VENUE, "walls": [[0, 0, 6, 0], [6, 0, 6, 4], [6, 4, 0, 4], [0, 4, 0, 0]], "bounds": [0, 0, 6, 4]}
        self.tracker.set_venue(room)
        status, state = call(self.port, "/api/sim/add", b"{}", json_post)
        self.assertEqual(status, 200)
        self.assertEqual([(robot["robot"], robot["kind"]) for robot in state["robots"]], [("sim-1", "sim")])

        goto = {"tool": "goto", "arguments": {"robot": "sim-1", "x": 3.0, "y": 2.0}}
        status, state = call(self.port, "/api/command", json.dumps(goto).encode(), json_post)
        self.assertEqual(status, 200)
        self.assertEqual(state["robots"][0]["task"]["state"], "running")
        self.assertEqual(state["robots"][0]["task"]["id"], state["answer"]["task"])
        sent = [event for event in self.fleet.journal.events() if event["kind"] == "tool"]
        self.assertEqual([(event["tool"], event["by"]) for event in sent], [("goto", "dashboard")])

        wave = {"tool": "wave", "arguments": {"robot": "sim-1"}}
        self.assertEqual(call(self.port, "/api/command", json.dumps(wave).encode(), json_post)[0], 400)
        outside = {"tool": "goto", "arguments": {"robot": "sim-1", "x": 30.0, "y": 2.0}}
        status, answer = call(self.port, "/api/command", json.dumps(outside).encode(), json_post)
        self.assertEqual(status, 409)
        self.assertIn("outside the floor plan", answer["error"])

        status, state = call(self.port, "/api/sim/remove", b'{"robot": "sim-1"}', json_post)
        self.assertEqual((status, state["robots"]), (200, []))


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
        self.requests.append((self.path, self.headers["Authorization"], body))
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

    def said(self) -> list:
        return [(e["who"], e["text"]) for e in self.fleet.journal.events() if e["kind"] == "said"]

    def test_each_message_carries_the_newest_five_exchanges_and_both_sides_are_logged(self):
        self.assertTrue(call(self.port, "/api/state")[1]["chat"])
        texts = [f"message {k}" for k in range(1, 8)]
        for text in texts:
            self.assertEqual(call(self.port, "/api/chat", json.dumps({"text": text}).encode(), self.JSON),
                             (200, {"answer": f"you said: {text}"}))
        path, auth, first = self.handler.requests[0]
        self.assertEqual((path, auth, first["model"]), ("/v1/chat/completions", "Bearer gateway-token", "openclaw/main"))
        self.assertNotIn("user", first)                  # no Gateway session: the station sends the history
        self.assertEqual(first["messages"], [{"role": "user", "content": "message 1"}])
        history = [{"role": role, "content": content} for text in texts[1:6]
                   for role, content in (("user", text), ("assistant", f"you said: {text}"))]
        self.assertEqual(self.handler.requests[-1][2]["messages"], [*history, {"role": "user", "content": "message 7"}])
        self.assertEqual(self.said()[-2:], [("person", "message 7"), ("agent", "you said: message 7")])

    def test_a_told_message_waits_for_the_answer_before_it_and_joins_the_conversation(self):
        self.release.clear()
        first = threading.Thread(target=call, args=(self.port, "/api/chat", b'{"text": "wave"}', self.JSON), daemon=True)
        first.start()
        deadline = time.monotonic() + 5
        while not self.handler.requests and time.monotonic() < deadline:
            time.sleep(0.01)
        self.chat.tell("Station: arm did not finish task 1.", from_person=False)
        self.chat.tell("Voice: wave again")
        time.sleep(0.1)
        self.assertEqual(len(self.handler.requests), 1)  # the agent answers one message at a time
        self.release.set()
        first.join(5)
        while len(self.said()) < 5 and time.monotonic() < deadline:
            time.sleep(0.01)
        self.assertEqual(self.said(), [("person", "wave"), ("agent", "you said: wave"),
                                       ("agent", "you said: Station: arm did not finish task 1."),
                                       ("person", "Voice: wave again"), ("agent", "you said: Voice: wave again")])
        self.assertEqual([m["content"] for m in self.handler.requests[-1][2]["messages"]],
                         ["wave", "you said: wave", "Station: arm did not finish task 1.",
                          "you said: Station: arm did not finish task 1.", "Voice: wave again"])

    def test_attached_text_goes_to_the_agent_with_its_message_and_stays_out_of_the_history_and_the_journal(self):
        states = iter(["\nstate 1", "\nstate 2"])
        self.chat.tell("Voice: wave", attach=lambda: next(states))
        self.chat.tell("Voice: wave again", attach=lambda: next(states))
        deadline = time.monotonic() + 5
        while len(self.said()) < 4 and time.monotonic() < deadline:
            time.sleep(0.01)
        self.assertEqual([m["content"] for m in self.handler.requests[-1][2]["messages"]],
                         ["Voice: wave", "you said: Voice: wave\nstate 1", "Voice: wave again\nstate 2"])
        self.assertEqual([text for who, text in self.said() if who == "person"], ["Voice: wave", "Voice: wave again"])

    def test_a_watch_follows_the_turn_of_the_agent_for_a_voice_command(self):
        self.release.clear()
        first = threading.Thread(target=call, args=(self.port, "/api/chat", b'{"text": "wave"}', self.JSON), daemon=True)
        first.start()
        deadline = time.monotonic() + 5
        while not self.handler.requests and time.monotonic() < deadline:
            time.sleep(0.01)
        watch = self.fleet.feedback.queue()
        self.chat.tell("Voice: where is the arm?", watch=watch)
        time.sleep(0.1)
        self.assertEqual(self.fleet.feedback.report(watch.number)["outcome_text"],
                         "The agent answers an earlier message first.")
        self.release.set()
        first.join(5)
        while self.fleet.feedback.report(watch.number)["outcome"] == "waiting" and time.monotonic() < deadline:
            time.sleep(0.01)
        self.assertEqual(self.fleet.feedback.report(watch.number), {
            "command": watch.number, "outcome": "answered", "outcome_final": True,
            "outcome_text": "you said: Voice: where is the arm?"})

    def test_a_refusal_of_the_gateway_reaches_the_page_and_the_log(self):
        self.handler.status = 405
        status, answer = call(self.port, "/api/chat", b'{"text": "wave"}', self.JSON)
        self.assertEqual(status, 502)
        self.assertIn("405: Method Not Allowed", answer["error"])
        self.assertIn("agent/start.sh", answer["error"])
        self.assertEqual(self.said(), [("person", "wave"), ("station", answer["error"])])

    def test_a_second_message_is_refused_while_the_agent_answers_the_first(self):
        self.release.clear()
        first = threading.Thread(target=call, args=(self.port, "/api/chat", b'{"text": "wave"}', self.JSON), daemon=True)
        first.start()
        deadline = time.monotonic() + 5
        while not self.handler.requests and time.monotonic() < deadline:
            time.sleep(0.01)
        self.assertEqual(call(self.port, "/api/chat", b'{"text": "stop"}', self.JSON)[0], 409)
        self.release.set()
        first.join(5)
        self.assertEqual(self.said(), [("person", "wave"), ("agent", "you said: wave")])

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
            venue, answers, motion = recording.load(Path(folder) / "session")

        played = Tracker()
        inbox = played.listen()
        recording.play(played, answers, motion, speed=10)
        events = [inbox.get_nowait() for _ in range(inbox.qsize())][1:]      # without the snapshot
        self.assertEqual((venue, motion), (VENUE, []))
        self.assertEqual([(e["camera"], e["fix"], e["x"], e["y"]) for e in events],
                         [(a["camera"], a["fix"], a["x"], a["y"]) for a in answers])
        self.assertTrue(all(abs((e["done"] - e["taken"]) - 70) <= 5 for e in events))    # 700 ms at speed 10

    def test_playback_gives_the_recorded_imu_samples_to_the_fused_path(self):
        live = Tracker()
        live.add_camera("a")
        with tempfile.TemporaryDirectory() as folder:
            recorder = recording.Recorder(Path(folder) / "session", pictures=False)
            now = live.clock()
            recorder.add_motion("a", now, [(now - 300, 0.0, 0.3), (now - 200, 0.0, 0.3)])
            recorder.add(live.record(fix("a", 1.0, 2.0), taken=now - 250))
            recorder.add_motion("a", now + 100, [(now - 100, 0.0, 0.3), (now, 0.0, 0.3)])
            recorder.close(VENUE)
            _, answers, motion = recording.load(Path(folder) / "session")

        played = Tracker()
        played.add_camera("a")                  # as __main__ does for each camera of the session
        recording.play(played, answers, motion)
        points = played.snapshot()["fused"]["a"]["points"]
        self.assertEqual((points[0]["x"], points[0]["y"]), (1.0, 2.0))      # the path starts at the fix
        self.assertEqual([p["t"] - points[0]["t"] for p in points], [0, 50, 150, 250])   # then each later sample

    def test_playback_gives_the_recorded_pictures_to_the_feed(self):
        live = Tracker()
        live.add_camera("a")
        with tempfile.TemporaryDirectory() as folder:
            session = Path(folder) / "session"
            recorder = recording.Recorder(session)
            for k in range(3):                                                # a camera that stands, one fix per second
                recorder.add(live.record(fix("a", 2.0 + 0.1 * k, 0.0), taken=live.clock() - 400 + 1000 * k),
                             f"jpeg {k}".encode())
            recorder.close(VENUE)
            _, answers, motion = recording.load(session)

            played = Tracker()
            recording.play(played, answers, motion, speed=1000, folder=session)
            frame = played.frame("a")
            self.assertEqual((frame.jpeg, frame.n), (b"jpeg 2", 3))
            self.assertEqual(frame.taken, played.last_fix["a"]["taken"])        # the picture and its position agree

            for path in (session / "a").iterdir():                            # a session in git keeps no pictures
                path.unlink()
            without = Tracker()
            recording.play(without, answers, motion, speed=1000, folder=session)
            self.assertIsNone(without.frame("a"))
            self.assertAlmostEqual(without.positions()["a"]["x"], 2.15, delta=0.06)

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
        self.assertEqual([camera.name for camera in everything.push_cameras], ["maixcam-body", "shoulder-camera"])
        self.assertEqual(everything.camera("maixcam-body").mount, settings.Mount(forward_m=0.15))
        self.assertIsNone(everything.camera("shoulder-camera").mount)
        self.assertEqual((everything.shoulder.camera, everything.arm.host), ("shoulder-camera", "root@192.168.116.102"))
        self.assertEqual(everything.robots, [settings.Robot(name="maixcam-body", camera="maixcam-body")])
        self.assertEqual(everything.voice, settings.Voice())     # the example shows the defaults
        self.assertEqual(everything.gorino, settings.Gorino(console="https://gorino.local:8443", camera="gorino-head"))
        self.assertEqual(everything.so101, settings.So101(port="/dev/cu.usbmodem5B790811081"))

    def test_mistakes_are_named(self):
        cases = {
            '[[camera]]\nname = "a"\nkind = "push"\nfocal_px = 500': "token",
            '[[camera]]\nname = "a"\nkind = "push"\n[inbox]\ntoken = "t"': "focal_px",
            '[[camera]]\nname = "a"\nkind = "maixcam-usb"\nfocal_px = 0': "focal_px must be",
            '[[camera]]\nname = "a"\nkind = "maixcam-usb"\nfocal_px = 500\nmin_inliers = 11': "min_inliers must be",
            '[[camera]]\nname = "a"\nkind = "usb"\nfocal_px = 500': "kind must be one of",
            '[[camera]]\nname = "a b"\nkind = "maixcam-usb"\nfocal_px = 500': "letters, digits",
            '[locator]\nhots = "x"': "hots",
            '[shoulder]\nhost = "pi"\ncamera = "none"': "not the name of a [[camera]]",
            '[arm]\nname = "arm"': "host",
            "[so101]": "port",
            '[so101]\nport = "COM3"': "serial port of the arm",
            '[so101]\nport = "/dev/cu.usbmodem1"\nname = "arm"\n[arm]\nhost = "root@arm"': "its own name",
            '[[camera]]\nname = "a"\nkind = "maixcam-usb"\nfocal_px = 500\n[[robot]]\nname = "r"\ncamera = "b"':
                "not the name of a [[camera]]",
            '[[camera]]\nname = "a"\nkind = "maixcam-usb"\nfocal_px = 500\n[[robot]]\nname = "a"\n[[robot]]\nname = "r"\n'
            'camera = "a"': "one robot only",
            '[[camera]]\nname = "a"\nkind = "maixcam-usb"\nfocal_px = 500\n[[camera]]\nname = "b"\nkind = "maixcam-usb"\n'
            'focal_px = 500\n[[robot]]\nname = "a"\ncamera = "b"': "its own name",
            '[station]\nport = "8780"': "port must be of type int",
            '[voice]\npython = ""': "must name the command",
            '[voice]\npython = "uv \'run"': "not a command",
            '[stick]\npython = ""\n[inbox]\ntoken = "t"': "a Python that has bleak",
            "[stick]": "[stick] needs [inbox] token",
            '[[camera]]\nname = "a"\nkind = "maixcam-usb"\nfocal_px = 500\n[camera.mount]\nyaw_deg = 270': "yaw_deg must be",
            '[[camera]]\nname = "a"\nkind = "maixcam-usb"\nfocal_px = 500\n[camera.mount]\nup_m = 1': "up_m",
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
