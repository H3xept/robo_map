import json
import shutil
import socket
import subprocess
import threading
import unittest
import urllib.error
import urllib.request
from pathlib import Path

from robomap.station import stick_imu
from robomap.station.agent_tools import EMOTIONS, GIMBAL_ACTIONS, PROMPT_ACTIONS, STOP_PRESSED, Fleet, Refused
from robomap.station.chat import Chat
from robomap.station.server import serve
from robomap.station.tracker import Tracker


class PolybotDouble:
    """In-memory SDK boundary; never opens SSH or a hardware device."""
    kind = "polybot"
    camera = ""
    simulated = False

    def __init__(self, name="polybot"):
        self.name = name
        self.can = ["emotion", "gimbal", "prompt", "face_tracking", "imu_mode"]
        self.problem = ""
        self.expression = None          # the expression that the state of the tracker names
        self.link_state = "ok"
        self.face_tracking_enabled = False
        self.command_epoch = 0
        self.sent = []
        self.halts = 0
        self.failure = None
        self.before_admit = None
        self.admitted = threading.Event()
        self.answer_gate = None
        self.lock = threading.Lock()
        self.acceptance = {"accepted": True, "outcome": "accepted", "tracker": {"pan_us": 1500},
                           "meaning": "Tracker accepted; not physical completion."}

    def link(self):
        return self.link_state

    def describe(self):
        return {"link": self.link(), "problem": self.problem or None, "command_phase": "idle",
                "transport_hold": False, "tracker_available": True, "state_live": self.link() == "ok",
                "face_tracking_enabled": self.face_tracking_enabled, "idle_pan_us": 1500, "idle_tilt_us": 900,
                "expression": self.expression}

    def command(self, kind, *, expected_epoch=None, **arguments):
        if self.before_admit:
            self.before_admit()
        with self.lock:
            if expected_epoch is not None and expected_epoch != self.command_epoch:
                raise ValueError("Polybot command was invalidated by STOP or release.")
            if self.failure:
                raise self.failure
            self.sent.append((kind, arguments))
            if kind == "face_tracking":
                self.face_tracking_enabled = arguments["enabled"]
            self.admitted.set()
        if self.answer_gate:
            if not self.answer_gate.wait(3):
                raise OSError("test acknowledgment timed out")
            if expected_epoch is not None and expected_epoch != self.command_epoch:
                raise OSError("STOP interrupted command; outcome unknown")
        return self.acceptance

    def halt(self):
        with self.lock:
            self.command_epoch += 1
            self.halts += 1

    def tick(self):
        return None


class PolybotFleetTest(unittest.TestCase):
    def setUp(self):
        self.tracker = Tracker()
        self.robot = PolybotDouble()
        self.other = PolybotDouble("other")
        self.fleet = Fleet(self.tracker, [self.robot, self.other])

    def test_real_roster_has_no_invented_pose_and_reading_never_commands(self):
        shown = self.fleet.get_state()["robots"][0]
        self.assertEqual((shown["robot"], shown["kind"], shown["can"], shown["imu_mode"]),
                         ("polybot", "polybot", ["emotion", "gimbal", "prompt", "face_tracking", "imu_mode"], None))
        self.assertIsNone(shown["pose"])
        self.assertIsNone(shown["camera"])
        self.assertNotIn("nearest_place", shown)
        self.assertEqual(self.robot.sent, [])

    def test_each_tool_routes_to_the_exact_robot_and_returns_sdk_acceptance_unchanged(self):
        cases = [("emotion", {"mode": "love"}),
                 ("gimbal", {"action": "aim", "pan": -1000, "tilt": 1000, "seconds": .1}),
                 ("prompt", {"action": "finish"}), ("face_tracking", {"enabled": True}),
                 ("face_tracking", {"enabled": False})]
        for tool, args in cases:
            answer = self.fleet.call(tool, {"robot": "other", **args})
            self.assertEqual(answer.pop("robot_state")["robot"], "other")
            self.assertEqual(answer, self.other.acceptance)
        self.assertEqual(self.other.sent, cases)
        self.assertEqual(self.robot.sent, [])
        self.assertEqual(self.fleet.tasks, {})
        commands = [event for event in self.fleet.journal.events() if event["kind"] == "command"]
        self.assertEqual([event["acceptance"] for event in commands], [self.other.acceptance] * len(cases))

    def test_invalid_inputs_never_reach_the_sdk(self):
        cases = [("emotion", {"mode": value}) for value in ("happy", "LOVE", None, True, [], {})]
        cases += [("prompt", {"action": value}) for value in ("status", "submit", None, [], True)]
        cases += [("gimbal", {"action": value}) for value in ("home", "calibrate", None, [], True)]
        cases += [("face_tracking", {"enabled": value}) for value in (0, 1, "true", "false", None, [], {})]
        cases += [("face_tracking", {}), ("face_tracking", {"enabled": False, "extra": 1})]
        for axis in ("pan", "tilt"):
            cases += [("gimbal", {"action": "aim", axis: value})
                      for value in (-1001, 1001, 1.0, True, "1", None, [], float("nan"))]
        cases += [("gimbal", {"action": "aim", "seconds": value})
                  for value in (0, .099, 10.01, 10**1000, True, "0.25", None, [], float("nan"), float("inf"))]
        cases += [("emotion", {"mode": "love", "extra": 1}), ("emotion", {}),
                  ("prompt", {"action": "start", "text": "arbitrary text"}),
                  ("gimbal", {"action": "release", "pan": True})]
        for tool, args in cases:
            with self.subTest(tool=tool, arguments=args), self.assertRaises(Refused):
                self.fleet.call(tool, {"robot": "polybot", **args})
        for robot in ([], {}, None, True):
            with self.subTest(robot=robot), self.assertRaises(Refused):
                self.fleet.call("emotion", {"robot": robot, "mode": "love"})
        for arguments in ([], None, "robot", True):
            with self.subTest(arguments=arguments), self.assertRaises(Refused):
                self.fleet.call("emotion", arguments)
        self.assertEqual(self.robot.sent, [])

    def test_unknown_person_wrong_kind_missing_capability_and_lost_link_are_refused(self):
        self.tracker.add_camera("person")
        for name in ("absent", "person"):
            with self.subTest(name=name), self.assertRaises(Refused):
                self.fleet.call("emotion", {"robot": name, "mode": "love"})
        self.robot.kind = "camera"
        with self.assertRaisesRegex(Refused, "cannot do emotion"):
            self.fleet.call("emotion", {"robot": "polybot", "mode": "love"})
        self.robot.kind = "polybot"
        self.robot.can.remove("emotion")
        with self.assertRaisesRegex(Refused, "cannot do emotion"):
            self.fleet.call("emotion", {"robot": "polybot", "mode": "love"})
        self.robot.can.append("emotion")
        self.robot.can.remove("face_tracking")
        for enabled in (True, False):
            with self.subTest(enabled=enabled), self.assertRaisesRegex(Refused, "cannot do face_tracking"):
                self.fleet.call("face_tracking", {"robot": "polybot", "enabled": enabled})
        self.robot.can.append("face_tracking")
        self.robot.link_state = "lost"
        for tool, args in [("emotion", {"mode": "love"}), ("gimbal", {"action": "release"}),
                           ("prompt", {"action": "cancel"}), ("face_tracking", {"enabled": False})]:
            with self.subTest(tool=tool), self.assertRaisesRegex(Refused, "no link"):
                self.fleet.call(tool, {"robot": "polybot", **args})
        self.assertEqual(self.robot.sent, [])

    def test_stop_blocks_new_control_but_allows_safe_release_resume_and_cancel(self):
        self.fleet.call("face_tracking", {"robot": "polybot", "enabled": True})
        self.fleet.press_stop()
        self.assertEqual((self.robot.halts, self.other.halts), (1, 1))
        for tool, args in [("emotion", {"mode": "love"}), ("gimbal", {"action": "aim"}),
                           ("gimbal", {"action": "nod"}), ("prompt", {"action": "start"}),
                           ("prompt", {"action": "finish"}), ("face_tracking", {"enabled": True})]:
            with self.subTest(tool=tool, args=args), self.assertRaises(Refused) as refused:
                self.fleet.call(tool, {"robot": "polybot", **args})
            self.assertEqual(str(refused.exception), STOP_PRESSED)
        self.robot.problem = "last command outcome unknown"
        for tool, action in (("gimbal", "release"), ("gimbal", "resume"), ("prompt", "cancel")):
            self.fleet.call(tool, {"robot": "polybot", "action": action})
        self.fleet.call("face_tracking", {"robot": "polybot", "enabled": False})
        self.assertIs(self.fleet.get_state()["robots"][0]["face_tracking_enabled"], False)
        self.assertTrue(self.fleet.get_state()["stop_pressed"])
        self.robot.problem = ""
        self.fleet.release()
        self.assertEqual(len(self.robot.sent), 5)  # Release STOP does not send/replay anything.
        self.assertIs(self.fleet.get_state()["robots"][0]["face_tracking_enabled"], False)
        self.fleet.call("emotion", {"robot": "polybot", "mode": "love"})

    def test_sdk_refusal_and_unknown_outcome_are_visible_not_successful_receipts(self):
        for failure in (ValueError("tracker busy"), OSError("ack lost; outcome unknown")):
            self.robot.failure = failure
            with self.subTest(failure=str(failure)), self.assertRaisesRegex(Refused, str(failure)):
                self.fleet.call("emotion", {"robot": "polybot", "mode": "love"})
        self.robot.failure = None
        self.robot.problem = "transport inhibit is present"
        with self.assertRaisesRegex(Refused, "transport inhibit"):
            self.fleet.call("emotion", {"robot": "polybot", "mode": "love"})
        self.assertFalse(any(event["kind"] == "command" for event in self.fleet.journal.events()))

    def test_stop_only_one_robot_routes_halt_without_claiming_motor_off(self):
        state = self.fleet.call("stop", {"robot": "other"})
        self.assertEqual((self.robot.halts, self.other.halts), (0, 1))
        self.assertFalse(state["stop_pressed"])

    def start_command(self):
        errors = []
        def run():
            try:
                self.fleet.call("gimbal", {"robot": "polybot", "action": "aim"})
            except Refused as error:
                errors.append(str(error))
        worker = threading.Thread(target=run, daemon=True)
        worker.start()
        return worker, errors

    def test_waiting_for_transport_does_not_hold_fleet_lock_or_delay_stop(self):
        self.robot.answer_gate = threading.Event()
        worker, errors = self.start_command()
        self.assertTrue(self.robot.admitted.wait(1))
        stopped = threading.Event()
        def stop_and_read():
            self.fleet.press_stop()
            self.fleet.get_state()
            stopped.set()
        stopper = threading.Thread(target=stop_and_read, daemon=True)
        stopper.start()
        try:
            self.assertTrue(stopped.wait(1), "STOP/state blocked behind the command reply")
            self.assertTrue(worker.is_alive())
        finally:
            self.robot.answer_gate.set()
            worker.join(2)
            stopper.join(2)
        self.assertFalse(worker.is_alive())
        self.assertEqual(errors, ["STOP interrupted command; outcome unknown"])

    def test_stop_and_release_in_admission_gap_cannot_send_old_command(self):
        entered, proceed = threading.Event(), threading.Event()
        def before_admit():
            entered.set()
            if not proceed.wait(3):
                raise OSError("test admission timed out")
        self.robot.before_admit = before_admit
        worker, errors = self.start_command()
        try:
            self.assertTrue(entered.wait(1))
            self.fleet.press_stop()
            self.fleet.release()
        finally:
            proceed.set()
            worker.join(2)
        self.assertFalse(worker.is_alive())
        self.assertEqual(self.robot.sent, [])
        self.assertEqual(errors, ["Polybot command was invalidated by STOP or release."])

    def test_a_second_expression_waits_until_the_first_ends(self):
        now = [100.0]
        fleet = Fleet(Tracker(), [self.robot], monotonic=lambda: now[0])
        fleet.call("emotion", {"robot": "polybot", "mode": "love"})
        done = threading.Event()
        worker = threading.Thread(target=lambda: (fleet.call("gimbal", {"robot": "polybot", "action": "nod"}),
                                                  done.set()), daemon=True)
        worker.start()
        self.robot.expression = "love"          # the tracker plays love
        self.assertFalse(done.wait(0.3))
        self.assertEqual(self.robot.sent, [("emotion", {"mode": "love"})])
        self.robot.expression = None            # love ended
        self.assertTrue(done.wait(2))
        self.assertEqual([kind for kind, _ in self.robot.sent], ["emotion", "gimbal"])
        self.assertEqual(self.robot.sent[1][1]["action"], "nod")


class PolybotImuTest(unittest.TestCase):
    """IMU mode: the voice stick steers the gimbal (stick_imu.py)."""

    def setUp(self):
        self.now = 100.0
        self.robot = PolybotDouble()
        self.other = PolybotDouble("other")
        self.fleet = Fleet(Tracker(), [self.robot, self.other], monotonic=lambda: self.now)

    def on(self, robot="polybot"):
        return self.fleet.call("imu_mode", {"robot": robot, "enabled": True})

    def read(self, yaw, pitch, zero=False):
        return self.fleet.stick_reading({"yaw_deg": yaw, "pitch_deg": pitch, "zero": zero})

    def tick(self):
        self.now += stick_imu.AIM_S
        self.fleet.imu_tick()

    def aims(self):
        return [(arguments["pan"], arguments["tilt"]) for kind, arguments in self.robot.sent
                if kind == "gimbal" and arguments["action"] == "aim"]

    def imu_state(self):
        return self.fleet.get_state()["robots"][0]["imu_mode"]

    def test_flat_stick_aims_forward_and_turn_right_and_front_up_aim_right_and_up(self):
        self.assertEqual(self.read(10, 0), {"imu_mode": False})
        self.on()
        # The first reading is the centre of the pan only: a stick tilted at the start still aims up.
        self.assertEqual(self.read(10, 15), {"imu_mode": True, "robot": "polybot", "pan": 0, "tilt": -500})
        self.assertEqual(self.read(10, 0)["tilt"], 0)
        # 30° clockwise seen from above (yaw down) is right; the front end 10° up is tilt up (negative).
        self.assertEqual(self.read(-20, 10), {"imu_mode": True, "robot": "polybot", "pan": 750, "tilt": -333})
        self.tick()
        self.assertEqual(self.robot.sent[-1], ("gimbal", {"action": "aim", "pan": 750, "tilt": -333,
                                                          "seconds": stick_imu.HOLD_S}))
        self.read(100, -80)
        self.tick()
        self.assertEqual(self.aims()[-1], (-1000, 1000))
        self.assertEqual(self.imu_state()["aim"], {"pan": -1000, "tilt": 1000})

    def test_side_button_makes_the_present_direction_the_centre(self):
        self.on()
        self.read(0, 0)
        self.assertEqual(self.read(-40, 0)["pan"], 1000)
        self.assertEqual(self.read(-40, 0, zero=True)["pan"], 0)
        self.assertEqual(self.read(-50, 0)["pan"], 250)

    def test_a_silent_stick_aims_nothing_and_a_new_reading_aims_again(self):
        self.on()
        self.read(0, 0)
        self.now += stick_imu.FRESH_S + 0.01
        self.fleet.imu_tick()
        self.assertEqual(self.aims(), [])
        self.assertEqual(self.imu_state()["stick"], "silent")
        self.read(-4, 0)
        self.tick()
        self.assertEqual(self.aims(), [(100, 0)])

    def test_off_releases_the_gimbal_and_ends_the_aims(self):
        self.on()
        self.read(0, 0)
        self.tick()
        answer = self.fleet.call("imu_mode", {"robot": "polybot", "enabled": False})
        self.assertEqual((answer["imu_mode"], self.robot.sent[-1]), (False, ("gimbal", {"action": "release"})))
        self.assertEqual(self.read(0, 0), {"imu_mode": False})
        self.tick()
        self.assertEqual(len(self.aims()), 1)
        self.assertIsNone(self.imu_state())

    def test_stop_ends_imu_mode_and_refuses_to_start_it(self):
        self.on()
        self.read(0, 0)
        self.fleet.press_stop()
        self.tick()
        self.assertEqual((self.aims(), self.imu_state(), self.read(0, 0)), ([], None, {"imu_mode": False}))
        with self.assertRaises(Refused) as refused:
            self.on()
        self.assertEqual(str(refused.exception), STOP_PRESSED)
        self.fleet.release()
        self.on()
        self.fleet.call("stop", {"robot": "polybot"})
        self.assertIsNone(self.imu_state())

    def test_stop_while_an_aim_waits_for_admission_sends_no_aim(self):
        self.on()
        self.read(0, 0)
        self.robot.before_admit = self.fleet.press_stop
        self.tick()
        self.assertEqual((self.aims(), self.imu_state()), ([], None))

    def test_gimbal_aims_are_refused_while_on_and_release_or_resume_end_it(self):
        for action in ("release", "resume"):
            with self.subTest(action=action):
                self.on()
                with self.assertRaisesRegex(Refused, "IMU mode steers the gimbal of polybot"):
                    self.fleet.call("gimbal", {"robot": "polybot", "action": "aim", "pan": 10})
                self.assertEqual(self.robot.sent, [])
                self.fleet.call("gimbal", {"robot": "polybot", "action": action})
                self.assertIsNone(self.imu_state())
                self.robot.sent.clear()
        self.on()
        self.fleet.call("face_tracking", {"robot": "polybot", "enabled": False})
        self.assertIsNone(self.imu_state())

    def test_an_emotion_pauses_the_aims_until_it_ends(self):
        self.on()
        self.read(0, 0)
        self.tick()
        self.fleet.call("emotion", {"robot": "polybot", "mode": "love"})
        # The tracker refuses an emotion while an aim holds: the release comes first.
        self.assertEqual(self.robot.sent[1:], [("gimbal", {"action": "release"}), ("emotion", {"mode": "love"})])
        self.assertTrue(self.imu_state()["paused"])
        self.robot.expression = "love"
        for _ in range(5):
            self.read(0, 0)
            self.tick()
        self.assertEqual(len(self.aims()), 1)
        self.robot.expression = None
        self.read(-4, 0)
        self.tick()
        self.assertEqual(self.aims(), [(0, 0), (100, 0)])
        self.assertFalse(self.imu_state()["paused"])

    def test_one_stick_steers_one_robot(self):
        self.on()
        with self.assertRaisesRegex(Refused, "IMU mode steers polybot"):
            self.on("other")
        self.robot.can.remove("imu_mode")
        with self.assertRaisesRegex(Refused, "cannot do imu_mode"):
            self.fleet.call("imu_mode", {"robot": "polybot", "enabled": False})

    def test_a_refused_aim_shows_its_reason_and_waits_before_the_next(self):
        self.on()
        self.read(0, 0)
        self.robot.failure = ValueError("Polybot command is busy; no command queued.")
        self.tick()
        self.assertEqual(self.imu_state()["problem"], "Polybot command is busy; no command queued.")
        self.robot.failure = None
        self.read(0, 0)
        self.now += stick_imu.AIM_S        # earlier than RETRY_S after the refusal
        self.fleet.imu_tick()
        self.assertEqual(self.aims(), [])
        self.read(0, 0)
        self.now += stick_imu.RETRY_S
        self.fleet.imu_tick()
        self.assertEqual(self.aims(), [(0, 0)])


class PolybotServerTest(unittest.TestCase):
    JSON = {"Content-Type": "application/json"}

    def setUp(self):
        self.tracker = Tracker()
        self.robot = PolybotDouble()
        self.fleet = Fleet(self.tracker, [self.robot])
        def free_port():
            with socket.socket() as probe:
                probe.bind(("127.0.0.1", 0))
                return probe.getsockname()[1]
        self.port, self.inbox = free_port(), free_port()
        self.servers = serve(self.tracker, self.fleet, Chat("http://127.0.0.1:9", None, self.fleet.journal),
                             "live", self.port, ("127.0.0.1", self.inbox, "secret"))

    def tearDown(self):
        self.tracker.stop()
        for server in self.servers:
            server.shutdown()
            server.server_close()

    def post(self, path, message, port=None, headers=None):
        request = urllib.request.Request(f"http://127.0.0.1:{port or self.port}{path}",
                                         data=json.dumps(message).encode(), headers=headers or self.JSON)
        try:
            with urllib.request.urlopen(request, timeout=3) as response:
                return response.status, json.loads(response.read())
        except urllib.error.HTTPError as error:
            with error:
                return error.code, json.loads(error.read())

    def mcp(self, tool, arguments):
        return self.post("/mcp", {"jsonrpc": "2.0", "id": 1, "method": "tools/call",
                                  "params": {"name": tool, "arguments": arguments}})

    def test_dashboard_and_mcp_return_the_same_sdk_acceptance(self):
        for tool, args in [("emotion", {"mode": "curious"}), ("gimbal", {"action": "release"}),
                           ("prompt", {"action": "finish"}), ("face_tracking", {"enabled": True}),
                           ("face_tracking", {"enabled": False})]:
            arguments = {"robot": "polybot", **args}
            status, dashboard = self.post("/api/command", {"tool": tool, "arguments": arguments})
            rpc_status, rpc = self.mcp(tool, arguments)
            self.assertEqual((status, rpc_status), (200, 200))
            self.assertEqual(dashboard["answer"], self.robot.acceptance)
            self.assertFalse(rpc["result"]["isError"])
            agent = json.loads(rpc["result"]["content"][0]["text"])
            self.assertEqual(agent.pop("robot_state")["robot"], "polybot")       # the agent gets the state too
            self.assertEqual(agent, dashboard["answer"])
        senders = [event["by"] for event in self.fleet.journal.events() if event["kind"] == "tool"]
        self.assertEqual(senders, ["dashboard", "agent"] * 5)
        self.assertIs(dashboard["robots"][0]["face_tracking_enabled"], False)
        self.assertEqual((dashboard["robots"][0]["idle_pan_us"], dashboard["robots"][0]["idle_tilt_us"]), (1500, 900))

    def test_both_paths_refuse_invalid_input_and_stop_with_safe_exits(self):
        invalid = {"robot": "polybot", "action": "aim", "pan": True}
        self.assertEqual(self.post("/api/command", {"tool": "gimbal", "arguments": invalid})[0], 409)
        self.assertTrue(self.mcp("gimbal", invalid)[1]["result"]["isError"])
        self.assertTrue(self.mcp("emotion", ["not", "an", "object"])[1]["result"]["isError"])
        for enabled in (0, 1, "false", None):
            arguments = {"robot": "polybot", "enabled": enabled}
            self.assertEqual(self.post("/api/command", {"tool": "face_tracking", "arguments": arguments})[0], 409)
            self.assertTrue(self.mcp("face_tracking", arguments)[1]["result"]["isError"])
        self.post("/api/stop", {})
        self.assertEqual(self.post("/api/command", {"tool": "prompt", "arguments": {"robot": "polybot", "action": "start"}})[0], 409)
        arguments = {"robot": "polybot", "enabled": True}
        self.assertEqual(self.post("/api/command", {"tool": "face_tracking", "arguments": arguments})[0], 409)
        self.assertTrue(self.mcp("face_tracking", arguments)[1]["result"]["isError"])
        arguments["enabled"] = False
        self.assertEqual(self.post("/api/command", {"tool": "face_tracking", "arguments": arguments})[0], 200)
        self.assertFalse(self.mcp("face_tracking", arguments)[1]["result"]["isError"])
        for tool, action in (("gimbal", "release"), ("gimbal", "resume"), ("prompt", "cancel")):
            self.assertEqual(self.post("/api/command", {"tool": tool, "arguments": {"robot": "polybot", "action": action}})[0], 200)
        self.assertTrue(self.fleet.stop_pressed)

    def test_existing_http_safety_and_tool_allowlist_are_preserved(self):
        message = {"tool": "emotion", "arguments": {"robot": "polybot", "mode": "love"}}
        self.assertEqual(self.post("/api/command", message, headers={**self.JSON, "Host": "evil.example"})[0], 403)
        self.assertEqual(self.post("/api/command", message, headers={"Content-Type": "text/plain"})[0], 415)
        self.assertEqual(self.post("/api/command", message, port=self.inbox,
                                   headers={**self.JSON, "Authorization": "Bearer secret"})[0], 404)
        for tool in ("wave", "stop", "get_state", "arbitrary"):
            self.assertEqual(self.post("/api/command", {"tool": tool, "arguments": {}})[0], 400)
        self.assertEqual(self.robot.sent, [])

    def test_inbox_takes_stick_readings_with_the_token_only(self):
        token = {**self.JSON, "Authorization": "Bearer secret"}
        reading = {"yaw_deg": 0, "pitch_deg": 0, "zero": True}
        self.assertEqual(self.post("/api/stick", reading, port=self.inbox)[0], 401)
        self.assertEqual(self.post("/api/stick", reading, port=self.inbox,
                                   headers={"Content-Type": "text/plain", "Authorization": "Bearer secret"})[0], 415)
        for wrong in ({"yaw_deg": "0", "pitch_deg": 0}, {"yaw_deg": 0, "pitch_deg": 91},
                      {"yaw_deg": 0, "pitch_deg": 0, "zero": 1}, {"yaw_deg": 0}):
            self.assertEqual(self.post("/api/stick", wrong, port=self.inbox, headers=token)[0], 400)
        self.assertEqual(self.post("/api/stick", reading, port=self.inbox, headers=token), (200, {"imu_mode": False}))
        status, answer = self.post("/api/command", {"tool": "imu_mode", "arguments": {"robot": "polybot", "enabled": True}})
        self.assertEqual((status, answer["robots"][0]["imu_mode"]["aim"]), (200, None))
        self.assertEqual(self.post("/api/stick", {"yaw_deg": -8, "pitch_deg": 0}, port=self.inbox, headers=token),
                         (200, {"imu_mode": True, "robot": "polybot", "pan": 0, "tilt": 0}))
        self.assertEqual(self.robot.sent, [])


@unittest.skipUnless(shutil.which("node"), "Node is needed for the isolated dashboard event regression")
class PolybotDashboardTest(unittest.TestCase):
    def test_hold_exit_error_refresh_and_unopened_page_paths(self):
        page = (Path(__file__).resolve().parents[1] / "robomap/station/web/index.html").read_text()
        controls = page.split("// Real Polybot controls share", 1)[1].split("// ----------------", 1)[0]
        controls = "// Real Polybot controls share" + controls
        harness = r"""
const assert = require('node:assert/strict');
const windowEvents = new Map(), documentEvents = new Map(), timers = new Map();
let timerId = 0, stopPressed = false, requests = [], pending = [], failAim = false, failRelease = false;
global.setTimeout = (fn, ms) => { const id = ++timerId; timers.set(id, {fn, ms}); return id; };
global.clearTimeout = id => timers.delete(id);
global.addEventListener = (type, fn) => windowEvents.set(type, fn);
class Node {
  constructor() {
    this.children = []; this.events = new Map(); this.attrs = {}; this.disabled = false; this.textContent = '';
    this.classList = {toggle() {}};
  }
  append(child) { this.children.push(child); }
  setAttribute(name, value) { this.attrs[name] = value; }
  addEventListener(type, fn) { this.events.set(type, fn); }
  replaceChildren(...children) { this.children = children; }
  setPointerCapture() {}
  emit(type, event = {}) { this.events.get(type)?.({preventDefault() {}, button: 0, pointerId: 1, ...event}); }
}
global.document = {hidden: false, addEventListener: (type, fn) => documentEvents.set(type, fn),
  createTextNode: text => { const node = new Node(); node.textContent = text; return node; }};
function element(tag, cls, text, parent) { const node = new Node(); node.textContent = text || ''; parent?.append(node); return node; }
function alertSet() {}
function onState() {}
const accepted = () => ({ok: true, json: async () => ({answer: {accepted: true, meaning: 'not physical completion'}})});
global.fetch = async (path, options) => {
  assert.equal(path, '/api/command');
  const request = JSON.parse(options.body);
  requests.push(request);
  if (request.arguments.action === 'aim') {
    if (failAim) throw new Error('tracker refused aim');
    return new Promise(resolve => pending.push(resolve));
  }
  if (failRelease) throw new Error('release unavailable');
  return accepted();
};
const flush = () => new Promise(resolve => setImmediate(resolve));
"""
        scenarios = r"""
(async () => {
  function fresh() {
    polybotCards.clear(); requests = []; pending = []; timers.clear();
    document.hidden = false; stopPressed = false; failAim = failRelease = false;
    const robot = {robot: 'polybot', link: 'ok', can: ['emotion', 'gimbal', 'prompt', 'face_tracking'], problem: null,
      transport_hold: false, state_live: true, face_tracking_enabled: false, idle_pan_us: 1500, idle_tilt_us: 900,
      command_phase: 'idle', camera: null, pose: null};
    polybotCard(robot);
    const entry = polybotCards.get('polybot');
    entry.button = entry.buttons.find(button => button.capability === 'gimbal' && !button.safe);
    return entry;
  }
  const actions = () => requests.map(request => request.arguments.action);
  const refreshTimers = () => [...timers.values()].filter(timer => timer.ms < 1000);
  async function settle() { for (const resolve of pending.splice(0)) resolve(accepted()); await flush(); }
  let entry = fresh();
  polybotCard(entry.robot); endAllAims();
  windowEvents.get('blur')(); windowEvents.get('pagehide')();
  document.hidden = true; documentEvents.get('visibilitychange')();
  assert.deepEqual(requests, [], 'rendering or exiting an untouched page must never issue robot commands');
  entry = fresh();
  const [enable, disable] = entry.buttons.filter(button => button.capability === 'face_tracking');
  enable.onclick(); await flush();
  assert.deepEqual(requests, [{tool: 'face_tracking', arguments: {robot: 'polybot', enabled: true}}]);
  requests = []; stopPressed = true; polybotCard(entry.robot);
  assert.equal(enable.disabled, true, 'STOP must block enable');
  assert.equal(disable.disabled, false, 'STOP must allow explicit disable');
  disable.onclick(); await flush();
  assert.deepEqual(requests, [{tool: 'face_tracking', arguments: {robot: 'polybot', enabled: false}}]);
  requests = []; stopPressed = false; delete entry.robot.face_tracking_enabled; polybotCard(entry.robot);
  assert.equal(enable.disabled, true); assert.equal(disable.disabled, true);
  assert.deepEqual(requests, [], 'unsupported status redraw must never send mode commands');
  for (const exit of ['pointerup', 'pointercancel', 'lostpointercapture', 'blur', 'contextmenu',
    'window-blur', 'pagehide', 'hidden', 'keyup']) {
    entry = fresh();
    if (exit === 'keyup') entry.button.emit('keydown', {key: 'Enter'});
    else entry.button.emit('pointerdown');
    assert.deepEqual(actions(), ['aim']);
    assert.equal(requests[0].arguments.seconds, .25);
    assert.equal(entry.hold.button, entry.button);
    if (exit === 'window-blur') windowEvents.get('blur')();
    else if (exit === 'pagehide') windowEvents.get('pagehide')();
    else if (exit === 'hidden') { document.hidden = true; documentEvents.get('visibilitychange')(); }
    else entry.button.emit(exit, {key: 'Enter'});
    assert.equal(entry.hold, null, exit);
    assert.equal(actions().at(-1), 'release', exit);
    await settle();
    assert.deepEqual(actions(), ['aim', 'release', 'release'], 'late aim acknowledgment gets a final safe release');
    assert.equal(refreshTimers().length, 0, exit);
  }
  entry = fresh();
  entry.button.setPointerCapture = () => { throw new Error('capture unavailable'); };
  entry.button.emit('pointerdown');
  assert.deepEqual(requests, [], 'capture failure must not begin a hold');
  entry = fresh(); failAim = true;
  entry.button.emit('pointerdown'); await flush();
  assert.equal(entry.hold, null);
  assert.equal(actions().filter(action => action === 'aim').length, 1);
  assert.equal(refreshTimers().length, 0);
  assert.match(entry.receipt.textContent, /Refused or unknown outcome/, 'successful cleanup must not hide a refusal');
  entry = fresh(); failAim = failRelease = true;
  entry.button.emit('pointerdown'); await flush();
  assert.equal(entry.hold, null);
  assert.equal(refreshTimers().length, 0, 'cleanup failure must never restart refreshing');
  entry = fresh();
  entry.button.emit('pointerdown'); await settle();
  const refresh = [...timers.entries()].find(([, timer]) => timer.ms < 1000);
  assert.ok(refresh, 'a held accepted aim schedules a short refresh');
  timers.delete(refresh[0]); refresh[1].fn();
  assert.deepEqual(actions(), ['aim', 'aim']);
  polybotCard(entry.robot);
  assert.equal(entry.hold.button, entry.button, 'status redraw preserves the actual held node');
  endAllAims(); await settle();
  assert.equal(refreshTimers().length, 0);
})().catch(error => { console.error(error); process.exitCode = 1; });
"""
        run = subprocess.run([shutil.which("node"), "-e", harness + controls + scenarios],
                             capture_output=True, text=True, timeout=10)
        self.assertEqual(run.returncode, 0, run.stdout + run.stderr)


if __name__ == "__main__":
    unittest.main()
