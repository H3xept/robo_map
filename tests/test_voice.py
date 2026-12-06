import json
import sys
import tempfile
import textwrap
import unittest
from pathlib import Path

from robomap.station import settings
from robomap.station.agent_tools import Fleet
from robomap.station.arm import Arm
from robomap.station.chat import Chat
from robomap.station.server import serve
from robomap.station.tracker import Tracker
from robomap.station.voice import NO_TOKEN, SpeechError, Transcriber, Voice
from tests.test_station import call, free_port

# A speech service that speaks the protocol of robomap/voice/transcriber.py without Parakeet: the text is the
# audio bytes. The audio b"crash" makes it write a reason to standard error and end.
FAKE_SERVICE = textwrap.dedent("""
    import os, sys
    sys.path.insert(0, os.getcwd())
    from robomap import wire
    wire.write_message(sys.stdout.buffer, {"ready": True})
    while (header := wire.read_message(sys.stdin.buffer)) is not None:
        audio = wire.read_exact(sys.stdin.buffer, header["audio"])
        if audio == b"crash":
            print("out of memory", file=sys.stderr, flush=True)
            sys.exit(1)
        wire.write_message(sys.stdout.buffer, {"text": audio.decode()} if audio != b"noise" else {"error": "no audio"})
""")


class Heard:
    """A transcriber that hears one fixed text."""

    def __init__(self, text: str):
        self.text = text

    def transcribe(self, audio: bytes) -> str:
        return self.text


class VoiceTest(unittest.TestCase):
    def setUp(self):
        self.arm = Arm(settings.Arm(host="nobody@nowhere"))
        self.arm.hear({"joints": []})                            # the arm program reported: the link is up
        self.fleet = Fleet(Tracker(), [self.arm])
        self.task = self.fleet.call("wave", {"robot": "arm"})["task"]
        self.told = []                                           # (message, state of the wave at that moment)

    def tell(self, text: str, watch=None, attach=None) -> None:
        self.told.append((text, self.fleet.tasks[self.task].state))

    def test_stop_word_stops_the_robots_before_the_agent_reads_the_text(self):
        for spoken, text in (("  Halt.  ", "Halt."), ("Stop, stop!", "Stop, stop!")):
            with self.subTest(text=text):
                self.setUp()
                heard = Voice(Heard(spoken), self.fleet, self.tell).command(b"audio")
                self.assertEqual(heard, {"text": text, "stopped": True, "sent": True, "command": 1})
                self.assertEqual(self.told, [(f"Voice: {text}", "stopped")])

    def test_command_goes_to_the_agent_and_moves_no_robot(self):
        heard = Voice(Heard("Wave with the arm three times."), self.fleet, self.tell).command(b"audio")
        self.assertEqual(heard, {"text": "Wave with the arm three times.", "stopped": False, "sent": True, "command": 1})
        self.assertEqual(self.told, [("Voice: Wave with the arm three times.", "running")])

    def test_the_agent_gets_the_state_of_the_moment_the_station_sends_the_command(self):
        attached = []
        Voice(Heard("Wave again."), self.fleet, lambda text, watch, attach: attached.append(attach)).command(b"audio")
        self.fleet.stop("arm")                                   # the state changes while the command waits for its turn
        note, _, state = attached[0]().rpartition("\n")
        self.assertIn("fleet__get_state", note)
        self.assertEqual([(robot["robot"], robot["task"]["state"]) for robot in json.loads(state)["robots"]],
                         [("arm", "stopped")])

    def test_journal_shows_the_voice_command_the_stop_and_the_text_the_agent_did_not_get(self):
        Voice(Heard("Stop!"), self.fleet, None).command(b"audio")
        events = self.fleet.journal.events()
        heard = next(k for k, e in enumerate(events) if e["kind"] == "voice")
        self.assertEqual([(e["kind"], e.get("text") or e.get("state") or e.get("command")) for e in events[heard:]],
                         [("voice", "Stop!"), ("command", "stop"), ("task", "stopped"), ("wake", "Voice: Stop!")])
        self.assertEqual(events[-1]["error"], NO_TOKEN)

    def test_a_sentence_with_a_stop_word_goes_to_the_agent_and_stops_nothing(self):
        for text in ("Tell the lamp to sing Don't Stop Believing.", "Halt the arm.", "Stop the arm, stop!",
                     "Show the nonstop tour"):
            with self.subTest(text=text):
                heard = Voice(Heard(text), self.fleet, self.tell).command(b"audio")
                self.assertEqual((heard["stopped"], heard["sent"]), (False, True))
                self.assertEqual(self.told[-1], (f"Voice: {text}", "running"))

    def test_silence_tells_the_agent_nothing(self):
        heard = Voice(Heard(""), self.fleet, self.tell).command(b"audio")
        self.assertEqual((heard, self.told), ({"text": "", "stopped": False, "sent": False}, []))

    def test_stop_word_works_without_the_agent(self):
        heard = Voice(Heard("Freeze!"), self.fleet, None).command(b"audio")
        self.assertEqual((heard["stopped"], heard["sent"], heard["error"]), (True, False, NO_TOKEN))
        self.assertEqual(self.fleet.tasks[self.task].state, "stopped")


class TranscriberTest(unittest.TestCase):
    def setUp(self):
        self.folder = tempfile.TemporaryDirectory()
        program = Path(self.folder.name) / "fake_service.py"
        program.write_text(FAKE_SERVICE)
        self.transcriber = Transcriber(settings.Voice(python=f"'{sys.executable}' '{program}'"))

    def tearDown(self):
        self.transcriber.stop_and_check()
        self.folder.cleanup()

    def test_service_starts_again_after_a_crash_and_the_crash_names_its_reason(self):
        self.assertEqual(self.transcriber.transcribe("where is the arm".encode()), "where is the arm")
        with self.assertRaises(SpeechError) as error:
            self.transcriber.transcribe(b"crash")
        self.assertIn("out of memory", str(error.exception))
        self.assertEqual(self.transcriber.transcribe(b"wave"), "wave")

    def test_audio_that_the_service_cannot_read_is_an_error(self):
        with self.assertRaises(SpeechError) as error:
            self.transcriber.transcribe(b"noise")
        self.assertIn("cannot read the audio: no audio", str(error.exception))


class SpeechServerTest(unittest.TestCase):
    TOKEN = "secret-token"

    def start(self, voice) -> None:
        self.tracker = Tracker()
        self.port, self.inbox = free_port(), free_port()
        fleet = Fleet(self.tracker, [])
        self.servers = serve(self.tracker, fleet, Chat("http://127.0.0.1:9", None, fleet.journal), "live", self.port,
                             ("127.0.0.1", self.inbox, self.TOKEN), voice)

    def tearDown(self):
        self.tracker.stop()
        for server in self.servers:
            server.shutdown()
            server.server_close()

    def test_speech_becomes_a_command_and_the_dashboard_sees_the_talk_button(self):
        told = []
        self.start(Voice(Heard("Where is everyone?"), Fleet(Tracker(), []), lambda text, watch, attach: told.append(text)))
        status, heard = call(self.port, "/api/speech", b"webm", {"Content-Type": "audio/webm;codecs=opus"})
        self.assertEqual((status, heard), (200, {"text": "Where is everyone?", "stopped": False, "sent": True, "command": 1}))
        self.assertEqual(told, ["Voice: Where is everyone?"])
        self.assertTrue(call(self.port, "/api/state")[1]["voice"])

    def test_speech_is_refused_from_a_form_and_a_foreign_host(self):
        told = []
        self.start(Voice(Heard("wave"), Fleet(Tracker(), []), lambda text, watch, attach: told.append(text)))
        self.assertEqual(call(self.port, "/api/speech", b"wave", {"Content-Type": "text/plain"})[0], 415)
        self.assertEqual(call(self.port, "/api/speech", b"wave", {"Content-Type": "audio/wav", "Host": "evil.example"})[0], 403)
        self.assertEqual(told, [])

    def test_network_inbox_takes_speech_of_a_voice_device_with_the_token_only(self):
        told = []
        self.start(Voice(Heard("Wave with the arm."), Fleet(Tracker(), []), lambda text, watch, attach: told.append(text)))
        wrong = {"Content-Type": "audio/wav", "Authorization": "Bearer guess"}
        self.assertEqual(call(self.inbox, "/api/speech", b"wav", wrong)[0], 401)
        self.assertEqual(told, [])
        right = {"Content-Type": "audio/wav", "Authorization": f"Bearer {self.TOKEN}"}
        status, heard = call(self.inbox, "/api/speech", b"wav", right)
        self.assertEqual((status, heard), (200, {"text": "Wave with the arm.", "stopped": False, "sent": True, "command": 1}))
        self.assertEqual(told, ["Voice: Wave with the arm."])
        self.assertEqual(call(self.inbox, "/api/speech", b"wav", {**right, "Content-Type": "text/plain"})[0], 415)

    def test_without_the_agent_speech_answers_502_with_the_text(self):
        self.start(Voice(Heard("wave"), Fleet(Tracker(), []), None))
        status, heard = call(self.port, "/api/speech", b"wav", {"Content-Type": "audio/wav"})
        self.assertEqual((status, heard["text"], heard["sent"]), (502, "wave", False))

    def test_without_voice_settings_the_station_takes_no_speech(self):
        self.start(None)
        status, answer = call(self.port, "/api/speech", b"wav", {"Content-Type": "audio/wav"})
        self.assertEqual(status, 404)
        self.assertIn("[voice]", answer["error"])
        self.assertFalse(call(self.port, "/api/state")[1]["voice"])


class StickFeedbackTest(unittest.TestCase):
    """The voice stick shows the outcome of its voice command: the tool calls of the agent, accepted or refused."""
    TOKEN = "secret-token"
    JSON = {"Content-Type": "application/json"}

    def setUp(self):
        self.arm = Arm(settings.Arm(host="nobody@nowhere"))
        self.arm.hear({"joints": []})                            # the arm program reported: the link is up
        self.tracker = Tracker()
        self.fleet = Fleet(self.tracker, [self.arm])
        self.port, self.inbox = free_port(), free_port()
        self.watches = []                                        # the turn of the agent for each voice command
        voice = Voice(Heard("Wave with the arm."), self.fleet, lambda text, watch, attach: self.watches.append(watch))
        self.servers = serve(self.tracker, self.fleet, Chat("http://127.0.0.1:9", None, self.fleet.journal), "live",
                             self.port, ("127.0.0.1", self.inbox, self.TOKEN), voice)

    def tearDown(self):
        self.tracker.stop()
        for server in self.servers:
            server.shutdown()
            server.server_close()

    def speak(self):
        """The stick sends speech. Returns the number of the voice command and the turn of the agent for it."""
        status, heard = call(self.inbox, "/api/speech", b"wav",
                             {"Content-Type": "audio/wav", "Authorization": f"Bearer {self.TOKEN}"})
        self.assertEqual((status, heard["sent"]), (200, True))
        return heard["command"], self.watches[-1]

    def agent(self, tool: str, **arguments) -> bool:
        """One tool call of the agent over MCP. True when the station accepted it."""
        message = {"jsonrpc": "2.0", "id": 1, "method": "tools/call", "params": {"name": tool, "arguments": arguments}}
        status, answer = call(self.port, "/mcp", json.dumps(message).encode(), self.JSON)
        self.assertEqual(status, 200)
        return not answer["result"]["isError"]

    def stick(self, reading: dict) -> tuple[int, dict]:
        return call(self.inbox, "/api/stick", json.dumps(reading).encode(),
                    {**self.JSON, "Authorization": f"Bearer {self.TOKEN}"})

    def outcome(self, command: int) -> dict:
        """What the stick gets when it asks for the outcome of `command`, without the IMU mode."""
        status, answer = self.stick({"yaw_deg": 0, "pitch_deg": 0, "command": command})
        self.assertEqual((status, answer.pop("imu_mode")), (200, False))
        return answer

    def test_accepted_command_is_followed_to_the_end_of_its_task(self):
        command, turn = self.speak()
        self.assertEqual(self.outcome(command), {
            "command": command, "outcome": "waiting", "outcome_final": False,
            "outcome_text": "The agent answers an earlier message first."})
        turn.started()
        self.assertEqual(self.outcome(command)["outcome_text"], "The agent works on it.")
        self.assertTrue(self.agent("get_state"))
        self.assertTrue(self.agent("wave", robot="arm", times=2))
        self.assertEqual(self.outcome(command), {"command": command, "outcome": "accepted",
                                                 "outcome_text": "wave arm: running", "outcome_final": False})
        self.fleet.hear(self.arm, {"motion": "done"})
        self.assertFalse(self.outcome(command)["outcome_final"])     # the agent may still call another tool
        turn.ended("The arm waved twice.", None)
        self.assertEqual(self.outcome(command), {"command": command, "outcome": "done",
                                                 "outcome_text": "wave arm: done", "outcome_final": True})

    def test_refused_command_shows_the_reason(self):
        command, turn = self.speak()
        turn.started()
        self.assertTrue(self.agent("wave", robot="arm"))
        self.assertFalse(self.agent("wave", robot="arm"))           # the arm is busy with the first wave
        turn.ended("The arm is busy.", None)
        shown = self.outcome(command)
        self.assertEqual((shown["outcome"], shown["outcome_final"]), ("refused", False))   # the first wave still runs
        running, refused = shown["outcome_text"].split("\n")
        self.assertEqual(running, "wave arm: running")
        self.assertTrue(refused.startswith("wave arm: refused: arm is busy with task 1"), refused)
        self.fleet.hear(self.arm, {"motion": "failed", "why": "a motor is hot"})
        shown = self.outcome(command)
        self.assertEqual((shown["outcome"], shown["outcome_final"]), ("refused", True))
        self.assertEqual(shown["outcome_text"].split("\n")[0], "wave arm: failed: a motor is hot")

    def test_without_a_command_tool_the_stick_shows_the_answer_of_the_agent(self):
        command, turn = self.speak()
        turn.started()
        self.assertTrue(self.agent("get_state"))
        turn.ended("The arm is at its rest pose.", None)
        self.assertEqual(self.outcome(command), {"command": command, "outcome": "answered", "outcome_final": True,
                                                 "outcome_text": "The arm is at its rest pose."})
        command, turn = self.speak()
        turn.started()
        turn.ended(None, "The Gateway at http://127.0.0.1:18789 did not answer (timed out).")
        self.assertEqual(self.outcome(command), {
            "command": command, "outcome": "unanswered", "outcome_final": True,
            "outcome_text": "The agent did not answer: The Gateway at http://127.0.0.1:18789 did not answer (timed out)."})

    def test_tool_calls_outside_the_turn_of_the_command_belong_to_no_voice_command(self):
        command, turn = self.speak()
        self.assertTrue(self.agent("wave", robot="arm"))            # the agent answers an earlier message
        self.fleet.hear(self.arm, {"motion": "done"})
        turn.started()
        turn.ended("Done.", None)
        self.assertTrue(self.agent("wave", robot="arm"))            # a report of a failed task, after the turn
        self.assertEqual(self.outcome(command)["outcome"], "answered")

    def test_a_newer_voice_command_replaces_the_one_the_stick_waits_for(self):
        first, first_turn = self.speak()
        second, _ = self.speak()
        first_turn.started()                                         # the agent reads the older command first
        self.assertTrue(self.agent("wave", robot="arm"))
        first_turn.ended("Waving.", None)
        self.assertEqual(self.outcome(first), {"command": second})
        self.assertEqual(self.outcome(second)["outcome"], "waiting")
        self.assertEqual(self.stick({"yaw_deg": 0, "pitch_deg": 0}), (200, {"imu_mode": False}))
        for wrong in ("1", -1, True, 1.5):
            self.assertEqual(self.stick({"yaw_deg": 0, "pitch_deg": 0, "command": wrong})[0], 400)


if __name__ == "__main__":
    unittest.main()
