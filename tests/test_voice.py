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

    def tell(self, text: str) -> None:
        self.told.append((text, self.fleet.tasks[self.task].state))

    def test_stop_word_stops_the_robots_before_the_agent_reads_the_text(self):
        for spoken, text in (("  Halt.  ", "Halt."), ("Stop, stop!", "Stop, stop!")):
            with self.subTest(text=text):
                self.setUp()
                heard = Voice(Heard(spoken), self.fleet, self.tell).command(b"audio")
                self.assertEqual(heard, {"text": text, "stopped": True, "sent": True})
                self.assertEqual(self.told, [(f"Voice: {text}", "stopped")])

    def test_command_goes_to_the_agent_and_moves_no_robot(self):
        heard = Voice(Heard("Wave with the arm three times."), self.fleet, self.tell).command(b"audio")
        self.assertEqual(heard, {"text": "Wave with the arm three times.", "stopped": False, "sent": True})
        self.assertEqual(self.told, [("Voice: Wave with the arm three times.", "running")])

    def test_journal_shows_the_voice_command_the_stop_and_the_text_the_agent_did_not_get(self):
        def gateway_down(text: str) -> None:
            raise ConnectionRefusedError("connection refused")

        Voice(Heard("Stop!"), self.fleet, gateway_down).command(b"audio")
        events = self.fleet.journal.events()
        heard = next(k for k, e in enumerate(events) if e["kind"] == "voice")
        self.assertEqual([(e["kind"], e.get("text") or e.get("state") or e.get("command")) for e in events[heard:]],
                         [("voice", "Stop!"), ("command", "stop"), ("task", "stopped"), ("wake", "Voice: Stop!")])
        self.assertIn("connection refused", events[-1]["error"])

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
        def gateway_down(text: str) -> None:
            raise ConnectionRefusedError("connection refused")

        for tell, reason in ((gateway_down, "did not take the text: connection refused"), (None, NO_TOKEN)):
            with self.subTest(reason=reason):
                self.setUp()
                heard = Voice(Heard("Freeze!"), self.fleet, tell).command(b"audio")
                self.assertEqual((heard["stopped"], heard["sent"]), (True, False))
                self.assertIn(reason, heard["error"])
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
        self.start(Voice(Heard("Where is everyone?"), Fleet(Tracker(), []), told.append))
        status, heard = call(self.port, "/api/speech", b"webm", {"Content-Type": "audio/webm;codecs=opus"})
        self.assertEqual((status, heard), (200, {"text": "Where is everyone?", "stopped": False, "sent": True}))
        self.assertEqual(told, ["Voice: Where is everyone?"])
        self.assertTrue(call(self.port, "/api/state")[1]["voice"])

    def test_speech_is_refused_from_a_form_and_a_foreign_host(self):
        told = []
        self.start(Voice(Heard("wave"), Fleet(Tracker(), []), told.append))
        self.assertEqual(call(self.port, "/api/speech", b"wave", {"Content-Type": "text/plain"})[0], 415)
        self.assertEqual(call(self.port, "/api/speech", b"wave", {"Content-Type": "audio/wav", "Host": "evil.example"})[0], 403)
        self.assertEqual(told, [])

    def test_network_inbox_takes_speech_of_a_voice_device_with_the_token_only(self):
        told = []
        self.start(Voice(Heard("Wave with the arm."), Fleet(Tracker(), []), told.append))
        wrong = {"Content-Type": "audio/wav", "Authorization": "Bearer guess"}
        self.assertEqual(call(self.inbox, "/api/speech", b"wav", wrong)[0], 401)
        self.assertEqual(told, [])
        right = {"Content-Type": "audio/wav", "Authorization": f"Bearer {self.TOKEN}"}
        status, heard = call(self.inbox, "/api/speech", b"wav", right)
        self.assertEqual((status, heard), (200, {"text": "Wave with the arm.", "stopped": False, "sent": True}))
        self.assertEqual(told, ["Voice: Wave with the arm."])
        self.assertEqual(call(self.inbox, "/api/speech", b"wav", {**right, "Content-Type": "text/plain"})[0], 415)

    def test_gateway_down_answers_502_with_the_text(self):
        def gateway_down(text: str) -> None:
            raise ConnectionRefusedError("connection refused")

        self.start(Voice(Heard("wave"), Fleet(Tracker(), []), gateway_down))
        status, heard = call(self.port, "/api/speech", b"wav", {"Content-Type": "audio/wav"})
        self.assertEqual((status, heard["text"], heard["sent"]), (502, "wave", False))

    def test_without_voice_settings_the_station_takes_no_speech(self):
        self.start(None)
        status, answer = call(self.port, "/api/speech", b"wav", {"Content-Type": "audio/wav"})
        self.assertEqual(status, 404)
        self.assertIn("[voice]", answer["error"])
        self.assertFalse(call(self.port, "/api/state")[1]["voice"])


if __name__ == "__main__":
    unittest.main()
