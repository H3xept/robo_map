import json
import math
import struct
import sys
import textwrap
import threading
import time
import unittest
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from robomap.station import settings
from robomap.station.stick_link import StickBridge
from robomap.voice import stick_bridge as bridge
from tests.test_station import free_port


def encode_adpcm(samples: list[int]) -> bytes:
    """IMA ADPCM as encodeAdpcm of robomap/devices/stick_voice packs it: the low nibble holds the first sample."""
    out, predictor, index = bytearray((len(samples) + 1) // 2), 0, 0
    for at, sample in enumerate(samples):
        step, difference, code = bridge.STEPS[index], sample - predictor, 0
        if difference < 0:
            code, difference = 8, -difference
        change = step >> 3
        for bit, part in ((4, step), (2, step >> 1), (1, step >> 2)):
            if difference >= part:
                code |= bit
                difference -= part
                change += part
        predictor = max(-32768, min(32767, predictor - change if code & 8 else predictor + change))
        index = max(0, min(88, index + bridge.INDEX[code & 7]))
        out[at // 2] |= code << 4 if at & 1 else code
    return bytes(out)


class ProtocolTest(unittest.TestCase):
    def test_requests_come_out_whole_however_the_radio_cuts_them(self):
        speech = struct.pack("<BBI", bridge.SPEECH, 7, 1000) + bytes(range(250)) * 4
        post = struct.pack("<BBI", bridge.STICK, 3, 13) + b'{"yaw_deg":1}'
        stream = speech + post + post
        for size in (1, 5, 20, 512, len(stream)):
            requests, found = bridge.Requests(), []
            for at in range(0, len(stream), size):
                found += requests.feed(stream[at:at + size], 0.0)
            with self.subTest(size=size):
                self.assertEqual([request[:3] for request in found],
                                 [(bridge.SPEECH, 7, speech[6:]), (bridge.STICK, 3, post[6:])] + [(bridge.STICK, 3, post[6:])])

    def test_a_request_knows_how_long_it_took_to_arrive(self):
        requests = bridge.Requests()
        frame = struct.pack("<BBI", bridge.SPEECH, 1, 4) + b"abcd"
        self.assertEqual(requests.feed(frame[:7], 10.0), [])
        self.assertEqual(requests.feed(frame[7:], 10.5), [(bridge.SPEECH, 1, b"abcd", 0.5)])

    def test_bytes_that_are_no_request_are_refused(self):
        for frame in (struct.pack("<BBI", ord("X"), 1, 4), struct.pack("<BBI", bridge.SPEECH, 1, bridge.MAX_BODY + 1)):
            with self.subTest(frame=frame), self.assertRaises(ValueError):
                bridge.Requests().feed(frame, 0.0)

    def test_an_answer_is_cut_to_the_packet_size_of_the_stick(self):
        body = json.dumps({"text": "Where is everyone?" * 20}).encode()
        chunks = bridge.answer_chunks(bridge.SPEECH, 9, 200, body, 100)
        self.assertTrue(all(len(chunk) <= 100 for chunk in chunks))
        frame = b"".join(chunks)
        self.assertEqual(struct.unpack_from("<BBhI", frame), (bridge.SPEECH, 9, 200, len(body)))
        self.assertEqual(frame[8:], body)

    def test_speech_survives_the_packing_of_the_stick(self):
        voice = [int(8000 * math.sin(2 * math.pi * 300 * t / bridge.RATE) + 3000 * math.sin(2 * math.pi * 1900 * t / bridge.RATE))
                 for t in range(bridge.RATE // 2)]
        heard = bridge.decode_adpcm(encode_adpcm(voice))
        self.assertEqual(len(heard), len(voice))
        noise = sum((a - b) ** 2 for a, b in zip(voice, heard))
        self.assertGreater(10 * math.log10(sum(a * a for a in voice) / noise), 25)       # dB

    def test_the_station_gets_a_wav_file_at_the_rate_of_the_stick(self):
        import io
        import wave
        samples = bridge.decode_adpcm(encode_adpcm([0, 1000, -1000, 500]))
        with wave.open(io.BytesIO(bridge.wav_of(samples))) as file:
            self.assertEqual((file.getnchannels(), file.getsampwidth(), file.getframerate(), file.getnframes()),
                             (1, 2, bridge.RATE, 4))


class InboxTest(unittest.TestCase):
    def setUp(self):
        test = self
        self.seen = []

        class Handler(BaseHTTPRequestHandler):
            protocol_version = "HTTP/1.1"

            def do_POST(self):
                body = self.rfile.read(int(self.headers["Content-Length"]))
                test.seen.append((self.path, self.headers["Authorization"], self.headers["Content-Type"], body))
                answer = json.dumps({"imu_mode": False}).encode()
                self.send_response(200 if self.headers["Authorization"] == "Bearer secret" else 401)
                self.send_header("Content-Length", str(len(answer)))
                self.end_headers()
                self.wfile.write(answer)

            def log_message(self, *_):
                pass

        self.port = free_port()
        self.server = ThreadingHTTPServer(("127.0.0.1", self.port), Handler)
        threading.Thread(target=self.server.serve_forever, daemon=True).start()
        self.addCleanup(self.server.server_close)
        self.addCleanup(self.server.shutdown)

    def test_a_post_carries_the_token_and_brings_the_answer_of_the_station(self):
        inbox = bridge.Inbox(f"http://127.0.0.1:{self.port}", "secret")
        self.assertEqual(inbox.post("/api/stick", "application/json", b"{}", 2), (200, b'{"imu_mode": false}'))
        self.assertEqual(self.seen, [("/api/stick", "Bearer secret", "application/json", b"{}")])
        self.assertEqual(bridge.Inbox(f"http://127.0.0.1:{self.port}", "wrong").post("/api/stick", "application/json", b"{}", 2)[0], 401)

    def test_the_stick_hears_why_the_station_gave_no_answer(self):
        status, body = bridge.Inbox(f"http://127.0.0.1:{free_port()}", "secret").post("/api/speech", "audio/wav", b"", 2)
        self.assertEqual(status, 503)
        self.assertIn("got no answer from the station", json.loads(body)["error"])


# A bridge that writes its inbox address and token, and ends when its standard input closes or gives one line.
FAKE_BRIDGE = textwrap.dedent("""
    import os, sys
    print(sys.argv[-2], sys.argv[-1], os.environ["STATION_INBOX_TOKEN"], file=sys.stderr, flush=True)
    sys.stdin.readline()
""")


class StickBridgeTest(unittest.TestCase):
    def test_the_bridge_gets_the_inbox_and_runs_again_after_it_ended(self):
        runner = StickBridge(settings.Stick(), settings.Inbox(port=8799, token="secret"), restart_s=0.05)
        runner.command = [sys.executable, "-c", FAKE_BRIDGE, *runner.command[-2:]]    # the fake in place of the module
        thread = threading.Thread(target=runner.run, daemon=True)
        thread.start()
        self.addCleanup(runner.stop_and_check)

        def lines() -> list[str]:
            return [line for line in runner.recent if "secret" in line]

        deadline = time.monotonic() + 10
        while not lines() and time.monotonic() < deadline:
            time.sleep(0.02)
        self.assertEqual(lines(), ["--inbox http://127.0.0.1:8799 secret"])
        runner.process.stdin.write(b"end\n")
        runner.process.stdin.flush()
        while len(lines()) < 2 and time.monotonic() < deadline:
            time.sleep(0.02)
        self.assertEqual(len(lines()), 2)
        runner.stop_and_check()
        thread.join(10)
        self.assertFalse(thread.is_alive())
        self.assertIsNotNone(runner.process.poll())


if __name__ == "__main__":
    unittest.main()
