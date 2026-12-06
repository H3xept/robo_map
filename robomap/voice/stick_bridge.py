"""The Bluetooth bridge of the voice stick. Runs on the Mac in a Python that has bleak.

  STATION_INBOX_TOKEN=<the [inbox] token> uv run --no-project --python 3.12 --with bleak==3.1.0 python \\
      -m robomap.voice.stick_bridge --inbox http://127.0.0.1:8781

The station starts this program when station.toml has a [stick] section (robomap/station/stick_link.py). The voice
stick with the setting "link ble" (robomap/devices/stick_voice) uses no WiFi: it advertises the Bluetooth Low Energy
service SERVICE. This program connects to the stick, takes each request of the stick, posts it to the inbox of the
station, and writes the answer of the station back. The header of the firmware describes the bytes:
  request  notifications of REQUEST: kind ('A' speech as IMA ADPCM, 'I' stick post as JSON), number, length, body
  answer   writes to ANSWER: kind, number, HTTP status of the station, length, body
The program turns the speech into a WAV file for POST /api/speech, and gives a stick post to POST /api/stick as it
is. When the station does not answer, the stick gets the status 503 and the reason. The program connects again when
the stick goes out of reach, and ends when its standard input closes.
"""
import argparse
import asyncio
import http.client
import io
import json
import os
import struct
import sys
import threading
import time
import urllib.parse
import wave
from array import array

SERVICE = "7e1f0001-5c1b-4b6e-9f0a-8d2c6b5a4e10"
REQUEST = "7e1f0002-5c1b-4b6e-9f0a-8d2c6b5a4e10"
ANSWER = "7e1f0003-5c1b-4b6e-9f0a-8d2c6b5a4e10"
RATE = 16000                                # samples per second of the stick
SPEECH, STICK = ord("A"), ord("I")
MAX_BODY = RATE * 30 // 2                   # 30 s of speech, the longest recording of the stick
SPEECH_TIMEOUT_S, STICK_TIMEOUT_S = 70, 2   # the stick waits 60 s and 1 s for these answers

INDEX = (-1, -1, -1, -1, 2, 4, 6, 8)
STEPS = (7, 8, 9, 10, 11, 12, 13, 14, 16, 17, 19, 21, 23, 25, 28, 31, 34, 37, 41, 45, 50, 55, 60, 66, 73, 80, 88, 97,
         107, 118, 130, 143, 157, 173, 190, 209, 230, 253, 279, 307, 337, 371, 408, 449, 494, 544, 598, 658, 724, 796,
         876, 963, 1060, 1166, 1282, 1411, 1552, 1707, 1878, 2066, 2272, 2499, 2749, 3024, 3327, 3660, 4026, 4428,
         4871, 5358, 5894, 6484, 7132, 7845, 8630, 9493, 10442, 11487, 12635, 13899, 15289, 16818, 18500, 20350,
         22385, 24623, 27086, 29794, 32767)


def say(text: str) -> None:
    print(text, file=sys.stderr, flush=True)


def decode_adpcm(data: bytes) -> array:
    """The samples (16 bit) of IMA ADPCM bytes: two samples per byte, the low nibble first, from predictor 0."""
    samples = array("h", bytes(4 * len(data)))
    predictor = index = at = 0
    for byte in data:
        for code in (byte & 15, byte >> 4):
            step = STEPS[index]
            change = (step >> 3) + (step if code & 4 else 0) + (step >> 1 if code & 2 else 0) + (step >> 2 if code & 1 else 0)
            predictor = max(-32768, min(32767, predictor - change if code & 8 else predictor + change))
            index = max(0, min(88, index + INDEX[code & 7]))
            samples[at] = predictor
            at += 1
    return samples


def wav_of(samples: array) -> bytes:
    if sys.byteorder == "big":
        samples = array("h", samples)
        samples.byteswap()
    file = io.BytesIO()
    with wave.open(file, "wb") as out:
        out.setnchannels(1)
        out.setsampwidth(2)
        out.setframerate(RATE)
        out.writeframes(samples.tobytes())
    return file.getvalue()


class Requests:
    """Joins the notifications of the stick into requests: (kind, number, body, seconds that the request took)."""

    def __init__(self):
        self.buffer = bytearray()
        self.started = 0.0

    def feed(self, data: bytes, now: float) -> list[tuple[int, int, bytes, float]]:
        if not self.buffer:
            self.started = now
        self.buffer += data
        found = []
        while len(self.buffer) >= 6:
            kind, number, length = struct.unpack_from("<BBI", self.buffer)
            if kind not in (SPEECH, STICK) or length > MAX_BODY:
                raise ValueError(f"the stick sent a request of the kind {kind} with {length} bytes: the link is out of step")
            if len(self.buffer) < 6 + length:
                break
            found.append((kind, number, bytes(self.buffer[6:6 + length]), now - self.started))
            del self.buffer[:6 + length]
            self.started = now
        return found


def answer_chunks(kind: int, number: int, status: int, body: bytes, size: int) -> list[bytes]:
    """One answer for the stick, cut into writes of at most `size` bytes."""
    frame = struct.pack("<BBhI", kind, number, status, len(body)) + body
    return [frame[at:at + size] for at in range(0, len(frame), size)]


class Inbox:
    """The inbox of the station. Each path keeps one connection; one post at a time per path."""

    def __init__(self, url: str, token: str):
        self.address = urllib.parse.urlsplit(url)
        self.token = token
        self.links: dict[str, tuple[threading.Lock, http.client.HTTPConnection]] = {}

    def post(self, path: str, kind: str, body: bytes, seconds: float) -> tuple[int, bytes]:
        """The HTTP status and body of the station; 503 and {"error": ...} when the station gives no answer."""
        lock, link = self.links.setdefault(path, (threading.Lock(), http.client.HTTPConnection(
            self.address.hostname, self.address.port, timeout=seconds)))
        headers = {"Content-Type": kind, "Authorization": f"Bearer {self.token}"}

        def ask() -> tuple[int, bytes]:
            link.request("POST", path, body, headers)
            answer = link.getresponse()
            return answer.status, answer.read()

        with lock:
            try:
                try:
                    return ask()
                except (http.client.RemoteDisconnected, BrokenPipeError, ConnectionResetError):
                    link.close()                # the station closed the idle connection: ask on a new one
                    return ask()
            except (OSError, http.client.HTTPException) as error:
                link.close()
                reason = f"the Bluetooth bridge got no answer from the station at {self.address.netloc}: {error}"
                return 503, json.dumps({"error": reason}).encode()


async def serve_stick(client, inbox: Inbox, lost: asyncio.Event) -> None:
    """Answer the requests of the connected stick until the link ends."""
    requests, writes, running = Requests(), asyncio.Lock(), set()
    last_stick_status = 200

    async def answer(kind: int, number: int, body: bytes, took: float) -> None:
        nonlocal last_stick_status
        started = time.monotonic()
        if kind == SPEECH:
            status, reply = await asyncio.to_thread(inbox.post, "/api/speech", "audio/wav",
                                                    wav_of(decode_adpcm(body)), SPEECH_TIMEOUT_S)
            say(f"speech: {len(body) * 2 / RATE:.1f} s of audio came in {took:.2f} s ({len(body)} bytes); the station "
                f"answered {status} after {time.monotonic() - started:.2f} s")
        else:
            status, reply = await asyncio.to_thread(inbox.post, "/api/stick", "application/json", body, STICK_TIMEOUT_S)
            if status != last_stick_status:
                say(f"stick posts: the station answers {status}" + ("" if status == 200 else f": {reply.decode(errors='replace')[:200]}"))
                last_stick_status = status
        async with writes:
            for chunk in answer_chunks(kind, number, status, reply, client.mtu_size - 3):
                await client.write_gatt_char(ANSWER, chunk, response=True)

    def heard(_, data: bytearray) -> None:
        try:
            found = requests.feed(bytes(data), time.monotonic())
        except ValueError as error:
            say(str(error))
            lost.set()
            return
        for request in found:
            task = asyncio.ensure_future(answer(*request))
            running.add(task)
            task.add_done_callback(done)

    def done(task: asyncio.Task) -> None:
        running.discard(task)
        if not task.cancelled() and task.exception():       # a write to a stick that went away
            say(f"an answer did not reach the stick: {task.exception()}")
            lost.set()

    await client.start_notify(REQUEST, heard)
    say(f"the voice stick is connected over Bluetooth ({client.mtu_size - 3} bytes per packet)")
    try:
        await lost.wait()
    finally:
        for task in running:
            task.cancel()


async def bridge(inbox: Inbox, stop: asyncio.Event) -> None:
    from bleak import BleakClient, BleakScanner
    from bleak.exc import BleakError

    say("searching for the voice stick over Bluetooth")
    while not stop.is_set():
        try:
            stick = await BleakScanner.find_device_by_filter(lambda device, seen: SERVICE in seen.service_uuids,
                                                             timeout=5, service_uuids=[SERVICE])
            if stick is None:
                continue
            lost = asyncio.Event()
            async with BleakClient(stick, disconnected_callback=lambda _: lost.set()) as client:
                await serve_stick(client, inbox, lost)
            say("the voice stick is out of reach; searching again")
        except (BleakError, OSError, asyncio.TimeoutError) as error:
            say(f"Bluetooth: {error}; trying again")
            await asyncio.sleep(2)


async def run(inbox: Inbox) -> None:
    stop = asyncio.Event()
    loop = asyncio.get_running_loop()

    def wait_for_end() -> None:
        sys.stdin.buffer.read()
        loop.call_soon_threadsafe(stop.set)

    threading.Thread(target=wait_for_end, daemon=True).start()
    work = asyncio.ensure_future(bridge(inbox, stop))
    await stop.wait()
    work.cancel()


def main() -> None:
    parser = argparse.ArgumentParser(prog="python -m robomap.voice.stick_bridge", description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--inbox", default="http://127.0.0.1:8781", help="the inbox of the station")
    args = parser.parse_args()
    token = os.environ.get("STATION_INBOX_TOKEN")
    if not token:
        parser.error("STATION_INBOX_TOKEN must hold the [inbox] token of station.toml")
    try:
        asyncio.run(run(Inbox(args.inbox, token)))
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
