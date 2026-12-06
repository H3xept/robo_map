"""The messages between the station and a locate service, on the standard input and output of the service process.

A frame is a 4-byte big-endian length, then that many bytes. A message is one frame of JSON. A request for a
position is a message {"camera": name, "jpeg": byte count}, then the JPEG bytes without a frame of their own. A
request may also carry "mount" (the body mount of the camera, from station.toml) and "gravity" (the direction of
gravity in camera axes, measured by the board for this picture). robomap/locator/service.py lists the answer.
A MaixCAM2 on the USB cable sends its pictures to the station as frames too: one frame is one JPEG.

Python standard library only: this module runs in the station and in the locate service (.venv-locator).
"""
import json
import struct


def read_exact(stream, count: int) -> bytes | None:
    """`count` bytes, or None when the stream ended before that."""
    data = stream.read(count)
    return data if len(data) == count else None


def read_frame(stream) -> bytes | None:
    head = read_exact(stream, 4)
    return None if head is None else read_exact(stream, struct.unpack(">I", head)[0])


def write_message(stream, message: dict, payload: bytes = b"") -> None:
    body = json.dumps(message).encode()
    stream.write(struct.pack(">I", len(body)) + body + payload)
    stream.flush()


def read_message(stream) -> dict | None:
    body = read_frame(stream)
    return None if body is None else json.loads(body)


def read_request(stream) -> tuple[dict, bytes] | None:
    """The next request for a position and its JPEG, or None when the stream ended."""
    header = read_message(stream)
    if header is None:
        return None
    jpeg = read_exact(stream, header["jpeg"])
    return None if jpeg is None else (header, jpeg)
