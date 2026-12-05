"""Authenticated, dead-man-gated UDP control for the tracker's stick worker."""

from __future__ import annotations

import hmac
import secrets
import socket
import struct
import time
from collections import deque
from typing import Callable, NamedTuple

_PACKET = struct.Struct('!4s8s8sBhhB')
_TAG_SIZE = 16
_PACKET_SIZE = _PACKET.size + _TAG_SIZE
_ZERO = b'\0' * 8
_TIMEOUT = 0.45
_ACTION_TTL = 0.17
_MAX_PACKETS = 16

_HELLO, _IDLE, _ARM, _AIM, _ACTION = range(5)
_ACCEPTED, _BUSY, _RELEASE_REQUIRED, _REJECTED = range(4)
_AUTO, _MANUAL = range(2)
_RESUME = 15
_ENABLE_TRACKING, _DISABLE_TRACKING = 16, 17


class _PendingAction(NamedTuple):
    peer: tuple[str, int]
    request_id: bytes
    challenge: bytes
    deadline: float


class _Exchange(NamedTuple):
    request: bytes
    result: int


class StickControl:
    """One authenticated peer and one outstanding challenge; never owns PWM."""

    def __init__(self, key: bytes, bind: tuple[str, int] = ('0.0.0.0', 8791)):
        if len(key) != 32:
            raise ValueError('Stick control key must be 32 bytes')
        self._key = key
        self._peer = None
        self._hello_ids: deque[bytes] = deque(maxlen=32)
        self._challenge = _ZERO
        self._challenge_until = 0.0
        self._last_exchange: _Exchange | None = None
        self._pending_action: _PendingAction | None = None
        self._aim: tuple[int, int] | None = None
        self.engagement = 0  # Changes even if release and re-arm share a tracker tick.
        self._lease_until = 0.0
        self._released = False
        self._allow_aim = False
        self._socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            self._socket.setblocking(False)
            self._socket.bind(bind)
        except OSError:
            self._socket.close()
            raise

    def _expire_aim(self, now: float) -> None:
        if self._aim is not None and now >= self._lease_until:
            self.disarm()

    @property
    def aim(self) -> tuple[int, int] | None:
        """Current relative aim, including armed neutral, or None when released."""
        self._expire_aim(time.monotonic())
        return self._aim

    @property
    def action_pending(self) -> bool:
        """Whether the owning worker can still claim the deferred action."""
        pending = self._pending_action
        return pending is not None and time.monotonic() < pending.deadline

    def disarm(self) -> None:
        """Drop manual control and require another authenticated IDLE before ARM."""
        self._aim = None
        self._lease_until = 0.0
        self._released = False

    def close(self) -> None:
        self.disarm()
        self._pending_action = None
        self._socket.close()

    def _tag(self, body: bytes) -> bytes:
        return hmac.digest(self._key, body, 'sha256')[:_TAG_SIZE]

    def _reply(self, peer: tuple[str, int], request_id: bytes, challenge: bytes,
               result: int, pan: int, tilt: int, mode: int) -> None:
        if self.aim is not None:
            mode = _MANUAL
        elif mode == _MANUAL:
            mode = _AUTO
        body = _PACKET.pack(b'POR1', request_id, challenge, result, pan, tilt, mode)
        try:
            self._socket.sendto(body + self._tag(body), peer)
        except OSError:
            # The old challenge is spent even if a nonblocking send fails.
            pass

    def finish_action(self, result: int | None, pan: int, tilt: int, mode: int) -> None:
        """Reply once for a claimed action, or send BUSY when an unclaimed one expires."""
        pending = self._pending_action
        if pending is None:
            return
        now = time.monotonic()
        if result is None:
            if now < pending.deadline:
                return
            result = _BUSY
        # A result means the worker already claimed the action before its deadline.
        self._pending_action = None
        if result == _ACCEPTED:
            self.disarm()
        self._challenge_until = now + _TIMEOUT
        self._reply(pending.peer, pending.request_id, pending.challenge, result, pan, tilt, mode)

    def poll(self, pan: int, tilt: int, mode: int, allow_aim: bool,
             on_action: Callable[[int], int | None]) -> None:
        if self._allow_aim and not allow_aim:
            self.disarm()
        self._allow_aim = allow_aim
        self._expire_aim(time.monotonic())
        for _ in range(_MAX_PACKETS):
            try:
                # An oversized datagram must not be accepted as a valid prefix.
                packet, peer = self._socket.recvfrom(_PACKET_SIZE + 1)
            except OSError:
                break
            received = time.monotonic()
            if len(packet) != _PACKET_SIZE:
                continue
            body, tag = packet[:_PACKET.size], packet[_PACKET.size:]
            if not hmac.compare_digest(self._tag(body), tag):
                continue
            magic, request_id, challenge, op, x, y, action = _PACKET.unpack(body)
            if (magic != b'POL1' or request_id == _ZERO
                    or (challenge == _ZERO) != (op == _HELLO)
                    or (op != _ACTION and action != 0)):
                continue
            if op == _AIM:
                if not (-1000 <= x <= 1000 and -1000 <= y <= 1000):
                    continue
            elif x != 0 or y != 0:
                continue
            now = time.monotonic()
            self._expire_aim(now)
            # Only the pinned peer can recover the latest reply. Resending it
            # neither executes the request nor extends either deadline.
            previous = self._last_exchange
            if (previous is not None and peer == self._peer
                    and now < self._challenge_until and body == previous.request):
                result = previous.result
                if op in (_ARM, _AIM) and result == _ACCEPTED and self._aim is None:
                    result = _RELEASE_REQUIRED
                self._reply(peer, request_id, self._challenge, result, pan, tilt, mode)
                continue

            if op == _HELLO:
                if request_id in self._hello_ids:
                    continue
                if (self._pending_action is not None or self._aim is not None
                        or now < self._challenge_until):
                    # Discovery doesn't replace a reserved challenge or disturb a live lease.
                    self._reply(peer, request_id, _ZERO, _BUSY, pan, tilt, mode)
                    continue
                self.disarm()
                self._peer = peer
                self._hello_ids.append(request_id)
            elif (self._pending_action is not None or peer != self._peer
                  or challenge != self._challenge or now >= self._challenge_until):
                continue

            # Spend the received challenge before any operation or callback can act.
            self._last_exchange = None
            fresh = secrets.token_bytes(8)
            while fresh == _ZERO or fresh == self._challenge:
                fresh = secrets.token_bytes(8)
            self._challenge = fresh
            result = _ACCEPTED
            called_action = False
            if op == _IDLE:
                self.disarm()
                self._released = True
            elif op == _ARM:
                if not allow_aim:
                    result = _BUSY
                    self.disarm()
                elif not self._released:
                    self.disarm()
                    result = _RELEASE_REQUIRED
                else:
                    self._released = False
                    self._aim = (0, 0)
                    self.engagement += 1
                    self._lease_until = now + _TIMEOUT
            elif op == _AIM:
                if self._aim is None:
                    result = _RELEASE_REQUIRED
                else:
                    self._aim = (x, y)
                    self._lease_until = now + _TIMEOUT
            elif op == _ACTION:
                if not 1 <= action <= _DISABLE_TRACKING:
                    result = _REJECTED
                elif self._aim is not None and action not in (_RESUME, _DISABLE_TRACKING):
                    result = _BUSY
                else:
                    if action == _DISABLE_TRACKING:
                        # Stop even centering/old AIM while the tracker claims this
                        # action; its acceptance still requires the real callback.
                        self.disarm()
                    result = on_action(action)
                    if result is None:
                        self._pending_action = _PendingAction(peer, request_id, fresh,
                                                              received + _ACTION_TTL)
                        break
                    called_action = True
                    if result == _ACCEPTED:
                        self.disarm()
            elif op != _HELLO:
                result = _REJECTED

            self._challenge_until = time.monotonic() + _TIMEOUT
            if op in (_HELLO, _IDLE, _ARM, _AIM):
                self._last_exchange = _Exchange(body, result)
            self._reply(peer, request_id, fresh, result, pan, tilt, mode)
            if called_action:
                # The callback can change the tracker's policy or mode before its next poll.
                break
