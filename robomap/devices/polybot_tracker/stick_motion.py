"""Service Stick UDP and serialize manual and tracker gimbal writes."""

from __future__ import annotations

import logging
import threading
import time
from typing import Callable, NamedTuple

_TICK = 0.020
_SLEW = 180  # µs of PWM pulse width per second
_MAX_SLEW_INTERVAL = 0.050  # Do not catch up with a large move after a delayed tick.
_HANDOFF = 0.45
_BUSY = 1


class MotionSnapshot(NamedTuple):
    pan: int
    tilt: int
    epoch: int
    engagement: int
    manual: bool
    centering: bool
    handoff_until: float


def _clamp(value, bounds):
    return max(bounds[0], min(bounds[1], value))


class StickMotion:
    """Own the transport and the last applied PWM, with one lock for both callers."""

    def __init__(self, control, home, pan_range, tilt_range, position, write_axis,
                 inhibited, command_mode):
        self._control = control
        self._home = home
        self._ranges = (pan_range, tilt_range)
        self._position = list(position)
        self._write_axis = write_axis
        self._inhibited = inhibited
        self._command_mode = command_mode
        self._lock = threading.Lock()
        self._stopped = threading.Event()
        self._thread = threading.Thread(target=self._run, name="stick-motion", daemon=True)
        self._held = False
        self._error: str | None = None
        self._tracker_mode = 0
        self._display_busy = False
        self._pending_action = None
        self._epoch = 0
        self._engagement = control.engagement
        self._manual = self._centering = False
        self._handoff_until = 0.0
        self._motion_at = self._slew_fraction = 0.0

    def start(self) -> None:
        with self._lock:
            if not self._stopped.is_set():
                self._thread.start()

    def close(self) -> None:
        with self._lock:
            if self._stopped.is_set():
                return
            self._stopped.set()
            self._disarm()
            self._pending_action = None
            self._control.close()
        if self._thread.ident is not None:
            self._thread.join()

    @property
    def error(self) -> str | None:
        """Permanent motion fault, if any."""
        with self._lock:
            return self._error

    def snapshot(self) -> MotionSnapshot:
        with self._lock:
            if not self._stopped.is_set():
                self._refresh_policy()
            return MotionSnapshot(*self._position, self._epoch, self._engagement,
                                  self._manual, self._centering, self._handoff_until)

    def apply_tracker(self, epoch: int, pan: int, tilt: int) -> tuple[int, int]:
        with self._lock:
            if not self._stopped.is_set():
                self._write(epoch, pan, tilt, manual=False)
            return tuple(self._position)

    def set_tracker_policy(self, mode: int, display_busy: bool) -> None:
        with self._lock:
            self._tracker_mode, self._display_busy = mode, display_busy
            if not self._stopped.is_set():
                self._refresh_policy()

    def handle_action(self, handler: Callable[[int], int]) -> None:
        """Claim at most one fresh action. The main-thread handler must not block or reenter."""
        with self._lock:
            if self._pending_action is None:
                return
            _, mode, _ = self._refresh_policy()
            if not self._control.action_pending:
                self._finish_action(None, mode)
                return
            try:
                result = _BUSY
                if not self._held and self._error is None:
                    result = handler(self._pending_action)
                _, mode, _ = self._refresh_policy()
            except Exception:
                self._finish_action(_BUSY, mode)
                raise
            self._finish_action(result, mode)

    def disarm(self) -> None:
        with self._lock:
            if not self._stopped.is_set():
                self._disarm()

    def _disarm(self):
        self._control.disarm()
        self._observe_aim(None, invalidate=True)

    def _observe_aim(self, aim, *, invalidate=False):
        manual = aim is not None
        engagement = self._control.engagement
        changed = manual != self._manual or engagement != self._engagement
        if invalidate or changed:
            self._epoch += 1
        if changed:
            now = time.monotonic()
            self._manual, self._engagement = manual, engagement
            if manual:
                # Release and re-arm can both occur inside one transport poll.
                self._centering = tuple(self._position) != self._home
                self._motion_at, self._slew_fraction = now, 0.0
            else:
                self._centering = False
                self._handoff_until = now + _HANDOFF

    def _refresh_policy(self):
        held = self._inhibited()
        hold_changed = held != self._held
        if hold_changed:
            self._held = held
            if held:
                self._control.disarm()
        command_mode = self._command_mode()
        allow_aim = not (held or self._error is not None or self._display_busy or command_mode >= 3)
        aim = self._control.aim
        if not allow_aim and aim is not None:
            self._control.disarm()
            aim = None
        self._observe_aim(aim, invalidate=hold_changed)
        return aim, command_mode or self._tracker_mode, allow_aim

    def _write(self, epoch, pan, tilt, *, manual):
        for axis, target in enumerate((pan, tilt)):
            pulse = _clamp(target, self._ranges[axis])
            if pulse == self._position[axis]:
                continue
            # Check before each write: the marker, voice phase, or lease can change
            # between the two axes even though no other caller holds the lock.
            self._refresh_policy()
            if epoch != self._epoch or manual != self._manual or self._held or self._error is not None:
                break
            try:
                self._write_axis(axis, pulse)
            except Exception as error:
                self._fail("gimbal PWM write failed", error)
                break
            self._position[axis] = pulse

    def _move_manual(self, aim):
        now = time.monotonic()
        budget = _SLEW * min(now - self._motion_at, _MAX_SLEW_INTERVAL) + self._slew_fraction
        step = int(budget)
        self._motion_at, self._slew_fraction = now, budget - step
        if not step:
            return
        pan, tilt = self._home
        if not self._centering:
            pan += round(aim[0] * .30)
            tilt -= round(aim[1] * .24)
        pan = _clamp(pan, self._ranges[0])
        tilt = _clamp(tilt, self._ranges[1])
        old_pan, old_tilt = self._position
        self._write(self._epoch, _clamp(pan, (old_pan - step, old_pan + step)),
                    _clamp(tilt, (old_tilt - step, old_tilt + step)), manual=True)
        if self._centering and tuple(self._position) == self._home:
            self._centering = False

    def _defer_action(self, action):
        if self._held or self._error is not None:
            return _BUSY
        self._pending_action = action
        return None

    def _finish_action(self, result, mode):
        self._pending_action = None
        self._control.finish_action(result, *self._position, mode)
        self._observe_aim(self._control.aim)

    def _tick(self):
        _, mode, allow_aim = self._refresh_policy()
        if self._pending_action is not None and not self._control.action_pending:
            self._finish_action(None, mode)
        self._control.poll(*self._position, mode, allow_aim, self._defer_action)
        aim, _, _ = self._refresh_policy()
        if aim is not None:
            self._move_manual(aim)

    def _fail(self, reason, error):
        self._error = f"{reason}: {error}"
        self._disarm()
        logging.exception("%s; motion disabled until tracker restarts", reason)

    def _run(self):
        try:
            while not self._stopped.is_set():
                with self._lock:
                    if self._stopped.is_set():
                        return
                    self._tick()
                self._stopped.wait(_TICK)
        except Exception as error:
            with self._lock:
                if not self._stopped.is_set():
                    self._fail("Stick motion worker stopped", error)
