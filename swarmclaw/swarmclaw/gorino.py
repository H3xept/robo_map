import asyncio
import re
from contextlib import suppress
from html.parser import HTMLParser
from typing import Any

from anyio import CancelScope

from swarmclaw.http import Peer, RobotError

BINARY = "application/octet-stream"
TEXT = "text/plain"
SIMULATION_LABEL = '<span class="backend">MuJoCo simulation</span>'
MOTION = "/api/motion/"
RECORD = "/api/original/submission"


class ConsolePage(HTMLParser):
    instance: str | None = None

    def handle_starttag(self, tag: str, attrs: list[tuple[str, str | None]]) -> None:
        if tag == "meta":
            meta = dict(attrs)
            if meta.get("name") == "console-instance":
                self.instance = meta.get("content")


def payload(result: dict[str, Any], key: str) -> bytes:
    values = result.get(key)
    if not isinstance(values, list) or not values or not all(
        type(value) is int and 0 <= value <= 255 for value in values
    ):
        raise RobotError(f"Console did not return a binary {key}")
    return bytes(values)


class GoRino:
    def __init__(self, peer: Peer, allowed_skills: frozenset[str]):
        self.peer = peer
        self.allowed_skills = allowed_skills

    def describe(self) -> dict[str, Any]:
        return {"kind": "gorino-sim", "mode": "simulation", "motion_enabled": bool(self.allowed_skills)}

    async def observe(self) -> dict[str, Any]:
        headers = await self.console_headers()
        actions = await self.peer.json(MOTION + "actions", headers=headers)
        installed = actions.get("actions")
        managed = actions.get("manual_actions", [])
        if not isinstance(installed, list) or not isinstance(managed, list) or not all(
            isinstance(skill, str) for skill in managed
        ):
            raise RobotError("Invalid Onboard motion actions response")

        async def read(path: str) -> dict[str, Any]:
            try:
                return await self.peer.json(path, headers=headers)
            except RobotError as error:
                return {"error": str(error)}

        admission, feedback = await asyncio.gather(
            read("/api/preflight"), read("/api/control/observations"),
        )
        return {
            "installed_skills": installed,
            "runnable_skills": sorted(self.allowed_skills.intersection(managed))
            if "protocol_version" in admission else [],
            "admission": admission,
            "feedback": feedback,
        }

    async def console_headers(self) -> dict[str, str]:
        html = (await self.peer.request("/", method="GET")).text
        if SIMULATION_LABEL not in html:
            raise RobotError("Onboard did not identify this Console as a MuJoCo simulation")
        page = ConsolePage()
        page.feed(html)
        if not page.instance:
            raise RobotError("Missing Onboard Console instance")
        return {"Origin": self.peer.origin, "X-Console-Instance": page.instance}

    async def run_status(self, run_ref: str) -> dict[str, Any]:
        if not re.fullmatch(r"(?:[0-9a-f]{2}){1,2048}", run_ref):
            raise RobotError("Invalid GoRino run_ref; use the reference returned by robot_run_skill")
        headers = await self.console_headers()
        task = await self.peer.json(RECORD, body=bytes.fromhex(run_ref),
                                    headers=headers | {"Content-Type": BINARY})
        result: dict[str, Any] = {"task": task, "handback_confirmed": False}
        task_id = task.get("task_id")
        if type(task_id) is int and task_id > 0:
            try:
                handback = await self.peer.json(f"/api/task-handbacks/{task_id}", headers=headers)
                result.update(handback=handback, handback_confirmed=(
                    handback.get("task_id") == task_id and handback.get("settled") is True
                ))
            except RobotError as error:
                result["handback_error"] = str(error)
        return result

    async def run(self, skill: str, seconds: float, stop: asyncio.Event) -> dict[str, Any]:
        if skill not in self.allowed_skills:
            raise RobotError("Skill is not allowed for this simulator")
        headers = await self.console_headers()
        actions = await self.peer.json(MOTION + "actions", headers=headers)
        if skill not in actions.get("manual_actions", []):
            raise RobotError("Skill is not an installed managed motion action")

        async def post(operation: str, body: bytes, content_type: str = BINARY,
                       session: str | None = None) -> dict[str, Any]:
            extra = {"Content-Type": content_type}
            if session is not None:
                extra["X-Motion-Session"] = session
            return await self.peer.json(MOTION + operation, body=body, headers=headers | extra)

        if stop.is_set():
            return {"outcome": "stopped_before_dispatch"}
        prepared = await post("prepare", skill.encode(), TEXT)
        original = payload(prepared, "original")
        result: dict[str, Any] = {"run_ref": original.hex(), "outcome": "handback_unconfirmed"}
        heartbeat: asyncio.Task[None] | None = None
        pulse_error: RobotError | None = None

        async def pulse(session: str, interval: float) -> None:
            nonlocal pulse_error
            while not stop.is_set():
                await asyncio.sleep(interval)
                if stop.is_set():
                    return
                try:
                    await post("pulse", b"", TEXT, session)
                except RobotError as error:
                    pulse_error = error
                    stop.set()
                    return

        try:
            session = prepared.get("session")
            period = prepared.get("heartbeat_ms")
            if (prepared.get("manual") is not True or prepared.get("skill") != skill
                    or not isinstance(session, str) or not session or type(period) is not int or period < 1):
                raise RobotError("Console did not grant the requested managed motion lease")
            if not stop.is_set():
                heartbeat = asyncio.create_task(pulse(session, period / 1000))
                receipt = await post("submit", payload(prepared, "request"), session=session)
                result["task_id"] = receipt.get("task_id")
            if not stop.is_set():
                start = await post("start/prepare", skill.encode(), TEXT, session)
                if not stop.is_set():
                    execution = await post("start/submit", payload(start, "request"), session=session)
                    result["execution_id"] = execution.get("execution_id")
                    with suppress(TimeoutError):
                        await asyncio.wait_for(stop.wait(), seconds)
            if pulse_error is not None:
                raise pulse_error
        except RobotError as error:
            result["error"] = str(error)
        finally:
            # Never replay Submit or Start after a lost response. Cancel the original
            # even then, and let Console lease expiry backstop process death.
            with CancelScope(shield=True):
                if heartbeat is not None:
                    heartbeat.cancel()
                    with suppress(asyncio.CancelledError):
                        await heartbeat
                try:
                    cancelled = await post("cancel", original)
                    result["cancel"] = cancelled
                    if cancelled.get("disposition") == "PreventedAdmission":
                        result["outcome"] = "prevented_admission"
                except RobotError as error:
                    result["cancel_error"] = str(error)

        if result["outcome"] != "prevented_admission":
            try:
                status = await self.run_status(result["run_ref"])
                result.update(status)
                if status["handback_confirmed"]:
                    result["outcome"] = "handback_confirmed"
            except RobotError as error:
                result["status_error"] = str(error)
        return result
