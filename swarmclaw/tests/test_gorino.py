import asyncio
import unittest

import httpx

from swarmclaw.gorino import GoRino
from swarmclaw.http import Peer, RobotError

ORIGIN = "http://127.0.0.1:8766"
SKILL = "bipedal_walk"
SIMULATION = '<span class="backend">MuJoCo simulation</span>'


class GoRinoTests(unittest.IsolatedAsyncioTestCase):
    async def test_lost_start_reply_cancels_the_original_without_replaying_start(self):
        mutations = []
        settled = False

        def respond(request: httpx.Request) -> httpx.Response:
            path = request.url.path
            if path == "/":
                return httpx.Response(200, text=SIMULATION + '<meta name="console-instance" content="test">')
            self.assertEqual(request.headers["X-Console-Instance"], "test")
            self.assertEqual(request.headers["Origin"], ORIGIN)
            if path == "/api/motion/actions":
                return httpx.Response(200, json={"manual_actions": [SKILL]})
            if path == "/api/original/submission":
                self.assertEqual(request.content, b"original")
                return httpx.Response(200, json={"task_id": 7, "state": "Interrupted"})
            if path == "/api/task-handbacks/7":
                return httpx.Response(200, json={"task_id": 7, "settled": settled})
            mutations.append((path, request.content))
            if path == "/api/motion/prepare":
                return httpx.Response(200, json={
                    "original": list(b"original"), "request": list(b"submit"),
                    "manual": True, "skill": SKILL, "session": "lease", "heartbeat_ms": 60_000,
                })
            if path == "/api/motion/cancel":
                return httpx.Response(200, json={"task_id": 7, "cancel": {"state": "pending"}})
            self.assertEqual(request.headers["X-Motion-Session"], "lease")
            if path == "/api/motion/submit":
                return httpx.Response(200, json={"task_id": 7})
            if path == "/api/motion/start/prepare":
                return httpx.Response(200, json={"request": list(b"start")})
            if path == "/api/motion/start/submit":
                raise httpx.ReadError("connection lost after dispatch", request=request)
            self.fail(f"Unexpected request to {path}")

        async with httpx.AsyncClient(transport=httpx.MockTransport(respond)) as client:
            gorino = GoRino(Peer(client, ORIGIN), frozenset({SKILL}))
            run = await gorino.run(SKILL, 1, asyncio.Event())
            self.assertEqual(run["outcome"], "handback_unconfirmed")
            self.assertIn("ReadError", run["error"])
            self.assertEqual(mutations, [
                ("/api/motion/prepare", SKILL.encode()), ("/api/motion/submit", b"submit"),
                ("/api/motion/start/prepare", SKILL.encode()), ("/api/motion/start/submit", b"start"),
                ("/api/motion/cancel", b"original"),
            ])
            settled = True
            self.assertTrue((await gorino.run_status(run["run_ref"]))["handback_confirmed"])

    async def test_console_restart_does_not_allow_stale_submission(self):
        async def respond(request: httpx.Request) -> httpx.Response:
            path = request.url.path
            if path == "/":
                return httpx.Response(200, text=SIMULATION + '<meta name="console-instance" content="old">')
            if path == "/api/motion/actions":
                return httpx.Response(200, json={"manual_actions": [SKILL]})
            if path == "/api/motion/prepare":
                self.assertEqual(request.headers["X-Console-Instance"], "old")
                return httpx.Response(409, json={"detail": "The Console restarted."})
            self.fail(f"Unexpected request after a Console restart: {path}")

        async with httpx.AsyncClient(transport=httpx.MockTransport(respond)) as client:
            gorino = GoRino(Peer(client, ORIGIN), frozenset({SKILL}))
            with self.assertRaisesRegex(RobotError, "Console restarted"):
                await gorino.run(SKILL, 1, asyncio.Event())

    async def test_board_console_is_never_sent_a_motion_request(self):
        def respond(request: httpx.Request) -> httpx.Response:
            if request.method != "GET" or request.url.path != "/":
                self.fail(f"Unexpected request to a board runtime: {request.method} {request.url.path}")
            return httpx.Response(200, text=(
                '<span class="backend">Board runtime</span><meta name="console-instance" content="board">'
            ))

        async with httpx.AsyncClient(transport=httpx.MockTransport(respond)) as client:
            gorino = GoRino(Peer(client, ORIGIN), frozenset({SKILL}))
            with self.assertRaisesRegex(RobotError, "MuJoCo simulation"):
                await gorino.run(SKILL, 1, asyncio.Event())

    async def test_installed_skill_is_not_runnable_without_task_preflight(self):
        def respond(request: httpx.Request) -> httpx.Response:
            if request.url.path == "/":
                return httpx.Response(200, text=SIMULATION + '<meta name="console-instance" content="test">')
            if request.url.path == "/api/motion/actions":
                return httpx.Response(200, json={"actions": [{"id": SKILL}], "manual_actions": [SKILL]})
            if request.url.path == "/api/preflight":
                return httpx.Response(503, json={"detail": "Task runtime unavailable"})
            if request.url.path == "/api/control/observations":
                return httpx.Response(200, json={"state": "available"})
            self.fail(f"Unexpected path during a read-only observation: {request.url.path}")

        async with httpx.AsyncClient(transport=httpx.MockTransport(respond)) as client:
            gorino = GoRino(Peer(client, ORIGIN), frozenset({SKILL}))
            observed = await gorino.observe()
            self.assertEqual(observed["installed_skills"], [{"id": SKILL}])
            self.assertEqual(observed["runnable_skills"], [])
            self.assertIn("Task runtime unavailable", observed["admission"]["error"])
            self.assertEqual(observed["feedback"], {"state": "available"})
