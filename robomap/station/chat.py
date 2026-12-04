"""The chat of the dashboard with the OpenClaw agent.

The dashboard sends a message to the station (POST /api/chat). The station passes it to the chat completions
endpoint of the OpenClaw Gateway (POST /v1/chat/completions) and waits for the answer of the agent. So the
Gateway token stays in the station, and the page talks only to the station. agent/start.sh switches that
endpoint on and gives the station the token (OPENCLAW_GATEWAY_TOKEN).

The station writes the message and the answer to the journal (journal.py). One conversation per station run: the
Gateway keeps one agent session for the `user` value of this run.
"""
import json
import threading
import time
import urllib.error
import urllib.request

from robomap.station.journal import Journal

MAX_TEXT = 4000           # characters of one message
ANSWER_WAIT_S = 180       # a wave and the wait for its end take about 1 minute
AGENT = "openclaw/main"   # the agent that agent/start.sh sets up


class ChatRefused(Exception):
    """The station does not pass the message on. `status` is the HTTP status for the page."""

    def __init__(self, status: int, text: str):
        super().__init__(text)
        self.status = status


class Chat:
    def __init__(self, gateway: str, token: str | None, journal: Journal):
        self.gateway, self.token, self.journal = gateway.rstrip("/"), token, journal
        self.conversation = f"robomap-dashboard-{int(time.time())}"
        self.lock = threading.Lock()
        self.busy = False

    @property
    def available(self) -> bool:
        return bool(self.token)

    def ask(self, text) -> str:
        """Pass one message to the agent and return its answer. Raises ChatRefused."""
        if not self.available:
            raise ChatRefused(503, "The chat needs the OpenClaw agent. Start the station with agent/start.sh.")
        if not isinstance(text, str) or not text.strip():
            raise ChatRefused(400, "send the message as {\"text\": \"...\"}")
        if len(text) > MAX_TEXT:
            raise ChatRefused(400, f"a message has at most {MAX_TEXT} characters")
        with self.lock:
            if self.busy:
                raise ChatRefused(409, "The agent still answers the last message. Wait for its answer.")
            self.busy = True
        try:
            self.journal.add("said", who="person", text=text.strip())
            try:
                answer = self.complete(text.strip())
            except ChatRefused as refusal:
                self.journal.add("said", who="station", text=str(refusal))
                raise
            self.journal.add("said", who="agent", text=answer)
            return answer
        finally:
            with self.lock:
                self.busy = False

    def complete(self, text: str) -> str:
        body = json.dumps({"model": AGENT, "user": self.conversation,
                           "messages": [{"role": "user", "content": text}]}).encode()
        request = urllib.request.Request(f"{self.gateway}/v1/chat/completions", body, {
            "Authorization": f"Bearer {self.token}", "Content-Type": "application/json"})
        try:
            with urllib.request.urlopen(request, timeout=ANSWER_WAIT_S) as response:
                answer = json.load(response)
        except urllib.error.HTTPError as error:
            with error:
                detail = error.read().decode(errors="replace")
            try:
                detail = str(json.loads(detail)["error"]["message"])
            except (ValueError, KeyError, TypeError):
                pass
            hint = " Start the agent with agent/start.sh: it switches the chat endpoint on." if error.code in (404, 405) else ""
            raise ChatRefused(502, f"The Gateway refused the message ({error.code}: {detail.strip()[:300]}).{hint}") from None
        except (OSError, ValueError) as error:           # no Gateway, a timeout, or an answer that is not JSON
            raise ChatRefused(502, f"The Gateway at {self.gateway} did not answer ({error}).") from None
        try:
            content = answer["choices"][0]["message"]["content"]
        except (KeyError, IndexError, TypeError):
            raise ChatRefused(502, "The Gateway sent an answer without a message.") from None
        return content if isinstance(content, str) else ""
