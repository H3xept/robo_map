"""The conversation of the station with the OpenClaw agent: one conversation, the main session of the agent.

Three kinds of message go to the agent, in the order in which they come:
  - a message that the person types in the Chat tab of the dashboard (POST /api/chat, server.py);
  - a voice command, as "Voice: <text>" (voice.py);
  - a report of the station, "Station: ...", when a task fails and the agent does not wait for it (agent_tools.py).

The station passes each message to the chat completions endpoint of the OpenClaw Gateway (POST /v1/chat/completions)
with the header x-openclaw-session-key: agent:main:main. So every message lands in the main session of the agent,
the Home chat of the OpenClaw Control UI, and the agent sees the typed messages and the voice commands in one
history. The Gateway token stays in the station. agent/start.sh switches the endpoint on and gives the station the
token (OPENCLAW_GATEWAY_TOKEN).

The station writes each message and each answer to the journal (journal.py, events of the kind "said"). The
dashboard shows the conversation from the journal, so a message returns at once and its answer comes later.
"""
import json
import queue
import threading
import urllib.error
import urllib.request

from robomap.station.journal import Journal

MAX_TEXT = 4000                 # characters of one message
ANSWER_WAIT_S = 180             # a wave and the wait for its end take about 1 minute
AGENT = "openclaw/main"         # the agent that agent/start.sh sets up
SESSION = "agent:main:main"     # its main session
OFF = "The chat needs the OpenClaw agent. Start the station with agent/start.sh."


class ChatRefused(Exception):
    """The station does not pass the message on. `status` is the HTTP status for the page."""

    def __init__(self, status: int, text: str):
        super().__init__(text)
        self.status = status


class AgentError(Exception):
    """The Gateway gave no answer. The text says why, for the person."""


class Chat:
    def __init__(self, gateway: str, token: str | None, journal: Journal):
        self.gateway, self.token, self.journal = gateway.rstrip("/"), token, journal
        self.messages: queue.Queue = queue.Queue()      # the messages for the agent, oldest first
        self.lock = threading.Lock()                    # keeps the journal in the order of the queue
        self.waiting = 0                                # messages that wait for their answer
        self.worker: threading.Thread | None = None

    @property
    def available(self) -> bool:
        return bool(self.token)

    def ask(self, text) -> None:
        """Pass a message that the person typed to the agent. Raises ChatRefused. The answer goes to the journal."""
        if not self.available:
            raise ChatRefused(503, OFF)
        if not isinstance(text, str) or not text.strip():
            raise ChatRefused(400, "send the message as {\"text\": \"...\"}")
        if len(text) > MAX_TEXT:
            raise ChatRefused(400, f"a message has at most {MAX_TEXT} characters")
        with self.lock:
            if self.waiting:
                raise ChatRefused(409, "The agent still answers the last message. Wait for its answer.")
            self.post(text.strip(), who="person", text=text.strip())

    def voice(self, text: str) -> None:
        """Pass a voice command to the agent. Raises ChatRefused when the station has no agent."""
        with self.lock:
            if not self.available:
                self.journal.add("said", who="person", via="voice", text=text)
                self.journal.add("said", who="station", text=OFF)
                raise ChatRefused(503, OFF)
            self.post(f"Voice: {text}", who="person", via="voice", text=text)

    def report(self, text: str) -> None:
        """Pass a report of the station to the agent."""
        with self.lock:
            self.post(text, who="station", via="report", text=text)

    # ---- inside: call post with self.lock held ----------------------------------------------------------------

    def post(self, message: str, **said) -> None:
        self.waiting += 1
        self.journal.add("said", **said)
        self.messages.put(message)
        if self.worker is None:
            self.worker = threading.Thread(target=self.work, daemon=True)
            self.worker.start()

    def work(self) -> None:
        """One message at a time: the agent answers them in order, in its one session."""
        while True:
            message = self.messages.get()
            try:
                said = {"who": "agent", "text": self.complete(message)}
            except AgentError as error:
                said = {"who": "station", "text": str(error)}
            with self.lock:
                self.waiting -= 1
                self.journal.add("said", **said)

    def complete(self, text: str) -> str:
        body = json.dumps({"model": AGENT, "messages": [{"role": "user", "content": text}]}).encode()
        request = urllib.request.Request(f"{self.gateway}/v1/chat/completions", body, {
            "Authorization": f"Bearer {self.token}", "Content-Type": "application/json",
            "x-openclaw-session-key": SESSION})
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
            raise AgentError(f"The Gateway refused the message ({error.code}: {detail.strip()[:300]}).{hint}") from None
        except (OSError, ValueError) as error:           # no Gateway, a timeout, or an answer that is not JSON
            raise AgentError(f"The Gateway at {self.gateway} did not answer ({error}).") from None
        try:
            content = answer["choices"][0]["message"]["content"]
        except (KeyError, IndexError, TypeError):
            raise AgentError("The Gateway sent an answer without a message.") from None
        return content if isinstance(content, str) else ""
