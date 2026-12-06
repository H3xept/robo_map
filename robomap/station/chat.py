"""The conversation of the station with the OpenClaw agent: the dashboard chat, voice commands and task reports.

Three kinds of message go to the agent:
  - a message of the dashboard chat (POST /api/chat): the station waits for the answer and returns it to the page;
  - a voice command, "Voice: <text>" with the state of the station attached (voice.py), and
  - a report of a failed task, "Station: ..." (agent_tools.py): the station sends these two later, from a thread.

The station passes each message to the chat completions endpoint of the OpenClaw Gateway (POST
/v1/chat/completions) with the Gateway token, so the token never reaches the page. agent/start.sh switches that
endpoint on and gives the station the token (OPENCLAW_GATEWAY_TOKEN).

Each request is a new agent session. The station sends the newest HISTORY_TURNS messages and their answers with
it, as text, and nothing older: a long history makes each model call slower (4 to 5 s at 140,000 tokens, about
2 s at 12,000). The history and the journal (journal.py) keep each message and each answer without the attached
state, which is true only for the moment of the message.
"""
import json
import queue
import threading
import urllib.error
import urllib.request
from collections import deque

from robomap.station.journal import Journal

MAX_TEXT = 4000           # characters of one message
ANSWER_WAIT_S = 180       # a wave and the wait for its end take about 1 minute
AGENT = "openclaw/main"   # the agent that agent/start.sh sets up
HISTORY_TURNS = 5         # earlier messages, with their answers, that the agent reads with a new message


class ChatRefused(Exception):
    """The station does not pass the message on. `status` is the HTTP status for the page."""

    def __init__(self, status: int, text: str):
        super().__init__(text)
        self.status = status


class Chat:
    def __init__(self, gateway: str, token: str | None, journal: Journal):
        self.gateway, self.token, self.journal = gateway.rstrip("/"), token, journal
        self.turn = threading.Lock()                      # held while the agent answers one message
        self.history: deque = deque(maxlen=HISTORY_TURNS)  # (message, answer), the oldest first; guarded by turn
        self.later: queue.Queue = queue.Queue()            # (message, from_person, watch) for tell
        if token:
            threading.Thread(target=self.send_later, daemon=True).start()

    @property
    def available(self) -> bool:
        return bool(self.token)

    def ask(self, text) -> str:
        """Pass one message of the dashboard chat to the agent and return its answer. Raises ChatRefused."""
        if not self.available:
            raise ChatRefused(503, "The chat needs the OpenClaw agent. Start the station with agent/start.sh.")
        if not isinstance(text, str) or not text.strip():
            raise ChatRefused(400, "send the message as {\"text\": \"...\"}")
        if len(text) > MAX_TEXT:
            raise ChatRefused(400, f"a message has at most {MAX_TEXT} characters")
        if not self.turn.acquire(blocking=False):
            raise ChatRefused(409, "The agent still answers the last message. Wait for its answer.")
        try:
            return self.exchange(text.strip(), from_person=True)
        finally:
            self.turn.release()

    def tell(self, text: str, from_person: bool = True, watch=None, attach=None) -> None:
        """Pass one message to the agent later, after the message that the agent answers now. The journal shows the
        message as said by the person when from_person, and the answer always. A watch (feedback.py) learns when the
        agent starts and ends its answer. attach() gives text that the agent reads after this message, such as the
        state of the station: the station calls it when it sends the message, and keeps its text nowhere."""
        self.later.put((text, from_person, watch, attach))

    def send_later(self) -> None:
        while True:
            text, from_person, watch, attach = self.later.get()
            with self.turn:
                if watch:
                    watch.started()
                answer, refusal = None, None
                try:
                    answer = self.exchange(text, from_person, attach)
                except ChatRefused as error:
                    refusal = str(error)
                    print(f"[station] the agent did not get {text!r}: {refusal}", flush=True)
                if watch:
                    watch.ended(answer, refusal)

    def exchange(self, text: str, from_person: bool, attach=None) -> str:
        """One message and its answer, with self.turn held. Raises ChatRefused."""
        if from_person:
            self.journal.add("said", who="person", text=text)
        try:
            answer = self.complete(text + attach() if attach else text)
        except ChatRefused as refusal:
            self.journal.add("said", who="station", text=str(refusal))
            raise
        self.journal.add("said", who="agent", text=answer)
        self.history.append((text, answer))
        return answer

    def complete(self, text: str) -> str:
        messages = [{"role": role, "content": content} for message, answer in self.history
                    for role, content in (("user", message), ("assistant", answer))]
        body = json.dumps({"model": AGENT, "messages": [*messages, {"role": "user", "content": text}]}).encode()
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
