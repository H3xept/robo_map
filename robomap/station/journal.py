"""The event log of the station: the commands that the station received, and the commands that it sent to the robots.

Each event is a dict with `seq` (1, 2, ...), `t` (station clock, ms) and `kind`. The other keys depend on the kind:

  said      who ("person", "agent" or "station"), text      a message of the dashboard chat (chat.py)
  tool      tool, arguments, by ("agent" or "dashboard")      the agent called a station tool (POST /mcp), or the
                                                             dashboard sent goto or follow (POST /api/command)
  refused   tool, reason, by                                 the station refused that tool call
  button    button ("stop" or "release")                     a person pressed a button of the dashboard
  command   robot, command ("wave", "graph", "goto", "follow" or "stop"), detail, task   the station sent a command to a robot
  task      robot, task, command, target, state, note        a task of a robot ended: done, stopped, replaced or failed
  wake      text                                             the station told the agent about a failed task
  sim       action ("add" or "remove"), robot, x, y          a person added or removed a simulated robot (sim.py)
  simulate  robot, simulated                                 a person linked a robot to its simulator (true) or to the
                                                             robot itself (false) with the switch of the dashboard

The log keeps the newest MAX_EVENTS of this run in memory. The dashboard reads it from the event stream
(GET /api/events?log=1): first {"type": "log", "events": [...]}, then {"type": "logged", "event": {...}} per event.
"""
import queue
import threading
from collections import deque

from robomap.station.tracker import now_ms

MAX_EVENTS = 2000


class Journal:
    def __init__(self, clock=now_ms, size: int = MAX_EVENTS):
        self.clock = clock
        self.lock = threading.Lock()                       # guards everything below
        self.kept: deque[dict] = deque(maxlen=size)
        self.listeners: set[queue.Queue] = set()
        self.seq = 0

    def add(self, kind: str, **fields) -> dict:
        with self.lock:
            self.seq += 1
            event = {"seq": self.seq, "t": self.clock(), "kind": kind, **fields}
            self.kept.append(event)
            for inbox in self.listeners:
                inbox.put({"type": "logged", "event": event})
            return event

    def events(self) -> list[dict]:
        with self.lock:
            return list(self.kept)

    def listen(self, inbox: queue.Queue) -> None:
        """Give the queue every kept event now, then each new event."""
        with self.lock:
            inbox.put({"type": "log", "events": list(self.kept)})
            self.listeners.add(inbox)

    def unlisten(self, inbox: queue.Queue) -> None:
        with self.lock:
            self.listeners.discard(inbox)
