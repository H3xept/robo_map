from typing import Any

from swarmclaw.http import Peer


class Cerberus:
    def __init__(self, peer: Peer):
        self.peer = peer

    def describe(self) -> dict[str, Any]:
        return {"kind": "cerberus-shoulder", "mode": "hardware", "motion_enabled": False}

    async def observe(self) -> dict[str, Any]:
        # Dashboard tracking state, not the face tracker daemon's ownership or servo feedback.
        return {"dashboard_tracking": await self.peer.json("/gimbal/tracking/state")}
