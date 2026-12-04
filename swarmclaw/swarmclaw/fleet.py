import asyncio
from typing import Any, Protocol

import httpx

from swarmclaw.cerberus import Cerberus
from swarmclaw.config import FleetConfig, GoRinoSim
from swarmclaw.gorino import GoRino
from swarmclaw.http import Peer, RobotError


class Observer(Protocol):
    def describe(self) -> dict[str, Any]: ...
    async def observe(self) -> dict[str, Any]: ...


class Motion(Protocol):
    async def run(self, skill: str, seconds: float, stop: asyncio.Event) -> dict[str, Any]: ...
    async def run_status(self, run_ref: str) -> dict[str, Any]: ...


class Fleet:
    def __init__(self, config: FleetConfig, client: httpx.AsyncClient):
        self.robots: dict[str, Observer] = {}
        self.motion: dict[str, Motion] = {}
        self.active: dict[str, asyncio.Event] = {}
        for robot in config.robots:
            peer = Peer(client, robot.origin)
            if isinstance(robot, GoRinoSim):
                adapter = GoRino(peer, robot.allowed_skills)
                self.robots[robot.id] = adapter
                self.motion[robot.id] = adapter
            else:
                self.robots[robot.id] = Cerberus(peer)

    def robot(self, robot_id: str) -> Observer:
        if robot_id not in self.robots:
            raise RobotError(f"Unknown robot: {robot_id}")
        return self.robots[robot_id]

    def controller(self, robot_id: str) -> Motion:
        self.robot(robot_id)
        if robot_id not in self.motion:
            raise RobotError(f"Motion is not supported for {robot_id}")
        return self.motion[robot_id]

    async def survey(self) -> list[dict[str, Any]]:
        async def sample(robot_id: str, robot: Observer) -> dict[str, Any]:
            result = {"id": robot_id, **robot.describe()}
            try:
                result.update(status="observed", observation=await robot.observe())
            except RobotError as error:
                result.update(status="unavailable", error=str(error))
            return result

        return await asyncio.gather(*(sample(robot_id, robot) for robot_id, robot in self.robots.items()))
