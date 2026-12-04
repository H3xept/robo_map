import argparse
import asyncio
from contextlib import asynccontextmanager
from pathlib import Path
from typing import Annotated, Any

import httpx
from mcp.server.fastmcp import Context, FastMCP
from mcp.types import ToolAnnotations
from pydantic import Field

from swarmclaw.config import FleetConfig
from swarmclaw.fleet import Fleet
from swarmclaw.http import RobotError


def create_server(config: FleetConfig) -> FastMCP:
    @asynccontextmanager
    async def lifespan(_server: FastMCP):
        async with httpx.AsyncClient(trust_env=False, follow_redirects=False) as client:
            yield Fleet(config, client)

    mcp = FastMCP("swarmclaw", lifespan=lifespan, instructions=(
        "Use robot_survey for a fresh fleet snapshot with per-robot unavailability. Coordinate by robot ID, "
        "only use listed runnable skills, and check each run's original status and device handback. "
        "Motion is simulator-only. Never interpret admission or cancellation as verified movement or release."
    ))
    read_only = ToolAnnotations(readOnlyHint=True)

    @mcp.tool(annotations=read_only)
    async def robot_list(ctx: Context) -> list[dict[str, Any]]:
        """List configured robot IDs, integrations, and motion permissions; does not check reachability."""
        fleet: Fleet = ctx.request_context.lifespan_context
        return [{"id": key, **robot.describe()} for key, robot in fleet.robots.items()]

    @mcp.tool(annotations=read_only)
    async def robot_survey(ctx: Context) -> list[dict[str, Any]]:
        """Observe the fleet concurrently without issuing commands. One unavailable robot does not hide the others."""
        fleet: Fleet = ctx.request_context.lifespan_context
        return await fleet.survey()

    @mcp.tool(annotations=read_only)
    async def robot_observe(robot_id: str, ctx: Context) -> dict[str, Any]:
        """Read the selected robot's current observations and, where supported, runnable skills."""
        fleet: Fleet = ctx.request_context.lifespan_context
        return {"id": robot_id, **await fleet.robot(robot_id).observe()}

    @mcp.tool()
    async def robot_run_skill(robot_id: str, skill: str,
                              seconds: Annotated[float, Field(ge=0.1, le=10)],
                              ctx: Context) -> dict[str, Any]:
        """Start a simulator's installed skill with its profile target, then request cancellation after at most 10 seconds from Start acknowledgement. Returns the original run reference and separate handback evidence."""
        fleet: Fleet = ctx.request_context.lifespan_context
        adapter = fleet.controller(robot_id)
        if robot_id in fleet.active:
            raise RobotError(f"This MCP process already owns a run on {robot_id}")
        stop = fleet.active[robot_id] = asyncio.Event()
        try:
            return {"id": robot_id, **await adapter.run(skill, seconds, stop)}
        finally:
            del fleet.active[robot_id]

    @mcp.tool()
    async def robot_stop(robot_id: str, ctx: Context) -> dict[str, Any]:
        """Request cancellation of the currently running call on this robot in this MCP process. Use that call's result or status for device handback."""
        fleet: Fleet = ctx.request_context.lifespan_context
        fleet.robot(robot_id)
        stop = fleet.active.get(robot_id)
        if stop is not None:
            stop.set()
        return {"id": robot_id, "stop_requested": stop is not None}

    @mcp.tool(annotations=read_only)
    async def robot_run_status(robot_id: str, run_ref: str, ctx: Context) -> dict[str, Any]:
        """Look up the original simulator run and device handback using the reference returned by robot_run_skill."""
        fleet: Fleet = ctx.request_context.lifespan_context
        return {"id": robot_id, **await fleet.controller(robot_id).run_status(run_ref)}

    return mcp


def main() -> None:
    parser = argparse.ArgumentParser(description="Robot fleet MCP server (stdio)")
    parser.add_argument("--config", type=Path, required=True, help="Path to fleet TOML configuration")
    args = parser.parse_args()
    try:
        config = FleetConfig.load(args.config)
    except (OSError, ValueError) as error:
        parser.error(str(error))
    create_server(config).run(transport="stdio")


if __name__ == "__main__":
    main()
