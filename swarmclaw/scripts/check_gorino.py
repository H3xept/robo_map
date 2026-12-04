"""Run acceptance checks against a launched M3.2 MuJoCo profile; never starts a robot."""

import argparse
import asyncio
import json
import sys
from pathlib import Path
from typing import Any

from mcp import ClientSession, StdioServerParameters
from mcp.client.stdio import stdio_client


class CheckFailed(Exception):
    pass


async def check(config: Path, robot: str, skill: str, seconds: float) -> None:
    params = StdioServerParameters(
        command=sys.executable, args=["-m", "swarmclaw.server", "--config", str(config.resolve())],
    )
    async with stdio_client(params) as (read, write), ClientSession(read, write) as client:
        await client.initialize()

        async def call(tool: str, **args: Any) -> dict[str, Any]:
            reply = await client.call_tool(tool, args)
            if reply.isError or reply.structuredContent is None:
                details = " ".join(block.text for block in reply.content if block.type == "text")
                raise CheckFailed(f"{tool}: {details or 'no structured result'}")
            return reply.structuredContent

        observation = await call("robot_observe", robot_id=robot)
        if "protocol_version" not in observation.get("admission", {}):
            raise CheckFailed(f"Task preflight unavailable: {observation.get('admission')}")
        if skill not in observation.get("runnable_skills", []):
            raise CheckFailed(f"{skill!r} not enabled; runnable: {observation.get('runnable_skills')}")
        print(f"PASS preflight and skill discovery: {robot}/{skill}", flush=True)

        denied = await client.call_tool("robot_run_skill", {
            "robot_id": robot, "skill": "not a valid skill id", "seconds": seconds,
        })
        if not denied.isError or not any(
            block.type == "text" and "Skill is not allowed" in block.text for block in denied.content
        ):
            raise CheckFailed("Unknown skill was not refused by the allowlist")
        print("PASS unlisted skill refused", flush=True)

        prior_ref = None
        for attempt in (1, 2):
            run = await call("robot_run_skill", robot_id=robot, skill=skill, seconds=seconds)
            ref = run.get("run_ref")
            execution = run.get("execution_id")
            if not ref or ref == prior_ref or not execution or run.get("error"):
                raise CheckFailed(f"Run did not acknowledge a new Start: {json.dumps(run)}")
            prior_ref = ref
            deadline = asyncio.get_running_loop().time() + 12
            while True:
                status = await call("robot_run_status", robot_id=robot, run_ref=ref)
                if cancellation_confirmed(status, execution):
                    break
                if asyncio.get_running_loop().time() >= deadline:
                    raise CheckFailed(f"Cancellation/handback not confirmed for {ref}: {json.dumps(status)}")
                await asyncio.sleep(0.25)
            print(f"PASS run {attempt}: execution {execution}, original cancellation and handback confirmed", flush=True)
        print("Check the MuJoCo canvas for movement and return to support; receipts alone do not establish motion.")


def cancellation_confirmed(status: dict[str, Any], execution: str) -> bool:
    return status["handback_confirmed"] and any(
        str(item["execution_id"]) == execution and (item.get("cancel") or {}).get("state") == "confirmed"
        for item in status["handback"]["executions"]
    )


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("config", type=Path)
    parser.add_argument("skill", help="An installed, allowlisted skill appropriate for the current pose")
    parser.add_argument("--robot", default="gorino")
    parser.add_argument("--seconds", default=1.0, type=float, help="Hold after Start acknowledgement (0.1–10 s)")
    args = parser.parse_args()
    if not 0.1 <= args.seconds <= 10:
        parser.error("--seconds must be between 0.1 and 10")
    failure = None
    try:
        asyncio.run(check(args.config, args.robot, args.skill, args.seconds))
    except* CheckFailed as errors:
        error = errors.exceptions[0]
        while isinstance(error, BaseExceptionGroup):
            error = error.exceptions[0]
        failure = str(error)
    if failure is not None:
        sys.exit(f"FAIL {failure}")


if __name__ == "__main__":
    main()
