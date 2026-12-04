import asyncio
from typing import Any

import httpx


class RobotError(Exception):
    """An endpoint rejected the operation or could not be reached."""


class Peer:
    def __init__(self, client: httpx.AsyncClient, origin: str):
        self.client = client
        self.origin = origin

    async def request(self, path: str, **kwargs: Any) -> httpx.Response:
        try:
            async with asyncio.timeout(3):
                response = await self.client.request(url=self.origin + path, **kwargs)
        except (TimeoutError, httpx.RequestError) as error:
            raise RobotError(f"{path}: {type(error).__name__}") from error
        if not response.is_success:
            detail = response.reason_phrase
            try:
                value = response.json()
                if isinstance(value, dict):
                    detail = value.get("disposition") or value.get("detail") or detail
            except ValueError:
                pass
            raise RobotError(f"{path}: HTTP {response.status_code}: {str(detail)[:200]}")
        return response

    async def json(self, path: str, *, body: bytes | None = None,
                   headers: dict[str, str] | None = None) -> dict[str, Any]:
        response = await self.request(path, method="GET" if body is None else "POST",
                                      content=body, headers=headers)
        try:
            result = response.json()
        except ValueError as error:
            raise RobotError(f"{path}: invalid JSON response") from error
        if not isinstance(result, dict):
            raise RobotError(f"{path}: expected a JSON object")
        return result
