import argparse
from contextlib import asynccontextmanager
from datetime import datetime, timezone
from pathlib import Path

import httpx
import uvicorn
from starlette.applications import Starlette
from starlette.middleware import Middleware
from starlette.middleware.trustedhost import TrustedHostMiddleware
from starlette.requests import Request
from starlette.responses import FileResponse, JSONResponse
from starlette.routing import Route

from swarmclaw.config import FleetConfig
from swarmclaw.fleet import Fleet

WEB = Path(__file__).with_name("web")


def create_app(config: FleetConfig) -> Starlette:
    @asynccontextmanager
    async def lifespan(app: Starlette):
        async with httpx.AsyncClient(trust_env=False, follow_redirects=False) as client:
            app.state.fleet = Fleet(config, client)
            yield

    async def home(_request: Request) -> FileResponse:
        return FileResponse(WEB / "index.html", headers={
            "Content-Security-Policy": "default-src 'none'; script-src 'self'; style-src 'self'; "
            "connect-src 'self'; frame-ancestors 'none'; base-uri 'none'",
        })

    async def script(_request: Request) -> FileResponse:
        return FileResponse(WEB / "dashboard.js", media_type="text/javascript")

    async def style(_request: Request) -> FileResponse:
        return FileResponse(WEB / "dashboard.css", media_type="text/css")

    async def snapshot(request: Request) -> JSONResponse:
        robots = await request.app.state.fleet.survey()
        return JSONResponse({
            "sampled_at": datetime.now(timezone.utc).isoformat(),
            "robots": robots,
        }, headers={"Cache-Control": "no-store"})

    return Starlette(
        lifespan=lifespan,
        middleware=[Middleware(TrustedHostMiddleware, allowed_hosts=["127.0.0.1", "localhost"])],
        routes=[
            Route("/", home, methods=["GET"]),
            Route("/dashboard.js", script, methods=["GET"]),
            Route("/dashboard.css", style, methods=["GET"]),
            Route("/api/fleet", snapshot, methods=["GET"]),
        ],
    )


def main() -> None:
    parser = argparse.ArgumentParser(description="Read-only robot fleet dashboard (127.0.0.1)")
    parser.add_argument("--config", required=True, type=Path, help="Path to fleet TOML configuration")
    parser.add_argument("--port", type=int, choices=range(1, 65536), metavar="PORT", default=8790)
    args = parser.parse_args()
    try:
        config = FleetConfig.load(args.config)
    except (OSError, ValueError) as error:
        parser.error(str(error))
    uvicorn.run(create_app(config), host="127.0.0.1", port=args.port, access_log=False, proxy_headers=False)


if __name__ == "__main__":
    main()
