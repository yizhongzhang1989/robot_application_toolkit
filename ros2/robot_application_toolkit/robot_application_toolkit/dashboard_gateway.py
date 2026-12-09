"""Independent web client for a robot's public HTTP/WebSocket control API.

No controller, ROS context, driver, control lease or motion watchdog is owned here.
Closing this process closes only its network connections. Requests are never retried.
"""

import argparse
import asyncio
import hashlib
import json
import re
from contextlib import asynccontextmanager, suppress
from pathlib import Path
from urllib.parse import urlsplit

SHARED_WEB = Path(__file__).parent / "web"


def mount_shared_web(app):
    """Serve browser control-session assets for ROS and legacy gateways."""
    from fastapi.staticfiles import StaticFiles

    app.mount("/shared", StaticFiles(directory=SHARED_WEB), name="shared_controls")


def mount_dashboard_web(app, web_directory):
    """Version local and shared ES modules together, including cached imports."""
    from fastapi.responses import HTMLResponse
    from fastapi.staticfiles import StaticFiles

    web = Path(web_directory)

    @app.get("/", include_in_schema=False)
    @app.get("/index.html", include_in_schema=False)
    def index():
        local = sorted([*web.glob("*.js"), *web.glob("*.css")])
        shared = sorted([*SHARED_WEB.glob("*.js"), *SHARED_WEB.glob("*.css")])
        html = (web / "index.html").read_text()
        digest = hashlib.sha256(html.encode())
        for path in [*local, *shared]:
            digest.update(path.name.encode())
            digest.update(path.read_bytes())
        revision = digest.hexdigest()[:16]
        urls = {"/" + p.name: "/" + p.name + "?v=" + revision for p in local}
        urls.update({"/shared/" + p.name: "/shared/" + p.name + "?v=" + revision for p in shared})
        pattern = r"(<script\b[^>]*type=[\"\x27]importmap[\"\x27][^>]*>)(.*?)(</script>)"

        def imports(match):
            data = json.loads(match[2])
            data.setdefault("imports", {}).update(
                {k: v for k, v in urls.items() if k.endswith(".js")}
            )
            return match[1] + json.dumps(data) + match[3]

        html = re.sub(pattern, imports, html, flags=re.DOTALL)
        # Version script/link URLs as well; import maps govern nested imports.
        html = re.sub(
            r'\b(src|href)=("|\x27)([^"\x27]+)\2',
            lambda m: f"{m[1]}={m[2]}{urls.get(m[3], m[3])}{m[2]}",
            html,
        )
        return HTMLResponse(html, headers={"Cache-Control": "no-store"})

    app.mount("/", StaticFiles(directory=web, html=True), name="dashboard")


def create_dashboard(controller_url, web_directory):
    import httpx
    from fastapi import FastAPI, Request, WebSocket, WebSocketDisconnect
    from fastapi.responses import JSONResponse, Response
    from websockets.exceptions import ConnectionClosed
    from websockets.legacy.client import connect

    base = controller_url.rstrip("/")
    parsed = urlsplit(base)
    if (
        parsed.scheme not in {"http", "https"}
        or not parsed.hostname
        or parsed.username
        or parsed.password
        or parsed.path not in {"", "/"}
        or parsed.query
        or parsed.fragment
    ):
        raise ValueError("controller URL must be an HTTP(S) origin without credentials or path")
    websocket_base = ("wss" if parsed.scheme == "https" else "ws") + "://" + parsed.netloc

    @asynccontextmanager
    async def lifespan(app):
        async with httpx.AsyncClient(timeout=30, trust_env=False, follow_redirects=False) as client:
            app.state.client = client
            yield

    app = FastAPI(title="Robot dashboard client", lifespan=lifespan)

    async def forward(request: Request):
        headers = {
            k: v
            for k, v in request.headers.items()
            if k.lower() in {"content-type", "accept", "x-control-token"}
        }
        try:
            response = await app.state.client.request(
                request.method,
                base + request.url.path,
                params=request.query_params,
                content=await request.body(),
                headers=headers,
            )
        except httpx.RequestError:
            message = (
                "Controller result unknown; inspect state; request was not retried"
                if request.method != "GET"
                else "Controller unavailable"
            )
            return JSONResponse({"detail": message}, status_code=503)
        forwarded = {
            k: v
            for k, v in response.headers.items()
            if k.lower() in {"content-type", "content-disposition", "etag", "last-modified"}
        }
        forwarded["cache-control"] = "no-store"
        return Response(response.content, status_code=response.status_code, headers=forwarded)

    app.add_api_route("/api/{path:path}", forward, methods=["GET", "POST"])
    app.add_api_route("/robot/{path:path}", forward, methods=["GET"])

    @app.websocket("/ws/{channel}")
    async def relay(ws: WebSocket, channel: str):
        if channel not in {"state", "control"}:
            await ws.close(code=1008)
            return
        await ws.accept()
        headers = {k: v for k, v in ws.headers.items() if k.lower() == "x-control-token"}
        try:
            async with connect(
                websocket_base + "/ws/" + channel,
                extra_headers=headers,
                open_timeout=5,
                close_timeout=1,
                max_size=2**20,
            ) as remote:

                async def to_controller():
                    while True:
                        event = await ws.receive()
                        if event["type"] == "websocket.disconnect":
                            return
                        await remote.send(
                            event.get("text") if event.get("text") is not None else event["bytes"]
                        )

                async def to_browser():
                    async for message in remote:
                        if isinstance(message, str):
                            await ws.send_text(message)
                        else:
                            await ws.send_bytes(message)

                tasks = [asyncio.create_task(to_controller()), asyncio.create_task(to_browser())]
                try:
                    await asyncio.wait(tasks, return_when=asyncio.FIRST_COMPLETED)
                finally:
                    for task in tasks:
                        task.cancel()
                    await asyncio.gather(*tasks, return_exceptions=True)
        except (OSError, TimeoutError, ConnectionClosed, WebSocketDisconnect):
            pass
        finally:
            with suppress(RuntimeError, WebSocketDisconnect):
                await ws.close(code=1011)

    mount_shared_web(app)
    mount_dashboard_web(app, web_directory)
    return app


def main(web_directory, default_controller, default_port):
    parser = argparse.ArgumentParser(
        description="Independent robot dashboard; never starts a controller"
    )
    parser.add_argument("--controller-url", default=default_controller)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=default_port)
    args = parser.parse_args()
    import uvicorn

    uvicorn.run(
        create_dashboard(args.controller_url, web_directory), host=args.host, port=args.port
    )
