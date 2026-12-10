"""Loopback desktop console. ROS stays on the robot; all commands use SSH."""

import asyncio
import base64
from contextlib import asynccontextmanager
import io
import json
import os
from pathlib import Path
import secrets
import sys
import zipfile

from fastapi import FastAPI, WebSocket, WebSocketDisconnect, HTTPException
from fastapi.responses import FileResponse, Response
from fastapi.staticfiles import StaticFiles
from starlette.middleware.base import BaseHTTPMiddleware
from .transport import ROOT, DEFAULT_PROFILE, SSHTransport, validate_profile

DATA = ROOT / "data"
DATA.mkdir(exist_ok=True)
PROFILE = DATA / "profile.json"
try:
    profile = validate_profile(json.loads(PROFILE.read_text()))
except (OSError, ValueError):
    profile = dict(DEFAULT_PROFILE)
transport = SSHTransport(profile)
TOKEN = secrets.token_urlsafe(32)
PORT = 8766
ALLOWED_HOSTS = {"127.0.0.1:" + str(PORT), "localhost:" + str(PORT)}
ALLOWED_ORIGINS = {"http://" + host for host in ALLOWED_HOSTS}


class LocalOnly(BaseHTTPMiddleware):
    async def dispatch(self, request, call_next):
        if request.headers.get("host") not in ALLOWED_HOSTS:
            return Response("Invalid Host", status_code=403)
        origin = request.headers.get("origin")
        if origin and origin not in ALLOWED_ORIGINS:
            return Response("Invalid Origin", status_code=403)
        if (
            request.method not in ("GET", "HEAD")
            and request.headers.get("x-console-token") != TOKEN
        ):
            return Response("Token required", status_code=403)
        return await call_next(request)


@asynccontextmanager
async def lifespan(app):
    async def initial():
        try:
            await transport.connect()
        except Exception as error:
            transport.error = str(error)

    task = asyncio.create_task(initial())
    yield
    task.cancel()
    await asyncio.gather(task, return_exceptions=True)
    await transport.close()
    demo.control.close()


app = FastAPI(title="Cartographer 远程工作台", lifespan=lifespan)
app.add_middleware(LocalOnly)


class DemoAdapter:
    def __init__(self):
        sys.path.insert(0, str(ROOT / "robot"))
        from car_console.control import Control

        self.control = Control(ROOT / "data/demo-resources", DATA / "demo", demo=True)
        self.control.runtime.active.update(
            hardware=True, map=True, nav=False, record=False
        )
        self.control.runtime.pose = [-2.0, -0.8, 0.25]

    def snapshot(self):
        s = self.control.status()
        s.update(
            frame="map",
            map_pose=s["pose"],
            mapping={"state": "tracking", "accepted": 234, "received": 236},
            meta=dict(
                robot_version="演示",
                ros="Foxy",
                slam="Cartographer",
                hostname="虚拟小车",
                domain=88,
                limits=dict(
                    max_x=0.12,
                    max_y=0.1,
                    max_linear=0.12,
                    max_angular=0.3,
                    teleop_linear=0.1,
                    teleop_lateral=0.08,
                    teleop_angular=0.25,
                ),
                sensors={
                    "laser": {"xyz": [0, 0, 0.25], "rpy": [0, 0, 0], "measured": False}
                },
                collision={
                    "footprint": {"front": 0.3, "rear": 0.28, "half_width": 0.2}
                },
                load=0.14,
                memory_total=16 * 1024**3,
                memory_available=12 * 1024**3,
                uptime=7200,
            ),
            battery=dict(voltage=24.6, current=0.8),
            tf={
                "laser": {"parent": "base_link"},
                "base_link": {"parent": "odom"},
                "odom": {"parent": "map"},
            },
        )
        return s

    async def call(self, method, params=None):
        from agent import dispatch

        return await asyncio.to_thread(dispatch, self.control, method, params or {})


demo = DemoAdapter()


@app.get("/api/bootstrap")
async def bootstrap():
    return dict(
        token=TOKEN,
        profile=transport.profile,
        version="1.0.0",
        connection=transport.connection(),
        capabilities=[
            "mapping",
            "exploration",
            "navigation",
            "teleop",
            "maps",
            "recording",
            "monitor",
            "ssh",
        ],
        reference="Leonhart999/slam-autonav-console",
    )


@app.get("/api/health")
async def health():
    return dict(
        app="car-desktop-console",
        version="1.0.0",
        project_root=str(ROOT),
        connection=transport.connection(),
    )


@app.post("/api/shutdown")
async def shutdown():
    callback = getattr(app.state, "request_shutdown", None)
    if callback is None:
        raise HTTPException(409, "请使用当前平台的停止入口")
    asyncio.get_running_loop().call_later(0.1, callback)
    return {"message": "正在关闭工作台并释放本窗口的控制权限"}


@app.get("/api/maps/{name}/image")
async def image(name: str, demo_mode: bool = False):
    try:
        result = await (
            demo.call("map", {"name": name})
            if demo_mode
            else transport.call("map", {"name": name})
        )
        return Response(
            base64.b64decode(result["image"]),
            media_type="image/png",
            headers={"Cache-Control": "no-cache"},
        )
    except Exception as error:
        raise HTTPException(409, str(error))


@app.get("/api/maps/{name}/download")
async def export_map(name: str):
    try:
        result = await transport.call("export", {"name": name}, timeout=60)
        return Response(
            base64.b64decode(result["data"]),
            media_type="application/zip",
            headers={
                "Content-Disposition": 'attachment; filename="'
                + result["filename"]
                + '"'
            },
        )
    except Exception as error:
        raise HTTPException(409, str(error))


@app.get("/api/project-download")
def project_download():
    stream = io.BytesIO()
    excluded = {
        ".venv",
        "runtime",
        "backups",
        "node_modules",
        "data",
        "__pycache__",
        ".git",
        ".pytest_cache",
        ".ruff_cache",
    }
    with zipfile.ZipFile(stream, "w", zipfile.ZIP_DEFLATED) as z:
        for directory, dirs, files in os.walk(ROOT):
            dirs[:] = [name for name in dirs if name not in excluded]
            for name in files:
                p = Path(directory) / name
                if p.is_file() and not p.is_symlink():
                    z.write(p, str(p.relative_to(ROOT)))
    return Response(
        stream.getvalue(),
        media_type="application/zip",
        headers={
            "Content-Disposition": 'attachment; filename="car-console-source.zip"'
        },
    )


@app.websocket("/ws")
async def websocket(ws: WebSocket):
    if (
        ws.headers.get("host") not in ALLOWED_HOSTS
        or ws.headers.get("origin") not in ALLOWED_ORIGINS
        or ws.query_params.get("token") != TOKEN
    ):
        await ws.close(code=1008)
        return
    await ws.accept()
    is_demo = ws.query_params.get("demo") == "1"
    client = None
    write_lock = asyncio.Lock()
    tasks = set()

    async def send(data):
        async with write_lock:
            await ws.send_json(data)

    async def states():
        while True:
            state = demo.snapshot() if is_demo else dict(transport.state)
            state["connection"] = (
                dict(connected=True, alias="演示模式", latency_ms=0, error="")
                if is_demo
                else transport.connection()
            )
            if not is_demo and not transport.connected:
                state.update(
                    sensors={},
                    laser=[],
                    pose=None,
                    map_pose=None,
                    velocity=None,
                    battery={},
                    ready=False,
                    motion_enabled=None,
                    control_owner=None,
                )
            state["demo"] = is_demo
            await send(dict(type="state", data=state))
            await asyncio.sleep(0.2)

    async def execute(message):
        nonlocal client
        identity = message.get("id")
        method = message.get("method")
        params = message.get("params") or {}
        try:
            if not isinstance(params, dict):
                raise ValueError("请求参数无效")
            if method == "connect":
                if is_demo:
                    result = {"connected": True}
                else:
                    result = await transport.connect()
            elif method == "disconnect":
                if not is_demo:
                    await transport.close()
                result = {"connected": False}
            elif method == "profile":
                new = validate_profile(params)
                if not is_demo:
                    tmp = PROFILE.with_suffix(".tmp")
                    tmp.write_text(json.dumps(new, ensure_ascii=False, indent=2))
                    tmp.replace(PROFILE)

                    await transport.close()
                    transport.profile = new
                result = new
            elif method == "ssh-log":
                result = "\n".join(transport.logs[-80:])
            else:
                allowed = {
                    "heartbeat",
                    "maps",
                    "map",
                    "layer",
                    "logs",
                    "recordings",
                    "runs",
                    "enable",
                    "stop",
                    "manual",
                    "job",
                }
                if method not in allowed:
                    raise ValueError("操作未开放")
                if method in {"heartbeat", "enable", "manual", "job"}:
                    value = params.get("client")
                    if not isinstance(value, str) or not __import__("re").fullmatch(
                        r"[A-Za-z0-9_-]{16,80}", value
                    ):
                        raise ValueError("浏览器会话无效")
                    if client and value != client:
                        raise ValueError("会话标识已绑定")
                    client = value
                result = await (
                    demo.call(method, params)
                    if is_demo
                    else transport.call(method, params)
                )
            await send(dict(id=identity, result=result))
        except Exception as error:
            await send(dict(id=identity, error=str(error)))

    sender = asyncio.create_task(states())
    try:
        while True:
            text = await ws.receive_text()
            if len(text) > 65536:
                await ws.close(code=1009)
                break
            try:
                message = json.loads(text)
            except ValueError:
                continue
            if not isinstance(message, dict):
                continue
            if len(tasks) >= 32:
                await send(dict(id=message.get("id"), error="请求过多"))
                continue
            task = asyncio.create_task(execute(message))
            tasks.add(task)
            task.add_done_callback(tasks.discard)
    except WebSocketDisconnect:
        pass
    finally:
        sender.cancel()
        state = demo.snapshot() if is_demo else transport.state
        if client and state.get("control_owner") == client:
            try:
                await (
                    demo.call("stop") if is_demo else transport.call("stop", timeout=5)
                )
            except Exception:
                pass
        for task in tasks:
            task.cancel()
        await asyncio.gather(sender, *tasks, return_exceptions=True)


if (ROOT / "web/dist/assets").exists():
    app.mount("/assets", StaticFiles(directory=ROOT / "web/dist/assets"), name="assets")


@app.get("/{path:path}")
async def index(path: str):
    p = ROOT / "web/dist/index.html"
    if not p.exists():
        raise HTTPException(503, "前端尚未构建")
    return FileResponse(p)
