"""One SSH connection carries a temporary ROS bridge and bounded JSON RPC."""

import asyncio
import base64
import io
import json
import os
from pathlib import Path
import re
import shlex
import time
import zipfile

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_PROFILE = {
    "alias": "car-190754118",
    "workspace": "/home/epic/ros2_ws",
    "speed_scale": 0.4,
}


def ssh_settings():
    """A portable installation keeps its own SSH identity outside program files."""
    config = ROOT / "data" / "ssh" / "config"
    if not config.is_file():
        config = Path.home() / ".ssh" / "config"
    native = Path(os.environ.get("WINDIR", "C:/Windows")) / "System32/OpenSSH/ssh.exe"
    executable = str(native) if os.name == "nt" and native.is_file() else "ssh"
    return executable, config


def validate_profile(value):
    profile = {**DEFAULT_PROFILE, **value}
    if not isinstance(profile["alias"], str) or not re.fullmatch(
        r"(?!-)[A-Za-z0-9_.@:-]{1,120}", profile["alias"]
    ):
        raise ValueError("SSH 名称无效")
    root = profile["workspace"]
    if (
        not isinstance(root, str)
        or not re.fullmatch(r"/[A-Za-z0-9_./-]{1,180}", root)
        or ".." in Path(root).parts
    ):
        raise ValueError("工作空间需要绝对路径")
    scale = profile["speed_scale"]
    if (
        isinstance(scale, bool)
        or not isinstance(scale, (int, float))
        or not 0.1 <= scale <= 1
    ):
        raise ValueError("遥控速度比例为0.1～1")
    return {key: profile[key] for key in DEFAULT_PROFILE}


def payload():
    stream = io.BytesIO()
    with zipfile.ZipFile(stream, "w", zipfile.ZIP_DEFLATED) as archive:
        for p in (ROOT / "robot").rglob("*.py"):
            archive.write(p, str(p.relative_to(ROOT / "robot")))
    return base64.b64encode(stream.getvalue()) + b"\n"


BOOTSTRAP = """import base64,io,os,sys,tempfile,zipfile,runpy
os.environ['RCUTILS_LOGGING_USE_STDOUT']='0'
with tempfile.TemporaryDirectory(prefix='car-desktop-bridge-') as tmp:
    z=zipfile.ZipFile(io.BytesIO(base64.b64decode(sys.stdin.buffer.readline())))
    z.extractall(tmp)
    sys.path.insert(0,tmp)
    runpy.run_path(tmp+'/agent.py',run_name='__main__')
"""


class SSHTransport:
    def __init__(self, profile):
        self.profile = profile
        self.process = None
        self.tasks = []
        self.pending = {}
        self.sequence = 0
        self.state = {}
        self.received = 0.0
        self.error = "尚未连接"
        self.logs = []
        self.latency = None
        self.write_lock = asyncio.Lock()
        self.connect_lock = asyncio.Lock()

    @property
    def connected(self):
        return (
            self.process is not None
            and self.process.returncode is None
            and time.monotonic() - self.received < 2.0
        )

    def connection(self):
        return dict(
            connected=self.connected,
            alias=self.profile["alias"],
            error=self.error,
            latency_ms=self.latency,
            age=time.monotonic() - self.received if self.received else None,
        )

    async def connect(self):
        async with self.connect_lock:
            await self.close()
            self.error = "正在建立SSH连接"
            self.state = {}
            self.received = 0.0
            command = (
                "bash "
                + shlex.quote(self.profile["workspace"] + "/car")
                + " exec python3 -u -c "
                + shlex.quote(BOOTSTRAP)
            )
            executable, config = ssh_settings()
            self.process = await asyncio.create_subprocess_exec(
                executable,
                "-T",
                "-F",
                str(config),
                "-o",
                "BatchMode=yes",
                "-o",
                "ConnectTimeout=8",
                "-o",
                "ServerAliveInterval=5",
                "-o",
                "ServerAliveCountMax=3",
                self.profile["alias"],
                command,
                stdin=asyncio.subprocess.PIPE,
                stdout=asyncio.subprocess.PIPE,
                stderr=asyncio.subprocess.PIPE,
                cwd=ROOT,
                **({"creationflags": 0x08000000} if os.name == "nt" else {}),
                limit=128 * 1024 * 1024,
            )
            self.process.stdin.write(payload())
            await self.process.stdin.drain()
            self.tasks = [
                asyncio.create_task(self.read()),
                asyncio.create_task(self.errors()),
            ]
            deadline = time.monotonic() + 15
            while not self.connected:
                if self.process.returncode is not None:
                    raise RuntimeError(self.error or "SSH进程退出")
                if time.monotonic() > deadline:
                    await self.close()
                    raise RuntimeError(self.error or "等待ROS桥接超时")
                await asyncio.sleep(0.05)
            self.error = ""
            return self.connection()

    async def errors(self):
        while self.process and self.process.stderr:
            line = await self.process.stderr.readline()
            if not line:
                break
            message = line.decode(errors="replace").strip()
            if message:
                self.logs.append(message)
                self.logs = self.logs[-120:]
                if not self.connected:
                    self.error = message[-500:]

    async def read(self):
        try:
            while self.process and self.process.stdout:
                line = await self.process.stdout.readline()
                if not line:
                    break
                try:
                    message = json.loads(line)
                except ValueError:
                    continue
                if message.get("type") == "state":
                    self.state = message["data"]
                    self.received = time.monotonic()
                    self.error = ""
                elif message.get("type") == "error":
                    self.error = message["error"]
                elif message.get("id") in self.pending:
                    future, started = self.pending.pop(message["id"])
                    self.latency = round((time.monotonic() - started) * 1000, 1)
                    if not future.done():
                        if "error" in message:
                            future.set_exception(RuntimeError(message["error"]))
                        else:
                            future.set_result(message.get("result"))
        except (OSError, ValueError) as error:
            self.error = str(error)
        finally:
            self.received = 0.0
            for future, _ in self.pending.values():
                if not future.done():
                    future.set_exception(RuntimeError("SSH连接已断开"))
            self.pending.clear()

    async def call(self, method, params=None, timeout=20):
        if not self.connected:
            raise RuntimeError(self.error or "请先连接小车")
        if len(self.pending) > 80:
            raise RuntimeError("SSH请求拥塞，请停车后重新连接")
        self.sequence += 1
        identity = self.sequence
        future = asyncio.get_running_loop().create_future()
        self.pending[identity] = (future, time.monotonic())
        try:
            async with self.write_lock:
                self.process.stdin.write(
                    (
                        json.dumps(
                            dict(id=identity, method=method, params=params or {}),
                            ensure_ascii=False,
                        )
                        + "\n"
                    ).encode()
                )
                await self.process.stdin.drain()
            return await asyncio.wait_for(future, timeout)
        finally:
            self.pending.pop(identity, None)

    async def close(self):
        process = self.process
        if process and process.returncode is None:
            if self.state.get("control_owner"):
                try:
                    await self.call("stop", timeout=5)
                except Exception:
                    pass
            if process.stdin:
                process.stdin.close()
            try:
                await asyncio.wait_for(process.wait(), 8)
            except asyncio.TimeoutError:
                process.terminate()
                try:
                    await asyncio.wait_for(process.wait(), 3)
                except asyncio.TimeoutError:
                    process.kill()
                    await process.wait()
        for task in self.tasks:
            task.cancel()
        if self.tasks:
            await asyncio.gather(*self.tasks, return_exceptions=True)
        self.tasks = []
        self.process = None
        self.received = 0.0
