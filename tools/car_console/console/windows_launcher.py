"""Windows portable entry: no installation, registry edits or global Python."""

import argparse
import ctypes
import json
from pathlib import Path
import subprocess
import sys
import time
from urllib.request import Request, urlopen
import webbrowser

ROOT = Path(__file__).resolve().parents[1]
DATA = ROOT / "data"
URL = "http://127.0.0.1:8766"


def request(path, token=None):
    headers = {"x-console-token": token} if token else {}
    req = Request(URL + path, headers=headers, method="POST" if token else "GET")
    with urlopen(req, timeout=3) as response:
        return json.load(response)


def healthy():
    try:
        result = request("/api/health")
        return result.get("app") == "car-desktop-console" and (
            Path(result["project_root"]).resolve() == ROOT
        )
    except (OSError, ValueError, KeyError):
        return False


def wait_process(pid, timeout=20):
    # Wait only; never terminate a possibly reused PID.
    kernel = ctypes.WinDLL("kernel32", use_last_error=True)
    kernel.OpenProcess.restype = ctypes.c_void_p
    kernel.WaitForSingleObject.argtypes = [ctypes.c_void_p, ctypes.c_ulong]
    kernel.CloseHandle.argtypes = [ctypes.c_void_p]
    handle = kernel.OpenProcess(0x00100000, False, pid)
    if handle:
        try:
            if kernel.WaitForSingleObject(handle, timeout * 1000) == 0x102:
                raise RuntimeError("服务尚未退出，请稍后重试，查看 data/server.log")
        finally:
            kernel.CloseHandle(handle)


def stop():
    if not healthy():
        print("此目录的工作台未运行。")
        return
    pid = int((DATA / "server.pid").read_text())
    request("/api/shutdown", request("/api/bootstrap")["token"])
    wait_process(pid)
    (DATA / "server.pid").unlink(missing_ok=True)
    print("工作台已停止。")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--stop", action="store_true")
    parser.add_argument("--status", action="store_true")
    parser.add_argument("--no-browser", action="store_true")
    args = parser.parse_args()
    DATA.mkdir(exist_ok=True)
    if args.status:
        print("运行中" if healthy() else "未运行")
        return
    import msvcrt
    with (DATA / "launch.lock").open("a+b") as lock:
        lock.seek(0)
        if not lock.read(1):
            lock.write(b"0")
            lock.flush()
        lock.seek(0)
        msvcrt.locking(lock.fileno(), msvcrt.LK_LOCK, 1)
        try:
            if args.stop:
                stop()
                return
            if not healthy():
                with (DATA / "server.log").open("ab") as log:
                    process = subprocess.Popen(
                        [sys.executable, "-m", "console.portable_server"],
                        cwd=ROOT, stdin=subprocess.DEVNULL, stdout=log, stderr=log,
                        creationflags=subprocess.CREATE_NO_WINDOW | subprocess.CREATE_NEW_PROCESS_GROUP,
                    )
                (DATA / "server.pid").write_text(str(process.pid))
                deadline = time.monotonic() + 20
                while not healthy():
                    if process.poll() is not None or time.monotonic() > deadline:
                        raise RuntimeError("启动失败，请查看 data/server.log；8766 端口可能已被占用")
                    time.sleep(.15)
        finally:
            lock.seek(0)
            msvcrt.locking(lock.fileno(), msvcrt.LK_UNLCK, 1)
    print(URL)
    if not args.no_browser:
        webbrowser.open(URL)


if __name__ == "__main__":
    try:
        main()
    except Exception as error:
        DATA.mkdir(exist_ok=True)
        (DATA / "launcher-error.txt").write_text(str(error), encoding="utf-8")
        if Path(sys.executable).name.lower() == "pythonw.exe":
            ctypes.windll.user32.MessageBoxW(0, str(error), "小车远程工作台", 0x10)
        else:
            print(str(error), file=sys.stderr)
        raise SystemExit(1)
