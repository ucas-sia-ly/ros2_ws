"""Start one loopback service and open the desktop's browser."""

import argparse
import fcntl
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
from urllib.error import URLError
from urllib.request import urlopen

ROOT = Path(__file__).resolve().parents[1]
URL = "http://127.0.0.1:8766"
DATA = ROOT / "data"
PID = DATA / "server.pid"


def healthy():
    try:
        with urlopen(URL + "/api/health", timeout=1) as response:
            info = json.load(response)
            return info.get("app") == "car-desktop-console" and info.get(
                "project_root"
            ) == str(ROOT)
    except (OSError, ValueError, URLError):
        return False


def install_shortcuts():
    home = Path.home()
    applications = (
        Path(os.environ.get("XDG_DATA_HOME", str(home / ".local/share")))
        / "applications"
    )
    applications.mkdir(parents=True, exist_ok=True)
    executable = str(ROOT / "start-console").replace("%", "%%")
    entry = (
        "[Desktop Entry]\nType=Application\nName=小车远程工作台\n"
        "Comment=通过 SSH 观察与控制 Cartographer 小车\n"
        f'Exec="{executable}"\nIcon={ROOT / "icon.svg"}\n'
        "Terminal=false\nCategories=Science;Robotics;\nStartupNotify=true\n"
    )
    target = applications / "cartographer-console.desktop"
    target.write_text(entry)
    target.chmod(0o755)
    print("应用入口：" + str(target))
    try:
        desktop = Path(
            subprocess.check_output(["xdg-user-dir", "DESKTOP"], text=True).strip()
        )
        if desktop.is_dir() and desktop != home:
            shortcut = desktop / "小车远程工作台.desktop"
            shortcut.write_text(entry)
            shortcut.chmod(0o755)
            subprocess.run(
                ["gio", "set", str(shortcut), "metadata::trusted", "true"],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                check=False,
            )
            print("桌面入口：" + str(shortcut))
    except (OSError, subprocess.CalledProcessError):
        pass


def main():
    parser = argparse.ArgumentParser(description="本机 Cartographer 小车工作台")
    parser.add_argument("--no-browser", action="store_true", help="只启动后台服务")
    parser.add_argument(
        "--stop", action="store_true", help="停止本项目后台服务并释放控制"
    )
    parser.add_argument("--status", action="store_true", help="检查本机服务")
    parser.add_argument(
        "--install-shortcut", action="store_true", help="安装本机桌面与应用菜单入口"
    )
    args = parser.parse_args()
    if args.install_shortcut:
        install_shortcuts()
        return
    DATA.mkdir(mode=0o700, exist_ok=True)
    if args.status:
        print(("运行中：" if healthy() else "未运行：") + URL)
        return
    if args.stop:
        try:
            pid = int(PID.read_text())
            command = Path(f"/proc/{pid}/cmdline").read_bytes()
            if (
                b"uvicorn" not in command
                or b"console.server:app" not in command
                or Path(f"/proc/{pid}/cwd").resolve() != ROOT
            ):
                raise ValueError("PID 已被其他进程使用")
            os.kill(pid, signal.SIGTERM)
            for _ in range(150):
                if not Path(f"/proc/{pid}").exists() or Path(
                    f"/proc/{pid}/stat"
                ).read_text().split(") ", 1)[1].startswith("Z"):
                    break
                time.sleep(0.1)
            else:
                raise RuntimeError("服务仍在退出，请检查 data/server.log")
            PID.unlink(missing_ok=True)
            print("工作台服务已停止。")
        except (FileNotFoundError, ProcessLookupError):
            PID.unlink(missing_ok=True)
            print("本项目没有正在运行的后台服务。")
        return
    with (DATA / "launch.lock").open("w") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        if not healthy():
            with (DATA / "server.log").open("ab") as log:
                process = subprocess.Popen(
                    [
                        sys.executable,
                        "-m",
                        "uvicorn",
                        "console.server:app",
                        "--host",
                        "127.0.0.1",
                        "--port",
                        "8766",
                        "--no-access-log",
                        "--log-level",
                        "warning",
                    ],
                    cwd=ROOT,
                    stdin=subprocess.DEVNULL,
                    stdout=log,
                    stderr=log,
                    start_new_session=True,
                )
            PID.write_text(str(process.pid))
            deadline = time.monotonic() + 15
            while not healthy():
                if process.poll() is not None or time.monotonic() > deadline:
                    raise RuntimeError(
                        "本机服务未能启动，请查看 " + str(DATA / "server.log")
                    )
                time.sleep(0.15)
    print("小车远程工作台：" + URL)
    if not args.no_browser:
        subprocess.Popen(
            ["xdg-open", URL],
            stdin=subprocess.DEVNULL,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            start_new_session=True,
        )


if __name__ == "__main__":
    main()
