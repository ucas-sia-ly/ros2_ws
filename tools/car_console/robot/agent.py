"""Temporary ROS adapter. JSON-lines on SSH stdio; no listening network socket."""

import base64
import concurrent.futures
import io
import json
import math
import os
from pathlib import Path
import signal
import sys
import threading
import time
import zipfile


def metadata(control):
    import yaml
    from importlib.metadata import version
    from car_control.motion import load_settings

    memory = {}
    for line in Path("/proc/meminfo").read_text().splitlines():
        key, value = line.split(":", 1)
        memory[key] = int(value.strip().split()[0]) * 1024
    root = control.root
    return dict(
        robot_version=version("car_control"),
        hostname=os.uname().nodename,
        workspace=str(root.parents[1]),
        ros="Foxy",
        slam="Cartographer",
        domain=int(os.environ.get("ROS_DOMAIN_ID", "19")),
        limits=load_settings(),
        sensors=yaml.safe_load((root / "config/sensors.yaml").read_text()),
        collision=yaml.safe_load((root / "config/collision.yaml").read_text()),
        devices=[
            dict(name=p.name, target=str(p.resolve()))
            for p in Path("/dev/serial/by-id").glob("*")
        ],
        load=os.getloadavg()[0],
        memory_total=memory.get("MemTotal"),
        memory_available=memory.get("MemAvailable"),
        uptime=float(Path("/proc/uptime").read_text().split()[0]),
    )


def list_recordings(control):
    import yaml

    roots = [control.root.parents[1] / "recordings", control.session_logs]
    rows = []
    for root in roots:
        for p in sorted(
            root.glob("*/metadata.yaml"), key=lambda f: f.stat().st_mtime, reverse=True
        )[:60]:
            try:
                info = yaml.safe_load(p.read_text())["rosbag2_bagfile_information"]
                rows.append(
                    dict(
                        name=p.parent.name,
                        path=str(p.parent),
                        duration=info.get("duration", {}).get("nanoseconds", 0) / 1e9,
                        messages=info.get("message_count", 0),
                        size=sum(
                            f.stat().st_size for f in p.parent.iterdir() if f.is_file()
                        ),
                        topics=[
                            dict(
                                name=t["topic_metadata"]["name"],
                                type=t["topic_metadata"]["type"],
                                count=t.get("message_count", 0),
                            )
                            for t in info.get("topics_with_message_count", [])
                        ],
                    )
                )
            except (OSError, ValueError, KeyError):
                continue
    return rows


def dispatch(control, method, params):
    if method == "heartbeat":
        control.heartbeat(params["client"])
        return {"ok": True}
    if method == "maps":
        return control.map_list()
    if method == "map":
        info, image = control.map_asset(params.get("name", "live"))
        return dict(info=info, image=base64.b64encode(image).decode())
    if method == "layer":
        layer = getattr(control.bridge, "layers", {}).get(params["name"])
        if not layer or time.monotonic() - layer.get("received", 0) > 3:
            return None
        target = params.get("frame", layer["frame"])
        if target not in ("map", "odom", "base_footprint"):
            raise ValueError("不支持的显示坐标系")
        row = dict(layer)
        if target != row["frame"]:
            try:
                transform, _ = control.bridge.transform(target, row["frame"])
            except Exception:
                return None
            c, s = math.cos(transform[2]), math.sin(transform[2])
            x, y, angle = row["origin"]
            row.update(
                frame=target,
                origin=[
                    transform[0] + c * x - s * y,
                    transform[1] + s * x + c * y,
                    angle + transform[2],
                ],
            )
        return {
            **{k: v for k, v in row.items() if k not in ("image", "received")},
            "image": base64.b64encode(row["image"]).decode(),
        }
    if method == "export":
        name = params["name"]
        meta = control.maps.resolve(name)
        import yaml

        info = yaml.safe_load(meta.read_text())
        image = (meta.parent / info["image"]).resolve()
        if image.parent != control.maps.root:
            raise ValueError("地图图片不在地图目录")
        files = [meta, image]
        state = meta.with_suffix(".pbstream")
        if state.is_file():
            files.append(state)
        if sum(p.stat().st_size for p in files) > 64 * 1024 * 1024:
            raise ValueError("地图超过64MB，请用SCP下载原文件")
        stream = io.BytesIO()
        with zipfile.ZipFile(stream, "w", zipfile.ZIP_DEFLATED) as archive:
            info["image"] = image.name
            archive.writestr(meta.name, yaml.safe_dump(info, allow_unicode=True))
            for p in files[1:]:
                archive.write(p, p.name)
        return dict(
            filename=name + ".zip", data=base64.b64encode(stream.getvalue()).decode()
        )
    if method == "logs":
        return control.logs(params.get("name", "console"))
    if method == "recordings":
        return [] if control.demo else list_recordings(control)
    if method == "runs":
        rows = []
        for p in sorted(
            control.data.glob("*_job.json"),
            key=lambda f: f.stat().st_mtime,
            reverse=True,
        )[:80]:
            try:
                rows.append(json.loads(p.read_text()))
            except (ValueError, OSError):
                pass
        return rows
    if method == "enable":
        control.enable(params["client"], params.get("acknowledged"))
        return {"ok": True}
    if method == "stop":
        return control.stop("界面停车")
    if method == "manual":
        control.manual(params["action"], params["client"], params.get("value"))
        return {"ok": True}
    if method == "job":
        kind = params["kind"]
        data = params.get("data", {})
        if kind == "session" and not isinstance(data.get("use_odometry", True), bool):
            raise ValueError("里程计模式必须为布尔值")
        return control.start_job(kind, data, params["client"])
    raise ValueError("未知操作")


def main():
    wire = sys.stdout
    sys.stdout = sys.stderr
    from car_console.control import Control
    from car_console.storage import clean

    root = Path(os.environ["CAR_ROOT"])
    control = Control(root, root.parents[1] / "runtime/car/desktop-console")
    stopped = threading.Event()
    output_lock = threading.Lock()

    def send(payload):
        with output_lock:
            wire.write(
                json.dumps(clean(payload), ensure_ascii=False, allow_nan=False) + "\n"
            )
            wire.flush()

    def respond(request):
        identity = request.get("id")
        try:
            send(
                dict(
                    id=identity,
                    result=dispatch(
                        control, request.get("method"), request.get("params", {})
                    ),
                )
            )
        except Exception as error:
            send(dict(id=identity, error=str(error)))

    def states():
        meta = {}
        last_meta = 0.0
        while not stopped.is_set():
            try:
                if time.monotonic() - last_meta > 5:
                    meta = metadata(control)
                    last_meta = time.monotonic()
                send(
                    dict(
                        type="state",
                        data={**control.status(), "meta": meta, "demo": False},
                    )
                )
            except Exception as error:
                try:
                    send(dict(type="error", error=str(error)))
                except (BrokenPipeError, OSError):
                    stopped.set()
                    break
            stopped.wait(0.2)

    def signal_stop(*_):
        stopped.set()

    signal.signal(signal.SIGTERM, signal_stop)
    signal.signal(signal.SIGINT, signal_stop)
    stream = threading.Thread(target=states, daemon=True)
    stream.start()
    pool = concurrent.futures.ThreadPoolExecutor(max_workers=4)
    try:
        for line in sys.stdin:
            if stopped.is_set():
                break
            if len(line) > 65536:
                raise ValueError("请求过大")
            try:
                request = json.loads(line)
                if request.get("method") == "heartbeat":
                    respond(request)
                else:
                    pool.submit(respond, request)
            except ValueError as error:
                send(dict(error=str(error)))
    finally:
        stopped.set()
        control.closing.set()
        if control.owner or control.bridge.manual_active:
            control.stop("SSH连接已关闭")
        pool.shutdown(wait=True)
        control.close()
        stream.join(timeout=2)


if __name__ == "__main__":
    main()
