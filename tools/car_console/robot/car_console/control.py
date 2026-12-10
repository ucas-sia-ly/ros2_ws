"""Single job ownership and fail-closed browser leases."""

import json
import math
import os
import re
import subprocess
import threading
import time
import uuid
from pathlib import Path
from .storage import MapStore, NAME, clean, finite_pose, sessions, tail

CLIENT = re.compile(r"^[A-Za-z0-9_-]{16,80}$")


def navigation_summary(record):
    """Keep final navigation evidence even when Nav2 aborts the task."""
    summary = {k: v for k, v in record.items() if k not in ("samples", "plan")}
    if record.get("result") == "STOPPED":
        errors = [str(record.get("error", ""))]
        errors += [
            str(row.get("message", ""))
            for row in record.get("nav2_errors", [])
            if isinstance(row, dict)
        ]
        if any("Failed to make progress" in error for error in errors):
            summary["message"] = "未取得足够位置进展，导航已中止；当前任务未成功"
        else:
            summary["message"] = "导航已中止，当前任务未成功：" + (
                record.get("error") or "导航停止"
            )
    return clean(summary)


def navigation_failure(summary):
    details = [summary["message"]]
    distance = summary.get("remaining_distance")
    angle = summary.get("remaining_yaw_error")
    if (
        isinstance(distance, (int, float))
        and not isinstance(distance, bool)
        and math.isfinite(distance)
        and distance >= 0
    ):
        details.append("剩余位置 %.3f 米" % distance)
    if (
        isinstance(angle, (int, float))
        and not isinstance(angle, bool)
        and math.isfinite(angle)
    ):
        details.append("朝向差 %.1f°" % math.degrees(abs(angle)))
    return "；".join(details)


class Control:
    def __init__(self, robot_root, data_root, demo=False):
        self.root = Path(robot_root).resolve()
        self.data = Path(data_root).resolve()
        self.data.mkdir(parents=True, exist_ok=True)
        self.session_logs = Path(
            os.environ.get(
                "CAR_LOG_DIR", str(self.root.parents[1] / "runtime/car/logs")
            )
        )
        self.demo = demo
        self.maps = MapStore(self.root / "maps")
        self.lock = threading.RLock()
        self.transition = threading.Lock()
        self.abort = threading.Event()
        self.closing = threading.Event()
        self.clients = {}
        self.owner = None
        self.stop_generation = 0
        self.stops_pending = 0
        self.job_owner = None
        self.job = None
        self.worker = None
        self.last_stop = None
        self.events = []
        self.runtime = None
        self.footprint = [[-0.28, -0.2], [-0.28, 0.2], [0.3, 0.2], [0.3, -0.2]]
        if not demo:
            from car_control.collision import load_collision_settings, footprint_polygon

            self.footprint = footprint_polygon(load_collision_settings(self.root))
        if demo:
            from .demo import Demo

            self.runtime = Demo()
        else:
            from .ros_bridge import RosRuntime

            self.runtime = RosRuntime(self)
        self.bridge = self.runtime.bridge
        self.watch = threading.Thread(target=self.watchdog, daemon=True)
        self.watch.start()

    def note(self, message):
        row = dict(time=time.time(), message=str(message))
        with self.lock:
            self.events.append(row)
            self.events = self.events[-100:]
        with open(self.data / "events.jsonl", "a") as f:
            f.write(json.dumps(row, ensure_ascii=False) + "\n")

    def heartbeat(self, owner):
        if not isinstance(owner, str) or not CLIENT.fullmatch(owner):
            raise ValueError("浏览器会话无效，请刷新页面")
        with self.lock:
            now = time.monotonic()
            self.clients = {k: v for k, v in self.clients.items() if now - v < 15}
            if len(self.clients) > 100:
                raise ValueError("浏览器会话过多")
            self.clients[owner] = now

    def require_owner(self, owner):
        if self.closing.is_set():
            raise RuntimeError("控制台正在退出")
        with self.lock:
            if (
                not owner
                or owner != self.owner
                or time.monotonic() - self.clients.get(owner, 0) > 2.0
            ):
                raise RuntimeError("浏览器控制租约已过期，请重新启用运动")

    def enable(self, owner, acknowledged):
        if self.closing.is_set():
            raise RuntimeError("控制台正在退出")
        if acknowledged is not True:
            raise ValueError("请先确认现场可立即停车")
        with self.lock:
            generation = self.stop_generation
            if self.stops_pending:
                raise RuntimeError("正在停车，请停车完成后重新启用运动")
        with self.transition:
            with self.lock:
                if generation != self.stop_generation or self.stops_pending:
                    raise RuntimeError("停车已取消本次启用，请重新启用运动")
                if self.job and self.job["running"]:
                    raise RuntimeError("任务进行中")
                if self.owner and self.owner != owner:
                    raise RuntimeError("另一浏览器正在控制小车")
                if time.monotonic() - self.clients.get(owner, 0) > 2:
                    raise RuntimeError("浏览器心跳未建立")
            s = self.bridge.snapshot()
            if not all(s["sensors"][k]["healthy"] for k in ("scan", "odom")):
                raise RuntimeError("雷达和底盘反馈连续后才能允许运动")
            fault = s["base"].partition(" fault=")[2]
            if fault and fault != "none":
                raise RuntimeError("底盘反馈故障已锁定")
            if s["gate"].get("mode") != "disarmed":
                raise RuntimeError("门控并非已解除状态，请先停车")
            self.bridge.set_motion(True)
            with self.lock:
                stale = (
                    generation != self.stop_generation or self.stops_pending
                    or self.closing.is_set()
                    or time.monotonic() - self.clients.get(owner, 0) > 2
                )
                if stale:
                    self.owner = None
                    self.abort.set()
                else:
                    self.owner = owner
                    self.abort.clear()
            if stale:
                self.bridge.stop()
                raise RuntimeError("启用请求已过期，请在停车后重新启用运动")
            self.note("用户显式允许运动")

    def stop(self, reason="用户停车"):
        self.abort.set()
        with self.lock:
            self.stop_generation += 1
            self.stops_pending += 1
            self.owner = None
        with self.transition:
            try:
                errors = self.bridge.stop()
                self.last_stop = dict(reason=reason, errors=errors, time=time.time())
                self.note(
                    reason
                    + ("；" + "；".join(errors) if errors else "：底盘禁止运动，门控解除")
                )
                return self.last_stop
            finally:
                with self.lock:
                    self.owner = None
                    self.abort.set()
                    self.stops_pending -= 1

    def watchdog(self):
        while not self.closing.wait(0.1):
            with self.lock:
                expired = (
                    self.owner
                    and time.monotonic() - self.clients.get(self.owner, 0) > 2.0
                )
            if expired:
                try:
                    self.stop("浏览器失联，控制租约过期")
                except Exception as e:
                    self.note("停车请求异常：" + str(e))

    def session_state(self):
        if self.demo:
            return {
                k: dict(running=v, command=[k, "demo_room"] if k == "nav" else [k])
                for k, v in self.runtime.active.items()
            }
        return sessions(self.session_logs)

    def active_map(self):
        row = self.session_state()["nav"]
        if row["running"] and len(row["command"]) > 1:
            return Path(row["command"][1]).stem
        return None

    def map_list(self):
        return [self.runtime.map_info] if self.demo else self.maps.list()

    def map_asset(self, name):
        if name == "live":
            if not self.bridge.image or not self.bridge.map_info:
                raise ValueError("尚未收到实时地图")
            return self.bridge.map_info, self.bridge.image
        if self.demo:
            if name != "demo_room":
                raise ValueError("演示地图不存在")
            return self.runtime.map_info, self.runtime.image
        return self.maps.assets(name)

    def status(self):
        s = self.bridge.snapshot()
        with self.lock:
            job = dict(self.job) if self.job else None
            owner = self.owner
            events = self.events[-15:]
        s.update(
            demo=self.demo,
            robot="190754118",
            version="1.0.0",
            sessions=self.session_state(),
            active_map=self.active_map(),
            job=job,
            control_owner=owner,
            events=events,
            last_stop=self.last_stop,
            footprint=self.footprint,
        )
        return clean(s)

    def exploration(self, action, owner):
        if action not in ("start", "pause", "stop"):
            raise ValueError("未知探索操作")
        if not self.session_state().get("explore", {}).get("running"):
            raise RuntimeError("请先启动自主探索建图会话")
        if action != "start":
            self.stop("暂停探索" if action == "pause" else "停止探索")
            return self.bridge.exploration(action)
        with self.transition:
            self.require_owner(owner)
            if self.bridge.manual_active:
                raise RuntimeError("请先松开手动控制")
            state = self.bridge.snapshot()
            if not state.get("exploration_ready"):
                reasons = (
                    state.get("exploration", {}).get("blockers")
                    or state.get("blockers")
                    or ["等待探索节点就绪"]
                )
                raise RuntimeError("；".join(reasons))
            try:
                result = self.bridge.exploration("start")
                # stop() revokes ownership before waiting on transition, so a
                # late start response cannot grant an independent motion lease.
                self.require_owner(owner)
            except Exception:
                self.bridge.stop()
                raise
            return result

    def session(self, action, name, map_name=None, use_odometry=True, state_name=None):
        if name not in (
            "hardware",
            "map",
            "nav",
            "explore",
            "record",
        ) or action not in (
            "start",
            "stop",
        ):
            raise ValueError("未知会话")
        if name == "explore":
            use_odometry = True
        if self.demo:
            if name == "record":
                self.runtime.active[name] = action == "start"
                return dict(message="演示录制状态已更新", demo=True)
            if (
                action == "start"
                and name == "nav"
                and (
                    map_name != "demo_room"
                    or self.runtime.active["map"]
                    or self.runtime.active["explore"]
                )
            ):
                raise RuntimeError("请选择演示地图，并先结束建图")
            if action == "start" and name in ("map", "explore"):
                if (
                    self.runtime.active["nav"]
                    or self.runtime.active["explore" if name == "map" else "map"]
                ):
                    raise RuntimeError("请先结束已有建图或导航会话")
            if action == "stop":
                self.stop("停止演示会话")
                if name == "hardware":
                    self.runtime.active.update(nav=False, map=False, explore=False)
            self.runtime.active[name] = action == "start"
            if name in ("map", "nav", "explore") and action == "start":
                self.runtime.active["hardware"] = True
            return dict(message="演示会话已更新", demo=True)

        def run(verb, target, args=()):
            command = [
                "python3",
                str(self.root / "scripts/session.py"),
                verb,
                target,
            ] + list(args)
            r = subprocess.run(
                command,
                cwd=str(self.root),
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
                timeout=12,
            )
            if r.returncode:
                raise RuntimeError(r.stdout[-1800:])
            if verb == "start":
                time.sleep(0.8)
                if not sessions(self.session_logs)[target]["running"]:
                    raise RuntimeError(
                        "启动失败："
                        + tail(self.session_logs / ("session_" + target + ".log"), 1800)
                    )
            return r.stdout.strip()

        state = self.session_state()
        if name == "record":
            if (
                action == "start"
                and not self.bridge.snapshot()["sensors"]["scan"]["healthy"]
            ):
                raise RuntimeError("雷达没有数据，请先启动硬件")
            return dict(message=run(action, name))
        if action == "stop":
            self.stop("停止" + name + "会话")
            if name == "hardware":
                for other in ("nav", "map", "explore", "record"):
                    if state.get(other, {}).get("running"):
                        run("stop", other)
            return dict(message=run("stop", name))
        if name == "nav":
            self.maps.resolve(map_name)
            if state["map"]["running"] or state.get("explore", {}).get("running"):
                raise RuntimeError("请先保存并结束建图，再启动定位导航")
            if state["nav"]["running"]:
                if (
                    self.active_map() == map_name
                    and "goal_listener:=false" in state["nav"]["command"]
                ):
                    return dict(message="所选地图的导航会话已在运行")
                self.stop("切换导航地图")
                run("stop", "nav")
        if name in ("map", "explore"):
            if state.get("explore" if name == "map" else "map", {}).get("running"):
                raise RuntimeError("请先结束另一建图模式")
            if state["nav"]["running"]:
                raise RuntimeError("请先结束导航，再开始建图")
            if state.get(name, {}).get("running"):
                return dict(message="建图已在运行")
        if name == "hardware" and state["hardware"]["running"]:
            return dict(message="硬件会话已在运行")
        nodes = set(self.bridge.get_node_names())
        if (
            name == "nav"
            and not state["nav"]["running"]
            and nodes.intersection({"amcl", "bt_navigator"})
        ):
            raise RuntimeError("检测到其他终端的导航进程，请先在原终端停止")
        if (
            name in ("map", "explore")
            and not state.get(name, {}).get("running")
            and "cartographer_node" in nodes
        ):
            raise RuntimeError("检测到其他终端的建图进程，请先在原终端停止")
        resume = None
        if name in ("map", "explore") and state_name:
            resume = self.maps.resolve(state_name).with_suffix(".pbstream")
            if not resume.is_file():
                raise ValueError("这张地图没有 Cartographer 续建状态")
        desired_tf = True if name in ("nav", "explore") else use_odometry
        if state["hardware"]["running"] and self.bridge.odom_tf_enabled() != desired_tf:
            self.stop("切换里程计模式")
            run("stop", "hardware")
            state["hardware"]["running"] = False
        if not state["hardware"]["running"]:
            if "car_base" in self.bridge.get_node_names():
                raise RuntimeError(
                    "检测到前台硬件驱动；请先在原终端 Ctrl+C，再由控制台管理"
                )
            run(
                "start",
                "hardware",
                ["motion_enabled:=false", "odom_tf:=" + str(desired_tf).lower()],
            )
            if name == "hardware":
                return dict(message="硬件已启动，运动输出关闭")
        self.stop("启动" + name + "前禁止运动")
        self.bridge.clear_path()
        return dict(
            message=run(
                "start",
                name,
                [map_name, "goal_listener:=false"]
                if name == "nav"
                else ["use_odometry:=" + str(use_odometry).lower()]
                + (["state:=" + str(resume)] if resume else [])
                if name in ("map", "explore")
                else [],
            )
        )

    def start_job(self, kind, data, owner):
        if self.closing.is_set():
            raise RuntimeError("控制台正在退出")
        if kind not in (
            "plan",
            "navigate",
            "route",
            "session",
            "save",
            "pose",
            "exploration",
        ):
            raise ValueError("未知任务")
        if kind == "save" and getattr(self.bridge, "exploration_active", False):
            phase = self.bridge.snapshot().get("exploration", {}).get("state")
            if phase in ("starting", "running", "planning", "navigating", "stopping"):
                raise RuntimeError("请先暂停探索再保存地图")
            self.stop("保存地图前结束探索运动")
        value = (
            finite_pose(data.get("pose"))
            if kind in ("plan", "navigate", "pose")
            else None
        )
        route = data.get("poses") if kind == "route" else None
        if kind == "route":
            if not isinstance(route, list) or not 1 <= len(route) <= 24:
                raise ValueError("航点数量应为1～24")
            route = [finite_pose(pose) for pose in route]
        if kind in ("plan", "navigate", "pose", "route"):
            if data.get("map") != self.active_map():
                raise RuntimeError(
                    "显示地图与当前导航地图不同，请先启动所选地图的定位导航"
                )
        if kind in ("navigate", "route"):
            self.require_owner(owner)
            if (
                not self.demo
                and "goal_listener:=false" not in self.session_state()["nav"]["command"]
            ):
                raise RuntimeError(
                    "请先停止旧导航，再从本工作台启动定位，避免其他目标监听者同时控制"
                )
        with self.lock:
            if self.job and self.job["running"]:
                raise RuntimeError("已有任务运行，请等待或停车")
            if self.bridge.manual_active:
                raise RuntimeError("请先松开手动控制")
            self.abort.clear()
            self.job_owner = owner
            self.job = dict(
                id=uuid.uuid4().hex,
                kind=kind,
                running=True,
                started=time.time(),
                result=None,
                error=None,
            )
            identity = self.job["id"]

        def work():
            try:
                if kind in ("plan", "navigate"):
                    result = self.runtime.navigate(value, kind == "navigate")
                    # Keep failures as well as successes; status stays bounded.
                    (self.data / (identity + ".json")).write_text(
                        json.dumps(clean(result), ensure_ascii=False, indent=2)
                    )
                    result = navigation_summary(result)
                    if result.get("result") == "STOPPED":
                        with self.lock:
                            self.job["result"] = result
                        raise RuntimeError(navigation_failure(result))
                elif kind == "route":
                    results = []
                    for index, target in enumerate(route):
                        self.require_owner(owner)
                        if self.abort.is_set():
                            raise RuntimeError("任务已停止")
                        with self.lock:
                            self.job.update(current=index + 1, total=len(route))
                        row = self.runtime.navigate(target, True)
                        (
                            self.data / (identity + "_" + str(index) + ".json")
                        ).write_text(
                            json.dumps(clean(row), ensure_ascii=False, indent=2)
                        )
                        row = navigation_summary(row)
                        if row.get("result") == "STOPPED":
                            with self.lock:
                                self.job["result"] = dict(
                                    row,
                                    failed_waypoint=index + 1,
                                    completed_waypoints=len(results),
                                )
                            raise RuntimeError(navigation_failure(row))
                        results.append(row)
                    result = dict(message="航点任务已完成", results=results)
                elif kind == "session":
                    result = self.session(
                        data.get("action"),
                        data.get("name"),
                        data.get("map"),
                        data.get("use_odometry", True),
                        data.get("state"),
                    )
                elif kind == "exploration":
                    result = self.exploration(data.get("action"), owner)
                elif kind == "pose":
                    self.stop("设置初始位置")
                    self.bridge.clear_path()
                    self.bridge.set_pose(value)
                    result = dict(message="初始位置已发送；请核对激光与地图重合")
                else:
                    name = data.get("name")
                    if not isinstance(name, str) or not NAME.fullmatch(name):
                        raise ValueError("地图名仅用字母、数字、下划线和短横线")
                    if not any(
                        self.session_state().get(k, {}).get("running")
                        for k in ("map", "explore")
                    ):
                        raise RuntimeError("只允许保存当前建图会话，请先开始建图")
                    if self.demo:
                        result = dict(message="演示模式未写入地图", demo=True)
                    else:
                        r = subprocess.run(
                            [str(self.root / "car"), "save", name],
                            stdout=subprocess.PIPE,
                            stderr=subprocess.STDOUT,
                            text=True,
                            timeout=25,
                        )
                        if r.returncode:
                            raise RuntimeError(r.stdout[-2000:])
                        state_path = self.root / "maps" / name
                        saved = subprocess.run(
                            [str(self.root / "car"), "save-state", str(state_path)],
                            stdout=subprocess.PIPE,
                            stderr=subprocess.STDOUT,
                            text=True,
                            timeout=65,
                        )
                        if saved.returncode:
                            raise RuntimeError(
                                "栅格已保存，Cartographer 状态保存失败："
                                + saved.stdout[-1600:]
                            )
                        result = dict(message="地图与 Cartographer 状态已保存：" + name)
                with self.lock:
                    self.job["result"] = clean(result)
                self.note(kind + " 完成")
            except Exception as e:
                with self.lock:
                    self.job["error"] = str(e)
                self.note(kind + "：" + str(e))
            finally:
                if kind in ("navigate", "route"):
                    self.stop("导航任务结束")
                with self.lock:
                    self.job["running"] = False
                    self.job["ended"] = time.time()
                    summary = dict(self.job)
                (self.data / (identity + "_job.json")).write_text(
                    json.dumps(clean(summary), ensure_ascii=False, indent=2)
                )

        self.worker = threading.Thread(target=work, daemon=True)
        self.worker.start()
        return {"job_id": identity}

    def manual(self, action, owner, value=None):
        # Serialize arm/disarm with parking so a late arm cannot outlive a stop.
        with self.transition:
            self.require_owner(owner)
            if (self.job and self.job["running"]) or getattr(
                self.bridge, "exploration_active", False
            ):
                raise RuntimeError("任务进行中，不能同时遥控")
            if action == "start":
                self.bridge.manual_begin()
            elif action == "command":
                self.bridge.manual_update(finite_pose(value))
            elif action == "stop":
                self.bridge.disarm()
            else:
                raise ValueError("未知手动操作")

    def logs(self, name):
        if name == "console":
            return tail(self.data / "events.jsonl")
        if name not in ("hardware", "map", "nav", "explore", "record"):
            raise ValueError("未知日志")
        if self.demo:
            return "演示模式：没有启动任何 ROS 或硬件进程。"
        return tail(self.session_logs / ("session_" + name + ".log"))

    def close(self):
        self.closing.set()
        if (
            self.owner
            or self.bridge.manual_active
            or (
                self.job
                and self.job["running"]
                and self.job["kind"] in ("navigate", "route")
            )
        ):
            self.stop("控制台退出")
        self.abort.set()
        if self.worker:
            self.worker.join(timeout=15)
        if self.worker and self.worker.is_alive():
            self.note("任务线程尚未退出；进程退出后租约将中断")
        self.runtime.close()
