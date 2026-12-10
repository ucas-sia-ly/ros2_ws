"""Foxy action client with live-scan path audit; plan-only by default."""

from .paths import project_root, log_directory
from collections import deque
import argparse
import json
import math
import queue
import threading
import time
import rclpy
import yaml
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from rclpy.action import ActionClient
from rclpy.time import Time
from rclpy.utilities import remove_ros_args
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from std_msgs.msg import String
from rcl_interfaces.msg import Log
from std_srvs.srv import Trigger, Empty
from tf2_ros import Buffer, TransformListener
from .common import (
    SENSOR,
    acquire_process_lock,
    angle,
    seconds,
    yaw,
    pose,
    wait,
    require_motion_enabled,
)
from .motion import load_settings
from .collision import load_collision_settings
from .goal_safety import final_pose_clearance


class OwnedActionClient(ActionClient):
    # Foxy calls destroy again from __del__; make ownership explicit/idempotent.
    def destroy(self):
        if getattr(self, "_closed", False):
            return
        super().destroy()
        self._closed = True


class Navigator(Node):
    """导航客户端：检查定位、请求路径、执行目标并保存结果。"""

    def __init__(self, args):
        super().__init__("car_navigator")
        self.args = args
        self.listener_lock = (
            acquire_process_lock("goal_listener") if args.listen else None
        )
        self.last_result = None
        self.nav_errors = deque(maxlen=20)
        self.create_subscription(Log, "/rosout", self.on_nav_log, 10)
        self.status_pub = self.create_publisher(String, "/car/navigation_status", 10)
        self.state = {}
        self.queue = queue.Queue(maxsize=1)
        self.motion = load_settings()
        goal_checker = yaml.safe_load(
            (project_root() / "config/nav2.yaml").read_text()
        )["controller_server"]["ros__parameters"]["goal_checker"]
        self.goal_yaw_tolerance = goal_checker["yaw_goal_tolerance"]
        self.lease_active = False
        self.navigation_timeout = getattr(args, "timeout", 0) or 0
        self.busy = False
        self.tfbuf = Buffer()
        self.tf = TransformListener(self.tfbuf, self)
        self.plan_client = OwnedActionClient(
            self, ComputePathToPose, "/compute_path_to_pose"
        )
        self.nav_client = OwnedActionClient(self, NavigateToPose, "/navigate_to_pose")
        self.arm = self.create_client(Trigger, "/car/arm_nav")
        self.stop = self.create_client(Trigger, "/car/disarm")
        self.lease = self.create_publisher(String, "/car/lease", 1)
        self.create_timer(0.1, self.renew_lease)
        if args.listen:
            self.create_timer(0.5, self.publish_status)
        for key, topic, message_type, qos in [
            ("scan", "/scan", LaserScan, SENSOR),
            ("odom", "/odom", Odometry, SENSOR),
            ("amcl", "/amcl_pose", PoseWithCovarianceStamped, 10),
            ("gate", "/car/control_status", String, 10),
            ("base", "/car/base_status", String, 10),
            ("cmd", "/car/planner_cmd", Twist, 10),
        ]:
            self.create_subscription(
                message_type,
                topic,
                lambda message, key=key: self.recv(key, message),
                qos,
            )
        if args.listen:
            self.create_subscription(PoseStamped, "/car/goal", self.on_goal, 10)

    def on_nav_log(self, message):
        """Keep the controller/BT error behind an otherwise opaque action status."""
        if message.level >= 40 and (  # ROS ERROR severity; Foxy Log.ERROR is bytes.
            message.name in ("controller_server", "bt_navigator", "DWBLocalPlanner")
            or message.name.startswith("dwb")
        ):
            self.nav_errors.append(
                dict(
                    node=message.name, message=message.msg, stamp=seconds(message.stamp)
                )
            )

    def publish_status(self):
        """持续报告监听状态；等待初始定位时也保持接收 RViz 目标。"""
        reason = ""
        state = "processing" if self.busy else "ready"
        if not self.busy:
            try:
                self.health()
            except Exception as error:
                state, reason = "waiting_localization", str(error)
        self.status_pub.publish(
            String(
                data=json.dumps(
                    dict(
                        state=state,
                        mode="execute" if self.args.execute else "plan_only",
                        reason=reason,
                        last_result=self.last_result,
                    )
                )
            )
        )

    def recv(self, key, message):
        self.state[key] = (message, time.monotonic())

    def renew_lease(self):
        # The executor keeps running while the caller waits for action ACKs.
        # Renew only with healthy sensors; the gate independently checks them.
        if self.lease_active:
            try:
                self.health()
            except Exception:
                return
            self.lease.publish(String(data="nav"))

    def on_goal(self, message):
        """接收 RViz 目标：只接受地图坐标系中的新鲜、有限位姿。"""
        try:
            age = self.get_clock().now().nanoseconds * 1e-9 - seconds(
                message.header.stamp
            )
            if self.busy or not self.queue.empty():
                raise RuntimeError("busy; no goal queue")
            if message.header.frame_id != "map" or abs(age) > 2:
                raise RuntimeError("goal frame/stamp invalid")
            goal_pose = message.pose
            orientation = goal_pose.orientation
            if not all(
                math.isfinite(value)
                for value in (
                    goal_pose.position.x,
                    goal_pose.position.y,
                    goal_pose.position.z,
                    orientation.x,
                    orientation.y,
                    orientation.z,
                    orientation.w,
                )
            ):
                raise RuntimeError("non-finite goal pose")
            if (
                abs(
                    orientation.x * orientation.x
                    + orientation.y * orientation.y
                    + orientation.z * orientation.z
                    + orientation.w * orientation.w
                    - 1
                )
                > 0.01
            ):
                raise RuntimeError("goal quaternion invalid")
            goal = [goal_pose.position.x, goal_pose.position.y, yaw(orientation)]
            if not all(math.isfinite(value) for value in goal):
                raise RuntimeError("non-finite goal")
            self.queue.put_nowait(goal)
            self.get_logger().info(
                "已收到地图目标 x=%.3f y=%.3f yaw=%.3f，正在检查定位与路径。"
                % tuple(goal)
            )
        except Exception as e:
            self.get_logger().warn("Goal rejected: " + str(e))

    def current(self):
        transform = self.tfbuf.lookup_transform("map", "base_footprint", Time())
        translation = transform.transform.translation
        if not all(
            math.isfinite(value)
            for value in (
                translation.x,
                translation.y,
                transform.transform.rotation.x,
                transform.transform.rotation.y,
                transform.transform.rotation.z,
                transform.transform.rotation.w,
            )
        ):
            raise RuntimeError("non-finite map transform")
        return [translation.x, translation.y, yaw(transform.transform.rotation)]

    def health(self):
        """验证导航所依赖的雷达、里程计与地图定位。"""
        now = time.monotonic()
        ros_now = self.get_clock().now().nanoseconds * 1e-9
        if "base" in self.state:
            fault = self.state["base"][0].data.partition(" fault=")[2]
            if fault and fault != "none":
                raise RuntimeError(
                    "底盘反馈暂不可用："
                    + fault
                    + "；保持停车，等待反馈恢复后检查原因，再显式启用运动。"
                )
        for key, limit in [("scan", 0.3), ("odom", 0.25)]:
            if key not in self.state or now - self.state[key][1] > limit:
                raise RuntimeError("stale " + key)
            if not -0.1 < ros_now - seconds(self.state[key][0].header.stamp) < 0.5:
                raise RuntimeError("bad stamp " + key)
        scan = self.state["scan"][0]
        if scan.header.frame_id != "laser":
            raise RuntimeError("scan frame invalid")
        valid_ranges = [
            v
            for v in scan.ranges
            if math.isfinite(v) and scan.range_min < v < scan.range_max
        ]
        if len(valid_ranges) < 100:
            raise RuntimeError("not enough scan points")
        try:
            transform = self.tfbuf.lookup_transform("map", "base_footprint", Time())
        except Exception as e:
            raise RuntimeError(
                "缺少 map → base_footprint 定位变换。请先启动 car nav 地图名，再在 RViz2 用 2D Pose Estimate 设置小车当前位置和朝向，核对激光与地图重合。原始原因："
                + str(e)
            ) from None
        if not -0.3 < ros_now - seconds(transform.header.stamp) < 0.7:
            raise RuntimeError("stale map transform")
        if "amcl" not in self.state:
            raise RuntimeError("no localization")
        covariance = self.state["amcl"][0].pose.covariance
        if not all(
            math.isfinite(covariance[index]) and 0 <= covariance[index] < limit
            for index, limit in ((0, 0.25), (7, 0.25), (35, 0.3))
        ):
            raise RuntimeError("AMCL uncertainty")
        return min(valid_ranges)

    def ready(self):
        # Foxy AMCL pose is volatile and may publish only after a filter update.
        refresh = self.create_client(Empty, "/request_nomotion_update")
        if refresh.wait_for_service(timeout_sec=3.0):
            wait(self, refresh.call_async(Empty.Request()), 3.0)
        end = time.monotonic() + 12
        while True:
            try:
                self.health()
                self.tfbuf.lookup_transform(
                    "map", "laser", Time.from_msg(self.state["scan"][0].header.stamp)
                )
                return
            except Exception:
                if time.monotonic() > end:
                    raise
                time.sleep(0.1)

    def base_enabled(self):
        require_motion_enabled(self)

    def request_plan(self, goal):
        """Request a path; execute owns the returned action handle."""
        if not self.plan_client.wait_for_server(timeout_sec=5.0):
            raise RuntimeError("no planning action server")
        request = ComputePathToPose.Goal()
        request.pose = pose(self, *goal)
        request.planner_id = "GridBased"
        plan_handle = wait(self, self.plan_client.send_goal_async(request))
        if not plan_handle.accepted:
            raise RuntimeError("planner rejected goal")
        return plan_handle

    def record_plan(self, plan_handle, goal, record):
        """Validate and record the planner's path before enabling motion."""
        response = wait(self, plan_handle.get_result_async())
        path = response.result.path
        if response.status != 4 or not path.poses:
            raise RuntimeError("no valid path")
        points = [
            [point.pose.position.x, point.pose.position.y] for point in path.poses
        ]
        record["plan"] = points
        if not all(math.isfinite(v) for point in points for v in point):
            raise RuntimeError("non-finite path")
        if math.hypot(points[-1][0] - goal[0], points[-1][1] - goal[1]) > 0.05:
            raise RuntimeError("path misses target")
        length = sum(
            math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(points, points[1:])
        )
        record["length"] = length
        # NavFn checks a goal cell, while the real gate protects the whole body.
        # Refuse a final heading that leaves too little observed body clearance.
        scan = self.state["scan"][0]
        laser = self.tfbuf.lookup_transform(
            "map", scan.header.frame_id, Time.from_msg(scan.header.stamp)
        )
        mount = (
            laser.transform.translation.x,
            laser.transform.translation.y,
            yaw(laser.transform.rotation),
        )
        collision = load_collision_settings()
        clearance = final_pose_clearance(scan, mount, goal, collision["footprint"])
        # One half-diagonal of the configured 5 cm global map cell.
        required = collision["stop_margin"] + math.sqrt(2.0) * 0.05 / 2
        record["goal_clearance"] = clearance if math.isfinite(clearance) else None
        record["required_goal_clearance"] = required
        try:
            extra_collision = json.loads(self.state['gate'][0].data).get('collision_enabled', True)
        except (KeyError, ValueError, TypeError):
            extra_collision = True
        record['extra_collision_enabled'] = extra_collision
        if extra_collision and clearance < required:
            raise RuntimeError(
                "目标位置/朝向离障碍过近：车身净空%.2fm，需至少%.2fm；请把目标移到更开阔位置或调整朝向"
                % (clearance, required)
            )

    def prepare_control(self):
        """Confirm that the chassis, control gate and Nav2 are available."""
        self.base_enabled()
        if not self.arm.wait_for_service(timeout_sec=3.0):
            raise RuntimeError("no gate")
        if not self.nav_client.wait_for_server(timeout_sec=5.0):
            raise RuntimeError("no navigation action")

    def request_navigation(self, goal):
        """Send the execution goal after control has been armed."""
        request = NavigateToPose.Goal()
        request.pose = pose(self, *goal)
        request.behavior_tree = str(project_root() / "config/navigate.xml")
        navigation_handle = wait(self, self.nav_client.send_goal_async(request))
        if not navigation_handle.accepted:
            raise RuntimeError("navigation rejected goal")
        return navigation_handle

    def monitor_navigation(self, navigation_handle, record):
        """Renew control and record progress until the action finishes."""
        future = navigation_handle.get_result_async()
        started = time.monotonic()
        gate_grace = started + 0.8
        while not future.done():
            self.lease.publish(String(data="nav"))
            nearest = self.health()
            if (
                self.navigation_timeout
                and time.monotonic() - started > self.navigation_timeout
            ):
                raise RuntimeError("navigation timeout")
            if (
                "gate" not in self.state
                or time.monotonic() - self.state["gate"][1] > 0.7
            ):
                raise RuntimeError("gate feedback stale")
            gate_status = json.loads(self.state["gate"][0].data)
            if time.monotonic() > gate_grace and gate_status["mode"] != "nav":
                raise RuntimeError("gate stopped: " + gate_status["reason"])
            odom_pose = self.state["odom"][0].pose.pose
            current = self.current()
            planner_command = self.state.get("cmd", (Twist(), 0))[0]
            record["samples"].append(
                dict(
                    elapsed=time.monotonic() - started,
                    pose=current,
                    odom=[
                        odom_pose.position.x,
                        odom_pose.position.y,
                        yaw(odom_pose.orientation),
                    ],
                    nearest=nearest,
                    gate=gate_status,
                    odom_velocity=[
                        self.state["odom"][0].twist.twist.linear.x,
                        self.state["odom"][0].twist.twist.linear.y,
                        self.state["odom"][0].twist.twist.angular.z,
                    ],
                    planner_cmd=[
                        planner_command.linear.x,
                        planner_command.linear.y,
                        planner_command.angular.z,
                    ],
                    base_cmd=gate_status.get("output"),
                )
            )
            time.sleep(0.05)
        return future.result()

    def record_outcome(self, response, goal, record):
        """Verify the action status and final position/heading independently."""
        record["action_status"] = response.status
        if response.status != 4:
            labels = {
                0: "UNKNOWN",
                1: "ACCEPTED",
                2: "EXECUTING",
                3: "CANCELING",
                5: "CANCELED",
                6: "ABORTED",
            }
            details = "; ".join(
                e["node"] + ": " + e["message"] for e in list(self.nav_errors)[-3:]
            )
            raise RuntimeError(
                "Nav2 %s (%d)%s"
                % (
                    labels.get(response.status, "UNKNOWN"),
                    response.status,
                    ": " + details if details else "; see Nav2 controller logs",
                )
            )
        current = self.current()
        record["final"] = current
        error = math.hypot(current[0] - goal[0], current[1] - goal[1])
        record["final_error"] = error
        record["final_yaw_error"] = abs(angle(current[2] - goal[2]))
        if error > 0.08:
            raise RuntimeError("action succeeded but final error >0.08m")
        record["yaw_goal_tolerance"] = self.goal_yaw_tolerance
        if record["final_yaw_error"] > self.goal_yaw_tolerance:
            raise RuntimeError(
                "action succeeded but final yaw error exceeds %.3frad"
                % self.goal_yaw_tolerance
            )

    def execute(self, goal):
        """按校验 → 规划 → 启用 → 执行 → 停车的顺序处理一个目标。"""
        record = dict(
            goal=goal,
            execute=self.args.execute,
            result="NOT_STARTED",
            stage="validation",
            samples=[],
            timestamp=time.time(),
        )
        self.nav_errors.clear()
        navigation_handle = None
        plan_handle = None
        armed = False
        try:
            self.health()
            start = self.current()
            record["start"] = start
            if not all(math.isfinite(v) for v in goal):
                raise RuntimeError("non-finite goal")
            plan_handle = self.request_plan(goal)
            self.record_plan(plan_handle, goal, record)
            if not self.args.execute:
                record["result"] = "PLANNED_OUTPUT_ISOLATED"
                return record
            self.prepare_control()
            record["stage"] = "arming"
            self.lease_active = True
            response = wait(self, self.arm.call_async(Trigger.Request()))
            if not response.success:
                raise RuntimeError("gate refused: " + response.message)
            armed = True
            record["stage"] = "execution"
            self.lease.publish(String(data="nav"))
            navigation_handle = self.request_navigation(goal)
            response = self.monitor_navigation(navigation_handle, record)
            self.record_outcome(response, goal, record)
            record["result"] = "SUCCEEDED"
        except KeyboardInterrupt:
            record["result"] = "STOPPED"
            record["error"] = "interrupted by operator"
            raise
        except Exception as e:
            record["result"] = "STOPPED"
            record["error"] = str(e)
            self.get_logger().error("导航未完成：" + str(e))
        finally:
            record["nav2_errors"] = list(self.nav_errors)
            if record["samples"]:
                last = record["samples"][-1]["pose"]
                record["last_observed_pose"] = last
                record["remaining_distance"] = math.hypot(
                    last[0] - goal[0], last[1] - goal[1]
                )
                record["remaining_yaw_error"] = abs(angle(last[2] - goal[2]))
            self.lease_active = False
            # Stop output before waiting on any remote action cancellation.
            if armed or record["stage"] == "arming":
                try:
                    wait(self, self.stop.call_async(Trigger.Request()), 2.0)
                except Exception:
                    pass
            for action in (navigation_handle, plan_handle):
                if action and action.accepted:
                    try:
                        wait(self, action.cancel_goal_async(), 2.0)
                    except Exception:
                        pass
            path = log_directory() / "navigation"
            path.mkdir(parents=True, exist_ok=True)
            file = path / (
                time.strftime("%Y%m%d_%H%M%S")
                + "_"
                + str(time.time_ns() % 1000000000)
                + ".json"
            )
            file.write_text(json.dumps(record, ensure_ascii=False, indent=2))
            record["log"] = str(file)
        return record


def parse_args(args):
    parser = argparse.ArgumentParser()
    parser.add_argument("--goal", nargs=3, type=float)
    parser.add_argument("--forward", type=float, default=0.2)
    parser.add_argument("--left", type=float, default=0.0)
    parser.add_argument("--execute", action="store_true")
    parser.add_argument("--listen", action="store_true")
    parser.add_argument(
        "--timeout",
        type=float,
        default=None,
        help="navigation seconds; 0 disables session timeout",
    )
    options = parser.parse_args(remove_ros_args()[1:] if args is None else args)
    if options.timeout is not None and (
        not math.isfinite(options.timeout) or options.timeout < 0
    ):
        parser.error("timeout must be finite and >= 0")
    return options


def print_result(result, indent=None):
    summary = {
        key: value for key, value in result.items() if key not in ("samples", "plan")
    }
    print(json.dumps(summary, ensure_ascii=False, indent=indent), flush=True)


def listen_for_goals(navigator):
    options = navigator.args
    print(
        "READY /car/goal; " + ("EXECUTION ENABLED" if options.execute else "PLAN ONLY"),
        flush=True,
    )
    print(
        "先用 2D Pose Estimate 设置实际位置和朝向，再用 2D Goal Pose 选目标；定位未就绪时继续等待。",
        flush=True,
    )
    while rclpy.ok():
        try:
            goal = navigator.queue.get(timeout=0.2)
        except queue.Empty:
            continue
        navigator.busy = True
        result = navigator.execute(goal)
        navigator.busy = False
        navigator.last_result = {k: result.get(k) for k in ("result", "stage", "error")}
        navigator.publish_status()
        print_result(result)
        if result["result"] == "STOPPED":
            if options.execute and result.get("stage") != "validation":
                print(
                    "运动控制已结束："
                    + result.get("error", result["result"])
                    + "；检查现场后需重新运行 follow-goals。",
                    flush=True,
                )
                break
            print(
                "目标未执行："
                + result.get("error", result["result"])
                + "；仍在监听 /car/goal，处理原因后可重新选点。",
                flush=True,
            )


def run_goal(navigator, options):
    current = navigator.current()
    c, s = math.cos(current[2]), math.sin(current[2])
    goal = options.goal or [
        current[0] + options.forward * c - options.left * s,
        current[1] + options.forward * s + options.left * c,
        current[2],
    ]
    result = navigator.execute(goal)
    print_result(result, indent=2)
    if result["result"] == "STOPPED":
        raise SystemExit(2)


def main(args=None):
    options = parse_args(args)
    rclpy.init()
    navigator = Navigator(options)
    executor = SingleThreadedExecutor()
    executor.add_node(navigator)
    worker = threading.Thread(target=executor.spin, daemon=True)
    worker.start()
    try:
        if not options.listen:
            navigator.ready()
        if options.listen:
            listen_for_goals(navigator)
        else:
            run_goal(navigator, options)
    except KeyboardInterrupt:
        pass
    except Exception as e:
        raise SystemExit("导航检查失败：" + str(e)) from None
    finally:
        executor.shutdown()
        worker.join(timeout=2)
        navigator.plan_client.destroy()
        navigator.nav_client.destroy()
        navigator.destroy_node()
        if navigator.listener_lock:
            navigator.listener_lock.close()
        if rclpy.ok():
            rclpy.shutdown()
