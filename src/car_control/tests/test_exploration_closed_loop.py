"""Actual Cartographer/Nav2/upstream explore_lite in isolated DDS96.

Virtual lidar and omnidirectional base only: no serial device or physical robot.
Run in a Foxy environment with the adapted explore_lite and car_control overlays.
The six-by-five-metre world has an occluding partition and a 0.75m doorway.
"""

import os

os.environ["ROS_DOMAIN_ID"] = "96"
os.environ["ROS_LOCALHOST_ONLY"] = "1"
import json
import math
import shutil
import signal
import subprocess
import tempfile
import threading
import time
from pathlib import Path

origin = Path(os.environ["CAR_ROOT"])
temporary = tempfile.TemporaryDirectory(prefix="car_virtual_exploration_")
root = Path(temporary.name)
shutil.copytree(origin / "config", root / "config")
shutil.copytree(origin / "launch", root / "launch")
os.environ["CAR_ROOT"] = str(root)
os.environ["CAR_LOG_DIR"] = str(root / "logs")
os.environ["CYCLONEDDS_URI"] = "file://" + str(root / "config/cyclonedds.xml")

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped, Twist
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import OccupancyGrid, Odometry
from rcl_interfaces.srv import GetParameters
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster
from car_control.command_router import CommandRouter
from car_control.common import SENSOR

rclpy.init()


class VirtualBase(Node):
    def __init__(self):
        super().__init__("car_base")
        self.declare_parameter("motion_enabled", True)
        self.x = self.y = self.w = 0.0
        self.command = Twist()
        self.command_at = 0.0
        self.last = time.monotonic()
        self.scan_at = self.lease_at = 0.0
        self.ui_lease = False
        self.output = []
        self.trace = []
        self.supervisor = {}
        self.backend = {}
        self.gate = {}
        self.mapping = {}
        self.maps = []
        self.odom_pub = self.create_publisher(Odometry, "/odom", 10)
        self.scan_pub = self.create_publisher(LaserScan, "/scan", SENSOR)
        self.base_pub = self.create_publisher(String, "/car/base_status", 10)
        self.ui_pub = self.create_publisher(String, "/car/exploration_lease", 10)
        self.create_subscription(Twist, "/car/base_cmd", self.receive_command, 10)
        for attribute, topic in [
            ("supervisor", "/car/exploration_status"),
            ("backend", "/explore/status"),
            ("gate", "/car/control_status"),
            ("mapping", "/car/mapping_status"),
        ]:
            self.create_subscription(
                String,
                topic,
                lambda m, key=attribute: setattr(self, key, json.loads(m.data)),
                10,
            )
        self.create_subscription(OccupancyGrid, "/map", self.receive_map, 10)
        self.tf = TransformBroadcaster(self)
        self.static = StaticTransformBroadcaster(self)
        transforms = []
        for parent, child in [("base_link", "base_footprint"), ("base_link", "laser")]:
            t = TransformStamped()
            t.header.frame_id, t.child_frame_id = parent, child
            t.transform.rotation.w = 1.0
            transforms.append(t)
        self.static.sendTransform(transforms)
        self.create_timer(0.02, self.tick)

    def receive_command(self, command):
        self.command = command
        self.command_at = time.monotonic()
        self.output.append(
            [self.command_at, command.linear.x, command.linear.y, command.angular.z]
        )

    def receive_map(self, m):
        self.maps.append(
            dict(
                time=time.monotonic(),
                width=m.info.width,
                height=m.info.height,
                known=sum(v >= 0 for v in m.data),
            )
        )

    def ray(self, angle):
        dx, dy = math.cos(angle), math.sin(angle)
        hits = []
        for lo_x, lo_y, hi_x, hi_y in [
            (-2.0, -2.5, 4.0, 2.5),
            (0.8, -2.5, 0.9, -0.375),
            (0.8, 0.375, 0.9, 2.5),
            (2.0, -1.7, 2.3, -1.3),
        ]:
            for x in (lo_x, hi_x):
                if abs(dx) > 1e-8:
                    distance = (x - self.x) / dx
                    y = self.y + distance * dy
                    if distance > 0.01 and lo_y <= y <= hi_y:
                        hits.append(distance)
            for y in (lo_y, hi_y):
                if abs(dy) > 1e-8:
                    distance = (y - self.y) / dy
                    x = self.x + distance * dx
                    if distance > 0.01 and lo_x <= x <= hi_x:
                        hits.append(distance)
        return min(hits) if hits else 8.0

    def tick(self):
        now = time.monotonic()
        dt = min(now - self.last, 0.05)
        self.last = now
        command = self.command if now - self.command_at < 0.3 else Twist()
        vx, vy, wz = command.linear.x, command.linear.y, command.angular.z
        c, s = math.cos(self.w), math.sin(self.w)
        self.x += (vx * c - vy * s) * dt
        self.y += (vx * s + vy * c) * dt
        self.w += wz * dt
        self.trace.append([now, self.x, self.y, self.w, vx, vy, wz])
        stamp = self.get_clock().now().to_msg()
        transform = TransformStamped()
        transform.header.stamp = stamp
        transform.header.frame_id = "odom"
        transform.child_frame_id = "base_link"
        transform.transform.translation.x, transform.transform.translation.y = (
            self.x,
            self.y,
        )
        transform.transform.rotation.z = math.sin(self.w / 2)
        transform.transform.rotation.w = math.cos(self.w / 2)
        self.tf.sendTransform(transform)
        odom = Odometry()
        odom.header = transform.header
        odom.child_frame_id = "base_link"
        odom.pose.pose.position.x, odom.pose.pose.position.y = self.x, self.y
        odom.pose.pose.orientation = transform.transform.rotation
        odom.twist.twist = command
        self.odom_pub.publish(odom)
        if now - self.scan_at > 0.08:
            self.scan_at = now
            scan = LaserScan()
            scan.header.stamp, scan.header.frame_id = stamp, "laser"
            scan.range_min, scan.range_max = 0.10, 8.0
            scan.angle_min, scan.angle_increment = -math.pi, math.pi / 180
            scan.angle_max = math.pi - scan.angle_increment
            scan.scan_time = 0.08
            scan.ranges = [
                float(self.ray(self.w + scan.angle_min + i * scan.angle_increment))
                for i in range(360)
            ]
            self.scan_pub.publish(scan)
            self.base_pub.publish(String(data="virtual base feedback fault=none"))
        if self.ui_lease and now - self.lease_at > 0.1:
            self.lease_at = now
            self.ui_pub.publish(String(data="explore"))


base = VirtualBase()
gate = CommandRouter()
executor = SingleThreadedExecutor()
executor.add_node(base)
executor.add_node(gate)
worker = threading.Thread(target=executor.spin, daemon=True)
worker.start()
out = origin / "evidence/exploration"
out.mkdir(parents=True, exist_ok=True)
log = open(out / "closed_loop.log", "w")
proc = subprocess.Popen(
    ["ros2", "launch", str(root / "launch/exploration.launch.py")],
    stdout=log,
    stderr=subprocess.STDOUT,
    start_new_session=True,
)
started = time.monotonic()
report = dict(
    domain=96,
    physical_hardware=False,
    world="6x5m room, occluding partition, 0.75m doorway",
    stacks=[
        "Cartographer",
        "Nav2",
        "upstream explore_lite",
        "ExplorationSupervisor",
        "CommandRouter",
    ],
)


def until(predicate, seconds, message):
    deadline = min(started + 180, time.monotonic() + seconds)
    while time.monotonic() < deadline:
        if predicate():
            return
        if proc.poll() is not None:
            raise RuntimeError("Exploration launch exited: " + str(proc.returncode))
        time.sleep(0.05)
    raise RuntimeError(
        message
        + ": "
        + json.dumps(
            dict(
                supervisor=base.supervisor,
                backend=base.backend,
                mapping=base.mapping,
                gate=base.gate,
            )
        )
    )


def service(kind, name, request):
    client = base.create_client(kind, name)
    try:
        assert client.wait_for_service(timeout_sec=4), name
        future = client.call_async(request)
        until(future.done, 5, name + " timed out")
        return future.result()
    finally:
        base.destroy_client(client)


def trigger(verb):
    result = service(Trigger, "/car/exploration_" + verb, Trigger.Request())
    assert result.success, result.message


def stationary_interval():
    time.sleep(0.4)
    begin = time.monotonic()
    initial = (base.x, base.y, base.w)
    time.sleep(1.0)
    assert math.hypot(base.x - initial[0], base.y - initial[1]) < 0.003
    assert abs(base.w - initial[2]) < 0.003
    samples = [v for v in base.output if v[0] >= begin]
    assert samples and all(max(abs(x) for x in row[1:]) < 1e-9 for row in samples)
    return len(samples)


try:
    until(
        lambda: (
            base.mapping.get("state") == "tracking"
            and base.maps
            and base.supervisor.get("state") == "idle"
            and base.backend.get("state") in ("idle", "paused")
        ),
        45,
        "Stack did not reach idle with live Cartographer map",
    )
    for name in ["planner_server", "controller_server", "bt_navigator"]:
        until(
            lambda name=name: (
                service(
                    GetState, "/" + name + "/get_state", GetState.Request()
                ).current_state.id
                == 3
            ),
            15,
            name + " failed lifecycle activation",
        )
    assert not base.get_publishers_info_by_topic("/amcl_pose"), (
        "AMCL unexpectedly present"
    )
    report["startup_zero_samples"] = stationary_interval()
    report["default_idle_without_motion"] = True
    first_known = base.maps[-1]["known"]
    base.ui_lease = True
    time.sleep(0.3)
    trigger("start")
    until(
        lambda: base.supervisor.get("state") == "running", 10, "Explicit start failed"
    )
    until(
        lambda: base.backend.get("frontier_count", 0) > 0 and base.backend.get("goal"),
        15,
        "No upstream exploration target observed",
    )
    report["first_goal"] = base.backend.copy()
    until(
        lambda: math.hypot(base.x, base.y) > 0.18,
        40,
        "Explorer did not move virtual base",
    )
    report["first_displacement"] = math.hypot(base.x, base.y)
    until(
        lambda: base.x > 1.1 or base.backend.get("visited_count", 0) >= 2,
        100,
        "Explorer did not sustain progress into the second room",
    )
    report["sustained_pose"] = [base.x, base.y, base.w]
    report["upstream_goals_reached"] = base.backend.get("visited_count", 0)
    trigger("pause")
    until(
        lambda: (
            base.supervisor.get("state") == "paused"
            and base.gate.get("mode") == "disarmed"
        ),
        3,
        "Pause failed to disarm",
    )
    report["pause_zero_samples"] = stationary_interval()
    assert base.supervisor["state"] == "paused"
    report["lease_does_not_resume_after_pause"] = True
    resume_at = (base.x, base.y)
    trigger("start")
    until(
        lambda: base.supervisor.get("state") == "running", 10, "Explicit restart failed"
    )
    until(
        lambda: math.hypot(base.x - resume_at[0], base.y - resume_at[1]) > 0.07,
        30,
        "Explicit restart did not move",
    )
    report["explicit_restart_moves"] = True
    base.ui_lease = False
    until(
        lambda: (
            base.supervisor.get("state") == "paused"
            and base.gate.get("mode") == "disarmed"
        ),
        3,
        "Lease loss did not latch pause and disarm",
    )
    report["lease_loss_reason"] = base.supervisor.get("message")
    report["lease_loss_zero_samples"] = stationary_interval()
    base.ui_lease = True
    report["lease_recovery_zero_samples"] = stationary_interval()
    assert base.supervisor["state"] == "paused" and base.gate["mode"] == "disarmed"
    report["lease_recovery_does_not_rearm"] = True
    request = GetParameters.Request()
    request.names = ["FollowPath.critics"]
    critics = (
        service(GetParameters, "/controller_server/get_parameters", request)
        .values[0]
        .string_array_value
    )
    assert "ObstacleFootprint" in critics and "BaseObstacle" in critics
    report["native_footprint_checks_enabled"] = True
    report["first_known_cells"] = first_known
    report["maximum_known_cells"] = max(m["known"] for m in base.maps)
    report["map_expanded"] = report["maximum_known_cells"] > first_known
    report["max_frontier_count"] = max(
        [
            report["first_goal"].get("frontier_count", 0),
            base.backend.get("frontier_count", 0),
        ]
    )
    trigger("stop")
    report["passed"] = True
except Exception as error:
    report["passed"] = False
    report["error"] = str(error)
finally:
    base.ui_lease = False
    gate.off("isolated exploration test ended")
    try:
        os.killpg(proc.pid, signal.SIGINT)
        proc.wait(timeout=8)
    except subprocess.TimeoutExpired:
        os.killpg(proc.pid, signal.SIGKILL)
        proc.wait()
    except ProcessLookupError:
        pass
    report["elapsed"] = time.monotonic() - started
    report["final_supervisor"] = base.supervisor
    report["final_backend"] = base.backend
    (out / "closed_loop_result.json").write_text(
        json.dumps(report, ensure_ascii=False, indent=2)
    )
    (out / "virtual_motion.json").write_text(
        json.dumps(dict(trace=base.trace, output=base.output, maps=base.maps))
    )
    print(json.dumps(report, ensure_ascii=False, indent=2), flush=True)
    executor.shutdown()
    worker.join(timeout=3)
    for node in [gate, base]:
        node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
    log.close()
    temporary.cleanup()
assert report["passed"], report
