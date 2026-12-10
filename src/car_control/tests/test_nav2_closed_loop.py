"""Actual Foxy Nav2 + gate + AMCL, virtual lidar/kinematics, DDS88 localhost.
NO serial devices, physical robot, or ROS domain19 participants are used.
"""

import os

os.environ["ROS_DOMAIN_ID"] = "88"
os.environ["ROS_LOCALHOST_ONLY"] = "1"
import json, math, signal, shutil, subprocess, tempfile, threading, time
import yaml
from pathlib import Path
from types import SimpleNamespace

origin = Path(os.environ["CAR_ROOT"])
temp = tempfile.TemporaryDirectory(prefix="car_virtual_nav_")
root = Path(temp.name)
shutil.copytree(origin / "config", root / "config")
shutil.copytree(origin / "launch", root / "launch")
os.environ["CAR_ROOT"] = str(root)
# 5m room and an off-axis 24cm square obstacle; fixed, known virtual geometry.
size = 100
grid = bytearray([254] * (size * size))
for j in range(size):
    for i in range(size):
        x = -2.5 + (i + 0.5) * 0.05
        y = 2.5 - (j + 0.5) * 0.05
        if abs(x) > 2.40 or abs(y) > 2.40 or (0.68 <= x <= 0.92 and 0.53 <= y <= 0.77):
            grid[j * size + i] = 0
(root / "world.pgm").write_bytes(b"P5\n100 100\n255\n" + grid)
(root / "world.yaml").write_text(
    "image: world.pgm\nresolution: 0.05\norigin: [-2.5, -2.5, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n"
)
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from geometry_msgs.msg import Twist, TransformStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry, OccupancyGrid
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster
from car_control.command_router import CommandRouter
from car_control.navigator import Navigator
from car_control.common import SENSOR

rclpy.init()


class VirtualBase(Node):
    def __init__(self):
        super().__init__("car_base")
        self.declare_parameter("motion_enabled", True)
        self.x = self.y = self.w = 0.0
        self.cmd = Twist()
        self.cmd_time = 0.0
        self.last = time.monotonic()
        self.last_scan = 0.0
        self.gap = False
        self.seq = 0
        # Nominal scans describe the known world. A transient, opt-in in-body
        # return is exercised separately during the first clear-space turn.
        self.inject_self_return = False
        self.control_status = {}
        self.motion_trace = []
        self.output_trace = []
        self.router = None
        self.o = self.create_publisher(Odometry, "/odom", 10)
        self.s = self.create_publisher(LaserScan, "/scan", SENSOR)
        self.initial = self.create_publisher(
            PoseWithCovarianceStamped, "/initialpose", 10
        )
        self.create_subscription(Twist, "/car/base_cmd", self.command, 10)
        self.create_subscription(String, "/car/control_status", self.control, 10)
        self.tf = TransformBroadcaster(self)
        self.static = StaticTransformBroadcaster(self)
        t = TransformStamped()
        t.header.frame_id = "base_footprint"
        t.child_frame_id = "laser"
        t.transform.rotation.w = 1.0
        self.static.sendTransform(t)
        self.create_timer(0.02, self.tick)

    def command(self, m):
        self.cmd = m
        self.cmd_time = time.monotonic()
        self.output_trace.append(
            dict(
                monotonic=self.cmd_time,
                injected=self.inject_self_return,
                output=[m.linear.x, m.linear.y, m.angular.z],
                collision=self.router.collision_reason if self.router else None,
            )
        )

    def control(self, m):
        self.control_status = json.loads(m.data)

    def ray(self, a):
        dx, dy = math.cos(a), math.sin(a)
        hits = []
        for lowx, lowy, highx, highy in [
            (-2.4, -2.4, 2.4, 2.4),
            (0.68, 0.53, 0.92, 0.77),
        ]:
            for x in (lowx, highx):
                if abs(dx) > 1e-8:
                    t = (x - self.x) / dx
                    y = self.y + t * dy
                    if t > 0.01 and lowy <= y <= highy:
                        hits.append(t)
            for y in (lowy, highy):
                if abs(dy) > 1e-8:
                    t = (y - self.y) / dy
                    x = self.x + t * dx
                    if t > 0.01 and lowx <= x <= highx:
                        hits.append(t)
        return min(hits) if hits else 8.0

    def tick(self):
        now = time.monotonic()
        dt = min(0.05, now - self.last)
        self.last = now
        v = self.cmd if now - self.cmd_time < 0.3 else Twist()
        self.motion_trace.append(
            dict(
                monotonic=now,
                injected=self.inject_self_return,
                output=[v.linear.x, v.linear.y, v.angular.z],
                collision=self.control_status.get("collision"),
            )
        )
        c, s = math.cos(self.w), math.sin(self.w)
        self.x += (v.linear.x * c - v.linear.y * s) * dt
        self.y += (v.linear.x * s + v.linear.y * c) * dt
        self.w += v.angular.z * dt
        stamp = self.get_clock().now().to_msg()
        t = TransformStamped()
        t.header.stamp = stamp
        t.header.frame_id = "odom"
        t.child_frame_id = "base_footprint"
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.rotation.z = math.sin(self.w / 2)
        t.transform.rotation.w = math.cos(self.w / 2)
        self.tf.sendTransform(t)
        o = Odometry()
        o.header.stamp = stamp
        o.header.frame_id = "odom"
        o.child_frame_id = "base_footprint"
        o.pose.pose.position.x = self.x
        o.pose.pose.position.y = self.y
        o.pose.pose.orientation = t.transform.rotation
        o.twist.twist = v
        self.o.publish(o)
        if not self.gap and now - self.last_scan > 0.08:
            self.last_scan = now
            self.seq += 1
            m = LaserScan()
            m.header.stamp = stamp
            m.header.frame_id = "laser"
            m.range_min = 0.1
            m.range_max = 8.0
            m.angle_min = -math.pi
            m.angle_increment = math.pi / 180
            m.angle_max = math.pi - m.angle_increment
            m.scan_time = 0.08
            rr = [
                float(self.ray(self.w + m.angle_min + i * m.angle_increment))
                for i in range(360)
            ]
            if self.inject_self_return and self.seq % 4 == 0:
                rr[299] = 0.151  # An uncalibrated in-body return must stop rotation.
            m.ranges = rr
            self.s.publish(m)

    def pose(self):
        m = PoseWithCovarianceStamped()
        m.header.frame_id = "map"
        m.header.stamp = self.get_clock().now().to_msg()
        m.pose.pose.orientation.w = 1.0
        for i in (0, 7, 35):
            m.pose.covariance[i] = 0.003
        self.initial.publish(m)


b = VirtualBase()
costmap_resolutions = []
b.create_subscription(
    OccupancyGrid,
    "/local_costmap/costmap",
    lambda m: costmap_resolutions.append(m.info.resolution),
    10,
)
localization_reports = []
b.create_subscription(
    String,
    "/car/localization_status",
    lambda m: localization_reports.append(json.loads(m.data)),
    10,
)
listener_reports = []
b.create_subscription(
    String,
    "/car/navigation_status",
    lambda m: listener_reports.append(json.loads(m.data)),
    10,
)
g = CommandRouter()
b.router = g
n = Navigator(SimpleNamespace(execute=True, listen=False))
e = SingleThreadedExecutor()
for node in (b, g, n):
    e.add_node(node)
worker = threading.Thread(target=e.spin, daemon=True)
worker.start()
out = origin / "evidence/nav2"
log = open(out / "virtual_nav2.log", "w")
proc = subprocess.Popen(
    [
        "ros2",
        "launch",
        str(root / "launch/navigation.launch.py"),
        "map:=" + str(root / "world.yaml"),
    ],
    stdout=log,
    stderr=subprocess.STDOUT,
    env=dict(os.environ),
    start_new_session=True,
)
tight_turn_stress = os.environ.get("CAR_NAV2_TIGHT_TURN") == "true"
# A nominal full turn needs room for the padded footprint, accepted position
# error and a costmap cell diagonal. Keep the old marginal goal as a stress case.
turn_goal = [1.10, 0.05 if tight_turn_stress else -0.15, -2.85]
if not tight_turn_stress:
    from car_control.collision import load_collision_settings

    collision = load_collision_settings()
    footprint = collision["footprint"]
    padding = collision["stop_margin"]
    rotation_radius = math.hypot(
        max(footprint["front"], footprint["rear"]) + padding,
        footprint["half_width"] + padding,
    )
    nearest_obstacle_corner = (0.92, 0.53)
    required_clearance = rotation_radius + 0.08 + math.sqrt(2) * 0.025
    assert (
        math.hypot(
            turn_goal[0] - nearest_obstacle_corner[0],
            turn_goal[1] - nearest_obstacle_corner[1],
        )
        > required_clearance
    ), "Full-turn fixture has insufficient error clearance"
yaw_tolerance = yaml.safe_load((root / "config/nav2.yaml").read_text())["controller_server"]["ros__parameters"]["goal_checker"]["yaw_goal_tolerance"]
report = {
    "yaw_tolerance": yaw_tolerance,
    "domain": 88,
    "physical_hardware": False,
    "results": [],
    "tight_turn_stress": tight_turn_stress,
}
full = []
fault_window = {}
fault_worker = None


def transient_inside_body_return():
    # Wait for real gate output before the fault, rather than injecting during
    # the arm-settling window. The first goal turns near the empty room center,
    # so removing the return also clears the release hysteresis margin.
    deadline = time.monotonic() + 10.0
    while time.monotonic() < deadline and rclpy.ok():
        if abs(b.cmd.angular.z) > 0.01:
            fault_window["started"] = time.monotonic()
            b.inject_self_return = True
            time.sleep(1.0)
            b.inject_self_return = False
            fault_window["removed"] = time.monotonic()
            return
        time.sleep(0.01)
    fault_window["error"] = "No rotation output before transient fault deadline"


try:
    time.sleep(3)
    for _ in range(3):
        b.pose()
        time.sleep(0.5)
    n.ready()
    costmap_deadline = time.monotonic() + 3
    while not costmap_resolutions and time.monotonic() < costmap_deadline:
        time.sleep(0.05)
    assert (
        costmap_resolutions and abs(costmap_resolutions[-1] - 0.025) < 1e-6
    ), "Local costmap did not apply 2.5cm resolution"
    report["local_costmap_resolution"] = costmap_resolutions[-1]
    for label, goal in [
        # Reproduce the reported ~4.15cm gap with a 95 degree final heading.
        ("near_cell_95deg", [0.0295, 0.0292, 1.66]),
        ("forward_over_old_limit", [1.20, 0.0, 0.0]),
        ("lateral", [1.20, 0.15, 0.0]),
        ("translate_turn", [1.10, 0.05, 0.20]),
        ("large_final_turn", turn_goal),
    ]:
        print(
            "CASE",
            label,
            "map_pose",
            n.current(),
            "virtual_pose",
            [b.x, b.y, b.w],
            flush=True,
        )
        if label == "near_cell_95deg":
            fault_worker = threading.Thread(
                target=transient_inside_body_return, daemon=True
            )
            fault_worker.start()
        result = n.execute(goal)
        if label == "near_cell_95deg":
            fault_worker.join(timeout=2.0)
            assert (
                not fault_worker.is_alive() and "removed" in fault_window
            ), fault_window
            # Keep the original every-fourth-scan fault pattern, but only in
            # this explicit clear-space interval. Assert that the gate's
            # blocked commands are zero, and that rotation resumes once the
            # transient fault is removed; clean intervening scans may pass.
            blocked = [
                row
                for row in b.output_trace
                if fault_window["started"] <= row["monotonic"] < fault_window["removed"]
                and row["collision"] == "obstacle within stopping sweep"
            ]
            resumed = [
                row
                for row in b.output_trace
                if row["monotonic"] > fault_window["removed"] + 0.2
                and abs(row["output"][2]) > 0.01
            ]
            report["inside_body_fault"] = dict(
                window=fault_window,
                stopped_samples=len(blocked),
                guard_reported_stop=any(
                    row["collision"] == "obstacle within stopping sweep"
                    for row in blocked
                ),
                outputs_zero=bool(blocked)
                and all(all(abs(v) < 1e-9 for v in row["output"]) for row in blocked),
                resumed_after_removal=bool(resumed),
                automatic_self_filter=False,
                fault_return_stride=4,
            )
            assert report["inside_body_fault"]["guard_reported_stop"], report[
                "inside_body_fault"
            ]
            assert report["inside_body_fault"]["outputs_zero"], report[
                "inside_body_fault"
            ]
            assert report["inside_body_fault"]["resumed_after_removal"], report[
                "inside_body_fault"
            ]
        full.append(result)
        result["case"] = label
        result["virtual_pose"] = [b.x, b.y, b.w]
        result["virtual_position_error"] = math.hypot(b.x - goal[0], b.y - goal[1])
        report["results"].append(
            {k: v for k, v in result.items() if k not in ("samples", "plan")}
        )
        if result["result"] != "SUCCEEDED":
            raise RuntimeError(label + ": " + result.get("error", "unknown"))
        result["virtual_yaw_error"] = abs(
            math.atan2(math.sin(b.w - goal[2]), math.cos(b.w - goal[2]))
        )
        # Match the configured goal checker; allow the same small localization
        # error allowance as the dedicated virtual heading regression.
        if result["virtual_yaw_error"] > yaw_tolerance + 0.05:
            raise RuntimeError(
                "Virtual ground-truth yaw error %.4frad exceeds configured %.4frad +0.05rad"
                % (result["virtual_yaw_error"], yaw_tolerance)
            )
        if result["virtual_position_error"] > 0.08:
            raise RuntimeError("Virtual ground-truth error >8cm")
        time.sleep(0.5)

    assert any(
        r.get("state") == "consistent" and r["matched_fraction"] > 0.85
        for r in localization_reports
    ), "No good scan/map match in virtual room"
    assert any(
        r.get("mode") == "plan_only" for r in listener_reports
    ), "Integrated RViz listener did not start"
    report["scan_map_consistency_reported"] = True
    report["integrated_rviz_listener_plan_only"] = True

    def stop_scans():
        time.sleep(1.5)
        b.gap = True

    fault = threading.Thread(target=stop_scans, daemon=True)
    fault.start()
    result = n.execute([1.35, 0.05, 0.20])
    report["scan_loss_stops"] = result["result"] == "STOPPED" and (
        "scan" in result.get("error", "")
    )
    full.append(result)
    report["scan_loss_result"] = {
        k: v for k, v in result.items() if k not in ("samples", "plan")
    }
    report["passed"] = report["scan_loss_stops"]
except Exception as ex:
    report["passed"] = False
    report["error"] = str(ex)
finally:
    b.inject_self_return = False
    if fault_worker:
        fault_worker.join(timeout=2.0)
    g.off("virtual test ended")
    (out / "virtual_nav2_motion_trace.json").write_text(
        json.dumps(
            dict(virtual_motion=b.motion_trace, gate_output=b.output_trace),
            ensure_ascii=False,
            indent=2,
        )
    )
    (out / "virtual_nav2_full.json").write_text(
        json.dumps(full, ensure_ascii=False, indent=2)
    )
    (out / "virtual_nav2_result.json").write_text(
        json.dumps(report, ensure_ascii=False, indent=2)
    )
    print(json.dumps(report, ensure_ascii=False, indent=2))
    try:
        os.killpg(proc.pid, signal.SIGINT)
        proc.wait(timeout=6)
    except subprocess.TimeoutExpired:
        os.killpg(proc.pid, signal.SIGKILL)
        proc.wait()
    except ProcessLookupError:
        pass
    e.shutdown()
    worker.join(timeout=2)
    n.plan_client.destroy()
    n.nav_client.destroy()
    for node in (g, n, b):
        node.destroy_node()
    rclpy.shutdown()
    log.close()
    if (root / "logs/navigation").exists():
        shutil.copytree(
            root / "logs/navigation", out / "virtual_navigation", dirs_exist_ok=True
        )
    temp.cleanup()
assert report["passed"], report
