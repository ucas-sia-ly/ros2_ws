"""激光与地图的一致性诊断；只观察数据，不移动小车或修改定位。"""

import json
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Empty
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker
from .common import SENSOR, LATCHED, seconds, yaw


class MapMatcher:
    """将扫描端点投到地图，统计与占据栅格的距离，不尝试自动标定。"""

    def __init__(self, grid):
        self.grid = grid
        self.resolution = grid.info.resolution
        self.width, self.height = grid.info.width, grid.info.height
        if (
            not math.isfinite(self.resolution)
            or self.resolution <= 0
            or self.width <= 0
            or self.height <= 0
            or self.width * self.height != len(grid.data)
        ):
            raise ValueError("invalid map dimensions/resolution")
        self.origin = grid.info.origin
        a = yaw(self.origin.orientation)
        self.c, self.s = math.cos(a), math.sin(a)
        self.tolerance = max(0.15, 2 * self.resolution)
        radius = math.ceil(self.tolerance / self.resolution) + 1
        # Occupied cells have area: allow half a cell diagonal around centers.
        distance = self.tolerance + self.resolution / math.sqrt(2)
        self.offsets = [
            (dx, dy)
            for dy in range(-radius, radius + 1)
            for dx in range(-radius, radius + 1)
            if math.hypot(dx, dy) * self.resolution <= distance
        ]

    def evaluate(self, scan, transform):
        t = transform.transform.translation
        q = transform.transform.rotation
        rxx, rxy = 1 - 2 * (q.y * q.y + q.z * q.z), 2 * (q.x * q.y - q.z * q.w)
        ryx, ryy = 2 * (q.x * q.y + q.z * q.w), 1 - 2 * (q.x * q.x + q.z * q.z)
        hits = known = outside = valid = 0
        # At most 180 endpoints per update; no heavy image/scientific dependency.
        step = max(1, math.ceil(len(scan.ranges) / 180))
        for i in range(0, len(scan.ranges), step):
            r = scan.ranges[i]
            if not math.isfinite(r) or not scan.range_min < r < min(
                scan.range_max, 8.0
            ):
                continue
            valid += 1
            theta = scan.angle_min + i * scan.angle_increment
            sx, sy = r * math.cos(theta), r * math.sin(theta)
            x = t.x + rxx * sx + rxy * sy - self.origin.position.x
            y = t.y + ryx * sx + ryy * sy - self.origin.position.y
            ux = (self.c * x + self.s * y) / self.resolution
            uy = (-self.s * x + self.c * y) / self.resolution
            gx, gy = math.floor(ux), math.floor(uy)
            if not (0 <= gx < self.width and 0 <= gy < self.height):
                outside += 1
                continue
            if self.grid.data[gy * self.width + gx] < 0:
                continue
            known += 1
            for dx, dy in self.offsets:
                xx, yy = gx + dx, gy + dy
                if (
                    0 <= xx < self.width
                    and 0 <= yy < self.height
                    and self.grid.data[yy * self.width + xx] >= 65
                ):
                    # Distance to the occupied cell area, not merely its index.
                    dx_cell = max(xx - ux, 0.0, ux - xx - 1)
                    dy_cell = max(yy - uy, 0.0, uy - yy - 1)
                    if math.hypot(dx_cell, dy_cell) * self.resolution <= self.tolerance:
                        hits += 1
                        break
        return dict(
            valid_points=valid,
            known_points=known,
            outside_points=outside,
            known_fraction=known / valid if valid else 0.0,
            matched_fraction=hits / known if known else None,
            tolerance_m=self.tolerance,
            # Consistency is not ground-truth localization accuracy.
            accuracy_verified=False,
        )


class LocalizationMonitor(Node):
    """每秒报告一致性；RViz 显示状态文字，接收初始位姿后请求静止更新。"""

    def __init__(self):
        super().__init__("car_localization")
        self.tfbuf = Buffer()
        self.tf = TransformListener(self.tfbuf, self)
        self.matcher = None
        self.scan = None
        self.pose = None
        self.nav_status = None
        self.nav_received = 0.0
        self.refresh_due = time.monotonic() + 0.5
        self.refresh_future = None
        self.refresh_attempt = 0.0
        self.pub = self.create_publisher(String, "/car/localization_status", 10)
        self.marker = self.create_publisher(Marker, "/car/rviz_status", 10)
        self.refresh = self.create_client(Empty, "/request_nomotion_update")
        self.create_subscription(OccupancyGrid, "/map", self.on_map, LATCHED)
        self.create_subscription(LaserScan, "/scan", self.on_scan, SENSOR)
        self.create_subscription(
            PoseWithCovarianceStamped, "/amcl_pose", self.on_pose, 10
        )
        self.create_subscription(
            PoseWithCovarianceStamped, "/initialpose", self.on_initial_pose, 10
        )
        self.create_subscription(
            String, "/car/navigation_status", self.on_navigation, 10
        )
        self.create_timer(0.5, self.tick)

    def on_map(self, message):
        try:
            if message.header.frame_id != "map":
                raise ValueError("occupancy grid must be in map frame")
            self.matcher = MapMatcher(message)
        except ValueError as error:
            self.matcher = None
            self.get_logger().warn(str(error))

    def on_scan(self, message):
        self.scan = message

    def on_pose(self, message):
        self.pose = message

    def on_initial_pose(self, message):
        if message.header.frame_id == "map":
            # Allow AMCL to apply the initial pose before asking for a scan update.
            self.refresh_due = time.monotonic() + 0.3

    def on_navigation(self, message):
        try:
            status = json.loads(message.data)
            if not isinstance(status, dict) or not all(
                isinstance(status.get(k), str) for k in ("mode", "state")
            ):
                return
            self.nav_status = status
            self.nav_received = time.monotonic()
        except (ValueError, TypeError):
            return

    def tick(self):
        now = time.monotonic()
        if self.refresh_due and now >= self.refresh_due:
            if now - self.refresh_attempt > 2 and self.refresh.service_is_ready():
                if not self.refresh_future or self.refresh_future.done():
                    self.refresh_future = self.refresh.call_async(Empty.Request())
                    self.refresh_attempt = now
                    self.refresh_due = 0.0
        # A monitor starting before AMCL retries until the first pose is received.
        if self.pose is None and not self.refresh_due:
            self.refresh_due = now + 2
        result = dict(
            state="waiting",
            reason="waiting for map, scan and AMCL initial pose",
            accuracy_verified=False,
        )
        try:
            if not self.matcher or self.scan is None or self.pose is None:
                raise ValueError(result["reason"])
            rt = self.get_clock().now().nanoseconds * 1e-9
            if not -0.1 < rt - seconds(self.scan.header.stamp) < 0.5:
                raise ValueError("scan timestamp is stale")
            transform = self.tfbuf.lookup_transform(
                "map", self.scan.header.frame_id, Time.from_msg(self.scan.header.stamp)
            )
            result.update(self.matcher.evaluate(self.scan, transform))
            cov = self.pose.pose.covariance
            result["covariance_xy_yaw"] = [cov[0], cov[7], cov[35]]
            uncertain = not all(
                math.isfinite(cov[i]) and 0 <= cov[i] < limit
                for i, limit in ((0, 0.25), (7, 0.25), (35, 0.3))
            )
            if result["known_points"] < 30 or result["known_fraction"] < 0.5:
                result.update(
                    state="insufficient", reason="too few endpoints in known map"
                )
            elif uncertain:
                result.update(state="uncertain", reason="AMCL uncertainty is high")
            elif result["matched_fraction"] < 0.6:
                result.update(
                    state="mismatch",
                    reason="check initial pose, map and laser mounting",
                )
            else:
                result.update(
                    state="consistent",
                    reason="scan/map consistency only; accuracy not calibrated",
                )
        except Exception as error:
            result.update(state="waiting", reason=str(error))
        result["goal_listener_present"] = any(
            p.node_name == "car_navigator"
            for p in self.get_subscriptions_info_by_topic("/car/goal")
        )
        result["navigation"] = self.nav_status if now - self.nav_received < 3 else None
        self.pub.publish(String(data=json.dumps(result)))
        m = Marker()
        m.header.frame_id = "base_footprint"
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns, m.id, m.type, m.action = (
            "car_status",
            0,
            Marker.TEXT_VIEW_FACING,
            Marker.ADD,
        )
        m.pose.position.y, m.pose.position.z = 0.7, 0.4
        m.pose.orientation.w = 1.0
        m.scale.z = 0.24
        m.color.r, m.color.g, m.color.b, m.color.a = (
            (0.2, 1.0, 0.3, 1.0)
            if result["state"] == "consistent"
            else (1.0, 0.7, 0.1, 1.0)
        )
        score = result.get("matched_fraction")
        match = (
            "%.0f%% within %.2fm" % (score * 100, result["tolerance_m"])
            if score is not None
            else "unavailable"
        )
        nav = result["navigation"]
        listener = (
            "%s / %s" % (nav["mode"], nav["state"])
            if nav
            else (
                "listener present / restart for status"
                if result["goal_listener_present"]
                else "listener offline"
            )
        )
        m.text = "Scan/map: %s [%s]\nRViz goals: %s" % (
            match,
            result["state"],
            listener,
        )
        m.lifetime.sec = 2
        self.marker.publish(m)


def main(args=None):
    rclpy.init(args=args)
    n = LocalizationMonitor()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
