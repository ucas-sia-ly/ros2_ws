"""Only feed timestamped scans with continuous odometry to the mapper.

Raw /scan stays available to RViz and navigation. No smoothing, fabricated
odometry, motion command, or guessed sensor calibration is performed here.
"""

import json
import math
import time
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker
from .common import SENSOR, seconds, yaw, angle, acquire_process_lock
from .motion import load_settings


class ScanQuality:
    """Numerical/temporal checks independent of ROS executors and TF buffers."""

    def __init__(self, linear, angular):
        self.linear, self.angular = linear, angular
        self.odom = None
        self.fault = None
        self.last_scan = None

    def observe_odom(self, stamp, pose):
        if not math.isfinite(stamp) or not all(math.isfinite(v) for v in pose):
            self.fault = "non-finite odometry; save map and restart mapping"
            return
        if self.odom:
            old_stamp, old = self.odom
            dt = stamp - old_stamp
            if dt <= 0:
                return  # Ignore repeated or delayed odometry messages.
            distance = math.hypot(pose[0] - old[0], pose[1] - old[1])
            turn = abs(angle(pose[2] - old[2]))
            if self.last_scan is not None and dt < 1.0 and (
                distance > 0.25 + 2 * self.linear * dt
                or turn > 0.35 + 2 * self.angular * dt
            ):
                self.fault = "odometry jumped/reset; save map and restart mapping"
        self.odom = (stamp, pose)

    def check(self, scan, now, require_odometry=True):
        if self.fault:
            return self.fault
        stamp = seconds(scan.header.stamp)
        if not -0.05 <= now - stamp <= 0.35:
            return "stale/future scan"
        if self.last_scan is not None and stamp <= self.last_scan:
            return "repeated/out-of-order scan"
        if require_odometry and (not self.odom or not -0.05 <= now - self.odom[0] <= 0.25):
            return "waiting for fresh odometry"
        n = len(scan.ranges)
        if (
            n < 2
            or not all(
                math.isfinite(v)
                for v in (
                    scan.angle_min,
                    scan.angle_max,
                    scan.angle_increment,
                    scan.range_min,
                    scan.range_max,
                )
            )
            or scan.angle_increment == 0
            or not 0 <= scan.range_min < scan.range_max
            or abs(scan.angle_min + (n - 1) * scan.angle_increment - scan.angle_max)
            > max(0.001, abs(scan.angle_increment) * 1.1)
        ):
            return "invalid scan geometry"
        if (
            sum(
                math.isfinite(r) and scan.range_min < r < min(8.0, scan.range_max)
                for r in scan.ranges
            )
            < 100
        ):
            return "too few valid returns"
        return None


class MappingInput(Node):
    def __init__(self):
        super().__init__("car_mapping_input")
        self.declare_parameter("require_odometry", True)
        self.require_odometry = self.get_parameter("require_odometry").value
        self.lock = acquire_process_lock("mapping_input")
        settings = load_settings()
        self.quality = ScanQuality(settings["max_linear"], settings["max_angular"])
        self.tfbuf = Buffer()
        self.tf = TransformListener(self.tfbuf, self)
        self.pub = self.create_publisher(LaserScan, "/car/mapping_scan", 5)
        self.status_pub = self.create_publisher(String, "/car/mapping_status", 10)
        self.marker = self.create_publisher(Marker, "/car/rviz_status", 10)
        self.create_subscription(Odometry, "/odom", self.on_odom, SENSOR)
        self.create_subscription(LaserScan, "/scan", self.on_scan, SENSOR)
        self.received = self.accepted = 0
        self.rejected = {}
        self.last_raw = self.last_good = 0.0
        self.reason = "waiting for scans"
        self.last_announced = None
        self.started = time.monotonic()
        self.create_timer(1.0, self.status)

    def on_odom(self, m):
        if not self.require_odometry:
            return
        if m.header.frame_id != "odom" or m.child_frame_id not in (
            "base_link",
            "base_footprint",
        ):
            return
        p = m.pose.pose
        self.quality.observe_odom(
            seconds(m.header.stamp), (p.position.x, p.position.y, yaw(p.orientation))
        )

    def on_scan(self, m):
        self.received += 1
        self.last_raw = time.monotonic()
        now = self.get_clock().now().nanoseconds * 1e-9
        reason = self.quality.check(m, now, require_odometry=self.require_odometry)
        if not reason:
            try:
                self.tfbuf.lookup_transform(
                    "odom" if self.require_odometry else "base_footprint",
                    m.header.frame_id, Time.from_msg(m.header.stamp)
                )
            except Exception:
                reason = "scan-time odom/laser TF unavailable" if self.require_odometry else "laser/base TF unavailable"
        if reason:
            self.reason = reason
            self.rejected[reason] = self.rejected.get(reason, 0) + 1
            return
        self.quality.last_scan = seconds(m.header.stamp)
        self.accepted += 1
        self.last_good = time.monotonic()
        self.reason = "tracking"
        self.pub.publish(m)  # Preserve original bytes, ranges and timestamp.

    def status(self):
        now = time.monotonic()
        reason = self.quality.fault or (
            "scan stream missing" if now - self.last_raw > 0.5 else self.reason
        )
        if now - self.last_good > 0.5 and reason == "tracking":
            reason = "no usable scans"
        if reason != self.last_announced:
            if reason == "tracking":
                self.get_logger().info("Mapping input ready")
            else:
                self.get_logger().warn("Mapping paused: " + reason)
            self.last_announced = reason
        result = dict(
            state="tracking" if reason == "tracking" else "paused",
            reason=reason,
            received=self.received,
            accepted=self.accepted,
            rejected=self.rejected,
            scan_age=now - self.last_raw if self.last_raw else None,
            odometry_fault=self.quality.fault,
            extrinsics_calibration_verified=False,
        )
        self.status_pub.publish(String(data=json.dumps(result)))
        m = Marker()
        m.header.frame_id = "base_footprint"
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns = "mapping_status"
        m.type = Marker.TEXT_VIEW_FACING
        m.action = Marker.ADD
        m.pose.orientation.w = 1.0
        m.pose.position.y = 0.8
        m.pose.position.z = 0.4
        m.scale.z = 0.24
        m.color.r, m.color.g, m.color.b, m.color.a = (
            (0.2, 1.0, 0.3, 1.0) if reason == "tracking" else (1.0, 0.6, 0.1, 1.0)
        )
        m.text = "Mapping: %s\nscans accepted %d / %d" % (
            reason,
            self.accepted,
            self.received,
        )
        m.lifetime.sec = 2
        self.marker.publish(m)


def main(args=None):
    rclpy.init(args=args)
    n = MappingInput()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
