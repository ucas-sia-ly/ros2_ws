"""The sole chassis command publisher. Disarmed at startup; explicit lease required.
Manual and Nav2 commands share the same current implementation.
"""

import json
import math
import time
from functools import partial

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener

from .collision import CollisionGuard, load_collision_settings
from .common import SENSOR, acquire_process_lock, angle, seconds, yaw
from .motion import (
    GATE_SETTLE_SECONDS,
    clamp_command,
    load_settings,
)

MIN_SCAN_POINTS = 100

INPUT_TOPICS = {
    "manual": "/car/manual_cmd",
    "nav": "/car/planner_cmd",
    "serial": "/car/serial_cmd",
}


class CommandRouter(Node):
    """运动控制门：管理启用模式、续租和数据时效，统一输出限速后的指令。"""

    def __init__(self):
        super().__init__("car_command_router")
        self.process_lock = acquire_process_lock("command_router")
        self.settings = load_settings()
        self.declare_parameter("collision_enabled", True)
        self.declare_parameter("localization_source", "amcl")
        self.add_on_set_parameters_callback(self.validate_parameters)
        self.collision = CollisionGuard(load_collision_settings())
        self.collision_reason = "idle"
        self.last_input = (0.0, 0.0, 0.0)
        self.last_output = (0.0, 0.0, 0.0)
        self.laser_pose = (0.0, 0.0, 0.0)
        self.mode = "disarmed"
        self.reason = "startup"
        self.state = {}
        self.lease = 0.0
        self.source_leases = {}
        self.arm_time = 0.0
        self.last_map = None
        self.buf = Buffer()
        self.tf = TransformListener(self.buf, self)
        self.pub = self.create_publisher(Twist, "/car/base_cmd", 1)
        self.status_pub = self.create_publisher(String, "/car/control_status", 10)
        for key, topic, message_type in [
            ("scan", "/scan", LaserScan),
            ("odom", "/odom", Odometry),
            ("base", "/car/base_status", String),
            ("amcl", "/amcl_pose", PoseWithCovarianceStamped),
            ("mapping", "/car/mapping_status", String),
        ]:
            self.create_subscription(
                message_type,
                topic,
                partial(self.receive, key),
                SENSOR if key in ("scan", "odom") else 10,
            )
        for mode, topic in INPUT_TOPICS.items():
            self.create_subscription(Twist, topic, partial(self.receive, mode), 1)
        self.create_subscription(String, "/car/lease", self.keepalive, 1)
        for mode in INPUT_TOPICS:
            self.create_service(
                Trigger, "/car/arm_" + mode, partial(self.arm, mode=mode)
            )
        self.create_service(Trigger, "/car/disarm", self.disarm)
        self.create_timer(0.05, self.tick)
        self.create_timer(0.25, self.status)

    def validate_parameters(self, parameters):
        # Validate the whole request before changing cached localization state.
        for parameter in parameters:
            if parameter.name == "collision_enabled":
                if not isinstance(parameter.value, bool):
                    return SetParametersResult(successful=False, reason="collision_enabled requires bool")
                if self.mode != "disarmed":
                    return SetParametersResult(successful=False, reason="disarm before changing collision_enabled")
            elif parameter.name == "localization_source":
                if parameter.value not in ("amcl", "cartographer"):
                    return SetParametersResult(successful=False, reason="unknown localization source")
                if self.mode != "disarmed":
                    return SetParametersResult(successful=False, reason="disarm before changing localization source")
        for parameter in parameters:
            if parameter.name == "localization_source":
                self.last_map = None
            elif parameter.name == "collision_enabled":
                self.get_logger().warn(
                    "Safety parameter requested while disarmed: collision_enabled=%s"
                    % parameter.value
                )
        return SetParametersResult(successful=True)

    def receive(self, key, msg):
        self.state[key] = (msg, time.monotonic())
        if key == "base" and self.mode != "disarmed":
            fault = msg.data.partition(" fault=")[2]
            if fault and fault != "none":
                self.off("base feedback fault: " + fault)

    def keepalive(self, message):
        if message.data in INPUT_TOPICS:
            self.source_leases[message.data] = time.monotonic()
        if message.data == self.mode:
            self.lease = time.monotonic()

    def off(self, reason):
        """立即输出零速、清除旧指令，并要求下次显式重新启用。"""
        if self.mode != "disarmed":
            if reason == "explicit stop":
                self.get_logger().info("DISARM: " + reason)
            else:
                self.get_logger().warn("DISARM: " + reason)
        for mode in INPUT_TOPICS:
            self.state.pop(mode, None)
        self.lease = 0.0
        self.mode = "disarmed"
        self.reason = reason
        self.last_input = (0.0, 0.0, 0.0)
        self.last_output = (0.0, 0.0, 0.0)
        self.pub.publish(Twist())

    def disarm(self, request, response):
        self.off("explicit stop")
        response.success = True
        response.message = self.reason
        return response

    def sensors(self, mode):
        """检查当前模式所需的数据、时间戳及定位质量。"""
        now = time.monotonic()
        rosnow = self.get_clock().now().nanoseconds * 1e-9
        if "base" in self.state:
            data = self.state["base"][0].data
            fault = data.partition(" fault=")[2]
            if fault and fault != "none":
                raise RuntimeError("base feedback fault: " + fault)
        required = [("odom", 0.25), ("scan", 0.3)]
        for key, max_age in required:
            if key not in self.state:
                raise RuntimeError("stale " + key)
            message, received_at = self.state[key]
            if now - received_at > max_age:
                raise RuntimeError("stale " + key)
            if not -0.1 < rosnow - seconds(message.header.stamp) < 0.5:
                raise RuntimeError("bad stamp " + key)
        self.validate_odometry(self.state["odom"][0])
        scan = self.state["scan"][0]
        if not scan.header.frame_id:
            raise RuntimeError("scan frame is empty")
        valid_points = sum(
            math.isfinite(distance) and scan.range_min < distance < scan.range_max
            for distance in scan.ranges
        )
        if valid_points < MIN_SCAN_POINTS:
            raise RuntimeError("insufficient scan points")
        try:
            mount = self.buf.lookup_transform(
                "base_footprint", scan.header.frame_id, Time.from_msg(scan.header.stamp)
            )
            self.laser_pose = (
                mount.transform.translation.x,
                mount.transform.translation.y,
                yaw(mount.transform.rotation),
            )
        except Exception as error:
            raise RuntimeError("laser/base transform unavailable") from error
        if mode == "nav":
            self.check_navigation_localization(scan, rosnow)

    def validate_odometry(self, odometry):
        """运动反馈与位置都必须有限，不能仅检查消息是否按时到达。"""
        velocity = odometry.twist.twist
        if not all(
            math.isfinite(value)
            for value in (
                velocity.linear.x,
                velocity.linear.y,
                velocity.angular.z,
            )
        ):
            raise RuntimeError("invalid odometry")
        pose = odometry.pose.pose
        if not all(
            math.isfinite(value)
            for value in (
                pose.position.x,
                pose.position.y,
                pose.orientation.x,
                pose.orientation.y,
                pose.orientation.z,
                pose.orientation.w,
            )
        ):
            raise RuntimeError("invalid odometry pose")

    def check_navigation_localization(self, scan, rosnow):
        """导航需足够激光回波、显式选择的定位来源和连续 map 位姿。"""
        transform = self.buf.lookup_transform("map", "base_footprint", Time())
        if not -0.3 < rosnow - seconds(transform.header.stamp) < 0.7:
            raise RuntimeError("stale map transform")
        source = self.get_parameter("localization_source").value
        if source == "cartographer":
            message, arrived = self.state.get("mapping", (None, 0.0))
            if message is None or time.monotonic() - arrived > 1.8:
                raise RuntimeError("mapping input status stale")
            try:
                report = json.loads(message.data)
                scan_age = report.get("scan_age")
                healthy = (
                    report.get("state") == "tracking"
                    and not report.get("odometry_fault")
                    and isinstance(scan_age, (int, float))
                    and math.isfinite(scan_age) and 0 <= scan_age < 0.5
                )
            except (TypeError, ValueError, AttributeError):
                healthy = False
            if not healthy:
                raise RuntimeError("Cartographer mapping input paused")
        elif source == "amcl":
            if "amcl" not in self.state:
                raise RuntimeError("no AMCL pose")
            covariance = self.state["amcl"][0].pose.covariance
            if not all(
                math.isfinite(covariance[index]) and 0 <= covariance[index] < limit
                for index, limit in ((0, 0.25), (7, 0.25), (35, 0.3))
            ):
                raise RuntimeError("localization uncertainty")
        else:
            raise RuntimeError("unknown localization source")
        map_pose = (
            transform.transform.translation.x,
            transform.transform.translation.y,
            yaw(transform.transform.rotation),
        )
        if self.last_map and (
            math.hypot(map_pose[0] - self.last_map[0], map_pose[1] - self.last_map[1])
            > 0.15
            or abs(angle(map_pose[2] - self.last_map[2])) > 0.3
        ):
            raise RuntimeError("localization jump")
        self.last_map = map_pose

    def publishers(self):
        pubs = self.get_publishers_info_by_topic("/car/base_cmd")
        if len(pubs) != 1 or pubs[0].node_name != self.get_name():
            raise RuntimeError(
                "/car/base_cmd 发布者应只有本指令路由；实际有 %d 个：%s。请检查重复启动的 hardware/command_router。"
                % (
                    len(pubs),
                    ", ".join(
                        p.node_namespace.rstrip("/") + "/" + p.node_name for p in pubs
                    ),
                )
            )
        if self.mode in INPUT_TOPICS:
            topic = INPUT_TOPICS[self.mode]
            if len(self.get_publishers_info_by_topic(topic)) > 1:
                raise RuntimeError("multiple input publishers")

    def arm(self, request, response, mode):
        """校验就绪状态后切换控制模式；不复用上一次的运动指令。"""
        try:
            if self.mode != "disarmed":
                raise RuntimeError("already armed")
            self.last_map = None
            self.sensors(mode)
            self.publishers()
            if len(self.get_publishers_info_by_topic(INPUT_TOPICS[mode])) > 1:
                raise RuntimeError("multiple input publishers")
            if mode == "serial" and (
                len(self.get_publishers_info_by_topic(INPUT_TOPICS[mode])) != 1
                or "serial" not in self.state
                or time.monotonic() - self.state["serial"][1] >= 0.25
                or time.monotonic() - self.source_leases.get("serial", 0.0) >= 0.25
            ):
                raise RuntimeError("serial bridge/input not ready")
            self.state.pop(mode, None)
            self.mode = mode
            self.reason = "armed " + mode
            self.arm_time = self.lease = time.monotonic()
            response.success = True
            response.message = self.reason
        except Exception as e:
            response.success = False
            response.message = str(e)
        return response

    def command_output(self, now):
        """等待启用稳定期，再对当前输入执行时效、限速和避障检查。"""
        output = Twist()
        settled = now - self.arm_time > GATE_SETTLE_SECONDS
        if not settled or self.mode not in self.state:
            return output
        message, received_at = self.state[self.mode]
        age = now - received_at
        fresh = age < 0.25
        if not fresh:
            # Nav2 sends no velocity while checking paths or waiting for a new
            # goal. Hold zero; tick still requires the live navigation lease and
            # healthy sensors. Manual/serial silence keeps its latched stop.
            self.last_input = (0.0, 0.0, 0.0)
            if age > 3 and self.mode != "nav":
                raise RuntimeError("input command stale")
            return output
        command = (message.linear.x, message.linear.y, message.angular.z)
        if not all(math.isfinite(value) for value in command):
            raise RuntimeError("invalid command")
        command = clamp_command(*command, settings=self.settings)
        self.last_input = command
        if self.get_parameter("collision_enabled").value:
            safe, self.collision_reason = self.collision.filter(
                command, self.state["scan"][0], self.laser_pose
            )
        else:
            safe, self.collision_reason = command, "disabled by user"
        output.linear.x, output.linear.y, output.angular.z = safe
        return output

    def tick(self):
        """每 50 ms 检查续租和输入，生成本周期唯一的底盘指令。"""
        output = Twist()
        now = time.monotonic()
        if self.mode != "disarmed":
            try:
                self.publishers()
                self.sensors(self.mode)
                if now - self.lease > 0.4:
                    raise RuntimeError("control lease expired")
                output = self.command_output(now)
            except Exception as e:
                self.off(str(e))
                output = Twist()
        self.last_output = (output.linear.x, output.linear.y, output.angular.z)
        self.pub.publish(output)

    def status(self):
        self.status_pub.publish(
            String(
                data=json.dumps(
                    dict(
                        mode=self.mode,
                        reason=self.reason,
                        max_linear=self.settings["max_linear"],
                        max_angular=self.settings["max_angular"],
                        collision=self.collision_reason,
                        collision_enabled=self.get_parameter("collision_enabled").value,
                        localization_source=self.get_parameter("localization_source").value,
                        input=list(self.last_input),
                        output=list(self.last_output),
                    )
                )
            )
        )


def main(args=None):
    rclpy.init(args=args)
    n = CommandRouter()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            n.off("shutdown")
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
