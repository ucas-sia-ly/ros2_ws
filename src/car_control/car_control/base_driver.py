"""Native rclpy base driver; real feedback only, fail closed on stale feedback.
Protocol/kinematics derived from the original Apache-2.0 Bingda ROS 1 driver.
"""

import fcntl
import json
import math
import struct
import time
import serial
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import BatteryState
from std_msgs.msg import String
from tf2_ros import TransformBroadcaster
from .protocol import Parser, request, velocity, decode_velocity_feedback
from .motion import load_settings, feedback_outlier_reason
from .paths import log_directory
from .common import BASE_SERIAL_PORT
from collections import deque


# 反馈筛查策略：最近 10 帧中 3 帧异常才关闭运动权限；单帧只暂缓输出。
FEEDBACK_TIMEOUT = 0.2
FEEDBACK_RECOVERY_FRAMES = 5
FEEDBACK_BAD_WINDOW = 10
FEEDBACK_BAD_LIMIT = 3


class BaseDriver(Node):
    """底盘串口驱动：接收速度指令，校验反馈，再发布 odom 和 TF。"""

    def __init__(self):
        super().__init__("car_base")
        self.settings = load_settings()
        defaults = dict(
            port=BASE_SERIAL_PORT,  # 底盘稳定串口路径，不依赖 ttyUSB 编号
            baudrate=115200,  # 串口波特率
            cmd_timeout=0.3,  # 指令超时时间，单位为秒
            max_linear=self.settings["max_linear"],  # 最大线速度，单位为米每秒
            max_angular=self.settings["max_angular"],  # 最大角速度，单位为弧度每秒
            motion_enabled=True,  # 是否启用运动控制，默认为 True
            odom_tf=True,  # 纯激光 Cartographer 接管 odom TF 时关闭；反馈话题仍发布。
            serial_audit_path="",  # 串口审计路径，默认为空
        )
        for name, default in defaults.items():
            self.declare_parameter(name, default)
        # Kernel lock prevents a second ROS 2 base process owning the chassis.
        self.lock = open("/tmp/car_base.lock", "w")
        fcntl.flock(self.lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        self.ser = serial.Serial(
            self.parameter_value("port"),
            self.parameter_value("baudrate"),
            timeout=0,
            write_timeout=0.1,
            exclusive=True,
        )
        self.parser = Parser()
        self.feedback_history = deque(maxlen=30)
        self.feedback_fault = None
        self.feedback_rejected = 0
        self.feedback_pending = False
        self.feedback_window = deque(maxlen=FEEDBACK_BAD_WINDOW)
        self.feedback_isolated = 0
        self.integration_gap = False
        self.recovery_streak = 0
        self.recovery_time = 0.0
        self.audit = (
            open(self.parameter_value("serial_audit_path"), "a", buffering=1)
            if self.parameter_value("serial_audit_path")
            else None
        )
        self.audit_until = time.monotonic() + 120.0
        self.x = self.y = self.yaw = 0.0
        self.v = (0.0, 0.0, 0.0)
        self.rx = self.cmd_time = 0.0
        self.command = (0.0, 0.0, 0.0)
        self.prev = time.monotonic()
        self.last_poll = self.last_tx = 0.0
        self.last_battery = 0.0
        self.pub = self.create_publisher(Odometry, "/odom", 10)
        self.bat = self.create_publisher(BatteryState, "/battery", 10)
        self.diag = self.create_publisher(String, "/car/base_status", 10)
        self.feedback_pub = self.create_publisher(String, "/car/feedback", 10)
        self.tf = TransformBroadcaster(self)
        self.create_subscription(Twist, "/car/base_cmd", self.cmd, 1)
        self.write(velocity(0, 0, 0))
        for code in (0xF1, 0xF3, 0x21):
            self.write(request(code))
        self.create_timer(0.005, self.tick)
        self.create_timer(1.0, self.status)
        self.get_logger().info(
            "Bingda native ROS2 driver opened " + self.parameter_value("port")
        )

    def parameter_value(self, name):
        """读取当前参数值，保留运行时启停、限速和 TF 开关的调整能力。"""
        return self.get_parameter(name).value

    def write(self, data):
        self.ser.write(data)
        self.audit_bytes("tx", data)

    def audit_bytes(self, direction, data):
        if self.audit and data and time.monotonic() < self.audit_until:
            self.audit.write(
                json.dumps(
                    {
                        "time": time.time(),
                        "monotonic": time.monotonic(),
                        "direction": direction,
                        "hex": data.hex(),
                    }
                )
                + "\n"
            )

    def cmd(self, message):
        """接收控制门指令；校验来源和数值，再限制合成速度。"""
        if self.feedback_fault or not self.parameter_value("motion_enabled"):
            self.command = (0.0, 0.0, 0.0)
            self.cmd_time = 0.0
            return
        commanded_velocity = (message.linear.x, message.linear.y, message.angular.z)
        # Only our protective gate may publish base commands.
        publishers = self.get_publishers_info_by_topic("/car/base_cmd")
        trusted = (
            all(p.node_name == "car_command_router" for p in publishers)
            and len(publishers) == 1
        )
        if not trusted or not all(math.isfinite(value) for value in commanded_velocity):
            self.command = (0.0, 0.0, 0.0)
            self.cmd_time = 0.0
            return
        linear_limit = min(
            self.parameter_value("max_linear"), self.settings["max_linear"]
        )
        angular_limit = min(
            self.parameter_value("max_angular"), self.settings["max_angular"]
        )
        if not all(
            math.isfinite(value) and value > 0
            for value in (linear_limit, angular_limit)
        ):
            self.command = (0.0, 0.0, 0.0)
            self.cmd_time = 0.0
            return
        vx, vy, yaw_rate = commanded_velocity
        speed = math.hypot(vx, vy)
        scale = min(1.0, linear_limit / max(speed, 1e-12))
        self.command = (
            vx * scale,
            vy * scale,
            max(-angular_limit, min(angular_limit, yaw_rate)),
        )
        self.cmd_time = time.monotonic()

    def frame(self, frame, now):
        """解析一个校验通过的反馈帧；异常速度不得进入里程计积分。"""
        code = frame[3]
        if code == 0x12:
            self.accept_velocity_feedback(frame, now)
        elif code == 0x08 and len(frame) >= 9:
            voltage, current = struct.unpack(">HH", frame[4:8])
            message = BatteryState()
            message.header.stamp = self.get_clock().now().to_msg()
            message.header.frame_id = "base_link"
            message.voltage = voltage * 0.001
            message.current = current * 0.001
            self.bat.publish(message)
        elif code in (0xF2, 0x22, 0xF4):
            self.get_logger().info("Controller response: " + frame.hex(" "))

    def accept_velocity_feedback(self, frame, now):
        """按解码、异常筛查、恢复确认、积分的顺序处理速度反馈。"""
        try:
            decoded = decode_velocity_feedback(frame)
        except ValueError as error:
            self.reject_feedback(str(error), frame)
            return
        decoded["monotonic"] = now
        decoded["command"] = list(self.command)
        self.feedback_history.append(decoded)
        reason = feedback_outlier_reason(decoded["decoded_velocity"], self.settings)
        if reason:
            self.reject_feedback(reason, frame)
            self.publish_feedback(decoded, False, reason)
            return
        self.feedback_window.append(False)
        if not self.recover_feedback(decoded, now):
            return
        self.publish_feedback(decoded, True, "accepted")
        self.integrate_feedback(decoded, now)

    def recover_feedback(self, decoded, now):
        """确认数据恢复；故障后的恢复不重新授予运动权限。"""
        if self.feedback_fault:
            if self.recovery_time and now - self.recovery_time > 0.1:
                self.recovery_streak = 0
            self.recovery_time = now
            self.recovery_streak += 1
            if self.recovery_streak < FEEDBACK_RECOVERY_FRAMES:
                self.publish_feedback(
                    decoded, False, "waiting for consecutive valid feedback"
                )
                return False
            self.set_parameters([Parameter("motion_enabled", value=False)])
            self.command = (0.0, 0.0, 0.0)
            self.cmd_time = 0.0
            self.rx = 0.0  # Do not integrate across the rejected-data gap.
            self.record_feedback_event(
                "recovered", "valid feedback confirmed; motion disabled"
            )
            self.feedback_fault = None
            self.recovery_streak = 0
            self.feedback_pending = False
            self.feedback_window.clear()
            self.get_logger().warn(
                "Feedback data recovered after 5 valid frames; motion remains disabled. "
                "Inspect the cause before explicitly enabling motion again."
            )
            self.status()
        elif self.feedback_pending:
            self.feedback_pending = False
            self.feedback_isolated += 1
            self.record_feedback_event(
                "isolated_resolved",
                "valid feedback returned; fresh commands may continue",
            )
            self.status()
        return True

    def integrate_feedback(self, decoded, now):
        """仅积分接受的反馈，不跨过隔离或故障造成的数据间隔。"""
        heading = decoded["yaw_radians"]
        elapsed = (
            min(0.1, max(0.0, now - self.rx))
            if self.rx and not self.integration_gap
            else 0.0
        )
        self.integration_gap = False
        self.v = tuple(decoded["decoded_velocity"])
        # Integrate a constant body velocity over the measured heading change.
        # Wrap before taking the midpoint so +179 -> -179 means a 2-degree turn.
        delta = math.atan2(math.sin(heading - self.yaw), math.cos(heading - self.yaw))
        half_turn = delta / 2.0
        scale = math.sin(half_turn) / half_turn if abs(half_turn) > 1e-9 else 1.0
        midpoint = self.yaw + half_turn
        self.x += (
            self.v[0] * math.cos(midpoint) - self.v[1] * math.sin(midpoint)
        ) * elapsed * scale
        self.y += (
            self.v[0] * math.sin(midpoint) + self.v[1] * math.cos(midpoint)
        ) * elapsed * scale
        self.yaw = heading
        self.rx = now
        self.publish_odom()

    def reject_feedback(self, reason, frame):
        """Quarantine one sample; repeated bad data becomes a confirmed fault."""
        was_pending = self.feedback_pending
        self.feedback_rejected += 1
        self.feedback_pending = True
        self.integration_gap = True
        self.feedback_window.append(True)
        # Suspend motor output immediately, but do not revoke permission for a
        # single isolated measurement error. output_command still checks age.
        self.write(velocity(0, 0, 0))
        if self.feedback_fault or sum(self.feedback_window) >= FEEDBACK_BAD_LIMIT:
            self.fail_feedback(reason, frame)
        elif not was_pending:
            self.record_feedback_event(
                "sample_rejected", reason + "; raw=" + frame.hex(" ")
            )
            self.get_logger().warn(
                "Feedback sample quarantined; output paused pending fresh valid feedback: "
                + reason
            )
            self.status()

    def fail_feedback(self, reason, frame):
        """Reject bad measurements and stop output without claiming real overspeed."""
        first_fault = self.feedback_fault is None
        self.feedback_fault = reason + "; raw=" + frame.hex(" ")
        self.recovery_streak = 0
        self.recovery_time = 0.0
        self.command = (0.0, 0.0, 0.0)
        self.cmd_time = 0.0
        self.rx = 0.0
        self.v = (0.0, 0.0, 0.0)
        if self.parameter_value("motion_enabled"):
            self.set_parameters([Parameter("motion_enabled", value=False)])
        self.write(velocity(0, 0, 0))
        if first_fault:
            self.record_feedback_event("fault_confirmed", self.feedback_fault)
            self.get_logger().error(
                "BASE FEEDBACK FAULT CONFIRMED: "
                + self.feedback_fault
                + "; output disabled; awaiting 5 consecutive valid frames; no odom/TF from rejected data"
            )
            self.status()

    def publish_feedback(self, decoded, accepted, reason):
        """Expose board bytes, decoded values and command alongside each other."""
        message = dict(
            decoded,
            accepted=accepted,
            reason=reason,
            software_envelope=[
                self.settings["max_linear"] * self.settings["feedback_outlier_ratio"],
                self.settings["max_angular"] * self.settings["feedback_outlier_ratio"],
            ],
            physically_calibrated=False,
            state=(
                "fault"
                if self.feedback_fault
                else "quarantined" if self.feedback_pending else "healthy"
            ),
        )
        self.feedback_pub.publish(String(data=json.dumps(message)))

    def record_feedback_event(self, event, reason):
        """One bounded diagnostic file, written only on rejection/recovery."""
        row = dict(
            time=time.time(),
            event=event,
            reason=reason,
            crc_errors=self.parser.bad_crc,
            command=list(self.command),
            context=list(self.feedback_history),
        )
        try:
            path = log_directory() / "feedback_events.jsonl"
            path.parent.mkdir(parents=True, exist_ok=True)
            # Bound disk use without accumulating rotated versions.
            mode = "w" if path.exists() and path.stat().st_size > 1024 * 1024 else "a"
            with path.open(mode) as stream:
                stream.write(json.dumps(row, ensure_ascii=False) + "\n")
        except OSError as error:
            self.get_logger().warn("Could not save feedback context: " + str(error))

    def publish_odom(self):
        """用真实反馈同时发布里程计与 odom → base_link 变换。"""
        m = Odometry()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = "odom"
        m.child_frame_id = "base_link"
        m.pose.pose.position.x = self.x
        m.pose.pose.position.y = self.y
        m.pose.pose.orientation.z = math.sin(self.yaw / 2)
        m.pose.pose.orientation.w = math.cos(self.yaw / 2)
        m.twist.twist.linear.x, m.twist.twist.linear.y, m.twist.twist.angular.z = self.v
        for i, value in (
            (0, 0.001),
            (7, 0.001),
            (14, 1e6),
            (21, 1e6),
            (28, 1e6),
            (35, 0.01),
        ):
            m.pose.covariance[i] = value
            m.twist.covariance[i] = value
        self.pub.publish(m)
        t = TransformStamped()
        t.header = m.header
        t.child_frame_id = m.child_frame_id
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.rotation = m.pose.pose.orientation
        if self.parameter_value("odom_tf"):
            self.tf.sendTransform(t)

    def tick(self):
        """串口轮询、状态请求及固定周期指令发送；失效时输出零速。"""
        now = time.monotonic()
        try:
            # A newly arrived batch must not hide an already missed deadline.
            self.check_feedback_timeout(now)
            data = self.ser.read(self.ser.in_waiting)
            self.audit_bytes("rx", data)
            for f in self.parser.feed(data):
                self.frame(f, now)
            if now - self.last_poll >= 0.02:
                self.write(request(0x11))
                self.last_poll = now
            if now - self.last_battery >= 1.0:
                self.write(request(7))
                self.last_battery = now
            if now - self.last_tx >= 0.05:
                self.write(velocity(*self.output_command(now)))
                self.last_tx = now
        except (serial.SerialException, OSError) as e:
            self.command = (0.0, 0.0, 0.0)
            self.cmd_time = 0.0
            # Do not fake odometry or resume automatically after loss of the base.
            raise RuntimeError(
                "Chassis serial failed; restart hardware explicitly: " + str(e)
            )

    def check_feedback_timeout(self, now):
        """Latch a feedback gap while enabled; recovery never re-enables motion."""
        if (
            self.rx
            and now - self.rx >= FEEDBACK_TIMEOUT
            and not self.feedback_fault
            and self.parameter_value("motion_enabled")
        ):
            self.fail_feedback("velocity feedback timeout", b"")

    def output_command(self, now):
        """No output during quarantine/fault, or with stale data/commands."""
        valid = (
            not self.feedback_fault
            and not self.feedback_pending
            and self.parameter_value("motion_enabled")
            and now - self.cmd_time < self.parameter_value("cmd_timeout")
            and now - self.rx < FEEDBACK_TIMEOUT
        )
        return self.command if valid else (0.0, 0.0, 0.0)

    def status(self):
        self.diag.publish(
            String(
                data="feedback_age=%.3f crc_errors=%d rejected=%d isolated=%d pending=%d recovery=%d fault=%s"
                % (
                    time.monotonic() - self.rx,
                    self.parser.bad_crc,
                    self.feedback_rejected,
                    self.feedback_isolated,
                    int(self.feedback_pending),
                    self.recovery_streak,
                    self.feedback_fault or "none",
                )
            )
        )

    def close(self):
        try:
            for _ in range(3):
                self.write(velocity(0, 0, 0))
            self.ser.close()
        except Exception:
            pass
        if self.audit:
            self.audit.close()


def main(args=None):
    rclpy.init(args=args)
    n = None
    try:
        n = BaseDriver()
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        if n:
            n.close()
            n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
