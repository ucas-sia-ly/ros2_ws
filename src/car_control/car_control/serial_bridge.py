"""External master serial -> protected router input; never arms the chassis."""

import math
import os
import time
import serial
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from .common import acquire_process_lock
from .master_protocol import MasterParser, canonical_command

MAPPING_PARAMETERS = (
    "invert_angular_z",
    "z_as_lateral",
    "invert_lateral_from_z",
    "cmd_deadband",
)


class SerialBridge(Node):
    def __init__(self):
        super().__init__("car_serial_bridge")
        defaults = dict(
            port="/dev/car_master",
            baudrate=115200,
            input_timeout=0.25,
            accept_crc_ff=False,
            invert_angular_z=False,
            z_as_lateral=True,
            invert_lateral_from_z=True,
            cmd_deadband=0.0,
        )
        for key, value in defaults.items():
            self.declare_parameter(key, value)
        values = {key: self.get_parameter(key).value for key in defaults}
        if not os.path.isabs(values["port"]):
            raise ValueError("master port must be an explicit absolute device path")
        self.timeout = float(values["input_timeout"])
        if not math.isfinite(self.timeout) or not 0 < self.timeout <= 0.4:
            raise ValueError("input_timeout must be in (0, 0.4] seconds")
        if not isinstance(values["baudrate"], int) or values["baudrate"] <= 0:
            raise ValueError("baudrate must be a positive integer")
        self.mapping = {key: values[key] for key in MAPPING_PARAMETERS}
        canonical_command((0, 0, 0), **self.mapping)
        self.lock = acquire_process_lock("serial_bridge")
        self.parser = MasterParser(values["accept_crc_ff"])
        self.last_input = None
        self.pub = self.create_publisher(Twist, "/car/serial_cmd", 1)
        self.lease = self.create_publisher(String, "/car/lease", 1)
        self.ser = serial.Serial(
            values["port"], values["baudrate"], timeout=0, exclusive=True
        )
        # Ignore buffered commands from before this process was ready.
        self.ser.reset_input_buffer()
        self.create_timer(0.01, self.tick)
        self.get_logger().info(
            "Master input opened %s; use /car/arm_serial explicitly to enable control"
            % values["port"]
        )

    def publish_command(self, velocity):
        message = Twist()
        message.linear.x, message.linear.y, message.angular.z = map(float, velocity)
        self.pub.publish(message)

    def tick(self):
        now = time.monotonic()
        try:
            waiting = self.ser.in_waiting
            if waiting > 4096:
                # Discard backlog instead of replaying an old movement stream.
                self.ser.reset_input_buffer()
                self.parser.buffer.clear()
                self.last_input = None
                self.publish_command((0, 0, 0))
                self.get_logger().warn("Master input backlog discarded")
                return
            commands = self.parser.feed(self.ser.read(waiting))
            if commands:
                command = canonical_command(commands[-1], **self.mapping)
                self.last_input = now
                self.publish_command(command)
                # Only valid newly received frames renew control. Zeros on a
                # timeout never renew the lease and never arm the router.
                self.lease.publish(String(data="serial"))
            elif self.last_input is None or now - self.last_input > self.timeout:
                self.publish_command((0, 0, 0))
        except (serial.SerialException, OSError) as error:
            self.last_input = None
            self.publish_command((0, 0, 0))
            raise RuntimeError(
                "Master serial input failed; restart explicitly: " + str(error)
            )

    def close(self):
        self.publish_command((0, 0, 0))
        self.ser.close()
        self.lock.close()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = SerialBridge()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node:
            node.close()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
