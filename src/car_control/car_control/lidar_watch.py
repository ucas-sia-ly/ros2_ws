"""Restart only the lidar subprocess if scan data stops; never re-arm motion."""

import os
import signal
import subprocess
import time
from pathlib import Path
import yaml
import rclpy
from rclpy.node import Node
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from sensor_msgs.msg import LaserScan
from .common import SENSOR, acquire_process_lock


class LidarWatch(Node):
    def __init__(self):
        super().__init__("car_lidar_watch")
        self.process_lock = acquire_process_lock("lidar_watch")
        self.config_path = (
            Path(get_package_share_directory("rplidar_ros")) / "config/lidar.yaml"
        )
        settings = yaml.safe_load(self.config_path.read_text())["/**"][
            "ros__parameters"
        ]
        self.declare_parameter("port", settings["serial_port"])
        self.child = None
        self.received = 0.0
        self.next_start = 0.0
        self.started = 0.0
        self.create_subscription(LaserScan, "/scan", self.scan, SENSOR)
        self.create_timer(0.5, self.tick)

    def scan(self, m):
        self.received = time.monotonic()

    def stop(self):
        child = self.child
        if child and child.poll() is None:
            try:
                os.killpg(child.pid, signal.SIGINT)
            except ProcessLookupError:
                pass
            try:
                child.wait(timeout=2)
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(child.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
                child.wait(timeout=2)
        self.child = None

    def tick(self):
        now = time.monotonic()
        if self.child:
            age = now - max(self.received, self.started)
            if self.child.poll() is not None or age > (
                12.0 if not self.received else 3.0
            ):
                self.get_logger().error(
                    "Lidar stream lost; reopen after 5s. Motion must be re-armed."
                )
                self.stop()
                self.next_start = now + 5.0
                self.received = 0.0
        elif now >= self.next_start and os.path.exists(
            self.get_parameter("port").value
        ):
            binary = (
                get_package_prefix("rplidar_ros")
                + "/lib/rplidar_ros/rplidar_composition"
            )
            self.child = subprocess.Popen(
                [
                    binary,
                    "--ros-args",
                    "-r",
                    "__node:=car_lidar",
                    "--params-file",
                    str(self.config_path),
                    "-p",
                    "serial_port:=" + self.get_parameter("port").value,
                ],
                start_new_session=True,
            )
            self.started = now


def main(args=None):
    rclpy.init(args=args)
    n = LidarWatch()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        # ros2 launch and an enclosing process-group stop may both send SIGINT.
        # Finish child cleanup rather than letting a second signal orphan it.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        n.stop()
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
