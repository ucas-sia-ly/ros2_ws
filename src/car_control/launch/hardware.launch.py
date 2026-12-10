"""Start one hardware group and stop the group if its chassis driver exits."""

import math
import yaml
from car_control.common import acquire_process_lock, BASE_SERIAL_PORT
from car_control.paths import project_root
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    OpaqueFunction,
    RegisterEventHandler,
    EmitEvent,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

_hardware_lock = None


def require_single_hardware(context):
    global _hardware_lock
    _hardware_lock = acquire_process_lock("hardware")
    return []


def laser_transform():
    """Configuration uses roll/pitch/yaw; Foxy expects yaw/pitch/roll."""
    mount = yaml.safe_load((project_root() / "config/sensors.yaml").read_text())[
        "laser"
    ]
    xyz, rpy = mount["xyz"], mount["rpy"]
    if (
        len(xyz) != 3
        or len(rpy) != 3
        or not all(math.isfinite(float(value)) for value in xyz + rpy)
    ):
        raise ValueError("laser xyz/rpy must each contain three finite numbers")
    return [str(value) for value in xyz + list(reversed(rpy))] + ["base_link", "laser"]


def shutdown_with_base(base):
    return RegisterEventHandler(
        OnProcessExit(
            target_action=base,
            on_exit=[
                EmitEvent(
                    event=Shutdown(
                        reason="底盘驱动已退出，停止整组硬件，避免残留半套节点"
                    )
                )
            ],
        )
    )


def generate_launch_description():
    base = Node(
        package="car_control",
        executable="base_driver",
        output="screen",
        parameters=[
            {
                name: LaunchConfiguration(name)
                for name in ("port", "motion_enabled", "odom_tf", "serial_audit_path")
            }
        ],
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "port",
                default_value=BASE_SERIAL_PORT,
                description="Stable chassis serial device",
            ),
            DeclareLaunchArgument("motion_enabled", default_value="true"),
            DeclareLaunchArgument(
                "odom_tf",
                default_value="true",
                description="false only for lidar-only Cartographer",
            ),
            DeclareLaunchArgument("serial_audit_path", default_value=""),
            OpaqueFunction(function=require_single_hardware),
            shutdown_with_base(base),
            base,
            Node(package="car_control", executable="command_router", output="screen"),
            Node(package="car_control", executable="lidar_watch", output="screen"),
            Node(
                package="tf2_ros",
                executable="static_transform_publisher",
                name="car_footprint_tf",
                arguments=["0", "0", "0", "0", "0", "0", "base_link", "base_footprint"],
            ),
            Node(
                package="tf2_ros",
                executable="static_transform_publisher",
                name="car_laser_tf",
                arguments=laser_transform(),
            ),
        ]
    )
