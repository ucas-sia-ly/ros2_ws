"""Start only this car's lidar; normal whole-car startup uses lidar_watch."""

from pathlib import Path
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    config = Path(get_package_share_directory("rplidar_ros")) / "config/lidar.yaml"
    settings = yaml.safe_load(config.read_text())["/**"]["ros__parameters"]
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "port",
                default_value=settings["serial_port"],
                description="Lidar serial device; defaults to config/lidar.yaml",
            ),
            Node(
                package="rplidar_ros",
                executable="rplidar_composition",
                name="car_lidar",
                output="screen",
                parameters=[str(config), {"serial_port": LaunchConfiguration("port")}],
            ),
        ]
    )
