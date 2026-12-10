"""Start Cartographer with shared scan checks and explicit TF ownership."""

from pathlib import Path
import tempfile

from ament_index_python.packages import get_package_share_directory
from car_control.common import acquire_process_lock
from car_control.paths import project_root
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

_map_lock = None
_config_directory = None


def boolean_argument(context, name):
    value = LaunchConfiguration(name).perform(context).lower()
    if value not in ("true", "false"):
        raise ValueError(name + " requires true or false")
    return value == "true"


def cartographer_configuration(root, use_odometry):
    global _config_directory
    # Resolve package resources even when official Debian binaries are installed
    # in the workspace rather than their compiled-in /opt/ros prefix.
    defaults = (
        Path(get_package_share_directory("cartographer_ros")).parent
        / "cartographer/configuration_files"
    )
    _config_directory = tempfile.TemporaryDirectory(prefix="car-cartographer-")
    config = Path(_config_directory.name)
    for path in defaults.glob("*.lua"):
        (config / path.name).symlink_to(path)
    (config / "car_base.lua").symlink_to(root / "config/cartographer.lua")
    # Apply mode settings after loading the user's tuning, without rewriting Lua.
    # Scan-only mapping owns odom -> base_link; hardware must use odom_tf:=false.
    mode = "true" if use_odometry else "false"
    provide_odom = "false" if use_odometry else "true"
    published_frame = "odom" if use_odometry else "base_link"
    (config / "car.lua").write_text(
        'include "car_base.lua"\n'
        f"options.use_odometry = {mode}\n"
        f"options.provide_odom_frame = {provide_odom}\n"
        f'options.published_frame = "{published_frame}"\n'
        "return options\n"
    )
    return config


def cartographer_nodes(root, state, use_odometry, use_sim_time):
    config = cartographer_configuration(root, use_odometry)
    arguments = [
        "-configuration_directory",
        str(config),
        "-configuration_basename",
        "car.lua",
    ]
    if state:
        filename = Path(state).expanduser().resolve()
        if filename.suffix != ".pbstream" or not filename.is_file():
            raise ValueError("Cartographer state must be an existing .pbstream file")
        arguments += [
            "-load_state_filename",
            str(filename),
            "-load_frozen_state",
            "true",
        ]
    return [
        Node(
            package="cartographer_ros",
            executable="cartographer_node",
            name="cartographer_node",
            output="screen",
            arguments=arguments,
            parameters=[{"use_sim_time": use_sim_time}],
            remappings=[("scan", "/car/mapping_scan"), ("odom", "/odom")],
        ),
        Node(
            package="cartographer_ros",
            executable="occupancy_grid_node",
            name="cartographer_grid",
            output="screen",
            parameters=[{"use_sim_time": use_sim_time}],
            arguments=["-resolution", "0.05", "-publish_period_sec", "1.0"],
        ),
    ]


def mapping_nodes(context):
    global _map_lock
    _map_lock = acquire_process_lock("map_owner")
    root = project_root()
    use_sim_time = boolean_argument(context, "use_sim_time")
    use_odometry = boolean_argument(context, "use_odometry")
    state = LaunchConfiguration("state").perform(context)
    mappers = cartographer_nodes(root, state, use_odometry, use_sim_time)
    return [
        Node(
            package="car_control",
            executable="mapping_input",
            output="screen",
            parameters=[
                {"use_sim_time": use_sim_time, "require_odometry": use_odometry}
            ],
        ),
        *mappers,
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("use_sim_time", default_value="false"),
            DeclareLaunchArgument(
                "use_odometry",
                default_value="true",
                description="False: Cartographer lidar-only; hardware needs odom_tf:=false",
            ),
            DeclareLaunchArgument(
                "state",
                default_value="",
                description="Cartographer .pbstream state to resume",
            ),
            OpaqueFunction(function=mapping_nodes),
        ]
    )
