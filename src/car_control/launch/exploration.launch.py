"""Cartographer live-map navigation with the explicitly started explorer.

The adapted upstream explorer defaults to autostart=false. Console services own
arming and the control lease; hardware should start motion_enabled:=false.
"""

import importlib.util
from pathlib import Path

from car_control.common import acquire_process_lock
from car_control.collision import load_collision_settings, footprint_polygon
from car_control.paths import project_root
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

_map_owner = None


def load_launch(name):
    spec = importlib.util.spec_from_file_location(
        "car_exploration_" + name, Path(__file__).with_name(name + ".launch.py")
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


# Keep module references alive: mapping owns temporary Cartographer config.
_mapping = load_launch("mapping")
_navigation = load_launch("navigation")


def exploration_nodes(context):
    global _map_owner
    _map_owner = acquire_process_lock("map_owner")
    root = project_root()
    use_sim_time = _mapping.boolean_argument(context, "use_sim_time")
    use_odometry = _mapping.boolean_argument(context, "use_odometry")
    state = LaunchConfiguration("state").perform(context)
    collision = load_collision_settings(root)
    return [
        Node(
            package="car_control",
            executable="mapping_input",
            output="screen",
            parameters=[
                {"use_sim_time": use_sim_time, "require_odometry": use_odometry}
            ],
        ),
        *_mapping.cartographer_nodes(root, state, use_odometry, use_sim_time),
        *_navigation.nav2_nodes(root, exploration=True, use_sim_time=use_sim_time),
        Node(
            package="car_control",
            executable="exploration_supervisor",
            name="car_exploration_supervisor",
            output="screen",
            parameters=[{"use_sim_time": use_sim_time}],
        ),
        Node(
            package="explore_lite",
            executable="explore",
            name="explore_node",
            output="screen",
            parameters=[
                str(root / "config/exploration.yaml"),
                {
                    "use_sim_time": use_sim_time,
                    "footprint": str(footprint_polygon(collision)),
                    "footprint_padding": collision["stop_margin"],
                },
            ],
        ),
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("use_sim_time", default_value="false"),
            DeclareLaunchArgument(
                "use_odometry",
                default_value="true",
                description="True: hardware owns odom TF; false requires odom_tf:=false",
            ),
            DeclareLaunchArgument("state", default_value=""),
            SetEnvironmentVariable(
                "CYCLONEDDS_URI", "file://" + str(project_root() / "config/cyclonedds.xml")
            ),
            OpaqueFunction(function=exploration_nodes),
        ]
    )
