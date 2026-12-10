"""Launch AMCL, Nav2 and optional goal/RViz tools under one map owner."""

import math
import yaml

from car_control.collision import load_collision_settings, footprint_polygon
from car_control.common import NAV2_SERVERS, acquire_process_lock
from car_control.motion import load_settings, nav2_overrides
from car_control.paths import project_root
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml

_map_owner = None


def require_map_owner(context):
    global _map_owner
    _map_owner = acquire_process_lock("map_owner")
    return []


def goal_listener(context):
    enabled = LaunchConfiguration("goal_listener").perform(context).lower()
    execute = LaunchConfiguration("execute").perform(context).lower()
    if enabled not in ("true", "false") or execute not in ("true", "false"):
        raise ValueError("goal_listener and execute must be true or false")
    if enabled == "false":
        return []
    arguments = ["--listen"] + (["--execute"] if execute == "true" else [])
    return [
        Node(
            package="car_control",
            executable="navigator",
            arguments=arguments,
            output="screen",
        )
    ]


def nav2_parameters(root, exploration=False):
    collision = load_collision_settings(root)
    config = yaml.safe_load((root / "config/nav2.yaml").read_text())
    yaw_tolerance = config["controller_server"]["ros__parameters"]["goal_checker"]["yaw_goal_tolerance"]
    if (
        isinstance(yaw_tolerance, bool)
        or not isinstance(yaw_tolerance, (int, float))
        or not math.isfinite(yaw_tolerance)
        or not 0 < yaw_tolerance <= math.pi
    ):
        raise ValueError("yaw_goal_tolerance must be finite and in (0, pi]")
    return RewrittenYaml(
        source_file=str(root / "config/nav2.yaml"),
        root_key="",
        param_rewrites={
            # Exploration consumes Cartographer /map; no map filename is needed.
            "yaml_filename": "" if exploration else LaunchConfiguration("map"),
            "default_bt_xml_filename": str(root / "config/navigate.xml"),
            "footprint": str(footprint_polygon(collision)),
            "footprint_padding": str(collision["stop_margin"]),
            # Finish inside the public final-pose bound: the controller and
            # post-action verifier can observe slightly different TF samples.
            "yaw_goal_tolerance": str(0.9 * yaw_tolerance),
            **(
                {
                    "map_subscribe_transient_local": "false",
                    "use_sim_time": LaunchConfiguration("use_sim_time"),
                }
                if exploration
                else {}
            ),
        },
        convert_types=True,
    )


def nav2_nodes(root, exploration=False, use_sim_time=False):
    configured = nav2_parameters(root, exploration=exploration)
    settings = load_settings(root)
    nodes = []
    servers = [
        (package, name)
        for package, name in NAV2_SERVERS
        if not exploration or name not in ("amcl", "map_server")
    ]
    for package, name in servers:
        parameters = [configured]
        if exploration:
            parameters.append({"use_sim_time": use_sim_time})
        if name == "controller_server":
            parameters.append(nav2_overrides(settings))
        nodes.append(
            Node(
                package=package,
                executable=name,
                name=name,
                output="screen",
                parameters=parameters,
                remappings=[("cmd_vel", "/car/planner_cmd")],
            )
        )
    nodes.append(
        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="car_lifecycle",
            output="screen",
            parameters=[
                {
                    "use_sim_time": use_sim_time,
                    "autostart": True,
                    "node_names": [name for _, name in servers],
                }
            ],
        )
    )
    return nodes


def generate_launch_description():
    root = project_root()
    return LaunchDescription(
        [
            OpaqueFunction(function=require_map_owner),
            DeclareLaunchArgument("map", default_value=str(root / "maps/room01.yaml")),
            DeclareLaunchArgument(
                "goal_listener",
                default_value="true",
                description="Listen to RViz /car/goal",
            ),
            DeclareLaunchArgument(
                "execute",
                default_value="false",
                description="Execute clicked goals; false only plans",
            ),
            DeclareLaunchArgument(
                "rviz",
                default_value="false",
                description="Open the car RViz configuration",
            ),
            Node(
                package="car_control",
                executable="localization_monitor",
                output="screen",
            ),
            OpaqueFunction(function=goal_listener),
            Node(
                package="rviz2",
                executable="rviz2",
                arguments=["-d", str(root / "config/car.rviz")],
                condition=IfCondition(LaunchConfiguration("rviz")),
                output="screen",
            ),
            *nav2_nodes(root),
        ]
    )
