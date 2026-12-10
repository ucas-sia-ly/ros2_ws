"""Read-only diagnostics and explicit pose/stop commands for the car."""

import argparse
import json
import math
import time
from pathlib import Path
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry, OccupancyGrid
from geometry_msgs.msg import PoseWithCovarianceStamped
from std_msgs.msg import String
from std_srvs.srv import Trigger, Empty
from lifecycle_msgs.srv import GetState
from rcl_interfaces.srv import GetParameters
from tf2_ros import Buffer, TransformListener
from rclpy.time import Time
from .common import NAV2_SERVERS, SENSOR, LATCHED, seconds, yaw
from .motion import load_settings


def parse_args(args):
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "command",
        choices=["status", "snapshot", "pose", "stop", "rviz-frame", "mapping-status"],
    )
    parser.add_argument("values", nargs="*", type=float)
    parser.add_argument("--seconds", type=float, default=10.0)
    parser.add_argument("--output")
    parser.add_argument("--position-variance", type=float, default=0.04)
    parser.add_argument("--yaw-variance", type=float, default=0.07)
    return parser.parse_args(args)


def spin_for(node, duration):
    deadline = time.monotonic() + duration
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)


def show_rviz_frame(node, args):
    # Give discovery time to distinguish hardware from mapping/navigation.
    spin_for(node, 2.0)
    print("map" if node.count_publishers("/map") else "odom")


def show_mapping_status(node, args):
    state = {}
    node.create_subscription(
        String, "/car/mapping_status", lambda message: state.update(mapping=message), 10
    )
    spin_for(node, args.seconds)
    if "mapping" not in state:
        raise RuntimeError("未收到建图状态；请先运行 car map")
    print(json.dumps(json.loads(state["mapping"].data), ensure_ascii=False, indent=2))


def stop_motion(node, args):
    client = node.create_client(Trigger, "/car/disarm")
    if not client.wait_for_service(timeout_sec=3.0):
        raise RuntimeError("gate is not running")
    future = client.call_async(Trigger.Request())
    rclpy.spin_until_future_complete(node, future, timeout_sec=3.0)
    if not future.done():
        raise RuntimeError("stop service timeout")
    print(future.result().message)


def send_initial_pose(node, args):
    if len(args.values) != 3 or not all(math.isfinite(v) for v in args.values):
        raise RuntimeError("pose X Y YAW_RAD required")
    publisher = node.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
    deadline = time.monotonic() + 5
    while publisher.get_subscription_count() == 0 and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
    if publisher.get_subscription_count() == 0:
        raise RuntimeError("No AMCL initialpose subscriber")
    message = PoseWithCovarianceStamped()
    message.header.frame_id = "map"
    message.header.stamp = node.get_clock().now().to_msg()
    message.pose.pose.position.x, message.pose.pose.position.y = args.values[:2]
    message.pose.pose.orientation.z = math.sin(args.values[2] / 2)
    message.pose.pose.orientation.w = math.cos(args.values[2] / 2)
    if not 0 < args.position_variance <= 1 or not 0 < args.yaw_variance <= 1:
        raise RuntimeError("invalid variance")
    message.pose.covariance[0] = message.pose.covariance[7] = args.position_variance
    message.pose.covariance[35] = args.yaw_variance
    publisher.publish(message)
    deadline = time.monotonic() + 0.7
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
    print("Initial pose sent. Verify scan-map alignment.")


def sensor_summary(state, now):
    result = {}
    for key in ("gate", "base"):
        if key in state:
            result[key] = state[key].data
    if "scan" in state:
        scan = state["scan"]
        valid_ranges = [
            distance
            for distance in scan.ranges
            if math.isfinite(distance) and scan.range_min < distance < scan.range_max
        ]
        result["scan"] = {
            "stamp_age": now - seconds(scan.header.stamp),
            "frame": scan.header.frame_id,
            "angle_min": scan.angle_min,
            "angle_increment": scan.angle_increment,
            "range_min": scan.range_min,
            "range_max": scan.range_max,
            "nearest": min(valid_ranges) if valid_ranges else None,
            "valid_points": len(valid_ranges),
            "ranges": [
                distance if math.isfinite(distance) else None
                for distance in scan.ranges
            ],
        }
    if "odom" in state:
        odometry = state["odom"]
        velocity = odometry.twist.twist
        pose = odometry.pose.pose
        result["odom"] = {
            "stamp_age": now - seconds(odometry.header.stamp),
            "pose": [pose.position.x, pose.position.y, yaw(pose.orientation)],
            "velocity": [velocity.linear.x, velocity.linear.y, velocity.angular.z],
        }
    if "amcl" in state:
        amcl = state["amcl"]
        pose = amcl.pose.pose
        result["amcl"] = {
            "pose": [pose.position.x, pose.position.y, yaw(pose.orientation)],
            "covariance": list(amcl.pose.covariance),
        }
    if "map" in state:
        grid = state["map"]
        result["map"] = {
            "width": grid.info.width,
            "height": grid.info.height,
            "resolution": grid.info.resolution,
            "stamp": seconds(grid.header.stamp),
            "known_cells": sum(cell >= 0 for cell in grid.data),
        }
    if "feedback" in state:
        result["feedback"] = json.loads(state["feedback"].data)
    result["localization"] = (
        json.loads(state["localization"].data) if "localization" in state else None
    )
    result["rviz_goal_listener"] = (
        json.loads(state["navigation"].data) if "navigation" in state else None
    )
    result["localization_accuracy_verified"] = False
    return result


def check_navigation(node, state, arrivals, now, tfbuf, lifecycle, base_future, result):
    """Add readiness findings without claiming calibrated localization accuracy."""
    blockers = []
    if "base" in state:
        fault = state["base"].data.partition(" fault=")[2]
        if fault and fault != "none":
            blockers.append("底盘反馈暂不可用：" + fault)
    for key, limit in (("scan", 0.3), ("odom", 0.25)):
        if key not in state or time.monotonic() - arrivals[key][-1] > limit:
            blockers.append(
                "没有连续雷达扫描 /scan" if key == "scan" else "没有连续底盘反馈 /odom"
            )
        elif not -0.1 < now - seconds(state[key].header.stamp) < 0.5:
            blockers.append(key + " 时间戳不新鲜")
    if "scan" in result and result["scan"]["valid_points"] < 100:
        blockers.append("有效激光点不足")
    try:
        transform = tfbuf.lookup_transform("map", "base_footprint", Time())
        if not -0.3 < now - seconds(transform.header.stamp) < 0.7:
            raise RuntimeError("定位变换超时")
        result["map_pose"] = [
            transform.transform.translation.x,
            transform.transform.translation.y,
            yaw(transform.transform.rotation),
        ]
    except Exception:
        blockers.append("缺少有效地图定位；需要扫描和 AMCL 初始位置")
    result["lifecycle"] = {
        name: (
            future.result().current_state.label
            if future and future.done() and future.result()
            else "unavailable"
        )
        for name, (_, future) in lifecycle.items()
    }
    inactive = [
        name for name, value in result["lifecycle"].items() if value != "active"
    ]
    if inactive:
        blockers.append("Nav2 节点尚未 active：" + ", ".join(inactive))
    if base_future and base_future.done() and base_future.result():
        values = base_future.result().values
        result["motion_enabled"] = (
            values[0].bool_value if values and values[0].type == 1 else None
        )
        if result["motion_enabled"] is False:
            blockers.append("底盘 motion_enabled=false，当前仅静止检查")
    if "amcl" not in state:
        blockers.append("未收到 AMCL 位姿与协方差")
    else:
        covariance = state["amcl"].pose.covariance
        if not all(
            math.isfinite(covariance[index]) and 0 <= covariance[index] < limit
            for index, limit in ((0, 0.25), (7, 0.25), (35, 0.3))
        ):
            blockers.append("AMCL 定位不确定度过大")
    if result["base_cmd_publishers"] != ["car_command_router"]:
        blockers.append("底盘速度发布源不唯一或不正确")
    result["navigation_ready"] = not blockers
    result["navigation_blockers"] = blockers


def collect_snapshot(node, args):
    state = {}
    counts = {}
    arrivals = {}

    def receive(key, message):
        counts[key] = counts.get(key, 0) + 1
        state[key] = message
        arrivals.setdefault(key, []).append(time.monotonic())

    tfbuf = Buffer()
    tf_listener = TransformListener(tfbuf, node)
    lifecycle = {}
    for _, name in NAV2_SERVERS:
        client = node.create_client(GetState, "/" + name + "/get_state")
        lifecycle[name] = (
            client,
            (
                client.call_async(GetState.Request())
                if client.wait_for_service(timeout_sec=0.1)
                else None
            ),
        )
    base_config = node.create_client(GetParameters, "/car_base/get_parameters")
    base_future = None
    if base_config.wait_for_service(timeout_sec=0.1):
        request = GetParameters.Request()
        request.names = ["motion_enabled"]
        base_future = base_config.call_async(request)
    for key, topic, message_type, qos in [
        ("scan", "/scan", LaserScan, SENSOR),
        ("odom", "/odom", Odometry, SENSOR),
        ("map", "/map", OccupancyGrid, LATCHED),
        ("amcl", "/amcl_pose", PoseWithCovarianceStamped, 10),
        ("gate", "/car/control_status", String, 10),
        ("base", "/car/base_status", String, 10),
        ("feedback", "/car/feedback", String, 10),
        ("localization", "/car/localization_status", String, 10),
        ("navigation", "/car/navigation_status", String, 10),
    ]:
        node.create_subscription(
            message_type, topic, lambda message, k=key: receive(k, message), qos
        )
    refresh = node.create_client(Empty, "/request_nomotion_update")
    if refresh.wait_for_service(timeout_sec=0.5):
        refresh.call_async(Empty.Request())
    begin = time.monotonic()
    spin_for(node, args.seconds)
    now = node.get_clock().now().nanoseconds * 1e-9
    result = {
        "motion_settings": load_settings(),
        "counts": counts,
        "duration": time.monotonic() - begin,
        "nodes": node.get_node_names(),
        "rates": {
            key: (len(times) - 1) / (times[-1] - times[0]) if len(times) > 1 else 0.0
            for key, times in arrivals.items()
        },
        "max_gaps": {
            key: max(
                (later - earlier for earlier, later in zip(times, times[1:])),
                default=0.0,
            )
            for key, times in arrivals.items()
        },
        "base_cmd_publishers": [
            publisher.node_name
            for publisher in node.get_publishers_info_by_topic("/car/base_cmd")
        ],
    }
    result.update(sensor_summary(state, now))
    result["goal_listener_present"] = any(
        subscription.node_name == "car_navigator"
        for subscription in node.get_subscriptions_info_by_topic("/car/goal")
    )
    check_navigation(node, state, arrivals, now, tfbuf, lifecycle, base_future, result)
    return result


def print_status(result):
    blockers = result["navigation_blockers"]
    print("导航数据和节点检查：" + ("通过" if not blockers else "暂未就绪"))
    print("定位精度：未标定；节点检查通过不代表激光与地图重合。")
    if result["localization"]:
        match = result["localization"]
        print(
            "激光/地图一致性：%s，匹配比例=%s"
            % (match["state"], match.get("matched_fraction"))
        )
    else:
        print("激光/地图一致性：未收到诊断；请使用更新后的 car nav 启动。")
    listener = result["rviz_goal_listener"]
    print(
        "RViz 目标监听："
        + (
            listener["mode"] + " / " + listener["state"]
            if listener
            else (
                "检测到监听，旧进程需重启以显示详细状态"
                if result["goal_listener_present"]
                else "未运行，点击目标不会经过导航客户端"
            )
        )
    )
    for message in blockers:
        print("  - " + message)
    if "gate" in result:
        print("避障：手动、串口和导航共用车体外廓检查，导航同时使用 Nav2 避障。")


def show_snapshot(node, args):
    result = collect_snapshot(node, args)
    if args.command == "status":
        print_status(result)
    if args.output:
        Path(args.output).write_text(json.dumps(result, ensure_ascii=False, indent=2))
    summary = dict(result)
    if "scan" in summary:
        summary["scan"] = dict(summary["scan"])
        summary["scan"].pop("ranges")
    print(json.dumps(summary, ensure_ascii=False, indent=2))


def main(args=None):
    options = parse_args(args)
    handlers = {
        "rviz-frame": show_rviz_frame,
        "mapping-status": show_mapping_status,
        "stop": stop_motion,
        "pose": send_initial_pose,
        "status": show_snapshot,
        "snapshot": show_snapshot,
    }
    rclpy.init()
    node = Node("car_tools")
    try:
        handlers[options.command](node, options)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
