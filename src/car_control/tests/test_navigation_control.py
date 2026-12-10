"""Isolated DDS88: relaxed budgets and slow action ACK, no hardware nodes.

Synthetic sensors and a fake Nav2 server exercise the real gate/navigator.
"""

import os

os.environ.update(ROS_DOMAIN_ID="88", ROS_LOCALHOST_ONLY="1")
import json
import math
import threading
import time
from types import SimpleNamespace
import rclpy
from rclpy.action import ActionServer, GoalResponse
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from geometry_msgs.msg import (
    Twist,
    TransformStamped,
    PoseWithCovarianceStamped,
    PoseStamped,
)
from nav_msgs.msg import Odometry
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from rcl_interfaces.msg import Log
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster
from car_control.common import SENSOR, wait
from car_control.command_router import CommandRouter
from car_control.navigator import Navigator

rclpy.init()
g = CommandRouter()
n = Node("navigation_test_source")
server_node = Node("slow_fake_nav2")
server_node.declare_parameter("unused", True)
nav = Navigator(SimpleNamespace(execute=True, listen=False))
e = SingleThreadedExecutor()
se = SingleThreadedExecutor()
for node in (g, n, nav):
    e.add_node(node)
se.add_node(server_node)
odom = n.create_publisher(Odometry, "/odom", SENSOR)
scan = n.create_publisher(LaserScan, "/scan", SENSOR)
amcl = n.create_publisher(PoseWithCovarianceStamped, "/amcl_pose", 10)
cmd = n.create_publisher(Twist, "/car/planner_cmd", 10)
lease = n.create_publisher(String, "/car/lease", 10)
tf = TransformBroadcaster(n)
st = StaticTransformBroadcaster(n)
t = TransformStamped()
t.header.frame_id = "base_footprint"
t.child_frame_id = "laser"
t.transform.rotation.w = 1.0
st.sendTransform(t)
arm = n.create_client(Trigger, "/car/arm_nav")
stop = n.create_client(Trigger, "/car/disarm")
outputs = []
n.create_subscription(Twist, "/car/base_cmd", lambda m: outputs.append(m), 10)
lease_messages = []
n.create_subscription(
    String, "/car/lease", lambda m: lease_messages.append(time.monotonic()), 10
)
renew = False
send_scan = True
finished = False
abort_goal = False
error_pub = n.create_publisher(Log, "/rosout", 10)
ack_modes = []


def feed():
    stamp = n.get_clock().now().to_msg()
    t = TransformStamped()
    t.header.stamp = stamp
    t.header.frame_id = "map"
    t.child_frame_id = "base_footprint"
    t.transform.rotation.w = 1.0
    tf.sendTransform(t)
    o = Odometry()
    o.header.stamp = stamp
    o.pose.pose.orientation.w = 1.0
    odom.publish(o)
    if send_scan:
        s = LaserScan()
        s.header.stamp = stamp
        s.header.frame_id = "laser"
        s.range_min = 0.1
        s.range_max = 8.0
        s.angle_min = -math.pi
        s.angle_increment = math.pi / 180
        s.angle_max = s.angle_min + 359 * s.angle_increment
        s.ranges = [5.0] * 360
        scan.publish(s)
    a = PoseWithCovarianceStamped()
    a.header.stamp = stamp
    a.pose.pose.orientation.w = 1.0
    for i in (0, 7, 35):
        a.pose.covariance[i] = 0.01
    amcl.publish(a)
    v = Twist()
    v.linear.x = 1.0
    v.linear.y = 1.0
    v.angular.z = 2.0
    cmd.publish(v)
    if renew:
        lease.publish(String(data="nav"))


def plan(handle):
    result = ComputePathToPose.Result()
    a = PoseStamped()
    a.header.frame_id = "map"
    a.pose.orientation.w = 1.0
    result.path.poses = [a, handle.request.pose]
    handle.succeed()
    return result


def slow_ack(request):
    time.sleep(1.2)
    ack_modes.append(g.mode)
    return GoalResponse.ACCEPT


def execute(handle):
    global finished
    time.sleep(0.3)
    if abort_goal:
        m = Log()
        m.name, m.level, m.msg = (
            "controller_server",
            40,
            "Failed to make progress (injected)",
        )
        m.stamp = n.get_clock().now().to_msg()
        error_pub.publish(m)
        time.sleep(0.2)
        handle.abort()
        return NavigateToPose.Result()
    finished = True
    handle.succeed()
    return NavigateToPose.Result()


planner = ActionServer(
    server_node, ComputePathToPose, "/compute_path_to_pose", execute_callback=plan
)
action = ActionServer(
    server_node,
    NavigateToPose,
    "/navigate_to_pose",
    execute_callback=execute,
    goal_callback=slow_ack,
)
n.create_timer(0.03, feed)
threads = [threading.Thread(target=x.spin, daemon=True) for x in (e, se)]
for thread in threads:
    thread.start()
report = {}


def check(key, value):
    report[key] = bool(value)
    assert value, (key, g.mode, g.reason)


try:
    time.sleep(1.2)
    renew = True
    r = wait(n, arm.call_async(Trigger.Request()))
    assert r.success, r.message
    g.arm_time -= 10000
    time.sleep(0.3)
    check("continuous_control_supported", g.mode == "nav")
    check(
        "shared_command_settings_applied",
        abs(math.hypot(outputs[-1].linear.x, outputs[-1].linear.y) - nav.motion["max_linear"]) < 1e-6
        and abs(outputs[-1].angular.z - nav.motion["max_angular"]) < 1e-6,
    )
    wait(n, stop.call_async(Trigger.Request()))
    renew = False
    nav.args.execute = False
    result = nav.execute([3.0, 0.0, 0.0])
    check(
        "three_meter_goal_and_path_accepted",
        result["result"] == "PLANNED_OUTPUT_ISOLATED",
    )
    for value in (float("nan"), float("inf")):
        bad = PoseStamped()
        bad.header.frame_id = "map"
        bad.header.stamp = n.get_clock().now().to_msg()
        bad.pose.orientation.w = value
        nav.on_goal(bad)
    check("nonfinite_quaternions_rejected", nav.queue.empty())
    nav.args.execute = True
    # A fake base readiness check; no BaseDriver instance or serial port is opened.
    nav.base_enabled = lambda: None
    nav.current = lambda: [3.0, 0.0, 0.0] if finished else [0.0, 0.0, 0.0]
    result = nav.execute([3.0, 0.0, 0.0])
    check(
        "lease_survives_slow_action_ack",
        ack_modes == ["nav"] and result["result"] == "SUCCEEDED",
    )
    check(
        "action_output_stops_after_completion",
        g.mode == "disarmed" and not nav.lease_active,
    )
    abort_goal = True
    finished = False
    result = nav.execute([3.0, 0.0, 0.0])
    check(
        "aborted_action_explains_controller_error",
        result["result"] == "STOPPED"
        and "ABORTED (6)" in result["error"]
        and "Failed to make progress" in result["error"]
        and result["nav2_errors"],
    )
    check(
        "failure_keeps_last_observed_error",
        result["remaining_distance"] == 3.0 and result["remaining_yaw_error"] == 0.0,
    )
    nav.args.execute = False
    result = nav.execute([3.0, 0.0, 0.0])
    check("old_controller_errors_cleared_on_new_goal", result["nav2_errors"] == [])
    nav.lease_active = True
    # Timer must withhold its heartbeat when navigation sensors disappear.
    send_scan = False
    time.sleep(0.6)
    count = len(lease_messages)
    time.sleep(0.3)
    check("stale_scan_withholds_lease", len(lease_messages) == count)
    check(
        "no_driver_instantiated",
        all(node.get_name() != "car_base" for node in (g, n, nav, server_node)),
    )
    report["passed"] = True
    print(json.dumps(report, indent=2))
finally:
    nav.lease_active = False
    g.off("test complete")
    for executor in (e, se):
        executor.shutdown()
    for thread in threads:
        thread.join(timeout=3)
    planner.destroy()
    action.destroy()
    nav.plan_client.destroy()
    nav.nav_client.destroy()
    for node in (g, n, nav, server_node):
        node.destroy_node()
    rclpy.shutdown()
