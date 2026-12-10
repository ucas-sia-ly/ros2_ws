"""ROS2 integration on isolated DDS domain 88, localhost; NO base/hardware.
Synthetic commands/scan only, asserting sole gate output and latch semantics.
"""

import os

os.environ["ROS_DOMAIN_ID"] = "88"
os.environ["ROS_LOCALHOST_ONLY"] = "1"
import json, math, threading, time
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rcl_interfaces.srv import SetParameters
from rclpy.executors import SingleThreadedExecutor
from geometry_msgs.msg import TransformStamped, Twist
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from std_srvs.srv import Trigger
from car_control.command_router import CommandRouter
from car_control.common import SENSOR, wait
from tf2_ros import StaticTransformBroadcaster

rclpy.init()
g = CommandRouter()
n = Node("footprint_test_source")
st = StaticTransformBroadcaster(n)
mount = TransformStamped()
mount.header.frame_id = "base_footprint"
mount.child_frame_id = "laser"
mount.transform.rotation.w = 1.0
st.sendTransform(mount)
e = SingleThreadedExecutor()
e.add_node(g)
e.add_node(n)
s = n.create_publisher(LaserScan, "/scan", SENSOR)
o = n.create_publisher(Odometry, "/odom", SENSOR)
c = n.create_publisher(Twist, "/car/manual_cmd", 10)
serial_cmd = n.create_publisher(Twist, "/car/serial_cmd", 10)
lease = n.create_publisher(String, "/car/lease", 10)
base = n.create_publisher(String, "/car/base_status", 10)
outputs = []
n.create_subscription(Twist, "/car/base_cmd", lambda m: outputs.append(m), 10)
arm = n.create_client(Trigger, "/car/arm_manual")
serial_arm = n.create_client(Trigger, "/car/arm_serial")
stop = n.create_client(Trigger, "/car/disarm")
parameters = n.create_client(SetParameters, "/car_command_router/set_parameters")
scene = "clear"
command = (0.3, 0.3, 0.8)
measured = (0.0, 0.0, 0.0)
send_scan = True
finite_scan = True
send_odom = True
send_lease = True
fault = "none"
input_mode = "manual"


def feed():
    stamp = n.get_clock().now().to_msg()
    base.publish(String(data="feedback_age=0.000 crc_errors=0 fault=" + fault))
    if send_scan:
        m = LaserScan()
        m.header.stamp = stamp
        m.header.frame_id = "laser"
        m.range_min = 0.1
        m.range_max = 8.0
        m.angle_min = -math.pi
        m.angle_increment = 2 * math.pi / 360
        m.angle_max = m.angle_min + 359 * m.angle_increment
        ranges = []
        for i in range(360):
            a = m.angle_min + i * m.angle_increment
            value = 2.0
            if scene == "blocked":
                value = 0.2
            if scene == "rear" and math.cos(a) < -0.15:
                value = 0.29 / -math.cos(a)
            ranges.append(float(value))
        m.ranges = ranges if finite_scan else [math.inf] * len(ranges)
        s.publish(m)
    m = Odometry()
    m.header.stamp = stamp
    m.pose.pose.orientation.w = 1.0
    m.twist.twist.linear.x, m.twist.twist.linear.y, m.twist.twist.angular.z = measured
    if send_odom:
        o.publish(m)
    m = Twist()
    m.linear.x, m.linear.y, m.angular.z = command
    (serial_cmd if input_mode == "serial" else c).publish(m)
    if send_lease:
        lease.publish(String(data=input_mode))


n.create_timer(0.04, feed)
worker = threading.Thread(target=e.spin, daemon=True)
worker.start()
report = {}


def check(name, condition):
    report[name] = bool(condition)
    assert condition, (name, g.mode, g.reason)


def enable():
    r = wait(n, arm.call_async(Trigger.Request()))
    assert r.success, r.message


def set_collision(value):
    request = SetParameters.Request()
    request.parameters = [Parameter("collision_enabled", value=value).to_parameter_msg()]
    return wait(n, parameters.call_async(request)).results[0]


def stopped():
    return g.mode == "disarmed" and all(
        abs(v) < 1e-9
        for v in (outputs[-1].linear.x, outputs[-1].linear.y, outputs[-1].angular.z)
    )


try:
    time.sleep(1)
    check("startup_disarmed", stopped())
    for topic in ("/car/manual_cmd", "/car/planner_cmd", "/car/serial_cmd", "/car/lease"):
        endpoints = [info for info in g.get_subscriptions_info_by_topic(topic)
                     if info.node_name == "car_command_router"]
        check("latest_only_" + topic.rsplit("/", 1)[-1],
              len(endpoints) == 1 and endpoints[0].qos_profile.depth == 1)
    scan_endpoint = next(info for info in g.get_subscriptions_info_by_topic("/scan")
                         if info.node_name == "car_command_router")
    check("sensor_qos_preserved", scan_endpoint.qos_profile.depth == SENSOR.depth
          and scan_endpoint.qos_profile.reliability == SENSOR.reliability)
    check("parked_collision_change_allowed", set_collision(False).successful
          and not g.get_parameter("collision_enabled").value)
    check("parked_collision_restore_allowed", set_collision(True).successful
          and g.get_parameter("collision_enabled").value)
    enable()
    check("armed_collision_change_rejected", not set_collision(False).successful
          and g.get_parameter("collision_enabled").value)
    time.sleep(1.2)
    nz = [m for m in outputs if m.linear.x > 0]
    check(
        "far_commands_clamped",
        bool(nz)
        and all(
            math.hypot(m.linear.x, m.linear.y) <= g.settings["max_linear"] + 1e-6
            and abs(m.angular.z) <= g.settings["max_angular"] + 1e-6
            for m in nz
        ),
    )
    scene = "blocked"
    time.sleep(0.3)
    check(
        "near_obstacle_stops_without_disarming",
        g.mode == "manual" and outputs[-1].linear.x == 0,
    )
    response = wait(n, stop.call_async(Trigger.Request()))
    check("explicit_stop_zeros_output", response.success and stopped())
    command = (0.04, 0.0, 0.0)
    enable()
    time.sleep(0.25)
    check("arming_with_near_obstacle_retains_startup_delay", outputs[-1].linear.x == 0)
    time.sleep(0.85)
    check(
        "arming_with_near_obstacle_keeps_zero_output",
        g.mode == "manual" and outputs[-1].linear.x == 0,
    )
    scene = "rear"
    command = (-0.04, 0.0, 0.0)
    time.sleep(0.25)
    check(
        "rear_wall_blocks_reverse",
        g.mode == "manual" and outputs[-1].linear.x == 0,
    )
    command = (0.04, 0.0, 0.0)
    time.sleep(0.25)
    check("retreat_from_rear_wall_allowed", outputs[-1].linear.x > 0)
    fault = "synthetic feedback fault"
    time.sleep(0.25)
    check(
        "base_feedback_fault_disarms", stopped() and "base feedback fault" in g.reason
    )
    fault = "none"
    time.sleep(0.3)
    check("base_feedback_recovery_does_not_rearm", stopped())
    enable()
    time.sleep(1.1)
    send_scan = False
    time.sleep(0.5)
    check(
        "stale_scan_disarms_manual",
        stopped() and "stale scan" in g.reason,
    )
    send_scan = True
    time.sleep(0.5)
    enable()
    send_odom = False
    time.sleep(0.5)
    check("stale_odometry_disarms", stopped() and "stale odom" in g.reason)
    send_odom = True
    time.sleep(0.5)
    check("odometry_recovery_does_not_rearm", stopped())
    enable()
    send_lease = False
    time.sleep(0.6)
    check("lease_expiry_disarms", stopped() and "lease expired" in g.reason)
    send_lease = True
    time.sleep(0.15)
    enable()
    finite_scan = False
    time.sleep(0.2)
    check("all_infinite_scan_disarms_manual", stopped()
          and "insufficient scan points" in g.reason)
    response = wait(n, arm.call_async(Trigger.Request()))
    check("all_infinite_scan_cannot_arm_manual", not response.success
          and "insufficient scan points" in response.message)
    response = wait(n, serial_arm.call_async(Trigger.Request()))
    check("all_infinite_scan_cannot_arm_serial", not response.success
          and "insufficient scan points" in response.message)
    finite_scan = True
    scene = "clear"
    input_mode = "serial"
    send_lease = False
    time.sleep(0.5)
    check("serial_input_does_not_auto_arm", stopped())
    response = wait(n, serial_arm.call_async(Trigger.Request()))
    check("serial_without_valid_frame_lease_cannot_arm", not response.success)
    send_lease = True
    time.sleep(0.3)
    response = wait(n, serial_arm.call_async(Trigger.Request()))
    check("serial_explicit_arm", response.success)
    time.sleep(1.1)
    check("serial_uses_same_router", g.mode == "serial" and outputs[-1].linear.x > 0)
    send_lease = False
    time.sleep(0.6)
    check("serial_lease_loss_disarms", stopped())
    report["passed"] = all(report.values())
finally:
    print(json.dumps(report, indent=2))
    e.shutdown()
    worker.join(timeout=2)
    g.destroy_node()
    n.destroy_node()
    rclpy.shutdown()
