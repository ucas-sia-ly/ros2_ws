import fcntl
import os
import math
import time
from geometry_msgs.msg import PoseStamped
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy

# Stable identity of this chassis; ttyUSB numbers change after reconnect/reboot.
BASE_SERIAL_PORT = "/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0"

# Shared server identities for launch and diagnostic lifecycle checks.
NAV2_SERVERS = (
    ("nav2_map_server", "map_server"),
    ("nav2_amcl", "amcl"),
    ("nav2_planner", "planner_server"),
    ("nav2_controller", "controller_server"),
    ("nav2_bt_navigator", "bt_navigator"),
)
SENSOR = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
LATCHED = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)


def angle(x):
    return math.atan2(math.sin(x), math.cos(x))


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def seconds(t):
    return t.sec + t.nanosec * 1e-9


def pose(node, x, y, w):
    p = PoseStamped()
    p.header.frame_id = "map"
    p.header.stamp = node.get_clock().now().to_msg()
    p.pose.position.x = float(x)
    p.pose.position.y = float(y)
    p.pose.orientation.z = math.sin(w / 2)
    p.pose.orientation.w = math.cos(w / 2)
    return p


def wait(node, future, timeout=10.0):
    # An executor must spin elsewhere for futures to complete.
    end = time.monotonic() + timeout
    while not future.done() and time.monotonic() < end:
        time.sleep(0.02)
    if not future.done():
        raise RuntimeError("ROS service/action timeout")
    if future.exception():
        raise future.exception()
    return future.result()


def require_motion_enabled(node):
    """Do not report a successful movement when the driver is output-disabled."""
    from rcl_interfaces.srv import GetParameters

    client = node.create_client(GetParameters, "/car_base/get_parameters")
    try:
        if not client.wait_for_service(timeout_sec=3.0):
            raise RuntimeError("no base configuration service")
        request = GetParameters.Request()
        request.names = ["motion_enabled"]
        values = wait(node, client.call_async(request), 3.0).values
        if len(values) != 1 or values[0].type != 1 or not values[0].bool_value:
            raise RuntimeError(
                "底盘 motion_enabled=false，当前仅静止检查；启用运动后再运行控制命令。"
            )
    finally:
        node.destroy_client(client)


def acquire_process_lock(name):
    """One owner per ROS domain; independent test domains remain isolated."""
    domain = int(os.environ.get("ROS_DOMAIN_ID", "0"))
    handle = open("/tmp/car_%s_%d.lock" % (name, domain), "a")
    try:
        fcntl.flock(handle, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        handle.close()
        raise RuntimeError(
            "%s 已在 ROS 域 %d 运行，请使用现有会话，勿重复启动" % (name, domain)
        ) from None
    return handle
