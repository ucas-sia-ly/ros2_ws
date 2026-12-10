"""Short supervised pulse through the command router."""

from .paths import log_directory
import argparse
import json
import math
import threading
import time
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from std_srvs.srv import Trigger
from .common import SENSOR, yaw, wait, require_motion_enabled
from .motion import load_settings, GATE_SETTLE_SECONDS as GATE_STARTUP_SECONDS


# The gate holds zero output for 0.75 s after arming. Allow two timer
# intervals of margin while keeping the manual lease alive at zero speed.
GATE_SETTLE_SECONDS = GATE_STARTUP_SECONDS + 0.10
COMMAND_PERIOD_SECONDS = 0.05


def publish_pulse(pub, lease, state, command, duration):
    zero = Twist()
    heartbeat = String(data="manual")
    armed_at = time.monotonic()
    send_at = armed_at + GATE_SETTLE_SECONDS
    started_at = None
    while True:
        now = time.monotonic()
        gate = state.get("gate", {})
        if now - armed_at > 0.7 and now - state.get("gate_time", 0) > 0.7:
            raise RuntimeError("gate feedback stale")
        if now - armed_at > 0.5 and gate.get("mode") == "disarmed":
            raise RuntimeError(str(gate))
        if now >= send_at:
            if started_at is None:
                started_at = now
            remaining = duration - (now - started_at)
            if remaining <= 0:
                break
            message = command
            wait_seconds = min(COMMAND_PERIOD_SECONDS, remaining)
        else:
            message = zero
            wait_seconds = min(COMMAND_PERIOD_SECONDS, send_at - now)
        lease.publish(heartbeat)
        pub.publish(message)
        time.sleep(wait_seconds)


def main(args=None):
    settings = load_settings()
    p = argparse.ArgumentParser()
    p.add_argument("--axis", choices=["x", "y", "yaw"], default="x")
    p.add_argument("--value", type=float, default=None)
    p.add_argument("--duration", type=float, default=1.0)
    p.add_argument("--execute", action="store_true")
    a = p.parse_args(args)
    if not a.execute:
        raise SystemExit("Physical pulse requires --execute")
    speed_key = {"x": "teleop_linear", "y": "teleop_lateral", "yaw": "teleop_angular"}[
        a.axis
    ]
    cap_key = {"x": "max_x", "y": "max_y", "yaw": "max_angular"}[a.axis]
    if a.value is None:
        a.value = settings[speed_key]
    if (
        not math.isfinite(a.duration)
        or not 0 < a.duration <= settings["pulse_max_duration"]
        or not math.isfinite(a.value)
        or not 0 < abs(a.value) <= settings[cap_key]
    ):
        p.error(
            "Pulse settings: speed <= %.3f, duration <= %.1fs"
            % (settings[cap_key], settings["pulse_max_duration"])
        )
    rclpy.init()
    n = Node("car_pulse")
    state = {}
    samples = []

    def odom(m):
        state["odom"] = m
        p = m.pose.pose
        samples.append(
            {
                "time": time.time(),
                "pose": [p.position.x, p.position.y, yaw(p.orientation)],
            }
        )

    def scan(m):
        state["scan"] = {
            "angle_min": m.angle_min,
            "angle_increment": m.angle_increment,
            "ranges": [v if math.isfinite(v) else None for v in m.ranges],
        }

    n.create_subscription(Odometry, "/odom", odom, SENSOR)
    n.create_subscription(LaserScan, "/scan", scan, SENSOR)
    n.create_subscription(
        String,
        "/car/control_status",
        lambda m: state.update(gate=json.loads(m.data), gate_time=time.monotonic()),
        10,
    )
    worker = threading.Thread(target=rclpy.spin, args=(n,), daemon=True)
    worker.start()
    pub = n.create_publisher(Twist, "/car/manual_cmd", 1)
    lease = n.create_publisher(String, "/car/lease", 1)
    arm = n.create_client(Trigger, "/car/arm_manual")
    stop = n.create_client(Trigger, "/car/disarm")
    armed = False
    result = {
        "axis": a.axis,
        "value": a.value,
        "duration": a.duration,
        "samples": samples,
    }
    try:
        time.sleep(1.0)
        require_motion_enabled(n)
        if not arm.wait_for_service(timeout_sec=3.0):
            raise RuntimeError("No gate")
        result["scan_before"] = state.get("scan")
        r = wait(n, arm.call_async(Trigger.Request()))
        if not r.success:
            raise RuntimeError(r.message)
        armed = True
        command = Twist()
        if a.axis == "x":
            command.linear.x = a.value
        elif a.axis == "y":
            command.linear.y = a.value
        else:
            command.angular.z = a.value
        publish_pulse(pub, lease, state, command, a.duration)
        pub.publish(Twist())
        wait(n, stop.call_async(Trigger.Request()))
        armed = False
        time.sleep(0.7)
        result["scan_after"] = state.get("scan")
        result["gate"] = state.get("gate")
        result["result"] = "COMPLETED"
    except Exception as e:
        result["result"] = "STOPPED"
        result["error"] = str(e)
    finally:
        pub.publish(Twist())
        if armed:
            try:
                wait(n, stop.call_async(Trigger.Request()), 2.0)
            except Exception:
                pass
        out = log_directory() / ("pulse_" + time.strftime("%Y%m%d_%H%M%S") + ".json")
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text(json.dumps(result, indent=2))
        print(
            json.dumps(
                {
                    "result": result["result"],
                    "log": str(out),
                    "error": result.get("error"),
                }
            )
        )
        rclpy.shutdown()
        worker.join(timeout=2)
        n.destroy_node()
    if result["result"] != "COMPLETED":
        raise SystemExit(2)
