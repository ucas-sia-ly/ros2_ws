"""Isolated DDS 88 integration: rejected clicks keep listening; motion fault exits.
No hardware, gate, motion server, or real navigation action is started.
"""

import os

os.environ["ROS_DOMAIN_ID"] = "88"
os.environ["ROS_LOCALHOST_ONLY"] = "1"
import json
from pathlib import Path
import subprocess
import sys
import threading
import time
import tempfile
import shutil

if "--child" in sys.argv:
    import car_control.navigator as nav

    def not_ready(self):
        raise RuntimeError("test: localization not yet available")

    def unexpected_ready(self):
        raise AssertionError("listener must start before localization is ready")

    nav.Navigator.ready = unexpected_ready
    nav.Navigator.health = not_ready
    nav.Navigator.current = lambda self: [0.0, 0.0, 0.0]
    original = nav.Navigator.execute

    def run(self, goal):
        if goal[0] < 1.0:
            return {
                "result": "STOPPED",
                "stage": "execution",
                "error": "injected fault; no motion was started",
            }
        return original(
            self, goal
        )  # Real distance validation rejects before any action/arming.

    nav.Navigator.execute = run
    nav.main(["--listen", "--execute"])
    raise SystemExit(0)

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from std_msgs.msg import String
from rclpy.node import Node

lines = []
results = []
commands = []
leases = []
statuses = []
testroot = tempfile.TemporaryDirectory(prefix="car_listener_test_")
shutil.copytree(Path(os.environ["CAR_ROOT"]) / "config", Path(testroot.name) / "config")
child = subprocess.Popen(
    [sys.executable, __file__, "--child"],
    env=dict(os.environ, CAR_ROOT=testroot.name),
    stdout=subprocess.PIPE,
    stderr=subprocess.STDOUT,
    text=True,
)


def read():
    for line in child.stdout:
        lines.append(line.rstrip())
        try:
            d = json.loads(line)
            if isinstance(d, dict) and "result" in d:
                results.append(d)
        except ValueError:
            pass


reader = threading.Thread(target=read, daemon=True)
reader.start()
rclpy.init()
n = Node("goal_listener_isolated_test")
pub = n.create_publisher(PoseStamped, "/car/goal", 10)
n.create_subscription(Twist, "/car/base_cmd", lambda m: commands.append(m), 10)
n.create_subscription(String, "/car/lease", lambda m: leases.append(m), 10)
n.create_subscription(
    String, "/car/navigation_status", lambda m: statuses.append(json.loads(m.data)), 10
)


def until(condition, timeout=8.0):
    end = time.monotonic() + timeout
    while not condition():
        if time.monotonic() > end:
            raise AssertionError("\n".join(lines))
        rclpy.spin_once(n, timeout_sec=0.05)


def click(x):
    m = PoseStamped()
    m.header.frame_id = "map"
    m.header.stamp = n.get_clock().now().to_msg()
    m.pose.position.x = x
    m.pose.orientation.w = 1.0
    pub.publish(m)


try:
    until(
        lambda: pub.get_subscription_count() == 1
        and any(s.startswith("READY ") for s in lines)
    )
    until(lambda: any(s["state"] == "waiting_localization" for s in statuses))
    for i, x in enumerate((2.0, 3.0), 1):
        click(x)
        until(lambda: len(results) >= i)
        assert (
            results[-1]["result"] == "STOPPED" and results[-1]["stage"] == "validation"
        )
        assert child.poll() is None, "Listener exited on a rejected click"
    click(0.2)
    until(lambda: child.poll() is not None)
    reader.join(timeout=2)
    assert child.returncode == 0
    assert len(results) == 3 and results[-1]["stage"] == "execution"
    assert not commands and not leases, "Unexpected motion/lease output"
    assert any("仍在监听" in s for s in lines)
    assert any("运动控制已结束" in s for s in lines)
    report = {
        "listener_starts_before_initial_pose": True,
        "waiting_localization_reported": True,
        "two_rejected_clicks_still_listening": True,
        "execution_fault_stops_listener": True,
        "no_motion_or_lease_output": True,
        "domain": 88,
        "passed": True,
    }
    print(json.dumps(report, ensure_ascii=False, indent=2))
    (
        Path(os.environ["CAR_ROOT"]) / "evidence/goal_listener/test_result.json"
    ).write_text(json.dumps(report, indent=2))
finally:
    if child.poll() is None:
        child.terminate()
        try:
            child.wait(timeout=3)
        except subprocess.TimeoutExpired:
            child.kill()
            child.wait()
    n.destroy_node()
    rclpy.shutdown()
    testroot.cleanup()
