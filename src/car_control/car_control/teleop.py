"""Keyboard teleop routed through the protective gate, with key repeat deadman."""

import argparse
import math
import select
import sys
import termios
import threading
import time
import tty
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from std_srvs.srv import Trigger
from .common import wait, require_motion_enabled
from .motion import load_settings


def main(args=None):
    settings = load_settings()
    p = argparse.ArgumentParser()
    p.add_argument("--execute", action="store_true")
    p.add_argument(
        "--linear",
        type=float,
        default=settings["teleop_linear"],
        help="forward/reverse m/s",
    )
    p.add_argument(
        "--lateral", type=float, default=settings["teleop_lateral"], help="sideways m/s"
    )
    p.add_argument(
        "--angular",
        type=float,
        default=settings["teleop_angular"],
        help="rotation rad/s",
    )
    p.add_argument(
        "--key-timeout",
        type=float,
        default=settings["key_timeout"],
        help="stop after no key repeats for this many seconds",
    )
    a = p.parse_args(args)
    for value, cap in (
        (a.linear, settings["max_x"]),
        (a.lateral, settings["max_y"]),
        (a.angular, settings["max_angular"]),
        (a.key_timeout, 2.0),
    ):
        if not math.isfinite(value) or not 0 < value <= cap:
            p.error("speed/key timeout exceeds selected settings")
    if not a.execute:
        raise SystemExit("Use teleop --execute to enable physical motion")
    if not sys.stdin.isatty():
        raise SystemExit("Keyboard control needs an interactive terminal")
    rclpy.init()
    n = Node("car_teleop")
    worker = threading.Thread(target=rclpy.spin, args=(n,), daemon=True)
    worker.start()
    pub = n.create_publisher(Twist, "/car/manual_cmd", 1)
    lease = n.create_publisher(String, "/car/lease", 1)
    c = n.create_client(Trigger, "/car/arm_manual")
    stop = n.create_client(Trigger, "/car/disarm")
    original = termios.tcgetattr(sys.stdin)
    try:
        require_motion_enabled(n)
        if not c.wait_for_service(timeout_sec=5.0):
            raise RuntimeError("Start hardware first")
        r = wait(n, c.call_async(Trigger.Request()))
        if not r.success:
            raise RuntimeError(r.message)
        print(
            "x=%.3f y=%.3f m/s, yaw=%.3f rad/s; release timeout %.2fs.\r"
            % (a.linear, a.lateral, a.angular, a.key_timeout)
        )
        print(
            "Hold/repeat w/s forward/back, a/d left/right, q/e rotate; SPACE stop; x exit.\r"
        )
        tty.setcbreak(sys.stdin.fileno())
        last = 0.0
        v = (0.0, 0.0, 0.0)
        while rclpy.ok():
            if select.select([sys.stdin], [], [], 0.05)[0]:
                key = sys.stdin.read(1)
                if key in ("x", "\x03"):
                    break
                v = {
                    "w": (a.linear, 0.0, 0.0),
                    "s": (-a.linear, 0.0, 0.0),
                    "a": (0.0, a.lateral, 0.0),
                    "d": (0.0, -a.lateral, 0.0),
                    "q": (0.0, 0.0, a.angular),
                    "e": (0.0, 0.0, -a.angular),
                }.get(key, (0.0, 0.0, 0.0))
                last = time.monotonic()
            m = Twist()
            if time.monotonic() - last < a.key_timeout:
                m.linear.x, m.linear.y, m.angular.z = v
            pub.publish(m)
            lease.publish(String(data="manual"))
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, original)
        pub.publish(Twist())
        if stop.wait_for_service(timeout_sec=1.0):
            wait(n, stop.call_async(Trigger.Request()), 2.0)
        rclpy.shutdown()
        worker.join(timeout=2)
        n.destroy_node()
