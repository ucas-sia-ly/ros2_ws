"""Real Cartographer, save/reload graph, synthetic scans; localhost only."""

import os

os.environ.update(ROS_DOMAIN_ID="88", ROS_LOCALHOST_ONLY="1")
use_odometry = os.environ.get("CAR_MAPPING_ODOMETRY", "true") != "false"
import json, math, signal, subprocess, sys, time
from pathlib import Path
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry, OccupancyGrid
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster
from car_control.common import SENSOR, LATCHED

rclpy.init()
n = Node("virtual_mapping_test")
tf = TransformBroadcaster(n)
st = StaticTransformBroadcaster(n)
t = TransformStamped()
t.header.frame_id = "base_link"
t.child_frame_id = "laser"
t.transform.rotation.w = 1.0
st.sendTransform(t)
f = TransformStamped()
f.header.frame_id = "base_link"
f.child_frame_id = "base_footprint"
f.transform.rotation.w = 1.0
st.sendTransform([t, f])
scan_pub = n.create_publisher(LaserScan, "/scan", 10)
odom_pub = n.create_publisher(Odometry, "/odom", 10)
maps = []
statuses = []
commands = []
n.create_subscription(OccupancyGrid, "/map", lambda m: maps.append(m), LATCHED)
n.create_subscription(
    String, "/car/mapping_status", lambda m: statuses.append(json.loads(m.data)), 10
)
from geometry_msgs.msg import Twist

n.create_subscription(Twist, "/car/base_cmd", lambda m: commands.append(m), 10)
root = Path(os.environ["CAR_ROOT"])
out = root / ("evidence/mapping_cartographer" + ("" if use_odometry else "_lidar_only"))
out.mkdir(parents=True, exist_ok=True)
log = (out / "mapping.log").open("w")
p = subprocess.Popen(
    [
        "ros2",
        "launch",
        str(root / "launch/mapping.launch.py"),
        "use_odometry:=" + str(use_odometry).lower(),
    ],
    stdout=log,
    stderr=subprocess.STDOUT,
    start_new_session=True,
)

# A 6m square room, plus an asymmetric small rectangular column.
boxes = [(-3.0, -3.0, 3.0, 3.0), (0.9, 0.7, 1.2, 1.1)]


def ray(x, y, a):
    dx, dy = math.cos(a), math.sin(a)
    hits = []
    for lx, ly, hx, hy in boxes:
        for xx in (lx, hx):
            if abs(dx) > 1e-8:
                d = (xx - x) / dx
                yy = y + d * dy
                if d > 0.1 and ly <= yy <= hy:
                    hits.append(d)
        for yy in (ly, hy):
            if abs(dy) > 1e-8:
                d = (yy - y) / dy
                xx = x + d * dx
                if d > 0.1 and lx <= xx <= hx:
                    hits.append(d)
    return min(hits) if hits else 8.0


def wall_distance(x, y):
    ds = []
    for lx, ly, hx, hy in boxes:
        for xx in (lx, hx):
            ds.append(math.hypot(x - xx, max(ly - y, 0, y - hy)))
        for yy in (ly, hy):
            ds.append(math.hypot(max(lx - x, 0, x - hx), y - yy))
    return min(ds)


report = {}
try:
    begun = time.monotonic()
    last = 0
    while time.monotonic() - begun < 30:
        now = time.monotonic()
        elapsed = now - begun
        # Stay still during startup, then drive a 60cm square in simulation.
        u = max(0.0, min(16.0, elapsed - 4.0)) / 4
        if u < 1:
            x, y = 0.6 * u, 0.0
        elif u < 2:
            x, y = 0.6, 0.6 * (u - 1)
        elif u < 3:
            x, y = 0.6 * (3 - u), 0.6
        else:
            x, y = 0.0, 0.6 * max(0.0, 4 - u)
        stamp = n.get_clock().now().to_msg()
        t = TransformStamped()
        t.header.stamp = stamp
        t.header.frame_id = "odom"
        t.child_frame_id = "base_link"
        t.transform.rotation.w = 1.0
        t.transform.translation.x = x
        t.transform.translation.y = y
        if use_odometry:
            tf.sendTransform(t)
        o = Odometry()
        o.header = t.header
        o.child_frame_id = "base_link"
        o.pose.pose.position.x = x
        o.pose.pose.position.y = y
        o.pose.pose.orientation.w = 1.0
        if use_odometry:
            odom_pub.publish(o)
        if now - last > 0.1:
            s = LaserScan()
            s.header.stamp = stamp
            s.header.frame_id = "laser"
            s.range_min = 0.1
            s.range_max = 8.0
            s.angle_min = -math.pi
            s.angle_increment = math.pi / 180
            s.angle_max = s.angle_min + 359 * s.angle_increment
            s.ranges = [
                float(ray(x, y, s.angle_min + i * s.angle_increment))
                for i in range(360)
            ]
            scan_pub.publish(s)
            last = now
        rclpy.spin_once(n, timeout_sec=0.02)
    assert p.poll() is None, "Mapping launch exited"
    assert maps and statuses, "Missing map or mapping status"
    assert (
        statuses[-1]["accepted"] > 100 and not statuses[-1]["odometry_fault"]
    ), statuses[-1]
    m = maps[-1]
    bad = occupied = 0
    for i, v in enumerate(m.data):
        if v < 65:
            continue
        occupied += 1
        x = m.info.origin.position.x + (i % m.info.width + 0.5) * m.info.resolution
        y = m.info.origin.position.y + (i // m.info.width + 0.5) * m.info.resolution
        bad += wall_distance(x, y) > 0.15
    assert occupied > 100, occupied
    assert bad / occupied < 0.1, (bad, occupied)
    assert not commands, "Mapping emitted chassis commands"
    report = dict(
        passed=False,
        mapper="cartographer",
        use_odometry=use_odometry,
        physical_hardware=False,
        domain=88,
        accepted=statuses[-1]["accepted"],
        occupied_cells=occupied,
        occupied_cells_far_from_known_walls=bad,
        far_fraction=bad / occupied,
    )
    conflict = subprocess.run(
        ["ros2", "launch", str(root / "launch/mapping.launch.py")],
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        timeout=8,
    )
    assert conflict.returncode != 0 and "map_owner" in conflict.stdout, conflict.stdout
    report["duplicate_launch_rejected"] = True
    state = out / "checkpoint.pbstream"
    state_files = [state]
    saved = subprocess.run(
        [sys.executable, "-m", "car_control.map_state", str(state)],
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        timeout=65,
    )
    assert saved.returncode == 0, saved.stdout
    report["state_save_cli"] = True
    assert "use_odometry:=" + str(use_odometry).lower() in saved.stdout, saved.stdout
    assert all(
        path.is_file() and path.stat().st_size > 0 for path in state_files
    ), state_files
    os.killpg(p.pid, signal.SIGINT)
    p.wait(timeout=12)
    # Restart mapping with its native saved graph; prove this is more than a PGM export.
    maps.clear()
    statuses.clear()
    p = subprocess.Popen(
        [
            "ros2",
            "launch",
            str(root / "launch/mapping.launch.py"),
            "state:=" + str(state),
            "use_odometry:=" + str(use_odometry).lower(),
        ],
        stdout=log,
        stderr=subprocess.STDOUT,
        start_new_session=True,
    )
    restarted = time.monotonic()
    while time.monotonic() - restarted < 12:
        stamp = n.get_clock().now().to_msg()
        t.header.stamp = stamp
        if use_odometry:
            tf.sendTransform(t)
        o.header.stamp = stamp
        if use_odometry:
            odom_pub.publish(o)
        s.header.stamp = stamp
        scan_pub.publish(s)
        rclpy.spin_once(n, timeout_sec=0.05)
    assert p.poll() is None and maps and statuses, "Native state reload failed"
    assert statuses[-1]["accepted"] > 10, statuses[-1]
    assert not commands, "Mapping/state reload emitted chassis commands"
    report.update(
        passed=True,
        state_saved=[str(path) for path in state_files],
        state_reloaded=True,
        resumed_scans=statuses[-1]["accepted"],
    )
    print(json.dumps(report, indent=2))
finally:
    (out / "mapping.json").write_text(json.dumps(report, indent=2))
    if p.poll() is None:
        os.killpg(p.pid, signal.SIGINT)
        try:
            p.wait(timeout=8)
        except subprocess.TimeoutExpired:
            os.killpg(p.pid, signal.SIGKILL)
            p.wait()
    n.destroy_node()
    rclpy.shutdown()
    log.close()
