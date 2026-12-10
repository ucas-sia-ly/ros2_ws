"""Check the requested final body pose against observed lidar obstacles."""

import math


def final_pose_clearance(scan, laser_pose, goal, footprint):
    """Return body-to-obstacle distance, not laser-to-obstacle range.

    Scan endpoints are transformed into map, then into the requested body pose.
    This can reject observed collisions; it does not certify unobserved space.
    """
    lx, ly, laser_yaw = laser_pose
    gx, gy, goal_yaw = goal
    c, s = math.cos(goal_yaw), math.sin(goal_yaw)
    front, rear, half_width = (footprint[k] for k in ("front", "rear", "half_width"))
    clearance = math.inf
    for i, distance in enumerate(scan.ranges):
        if (
            not math.isfinite(distance)
            or not scan.range_min < distance < scan.range_max
        ):
            continue
        bearing = scan.angle_min + i * scan.angle_increment + laser_yaw
        dx = lx + distance * math.cos(bearing) - gx
        dy = ly + distance * math.sin(bearing) - gy
        x, y = c * dx + s * dy, -s * dx + c * dy
        ox, oy = max(-rear - x, 0.0, x - front), max(abs(y) - half_width, 0.0)
        d = (
            math.hypot(ox, oy)
            if ox or oy
            else -min(x + rear, front - x, half_width - abs(y))
        )
        clearance = min(clearance, d)
    return clearance
