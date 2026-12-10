"""Planar footprint collision filter shared by every chassis command source.

This is a last command filter, not a path planner. It checks the rectangular
body swept by a constant body-frame twist, including sideways and rotating
motion. It never invents ranges, and permits retreat from a nearby obstacle.
Scan age and the timestamped laser transform are checked by the caller.
"""

import math
from pathlib import Path

import yaml


def load_collision_settings(root=None):
    if root is None:
        from .paths import project_root

        root = project_root()
    settings = yaml.safe_load((Path(root) / "config/collision.yaml").read_text())
    required = {
        "footprint",
        "stop_margin",
        "release_margin",
        "slow_margin",
        "prediction_time",
        "coverage_bin_deg",
        "max_unknown_gap_deg",
    }
    if not isinstance(settings, dict) or set(settings) != required:
        raise ValueError("Collision settings have missing or unknown fields")
    footprint = settings["footprint"]
    if not isinstance(footprint, dict) or set(footprint) != {
        "front",
        "rear",
        "half_width",
    }:
        raise ValueError("Collision footprint requires front, rear, half_width")
    for name, value in list(footprint.items()) + [
        (k, v) for k, v in settings.items() if k != "footprint"
    ]:
        if (
            isinstance(value, bool)
            or not isinstance(value, (int, float))
            or not math.isfinite(value)
            or value <= 0
        ):
            raise ValueError("Invalid collision setting: " + name)
    if (
        not settings["stop_margin"]
        < settings["release_margin"]
        < settings["slow_margin"]
    ):
        raise ValueError("Require stop_margin < release_margin < slow_margin")
    if not 1 <= settings["coverage_bin_deg"] <= 10:
        raise ValueError("coverage_bin_deg must be between 1 and 10 degrees")
    if not settings["coverage_bin_deg"] <= settings["max_unknown_gap_deg"] <= 30:
        raise ValueError("max_unknown_gap_deg must be between one bin and 30 degrees")
    if settings["prediction_time"] > 3:
        raise ValueError("prediction_time must be <= 3 seconds")
    return settings


def footprint_polygon(settings):
    """The same footprint can be supplied to both Nav2 costmaps."""
    p = settings["footprint"]
    return [
        [-p["rear"], -p["half_width"]],
        [-p["rear"], p["half_width"]],
        [p["front"], p["half_width"]],
        [p["front"], -p["half_width"]],
    ]


class CollisionGuard:
    def __init__(self, settings):
        self.settings = settings
        p = settings["footprint"]
        self.front, self.rear, self.width = p["front"], p["rear"], p["half_width"]
        self.radius = math.hypot(max(self.front, self.rear), self.width)
        self.bin_count = int(math.ceil(360 / settings["coverage_bin_deg"]))
        self.bin_angle = 2 * math.pi / self.bin_count
        self.blocked = []

    def _clearance(self, x, y):
        dx = max(-self.rear - x, 0.0, x - self.front)
        dy = max(abs(y) - self.width, 0.0)
        if dx or dy:
            return math.hypot(dx, dy)
        return -min(x + self.rear, self.front - x, self.width - abs(y))

    @staticmethod
    def _ray_hits_box(x, y, dx, dy, box):
        """Slab intersection, including a laser mounted inside the strip."""
        near, far = 0.0, math.inf
        for origin, direction, lo, hi in (
            (x, dx, box[0], box[1]),
            (y, dy, box[2], box[3]),
        ):
            if abs(direction) < 1e-12:
                if not lo <= origin <= hi:
                    return False
                continue
            a, b = (lo - origin) / direction, (hi - origin) / direction
            near, far = max(near, min(a, b)), min(far, max(a, b))
            if far < near:
                return False
        return far >= near

    def _coverage_mask(self, command, laser_pose):
        """Project leading swept strips from the actual sensor origin.

        Using only the command's bearing is incorrect for an offset laser:
        part of the approaching body can lie behind an outboard sensor.
        Rotation conservatively requires all-around angular coverage.
        """
        vx, vy, wz = command
        if abs(wz) > 1e-8:
            return [True] * self.bin_count
        lx, ly, _ = laser_pose
        margin, horizon = self.settings["slow_margin"], self.settings["prediction_time"]
        mx, my = vx * horizon, vy * horizon
        min_x, max_x = -self.rear - margin + min(0, mx), self.front + margin + max(
            0, mx
        )
        min_y, max_y = -self.width - margin + min(0, my), self.width + margin + max(
            0, my
        )
        strips = []
        if vx > 1e-8:
            strips.append((self.front, max_x, min_y, max_y))
        elif vx < -1e-8:
            strips.append((min_x, -self.rear, min_y, max_y))
        if vy > 1e-8:
            strips.append((min_x, max_x, self.width, max_y))
        elif vy < -1e-8:
            strips.append((min_x, max_x, min_y, -self.width))
        return [
            any(
                self._ray_hits_box(
                    lx,
                    ly,
                    math.cos((i + 0.5) * self.bin_angle),
                    math.sin((i + 0.5) * self.bin_angle),
                    box,
                )
                for box in strips
            )
            for i in range(self.bin_count)
        ]

    def _scan(self, scan, laser_pose, command):
        """Return observed endpoints; missing directional coverage fails closed."""
        try:
            count = len(scan.ranges)
            lx, ly, heading = laser_pose
            geometry = (
                scan.angle_min,
                scan.angle_max,
                scan.angle_increment,
                scan.range_min,
                scan.range_max,
                lx,
                ly,
                heading,
            )
            if count < 2 or not all(math.isfinite(v) for v in geometry):
                return None, "invalid scan geometry"
            if not (
                0 <= scan.range_min < scan.range_max
                and 0 < abs(scan.angle_increment) <= math.pi
            ):
                return None, "invalid scan geometry"
            span = (count - 1) * scan.angle_increment
            if abs(scan.angle_min + span - scan.angle_max) > max(
                0.001, 1.1 * abs(scan.angle_increment)
            ) or abs(span) > 2 * math.pi + abs(scan.angle_increment):
                return None, "invalid scan geometry"
        except (TypeError, AttributeError, ValueError):
            return None, "invalid scan geometry"
        vx, vy, wz = command
        reach = (
            self.radius
            + math.hypot(vx, vy) * self.settings["prediction_time"]
            + self.settings["slow_margin"]
        )
        if scan.range_max < reach + math.hypot(lx, ly):
            return None, "insufficient scan range"
        bins = [False] * self.bin_count
        points = []
        for i, distance in enumerate(scan.ranges):
            bearing = scan.angle_min + i * scan.angle_increment + heading
            # +inf is a no-return ray, observable as free only to range_max.
            # NaN, zero, -inf and out-of-range values do not establish coverage.
            usable = (
                math.isfinite(distance)
                and scan.range_min <= distance <= scan.range_max
                and distance > 0
            ) or distance == math.inf
            if not usable:
                continue
            bins[int((bearing % (2 * math.pi)) / self.bin_angle) % self.bin_count] = (
                True
            )
            if math.isfinite(distance):
                x = lx + distance * math.cos(bearing)
                y = ly + distance * math.sin(bearing)
                if math.hypot(x, y) <= reach:
                    points.append((x, y))
        required = self._coverage_mask(command, laser_pose)
        run = longest = 0
        # Double the circular mask to include a missing arc across angle zero.
        checks = list(zip(required, bins)) * 2
        for needed, observed in checks:
            run = run + 1 if needed and not observed else 0
            longest = max(longest, run)
        longest = min(longest, self.bin_count)
        if (
            longest * math.degrees(self.bin_angle)
            > self.settings["max_unknown_gap_deg"] + 1e-8
        ):
            return None, "scan coverage unknown in motion direction"
        return points, None

    def _predict_motion(self, command):
        """Sample body poses and return the padding needed between samples."""
        vx, vy, wz = command
        horizon = self.settings["prediction_time"]
        # Bound the largest corner displacement between samples to 1 cm;
        # inflate the swept body by that bound to avoid sampling gaps.
        speed = math.hypot(vx, vy) + abs(wz) * self.radius
        steps = max(1, int(math.ceil(speed * horizon / 0.01)))
        if steps > 300:
            return None, None
        sampling_margin = speed * horizon / steps
        poses = []
        for step in range(1, steps + 1):
            t = horizon * step / steps
            angle = wz * t
            c, s = math.cos(angle), math.sin(angle)
            if abs(wz) < 1e-8:
                x, y = vx * t, vy * t
            else:
                x = (vx * s + vy * (c - 1)) / wz
                y = (vx * (1 - c) + vy * s) / wz
            poses.append((x, y, c, s))
        return poses, sampling_margin

    def _swept_clearance(self, command, points, poses, sampling_margin):
        """Find the nearest approached point, while permitting an escape."""
        vx, vy, wz = command
        clearance = math.inf
        for px, py in points:
            initial = self._clearance(px, py)
            # A return already inside the footprint is not evidence of free
            # space. Only straight translation away from it is an escape;
            # rotation or a command toward it must remain blocked.
            if initial <= 0 and (abs(wz) > 1e-8 or vx * px + vy * py >= 0):
                clearance = min(clearance, initial)
                continue
            nearest = min(
                self._clearance(
                    c * (px - x) + s * (py - y), -s * (px - x) + c * (py - y)
                )
                for x, y, c, s in poses
            )
            # A close point that the requested trajectory moves away from
            # must not trap the robot. Do not reduce diagonal axes separately.
            if nearest < initial - 1e-5:
                clearance = min(clearance, nearest - sampling_margin)
        return clearance

    def _limit_command(self, command, clearance):
        """Retain directional hysteresis and scale the whole twist together."""
        vx, vy, wz = command
        # Use normalized physical motion rather than exact sign tuples: an
        # arbitrarily small yaw/lateral perturbation must not clear a latch.
        norm = math.sqrt(vx * vx + vy * vy + (self.radius * wz) ** 2)
        direction = (vx / norm, vy / norm, self.radius * wz / norm)
        related = [
            old
            for old in self.blocked
            if sum(a * b for a, b in zip(old, direction)) >= 0.5
        ]
        stop = self.settings["stop_margin"]
        threshold = self.settings["release_margin"] if related else stop
        if clearance <= threshold:
            if not related:
                self.blocked.append(direction)
            return (0.0, 0.0, 0.0), "obstacle within stopping sweep"
        self.blocked = [old for old in self.blocked if old not in related]
        if clearance < self.settings["slow_margin"]:
            scale = (clearance - stop) / (self.settings["slow_margin"] - stop)
            return (
                tuple(v * max(0.0, min(1.0, scale)) for v in command),
                "obstacle slowdown",
            )
        return tuple(command), "clear"

    def filter(self, command, scan, laser_pose=(0.0, 0.0, 0.0)):
        """Return ``(filtered_twist_tuple, reason)`` without changing direction.

        A zero command always passes. Unknown scan coverage stops the command.
        Obstacles only behind the requested motion do not prevent retreat.
        Hysteresis is retained for similar motion directions, including commands
        with small lateral/rotational noise, while allowing a reverse escape.
        """
        zero = (0.0, 0.0, 0.0)
        if len(command) != 3 or not all(math.isfinite(v) for v in command):
            return zero, "invalid command"
        if not any(abs(v) > 1e-8 for v in command):
            return zero, "stopped"
        points, reason = self._scan(scan, laser_pose, command)
        if reason:
            return zero, reason
        poses, sampling_margin = self._predict_motion(command)
        if poses is None:
            return zero, "command exceeds collision prediction envelope"
        clearance = self._swept_clearance(command, points, poses, sampling_margin)
        return self._limit_command(command, clearance)
