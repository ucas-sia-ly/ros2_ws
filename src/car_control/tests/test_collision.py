"""No ROS or hardware: directional footprint sweep and fail-closed coverage."""

import math
from pathlib import Path
from types import SimpleNamespace
import unittest

from car_control.collision import CollisionGuard, load_collision_settings


ROOT = Path(__file__).resolve().parents[1]


def scan(points=(), missing=None, pose=(0.0, 0.0, 0.0)):
    m = SimpleNamespace(angle_min=-math.pi, angle_increment=math.pi / 180,
                        angle_max=math.pi - math.pi / 180,
                        range_min=0.05, range_max=8.0, ranges=[math.inf] * 360)
    for x, y in points:
        dx, dy = x - pose[0], y - pose[1]
        angle = math.atan2(dy, dx) - pose[2]
        index = round(((angle + math.pi) % (2 * math.pi)) / m.angle_increment) % 360
        m.ranges[index] = math.hypot(dx, dy)
    if missing:
        for i in range(360):
            a = m.angle_min + i * m.angle_increment
            if missing(a):
                m.ranges[i] = math.nan
    return m


class CollisionTests(unittest.TestCase):
    def setUp(self):
        # Stable geometry for these scenario coordinates, independent of car tuning.
        self.guard = CollisionGuard(dict(
            footprint=dict(front=0.30, rear=0.28, half_width=0.20),
            stop_margin=0.10, release_margin=0.16, slow_margin=0.35,
            prediction_time=0.8, coverage_bin_deg=5.0, max_unknown_gap_deg=15.0,
        ))

    def stopped(self, command, m, pose=(0.0, 0.0, 0.0)):
        output, reason = self.guard.filter(command, m, pose)
        self.assertEqual(output, (0.0, 0.0, 0.0), reason)
        return reason

    def test_current_car_configuration_loads_and_accepts_clear_scan(self):
        guard = CollisionGuard(load_collision_settings(ROOT))
        command = (0.05, 0.0, 0.0)
        self.assertEqual(guard.filter(command, scan()), (command, "clear"))

    def test_clear_infinite_returns(self):
        command = (0.1, 0.05, 0.2)
        self.assertEqual(self.guard.filter(command, scan()), (command, "clear"))

    def test_each_translation_and_retreat(self):
        for command, point in [((0.1, 0, 0), (0.45, 0)),
                               ((-0.1, 0, 0), (-0.43, 0)),
                               ((0, 0.1, 0), (0, 0.35)),
                               ((0, -0.1, 0), (0, -0.35))]:
            with self.subTest(command=command):
                self.stopped(command, scan([point]))
                retreat = tuple(-v for v in command)
                self.assertEqual(self.guard.filter(retreat, scan([point]))[0], retreat)

    def test_diagonal_sweeps_corner_and_preserves_direction(self):
        command = (0.1, 0.1, 0.0)
        self.stopped(command, scan([(0.4, 0.30)]))
        output, reason = self.guard.filter(command, scan([(0.6, 0.5)]))
        self.assertEqual(reason, "obstacle slowdown")
        self.assertGreater(output[0], 0)
        self.assertLess(output[0], command[0])
        self.assertAlmostEqual(output[0], output[1])

    def test_rotation_sweeps_corner(self):
        # This return is clear of the unrotated rectangle, but a turning
        # front-left corner approaches it. A center-ray-only guard misses it.
        self.stopped((0.0, 0.0, 0.3), scan([(0.27, 0.33)]))
        self.assertEqual(self.guard.filter((0.0, 0.0, 0.3), scan([(2, 2)]))[1], "clear")

    def test_hysteresis_then_release(self):
        command = (0.1, 0.0, 0.0)
        self.stopped(command, scan([(0.47, 0)]))
        self.stopped(command, scan([(0.52, 0)]))
        output, reason = self.guard.filter(command, scan([(0.65, 0)]))
        self.assertGreater(output[0], 0, reason)

    def test_hysteresis_survives_command_noise_and_reverse(self):
        self.stopped((0.1, 0, 0), scan([(0.47, 0)]))
        # A changed sign tuple must not bypass the release distance.
        self.stopped((0.1, 1e-6, -1e-6), scan([(0.52, 0)]))
        self.assertEqual(self.guard.filter((-0.1, 0, 0), scan([(0.52, 0)]))[0], (-0.1, 0, 0))
        self.stopped((0.1, 0, 0), scan([(0.52, 0)]))

    def test_missing_direction_fails_closed_but_retreat_has_coverage(self):
        m = scan(missing=lambda a: abs(a) < 0.3)
        self.assertIn("coverage unknown", self.stopped((0.1, 0, 0), m))
        reverse = (-0.1, 0.0, 0.0)
        self.assertEqual(self.guard.filter(reverse, m)[0], reverse)
        self.stopped((0, 0, 0.2), m)

    def test_invalid_returns_do_not_count_as_clear(self):
        for bad in [math.nan, -math.inf, 0.0, 10.0]:
            with self.subTest(bad=bad):
                m = scan()
                m.ranges = [bad] * 360
                self.stopped((0.1, 0, 0), m)

    def test_sensor_mount_is_applied(self):
        pose = (0.08, 0.02, math.pi / 2)
        self.stopped((0.1, 0, 0), scan([(0.45, 0)], pose=pose), pose)

    def test_offset_sensor_coverage_projects_from_sensor_origin(self):
        # A sensor mounted in front of the body needs rear rays to observe
        # part of the approaching body strip, despite a forward command.
        m = scan(missing=lambda a: abs(a) > 2.2)
        self.assertEqual(self.guard.filter((0.1, 0, 0), m)[0], (0.1, 0, 0))
        reason = self.stopped((0.1, 0, 0), m, (0.5, 0.0, 0.0))
        self.assertIn("coverage unknown", reason)

    def test_return_inside_footprint_allows_only_straight_retreat(self):
        m = scan([(0.10, 0.0)])
        self.stopped((0.1, 0, 0), m)
        self.stopped((0, 0, 0.3), m)
        self.assertEqual(self.guard.filter((-0.1, 0, 0), m)[0], (-0.1, 0, 0))

    def test_malformed_scan_and_command(self):
        m = scan()
        m.angle_increment = 0
        self.stopped((0.1, 0, 0), m)
        self.stopped((math.nan, 0, 0), scan())
        self.assertEqual(self.guard.filter((0, 0, 0), None)[0], (0, 0, 0))


if __name__ == "__main__":
    unittest.main()
