"""Reject bad timing/geometry and odometry resets without modifying good scans."""

import math
import unittest
from sensor_msgs.msg import LaserScan
from car_control.mapping_input import ScanQuality


def scan(t=10.0):
    m = LaserScan()
    m.header.stamp.sec = int(t)
    m.header.stamp.nanosec = round((t - int(t)) * 1e9)
    m.header.frame_id = "laser"
    m.angle_min = -math.pi
    m.angle_increment = math.pi / 180
    m.angle_max = m.angle_min + 359 * m.angle_increment
    m.range_min = 0.1
    m.range_max = 8.0
    m.ranges = [2.0] * 360
    return m


class QualityTests(unittest.TestCase):
    def gate(self):
        q = ScanQuality(0.12, 0.3)
        q.observe_odom(10.0, (0, 0, 0))
        return q

    def test_good_scan_unchanged(self):
        q = self.gate()
        m = scan()
        before = list(m.ranges)
        self.assertIsNone(q.check(m, 10.05))
        self.assertEqual(list(m.ranges), before)

    def test_lidar_only_skips_wheel_odometry_but_checks_scan(self):
        q = ScanQuality(0.12, 0.3)
        self.assertEqual(q.check(scan(), 10.05), "waiting for fresh odometry")
        self.assertIsNone(q.check(scan(), 10.05, require_odometry=False))
        self.assertEqual(q.check(scan(), 11.0, require_odometry=False), "stale/future scan")

    def test_old_future_and_duplicate(self):
        q = self.gate()
        self.assertEqual(q.check(scan(), 11.0), "stale/future scan")
        self.assertEqual(q.check(scan(11), 10.0), "stale/future scan")
        q.last_scan = 10.0
        self.assertEqual(q.check(scan(), 10.05), "repeated/out-of-order scan")

    def test_geometry_and_returns(self):
        q = self.gate()
        m = scan()
        m.angle_increment = 0.0
        self.assertEqual(q.check(m, 10.05), "invalid scan geometry")
        m = scan()
        m.ranges = [float("inf")] * 360
        self.assertEqual(q.check(m, 10.05), "too few valid returns")

    def test_odom_jump_latches(self):
        q = self.gate()
        q.last_scan = 10.0  # The map already contains scans in the old odom frame.
        q.observe_odom(10.02, (1, 0, 0))
        q.observe_odom(10.04, (1, 0, 0))
        self.assertIn("jumped/reset", q.check(scan(10.04), 10.05))

    def test_startup_origin_change_before_first_scan_is_allowed(self):
        q = self.gate()
        q.observe_odom(10.02, (1, 0, 0))
        self.assertIsNone(q.check(scan(10.02), 10.04))

    def test_heading_wrap_and_small_motion(self):
        q = ScanQuality(0.12, 0.3)
        q.observe_odom(10.0, (0, 0, math.pi - 0.001))
        q.observe_odom(10.02, (0.002, 0, -math.pi + 0.001))
        self.assertIsNone(q.check(scan(10.02), 10.04))

    def test_delayed_odometry_does_not_replace_fresh(self):
        q = self.gate()
        q.observe_odom(9.0, (5, 5, 0))
        self.assertIsNone(q.check(scan(), 10.05))
        self.assertEqual(q.check(scan(10.3), 10.31), "waiting for fresh odometry")


if __name__ == "__main__":
    unittest.main(verbosity=2)
