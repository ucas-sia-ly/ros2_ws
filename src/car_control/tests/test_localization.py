"""Known geometry: correct alignment, wrong transform, rotated map, unknown cells."""

import math
import unittest
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
from car_control.localization import MapMatcher


def room(angle=0.0):
    m = OccupancyGrid()
    m.info.width = m.info.height = 100
    m.info.resolution = 0.05
    m.info.origin.orientation.z = math.sin(angle / 2)
    m.info.origin.orientation.w = math.cos(angle / 2)
    m.data = [
        100 if x in (0, 99) or y in (0, 99) else 0
        for y in range(100)
        for x in range(100)
    ]
    return m


def scan():
    m = LaserScan()
    m.range_min, m.range_max = 0.1, 8.0
    m.angle_min, m.angle_increment = 0.0, 2 * math.pi / 360
    m.ranges = [
        2.475
        / max(
            abs(math.cos(i * m.angle_increment)), abs(math.sin(i * m.angle_increment))
        )
        for i in range(360)
    ]
    return m


def transform(x=2.5, y=2.5, a=0.0):
    t = TransformStamped()
    t.transform.translation.x, t.transform.translation.y = x, y
    t.transform.rotation.z, t.transform.rotation.w = math.sin(a / 2), math.cos(a / 2)
    return t


class MatcherTests(unittest.TestCase):
    def test_correct_alignment(self):
        r = MapMatcher(room()).evaluate(scan(), transform())
        self.assertGreater(r["matched_fraction"], 0.98)
        self.assertFalse(r["accuracy_verified"])
        self.assertEqual(r["valid_points"], 180)

    def test_wrong_translation_reduces_match(self):
        r = MapMatcher(room()).evaluate(scan(), transform(2.0, 2.0))
        self.assertLess(r["matched_fraction"], 0.4)

    def test_rotated_map_origin_and_laser(self):
        r = MapMatcher(room(math.pi / 2)).evaluate(
            scan(), transform(-2.5, 2.5, math.pi / 2)
        )
        self.assertGreater(r["matched_fraction"], 0.98)

    def test_unknown_map_has_no_evidence(self):
        m = room()
        m.data = [-1] * 10000
        r = MapMatcher(m).evaluate(scan(), transform())
        self.assertEqual(r["known_points"], 0)
        self.assertIsNone(r["matched_fraction"])

    def test_empty_or_invalid_ranges_are_not_matches(self):
        m = scan()
        m.ranges = [float("inf"), float("nan"), 0.01, 8.0] * 90
        r = MapMatcher(room()).evaluate(m, transform())
        self.assertEqual(r["valid_points"], 0)
        self.assertIsNone(r["matched_fraction"])

    def test_invalid_map_is_rejected(self):
        m = room()
        m.info.resolution = 0.0
        with self.assertRaises(ValueError):
            MapMatcher(m)


if __name__ == "__main__":
    unittest.main(verbosity=2)
