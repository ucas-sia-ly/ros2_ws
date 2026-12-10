import math
from types import SimpleNamespace
import unittest
from car_control.goal_safety import final_pose_clearance

F = {"front": 0.3, "rear": 0.28, "half_width": 0.2}


def scan(distance):
    return SimpleNamespace(
        ranges=[distance],
        range_min=0.1,
        range_max=8.0,
        angle_min=0.0,
        angle_increment=1.0,
    )


class GoalPoseTests(unittest.TestCase):
    def test_heading_changes_whole_footprint_clearance(self):
        self.assertAlmostEqual(
            final_pose_clearance(scan(0.42), (0, 0, 0), (0, 0, 0), F), 0.12
        )
        self.assertAlmostEqual(
            final_pose_clearance(scan(0.42), (0, 0, 0), (0, 0, math.pi / 2), F), 0.22
        )

    def test_mounted_laser_heading_and_offset_are_applied(self):
        self.assertAlmostEqual(
            final_pose_clearance(scan(0.5), (0.1, 0, math.pi), (0, 0, 0), F), 0.12
        )

    def test_observed_point_inside_requested_body_is_rejected(self):
        self.assertLess(final_pose_clearance(scan(0.5), (0, 0, 0), (0.5, 0, 0), F), 0.0)

    def test_no_return_is_not_invented_as_a_finite_obstacle(self):
        self.assertTrue(
            math.isinf(final_pose_clearance(scan(math.inf), (0, 0, 0), (0, 0, 0), F))
        )


if __name__ == "__main__":
    unittest.main()
