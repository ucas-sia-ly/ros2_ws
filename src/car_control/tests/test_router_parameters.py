"""Gate parameter and scan-health checks; no ROS nodes or publishers are created."""

import math
import time
import unittest
from types import SimpleNamespace

from builtin_interfaces.msg import Time as TimeMessage
from car_control.command_router import CommandRouter, MIN_SCAN_POINTS


def parameter(name, value):
    return SimpleNamespace(name=name, value=value)


class RouterSafetyTests(unittest.TestCase):
    def gate(self, mode="disarmed"):
        logs = []
        gate = SimpleNamespace(mode=mode, last_map=(1.0, 2.0, 0.0),
                               get_logger=lambda: SimpleNamespace(warn=logs.append))
        return gate, logs

    def test_collision_changes_require_explicit_disarm_in_every_input_mode(self):
        for mode in ("manual", "nav", "serial"):
            for value in (True, False):
                with self.subTest(mode=mode, value=value):
                    gate, logs = self.gate(mode)
                    result = CommandRouter.validate_parameters(
                        gate, [parameter("collision_enabled", value)])
                    self.assertFalse(result.successful)
                    self.assertIn("disarm", result.reason)
                    self.assertEqual(logs, [])

    def test_disarmed_collision_changes_require_bool_and_are_audited(self):
        gate, logs = self.gate()
        for value in (False, True):
            self.assertTrue(CommandRouter.validate_parameters(
                gate, [parameter("collision_enabled", value)]).successful)
        self.assertEqual(len(logs), 2)
        self.assertIn("collision_enabled=False", logs[0])
        self.assertIn("disarmed", logs[0])
        for value in (0, 1, "false", None):
            with self.subTest(value=value):
                self.assertFalse(CommandRouter.validate_parameters(
                    gate, [parameter("collision_enabled", value)]).successful)
        self.assertEqual(len(logs), 2)

    def test_rejected_batch_preserves_localization_cache_and_audit(self):
        gate, logs = self.gate()
        before = gate.last_map
        result = CommandRouter.validate_parameters(gate, [
            parameter("localization_source", "cartographer"),
            parameter("collision_enabled", "false"),
        ])
        self.assertFalse(result.successful)
        self.assertEqual(gate.last_map, before)
        self.assertEqual(logs, [])
        result = CommandRouter.validate_parameters(gate, [
            parameter("collision_enabled", False),
            parameter("localization_source", "invalid"),
        ])
        self.assertFalse(result.successful)
        self.assertEqual(gate.last_map, before)
        self.assertEqual(logs, [])

    def scan_gate(self, count, bad=math.inf):
        stamp = TimeMessage(sec=10, nanosec=0)
        scan = SimpleNamespace(header=SimpleNamespace(stamp=stamp, frame_id="laser"),
                               range_min=.2, range_max=8.,
                               ranges=[1.] * count + [bad] * (360-count))
        odom = SimpleNamespace(header=SimpleNamespace(stamp=stamp))
        transform = SimpleNamespace(transform=SimpleNamespace(
            translation=SimpleNamespace(x=0., y=0.),
            rotation=SimpleNamespace(x=0., y=0., z=0., w=1.)))
        return SimpleNamespace(
            state={"scan": (scan, time.monotonic()), "odom": (odom, time.monotonic())},
            get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=10_000_000_000)),
            validate_odometry=lambda _: None,
            buf=SimpleNamespace(lookup_transform=lambda *args: transform),
            check_navigation_localization=lambda *args: None,
        )

    def test_finite_point_minimum_applies_to_manual_nav_and_serial(self):
        for mode in ("manual", "nav", "serial"):
            for count, bad in ((0, math.inf), (0, math.nan), (MIN_SCAN_POINTS-1, math.inf)):
                with self.subTest(mode=mode, count=count, bad=bad):
                    gate = self.scan_gate(count, bad)
                    with self.assertRaisesRegex(RuntimeError, "insufficient scan points"):
                        CommandRouter.sensors(gate, mode)
            CommandRouter.sensors(self.scan_gate(MIN_SCAN_POINTS), mode)


if __name__ == "__main__":
    unittest.main()
