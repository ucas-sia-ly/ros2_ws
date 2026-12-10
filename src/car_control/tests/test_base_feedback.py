"""Driver feedback handling only: no serial ports, no ROS graph or actuation."""

import struct
import math
import json
import unittest
from types import SimpleNamespace
from std_msgs.msg import String
from car_control.base_driver import BaseDriver, FEEDBACK_RECOVERY_FRAMES
from car_control.command_router import CommandRouter
from car_control.navigator import Navigator
from car_control.protocol import Parser, crc, velocity
from car_control.motion import load_settings
from collections import deque
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch


class Logger:
    def __init__(self):
        self.errors = []
        self.warnings = []

    def warn(self, m):
        self.warnings.append(m)

    def error(self, m):
        self.errors.append(m)


class Fake:
    def __init__(self):
        self.settings = load_settings()
        self.parser = SimpleNamespace(bad_crc=0)
        self.feedback_history = deque(maxlen=30)
        self.events = []
        self.feedback_messages = []
        self.feedback_fault = None
        self.feedback_rejected = 0
        self.feedback_pending = False
        self.feedback_window = deque(maxlen=10)
        self.feedback_isolated = 0
        self.integration_gap = False
        self.recovery_streak = 0
        self.recovery_time = 0.0
        self.motion_enabled = True
        self.x = self.y = self.yaw = 0.0
        self.v = (0, 0, 0)
        self.rx = 10.0
        self.cmd_time = 10.0
        self.command = (0.03, 0, 0)
        self.writes = []
        self.published = 0
        self.logger = Logger()

    def parameter_value(self, key):
        return {"motion_enabled": self.motion_enabled, "cmd_timeout": 0.3}[key]

    def set_parameters(self, values):
        for value in values:
            assert value.name == "motion_enabled"
            self.motion_enabled = value.value

    def publish_feedback(self, decoded, accepted, reason):
        self.feedback_messages.append((decoded, accepted, reason))

    def record_feedback_event(self, event, reason):
        self.events.append((event, reason, list(self.feedback_history)))

    def write(self, d):
        self.writes.append(d)

    def get_logger(self):
        return self.logger

    def publish_odom(self):
        self.published += 1

    def status(self):
        pass

    reject_feedback = BaseDriver.reject_feedback
    check_feedback_timeout = BaseDriver.check_feedback_timeout
    output_command = BaseDriver.output_command
    fail_feedback = BaseDriver.fail_feedback
    frame = BaseDriver.frame
    accept_velocity_feedback = BaseDriver.accept_velocity_feedback
    recover_feedback = BaseDriver.recover_feedback
    integrate_feedback = BaseDriver.integrate_feedback


def frame(vx, vy, yaw, w):
    d = bytes([0x5A, 14, 1, 0x12]) + struct.pack(">hhhh", vx, vy, yaw, w) + b"\x00"
    return d + bytes([crc(d)])


BAD_FRAMES = [
    bytes.fromhex(raw)
    for raw in (
        "5a 0e 01 12 ac bf 53 69 00 00 3f 70 00 2e",
        "5a 0e 01 12 af d3 50 4d fe 70 33 a2 00 f6",
        "5a 0e 01 12 2b 36 d4 ca 00 00 5a 9a 00 0c",
    )
]


class FeedbackTests(unittest.TestCase):
    def test_curved_body_translation_matches_analytic_arc(self):
        f = Fake()
        start, end, dt = 0.60, 0.63, 0.1
        f.yaw = start
        vx, vy = 0.1, 0.04
        f.integrate_feedback(dict(yaw_radians=end, decoded_velocity=[vx, vy, 0.3]), 10.1)
        rate = (end - start) / dt
        expected_x = (vx * (math.sin(end) - math.sin(start)) +
                      vy * (math.cos(end) - math.cos(start))) / rate
        expected_y = (vx * (math.cos(start) - math.cos(end)) +
                      vy * (math.sin(end) - math.sin(start))) / rate
        self.assertAlmostEqual(f.x, expected_x, places=10)
        self.assertAlmostEqual(f.y, expected_y, places=10)
        self.assertEqual(f.yaw, end)

    def test_heading_wrap_uses_short_arc_for_omni_translation(self):
        f = Fake()
        f.yaw = math.radians(179)
        end = math.radians(-179)
        f.integrate_feedback(dict(yaw_radians=end, decoded_velocity=[0.1, 0.04, 0.3]), 10.1)
        arc_scale = math.sin(math.radians(1)) / math.radians(1)
        self.assertAlmostEqual(f.x, -0.1 * 0.1 * arc_scale, places=10)
        self.assertAlmostEqual(f.y, -0.04 * 0.1 * arc_scale, places=10)

    def test_first_equal_time_and_gap_samples_do_not_invent_displacement(self):
        f = Fake()
        f.x, f.y, f.rx = 1.0, 2.0, 0.0
        decoded = dict(yaw_radians=0.3, decoded_velocity=[0.1, 0.04, 0.3])
        f.integrate_feedback(decoded, 10.0)
        f.integrate_feedback(decoded, 10.0)
        f.integration_gap = True
        f.integrate_feedback(decoded, 10.02)
        self.assertEqual((f.x, f.y), (1.0, 2.0))

    def test_feedback_timeout_does_not_latch_during_startup_or_disabled_output(self):
        f = Fake()
        f.rx = 0.0
        f.check_feedback_timeout(10.3)
        self.assertIsNone(f.feedback_fault)
        f.rx = 10.0
        f.motion_enabled = False
        f.check_feedback_timeout(10.3)
        self.assertIsNone(f.feedback_fault)
        f.motion_enabled = True
        f.check_feedback_timeout(10.19)
        self.assertIsNone(f.feedback_fault)
        f.check_feedback_timeout(10.21)
        self.assertIsNotNone(f.feedback_fault)
        self.assertFalse(f.motion_enabled)
        self.assertEqual(f.writes[-1], velocity(0, 0, 0))

    def test_buffered_recovery_cannot_hide_timeout_or_resume_motion(self):
        f = Fake()
        data = frame(0, 0, 0, 0) * FEEDBACK_RECOVERY_FRAMES
        f.ser = SimpleNamespace(in_waiting=len(data), read=lambda _: data)
        f.parser = Parser()
        f.audit_bytes = lambda *a: None
        f.last_poll = f.last_battery = 10.25
        f.last_tx = 10.0
        with patch("car_control.base_driver.time.monotonic", return_value=10.25):
            BaseDriver.tick(f)
        self.assertTrue(any(row[0] == "fault_confirmed" for row in f.events))
        self.assertTrue(any(row[0] == "recovered" for row in f.events))
        self.assertIsNone(f.feedback_fault)
        self.assertFalse(f.motion_enabled)
        self.assertEqual(f.output_command(10.26), (0.0, 0.0, 0.0))
        self.assertEqual((f.x, f.y), (0.0, 0.0))
        self.assertEqual(f.writes[-1], velocity(0, 0, 0))

    def test_latest_isolated_packets_pause_without_revoking_permission(self):
        for bad in BAD_FRAMES:
            self.assertEqual(crc(bad[:-1]), bad[-1])
            f = Fake()
            f.command = (0.0, 0.04, 0.0)
            f.frame(frame(0, 39, 0, 0), 10.02)
            position = f.y
            published = f.published
            f.frame(bad, 10.045)
            self.assertIsNone(f.feedback_fault)
            self.assertTrue(f.motion_enabled and f.feedback_pending)
            self.assertEqual(f.y, position)
            self.assertEqual(f.published, published)
            self.assertEqual(f.writes[-1], velocity(0, 0, 0))
            self.assertEqual(f.output_command(10.046), (0.0, 0.0, 0.0))
            f.frame(frame(0, 31, 0, 0), 10.07)
            self.assertFalse(f.feedback_pending)
            self.assertTrue(f.motion_enabled)
            self.assertEqual(f.y, position)  # no fabricated integration across the gap
            self.assertEqual(f.output_command(10.071), (0.0, 0.04, 0.0))
            f.frame(frame(0, 39, 0, 0), 10.095)
            self.assertAlmostEqual(f.y - position, 0.039 * 0.025)
            self.assertEqual(f.feedback_isolated, 1)

    def test_stale_command_never_resumes_after_quarantine(self):
        f = Fake()
        f.frame(BAD_FRAMES[0], 10.02)
        f.frame(frame(0, 0, 0, 0), 10.5)
        self.assertEqual(f.output_command(10.51), (0.0, 0.0, 0.0))
        # A newly received command cannot make old feedback fresh.
        f.cmd_time = 10.8
        self.assertEqual(f.output_command(10.8), (0.0, 0.0, 0.0))

    def test_malformed_velocity_schema_uses_the_same_fault_policy(self):
        f = Fake()
        malformed = bytes([0x5A, 6, 1, 0x12, 0, 0])
        f.frame(malformed, 10.02)
        self.assertTrue(f.feedback_pending and f.motion_enabled)
        self.assertEqual(f.published, 0)
        f.frame(malformed, 10.04)
        f.frame(malformed, 10.06)
        self.assertIsNotNone(f.feedback_fault)
        self.assertFalse(f.motion_enabled)

    def test_repeated_or_dense_errors_disable_motion(self):
        for interleave in (False, True):
            f = Fake()
            for i in range(3):
                f.frame(BAD_FRAMES[0], 10.02 + i * 0.04)
                if interleave and i < 2:
                    f.frame(frame(0, 39, 0, 0), 10.04 + i * 0.04)
            self.assertIsNotNone(f.feedback_fault)
            self.assertFalse(f.motion_enabled)
            self.assertEqual(f.command, (0.0, 0.0, 0.0))
            for i in range(FEEDBACK_RECOVERY_FRAMES):
                f.frame(frame(0, 0, 0, 0), 10.14 + i * 0.02)
            self.assertIsNone(f.feedback_fault)
            self.assertFalse(f.motion_enabled or f.feedback_pending)
            self.assertEqual(f.output_command(10.24), (0.0, 0.0, 0.0))

    def test_distant_isolated_events_do_not_accumulate_as_a_fault(self):
        f = Fake()
        for k in range(2):
            t = 10.0 + k
            f.frame(BAD_FRAMES[0], t + 0.02)
            for i in range(12):
                f.frame(frame(0, 31, 0, 0), t + 0.04 + i * 0.02)
        self.assertIsNone(f.feedback_fault)
        self.assertTrue(f.motion_enabled)
        self.assertEqual(f.feedback_isolated, 2)

    def test_recovery_requires_consecutive_fresh_frames(self):
        f = Fake()
        for i in range(3):
            f.frame(BAD_FRAMES[0], 10.0 + i * 0.02)
        for i in range(4):
            f.frame(frame(0, 0, 0, 0), 10.1 + i * 0.02)
        f.frame(frame(0, 0, 0, 0), 10.5)
        self.assertIsNotNone(f.feedback_fault)
        f.frame(BAD_FRAMES[0], 10.52)
        self.assertEqual(f.recovery_streak, 0)

    def test_evidence_file_is_bounded_and_contains_raw_context(self):
        f = Fake()
        f.frame(BAD_FRAMES[0], 10.02)
        with TemporaryDirectory() as directory, patch(
            "car_control.base_driver.log_directory", return_value=Path(directory)
        ):
            BaseDriver.record_feedback_event(f, "sample_rejected", "test")
            file = Path(directory) / "feedback_events.jsonl"
            self.assertEqual(
                json.loads(file.read_text())["context"][-1]["raw_fields"],
                [-21313, 21353, 0, 16240],
            )
            file.write_text("x" * (1024 * 1024 + 1))
            BaseDriver.record_feedback_event(f, "sample_rejected", "test")
            self.assertLess(file.stat().st_size, 10000)

    def test_regular_feedback_above_old_caps_remains_valid(self):
        f = Fake()
        f.frame(frame(220, 50, 0, 600), 10.02)
        self.assertEqual(f.v, (0.22, 0.05, 0.6))
        self.assertFalse(f.feedback_pending)

    def test_confirmed_fault_reaches_consumers(self):
        mock = SimpleNamespace(
            state={"base": (String(data="feedback_age=0 fault=captured raw frame"), 0)},
            get_clock=lambda: SimpleNamespace(
                now=lambda: SimpleNamespace(nanoseconds=0)
            ),
        )
        for method, arg in [(CommandRouter.sensors, "nav"), (Navigator.health, None)]:
            with self.assertRaises(RuntimeError):
                method(mock, arg) if arg else method(mock)


if __name__ == "__main__":
    unittest.main(verbosity=2)
