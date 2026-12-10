"""Verify one motion configuration and numerical command handling."""

import math
import os
from pathlib import Path
import tempfile
import unittest
import yaml
from car_control.motion import load_settings, clamp_command, nav2_overrides


class MotionTests(unittest.TestCase):
    def test_settings_shared_with_nav2(self):
        settings = load_settings()
        self.assertEqual(
            nav2_overrides(settings)["FollowPath.max_speed_xy"], settings["max_linear"]
        )
        self.assertNotIn("profiles", settings)

    def test_command_settings_are_not_tied_to_old_feedback_caps(self):
        cfg = load_settings()
        cfg.update(max_x=0.25, max_linear=0.25, max_angular=0.6)
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "config"
            path.mkdir()
            (path / "motion.yaml").write_text(yaml.safe_dump(cfg))
            self.assertEqual(load_settings(directory)["max_linear"], 0.25)

    def test_vector_cap_and_small_commands(self):
        settings = load_settings()
        for x, y, w in [(1.0, 1.0, 2.0), (-1.0, -1.0, -2.0), (0.01, -0.005, 0.01)]:
            vx, vy, wz = clamp_command(x, y, w, settings)
            self.assertLessEqual(math.hypot(vx, vy), settings["max_linear"] + 1e-12)
            self.assertLessEqual(abs(wz), settings["max_angular"])
            self.assertGreater(vx * x, 0)
            self.assertGreater(vy * y, 0)
        self.assertEqual(
            clamp_command(0.001, -0.001, 0.001, settings), (0.001, -0.001, 0.001)
        )

    def test_nonfinite_command_rejected(self):
        for value in (float("nan"), float("inf"), -float("inf")):
            with self.assertRaises(ValueError):
                clamp_command(value, 0.0, 0.0, load_settings())

    def test_invalid_configuration_rejected(self):
        original = yaml.safe_load(
            (Path(os.environ["CAR_ROOT"]) / "config/motion.yaml").read_text()
        )
        for key, value in [
            ("max_linear", float("nan")),
            ("max_x", -0.1),
            ("feedback_outlier_ratio", 0.5),
            ("key_timeout", True),
        ]:
            with tempfile.TemporaryDirectory() as directory:
                cfg = dict(original)
                cfg[key] = value
                path = Path(directory) / "config"
                path.mkdir()
                (path / "motion.yaml").write_text(yaml.safe_dump(cfg))
                with self.assertRaises(ValueError):
                    load_settings(directory)


if __name__ == "__main__":
    unittest.main()
