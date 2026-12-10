"""Resolve real Foxy launch parameters; no processes, nodes or motion started."""

import importlib.util
import math
from pathlib import Path
import shutil
import tempfile
import unittest

from launch import LaunchContext
import yaml

ROOT = Path(__file__).resolve().parents[1]
SPEC = importlib.util.spec_from_file_location(
    "navigation_launch_under_test", ROOT / "launch/navigation.launch.py"
)
NAVIGATION = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(NAVIGATION)


class NavigationLaunchTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.root = Path(self.temporary.name)
        shutil.copytree(ROOT / "config", self.root / "config")
        self.config_file = self.root / "config/nav2.yaml"

    def configured(self, tolerance=None):
        config = yaml.safe_load(self.config_file.read_text())
        goal_checker = config["controller_server"]["ros__parameters"]["goal_checker"]
        if tolerance is not None:
            goal_checker["yaw_goal_tolerance"] = tolerance
            self.config_file.write_text(yaml.safe_dump(config))
        return goal_checker

    def effective(self, exploration):
        context = LaunchContext()
        context.launch_configurations.update(map="/unused/map.yaml", use_sim_time="false")
        filename = NAVIGATION.nav2_parameters(self.root, exploration=exploration).perform(context)
        self.addCleanup(Path(filename).unlink, missing_ok=True)
        return yaml.safe_load(Path(filename).read_text())["controller_server"]["ros__parameters"]["goal_checker"]

    def test_controller_headroom_preserves_configured_public_bound(self):
        original = self.config_file.read_bytes()
        public = self.configured()
        self.assertAlmostEqual(public["yaw_goal_tolerance"], math.radians(15))
        for exploration in (False, True):
            with self.subTest(exploration=exploration):
                effective = self.effective(exploration)
                self.assertAlmostEqual(effective["yaw_goal_tolerance"], math.radians(13.5))
                self.assertEqual(effective["xy_goal_tolerance"], public["xy_goal_tolerance"])
                self.assertEqual(effective["stateful"], public["stateful"])
        self.assertEqual(self.config_file.read_bytes(), original)

    def test_headroom_follows_a_changed_public_bound(self):
        self.configured(math.radians(10))
        for exploration in (False, True):
            self.assertAlmostEqual(self.effective(exploration)["yaw_goal_tolerance"], math.radians(9))
        self.assertAlmostEqual(self.configured()["yaw_goal_tolerance"], math.radians(10))

    def test_invalid_public_limits_are_rejected_before_starting_nodes(self):
        for tolerance in (0, -0.1, math.pi + 0.01, math.inf, math.nan, True, "15 degrees"):
            for exploration in (False, True):
                with self.subTest(tolerance=tolerance, exploration=exploration):
                    self.configured(tolerance)
                    with self.assertRaisesRegex(ValueError, "yaw_goal_tolerance"):
                        self.effective(exploration)


if __name__ == "__main__":
    unittest.main(verbosity=2)
