"""Coverage registration cannot silently omit new test scripts."""

import importlib.util
from pathlib import Path
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location("test_catalog", ROOT / "scripts/test_catalog.py")
catalog = importlib.util.module_from_spec(spec)
spec.loader.exec_module(catalog)


class CatalogTests(unittest.TestCase):
    def test_all_covers_every_file_and_both_mapping_modes(self):
        plan = catalog.execution_plan("all", ROOT / "tests")
        self.assertEqual({name for name, variant in plan if variant != "ctest"},
                         {p.stem for p in (ROOT / "tests").glob("test_*.py")})
        self.assertIn(("test_mapping_closed_loop", "lidar-only"), plan)
        self.assertIn(("test_mapping_closed_loop", "wheel-odometry"), plan)
        self.assertIn(("test_nav2_heading_regression", "default"), plan)
        self.assertIn(("test_exploration_retries", "default"), plan)
        self.assertIn(("explore_lite", "ctest"), plan)

    def test_unclassified_or_missing_tests_fail_before_running(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            names = catalog.PURE + catalog.ROS_QUICK + catalog.MAPPING + catalog.NAV2 + catalog.EXPLORATION
            for name in names:
                (root / (name + ".py")).touch()
            (root / "test_unclassified.py").touch()
            with self.assertRaisesRegex(ValueError, "unclassified"):
                catalog.execution_plan("all", root)
            (root / "test_unclassified.py").unlink()
            (root / (names[0] + ".py")).unlink()
            with self.assertRaisesRegex(ValueError, "missing"):
                catalog.execution_plan("quick", root)

    def test_pure_and_quick_exclude_heavy_stacks(self):
        pure = {name for name, _ in catalog.execution_plan("pure", ROOT / "tests")}
        quick = {name for name, _ in catalog.execution_plan("quick", ROOT / "tests")}
        self.assertEqual(pure, set(catalog.PURE))
        self.assertFalse(pure & set(catalog.ROS_QUICK))
        self.assertTrue(set(catalog.PURE + catalog.ROS_QUICK) == quick)
        self.assertFalse(quick & set(catalog.MAPPING + catalog.NAV2 + catalog.EXPLORATION))


if __name__ == "__main__":
    unittest.main()
