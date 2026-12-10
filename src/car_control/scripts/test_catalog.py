#!/usr/bin/env python3
"""Register isolated tests without importing their executable module bodies."""

import argparse
from pathlib import Path

PURE = (
    "test_motion", "test_protocol", "test_collision", "test_goal_safety",
    "test_test_catalog",
)
ROS_QUICK = (
    "test_serial_bridge", "test_mapping_input", "test_localization",
    "test_base_feedback", "test_motion_readiness", "test_command_router",
    "test_goal_listener", "test_navigation_control", "test_exploration_supervisor",
    "test_router_parameters", "test_navigation_launch",
)
MAPPING = ("test_mapping_closed_loop",)
NAV2 = ("test_nav2_closed_loop", "test_nav2_heading_regression")
EXPLORATION = ("test_exploration_retries", "test_exploration_closed_loop")
MODES = ("quick", "pure", "mapping", "cartographer", "lidar-only", "slam-all",
         "nav2", "exploration", "all")


def execution_plan(mode, test_directory):
    """Fail visibly if a new test has not been classified or a file vanished."""
    registered = PURE + ROS_QUICK + MAPPING + NAV2 + EXPLORATION
    found = {p.stem for p in Path(test_directory).glob("test_*.py")}
    if len(set(registered)) != len(registered):
        raise ValueError("Duplicate test registration")
    missing, unknown = set(registered) - found, found - set(registered)
    if missing or unknown:
        raise ValueError("Test catalog mismatch: missing=%s; unclassified=%s" %
                         (sorted(missing), sorted(unknown)))
    if mode not in MODES:
        raise ValueError("Unknown test mode: " + mode)
    plan = [(name, "default") for name in PURE]
    if mode == "pure":
        return plan
    plan.extend((name, "default") for name in ROS_QUICK)
    if mode in ("lidar-only", "slam-all", "all"):
        plan.append((MAPPING[0], "lidar-only"))
    if mode in ("mapping", "cartographer", "slam-all", "all"):
        plan.append((MAPPING[0], "wheel-odometry"))
    if mode in ("nav2", "all"):
        plan.extend((name, "default") for name in NAV2)
    if mode in ("exploration", "all"):
        plan.extend((name, "default") for name in EXPLORATION)
    if mode == "all":
        plan.append(("explore_lite", "ctest"))
    return plan


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=MODES)
    parser.add_argument("--tests", type=Path,
                        default=Path(__file__).resolve().parents[1] / "tests")
    args = parser.parse_args()
    try:
        for name, variant in execution_plan(args.mode, args.tests):
            print(name + "\t" + variant)
    except ValueError as error:
        parser.error(str(error))


if __name__ == "__main__":
    main()
