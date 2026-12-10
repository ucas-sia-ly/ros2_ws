"""Resolve installed resources separately from writable run logs.

CAR_ROOT is an optional source/test override; direct ros2 commands use
the package's installed share directory without requiring the car wrapper.
"""

import os
from pathlib import Path


def project_root() -> Path:
    """Return the directory containing config/, launch/ and maps/."""
    override = os.environ.get("CAR_ROOT")
    if override:
        return Path(override).resolve()
    from ament_index_python.packages import get_package_share_directory

    return Path(get_package_share_directory("car_control"))


def log_directory() -> Path:
    """Keep source-based tests isolated and installed resources read-only."""
    override = os.environ.get("CAR_LOG_DIR")
    if override:
        return Path(override)
    if os.environ.get("CAR_ROOT"):
        return project_root() / "logs"
    return Path(os.environ.get("ROS_HOME", str(Path.home() / ".ros"))) / "car" / "logs"
